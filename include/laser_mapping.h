#ifndef FASTER_LIO_LASER_MAPPING_H
#define FASTER_LIO_LASER_MAPPING_H

#include <livox_ros_driver/CustomMsg.h>
#include <nav_msgs/Path.h>
#include <pcl/filters/voxel_grid.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <condition_variable>
#include <thread>

#include "imu_processing.hpp"
#include "ivox3d/ivox3d.h"
#include "options.h"
#include "pointcloud_preprocess.h"

namespace faster_lio {

class LaserMapping {
   public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW;

#ifdef IVOX_NODE_TYPE_PHC
    using IVoxType = IVox<3, IVoxNodeType::PHC, PointType>;
#else
    using IVoxType = IVox<3, IVoxNodeType::DEFAULT, PointType>;
#endif

    LaserMapping();
    ~LaserMapping() {
        scan_down_body_ = nullptr;
        scan_undistort_ = nullptr;
        scan_down_world_ = nullptr;
        LOG(INFO) << "laser mapping deconstruct";
    }

    /// init with ros
    bool InitROS(ros::NodeHandle &nh);

    /// init without ros
    bool InitWithoutROS(const std::string &config_yaml);

    void Run();

    // callbacks of lidar and imu
    void StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg);
    void LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg);
    void IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in);

    // sync lidar with imu
    bool SyncPackages();

    /// interface of mtk, customized obseravtion model
    void ObsModel(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data);

    ////////////////////////////// debug save / show ////////////////////////////////////////////////////////////////
    void PublishPath(const ros::Publisher pub_path);
    void PublishOdometry(const ros::Publisher &pub_odom_aft_mapped);
    void PublishFrameWorld();
    void PublishFrameBody(const ros::Publisher &pub_laser_cloud_body);
    void PublishFrameEffectWorld(const ros::Publisher &pub_laser_cloud_effect_world);
    void Savetrajectory(const std::string &traj_file);

    void Finish();

   private:
    template <typename T>
    void SetPosestamp(T &out);

    void PointBodyToWorld(PointType const *pi, PointType *const po);
    void PointBodyToWorld(const common::V3F &pi, PointType *const po);
    void PointBodyLidarToIMU(PointType const *const pi, PointType *const po);

    void MapIncremental();

    /// APEX：每帧 IMU 上对镜像状态做刚体积分并发布（与主 EKF 解耦，不改 kf_）
    void IntegrateImuAndPublish(const sensor_msgs::Imu::ConstPtr &msg);
    /// APEX：发布 nav_msgs/Odometry 到 odom_imu_topic_（twist.linear 为世界系线速度）。
    /// 形参为调用方在持锁内拷贝出的 fast_state_ 快照，避免 publish 的 IO 阻塞 fast_state_mtx_。
    void PublishOdometryIMU(const ros::Time &stamp, const Eigen::Vector3d &pos,
                            const Eigen::Quaterniond &rot, const Eigen::Vector3d &vel);

    void SubAndPubToROS(ros::NodeHandle &nh);

    bool LoadParams(ros::NodeHandle &nh);
    bool LoadParamsFromYAML(const std::string &yaml);

    void PrintState(const state_ikfom &s);

   private:
    /// modules
    IVoxType::Options ivox_options_;
    std::shared_ptr<IVoxType> ivox_ = nullptr;                    // localmap in ivox
    std::shared_ptr<PointCloudPreprocess> preprocess_ = nullptr;  // point cloud preprocess
    std::shared_ptr<ImuProcess> p_imu_ = nullptr;                 // imu process

    /// local map related
    float det_range_ = 300.0f;
    double cube_len_ = 0;
    double filter_size_map_min_ = 0;
    bool localmap_initialized_ = false;

    /// params
    std::vector<double> extrinT_{3, 0.0};  // lidar-imu translation
    std::vector<double> extrinR_{9, 0.0};  // lidar-imu rotation
    std::string map_file_path_;

    /// point clouds data
    CloudPtr scan_undistort_{new PointCloudType()};   // scan after undistortion
    CloudPtr scan_down_body_{new PointCloudType()};   // downsampled scan in body
    CloudPtr scan_down_world_{new PointCloudType()};  // downsampled scan in world
    std::vector<PointVector> nearest_points_;         // nearest points of current scan
    common::VV4F corr_pts_;                           // inlier pts
    common::VV4F corr_norm_;                          // inlier plane norms
    pcl::VoxelGrid<PointType> voxel_scan_;            // voxel filter for current scan
    std::vector<float> residuals_;                    // point-to-plane residuals
    std::vector<char> point_selected_surf_;           // selected points
    common::VV4F plane_coef_;                         // plane coeffs

    /// ros pub and sub stuffs
    ros::Subscriber sub_pcl_;
    ros::Subscriber sub_imu_;
    ros::Publisher pub_laser_cloud_world_;
    ros::Publisher pub_laser_cloud_body_;
    ros::Publisher pub_laser_cloud_effect_world_;
    ros::Publisher pub_odom_aft_mapped_;
    ros::Publisher pub_path_;
    std::string tf_imu_frame_;
    std::string tf_world_frame_;

    std::mutex mtx_buffer_;
    std::deque<double> time_buffer_;
    std::deque<PointCloudType::Ptr> lidar_buffer_;
    std::deque<sensor_msgs::Imu::ConstPtr> imu_buffer_;
    nav_msgs::Odometry odom_aft_mapped_;

    /// options
    bool time_sync_en_ = false;
    double timediff_lidar_wrt_imu_ = 0.0;
    double last_timestamp_lidar_ = 0;
    double lidar_end_time_ = 0;
    double last_timestamp_imu_ = -1.0;
    double first_lidar_time_ = 0.0;
    bool lidar_pushed_ = false;

    /// statistics and flags ///
    int scan_count_ = 0;
    int publish_count_ = 0;
    bool flg_first_scan_ = true;
    bool flg_EKF_inited_ = false;
    int pcd_index_ = 0;
    double lidar_mean_scantime_ = 0.0;
    int scan_num_ = 0;
    bool timediff_set_flg_ = false;
    int effect_feat_num_ = 0, frame_num_ = 0;

    ///////////////////////// EKF inputs and output ///////////////////////////////////////////////////////
    common::MeasureGroup measures_;                    // sync IMU and lidar scan
    esekfom::esekf<state_ikfom, 12, input_ikfom> kf_;  // esekf
    state_ikfom state_point_;                          // ekf current state
    vect3 pos_lidar_;                                  // lidar position after eskf update
    common::V3D euler_cur_ = common::V3D::Zero();      // rotation in euler angles
    bool extrinsic_est_en_ = true;

    /////////////////////////  debug show / save /////////////////////////////////////////////////////////
    bool run_in_offline_ = false;
    bool path_pub_en_ = true;
    bool scan_pub_en_ = false;
    bool dense_pub_en_ = false;
    bool scan_body_pub_en_ = false;
    bool scan_effect_pub_en_ = false;
    bool pcd_save_en_ = false;
    bool runtime_pos_log_ = true;
    int pcd_save_interval_ = -1;
    bool path_save_en_ = false;
    std::string dataset_;

    PointCloudType::Ptr pcl_wait_save_{new PointCloudType()};  // debug save
    nav_msgs::Path path_;
    geometry_msgs::PoseStamped msg_body_pose_;

    // ========== FASTER-LIO-APEX：方案 A（高频 IMU 里程计，与 LiDAR 帧率主 /Odometry 并存）==========
    // 每帧 LiDAR 完成 iEKF 更新后，将 EKF 状态拷贝到 fast_state_；帧间仅用 IMU 前向积分外推并发布。
    // 积分方式：中点法（Midpoint）。与 Forward Euler 相比，旋转/机动期间能显著降低 50ms 内的位置/速度误差。
    struct FastOdomState {
        Eigen::Vector3d pos = Eigen::Vector3d::Zero();               // 世界系位置（与 EKF 对齐）
        Eigen::Quaterniond rot = Eigen::Quaterniond::Identity();     // 世界系姿态
        Eigen::Vector3d vel = Eigen::Vector3d::Zero();               // 世界系线速度
        Eigen::Vector3d bg = Eigen::Vector3d::Zero();                // 陀螺零偏（LiDAR 更新时从 EKF 快照）
        Eigen::Vector3d ba = Eigen::Vector3d::Zero();                // 加计零偏快照
        Eigen::Vector3d grav = Eigen::Vector3d::Zero();              // EKF 重力（世界系），与 UndistortPcl 一致
        double time = -1.0;                                          // 记录用时间戳
        bool valid = false;  // EKF 已过 INIT_TIME 且至少 re-anchor 一次后为 true；此前不发布高频里程计

        // ----- 中点积分缓存（前一拍 IMU 已扣零偏后的量，记录在 fast_state_ 同步坐标下）-----
        // anchor 后 bias 会变化，旧值不再适用，因此在 anchor 时一律置 has_prev_imu = false，
        // 第一条新 IMU 走 Forward Euler 兜底，从第二条起用 (prev,curr) 平均做中点积分。
        Eigen::Vector3d omega_prev = Eigen::Vector3d::Zero();
        Eigen::Vector3d acc_body_prev = Eigen::Vector3d::Zero();
        bool has_prev_imu = false;
    };

    FastOdomState fast_state_;                    // 镜像状态，不修改 kf_ / state_point_
    std::mutex fast_state_mtx_;                  // 保护 fast_state_（预留多线程 spin；当前顺序 spin 亦无害）
    double last_imu_integrate_time_ = -1.0;     // 上一 IMU 积分时刻，用于 dt；与 lidar_end 对齐防乱序

    bool odom_imu_pub_en_ = false;               // YAML/ROS：publish/odom_imu_pub_en，默认关
    std::string odom_imu_topic_ = "/Odometry_imu";  // YAML/ROS：publish/odom_imu_topic

    ros::Publisher pub_odom_imu_;                // 高频 nav_msgs/Odometry（默认不写 TF，避免与 /Odometry 冲突）
    nav_msgs::Odometry odom_imu_msg_;

    // ========== FASTER-LIO-APEX：发散检测（不做自动重启，仅 warn / 静默发布）==========
    // 设计原则：飞行中 LIO 内部的 reinit 是危险动作（地图清空、需要静止 IMU 重新初始化），
    //          只在地面 / disarmed 时才适合做。本检测器只负责 detect + 静默 + 警告日志，
    //          不主动触碰 kf_ / ivox_ / p_imu_。真正的"重启"应由外层守护节点根据 armed 状态决定。
    enum class DivergenceAction {
        kWarn = 0,      // 仅 LOG 警告，正常发布
        kStopPub = 1,   // 警告 + 停止发布 /Odometry 与 /Odometry_imu，让 PX4 自然回退到 IMU 推算
    };

    bool divergence_check_en_ = false;             // YAML：divergence/enable
    DivergenceAction divergence_action_ = DivergenceAction::kWarn;  // YAML：divergence/action
    double div_vel_max_ = 30.0;                    // YAML：divergence/vel_max（m/s），超此值视为硬发散
    double div_pos_cov_max_ = 1.0;                 // YAML：divergence/pos_cov_max（m），位置 1σ 超此视为硬发散
    int div_min_eff_pts_ = 50;                     // YAML：divergence/min_eff_pts，单帧有效点低于此 → 进入软发散累积
    int div_min_eff_consecutive_ = 10;             // YAML：divergence/min_eff_consecutive，软发散触发阈值（帧）
    bool div_soft_recovery_en_ = true;             // YAML：divergence/soft_recovery_en；
                                                   // true=v1.2 行为（软发散可自动恢复），false=v1.0 行为（任何发散都 sticky）
                                                   // 极保守用户/首飞建议 false；调好阈值后再开 true
    int div_recover_eff_pts_ = 100;                // YAML：divergence/recover_eff_pts，恢复需要的有效点下限（>= 触发阈值）
    int div_recover_consecutive_ = 20;             // YAML：divergence/recover_consecutive，恢复需要连续正常帧数
    int div_soft_timeout_consecutive_ = 600;       // YAML：divergence/soft_timeout_consecutive，软发散持续 N 帧未恢复 → 升级硬发散
    double div_recover_residual_max_ = 0.05;       // YAML：divergence/recover_residual_max（m）；恢复时单帧 ICP 残差均值上限。
                                                   // 防止「错位地图给出的高有效点匹配」假装恢复——这是 v1.2 相对 v1.0/v1.1 必须补上的安全门

    int low_eff_consecutive_ = 0;                  // 软发散计数器（连续低 eff_pts 帧数）
    int high_eff_consecutive_ = 0;                 // 恢复计数器（连续高 eff_pts 帧数）
    int soft_diverged_age_ = 0;                    // 软发散持续帧数（用于 timeout 升级到硬发散）

    // ----- 双档发散标志 -----
    // soft_diverged_：仅 effect_feat_num 持续过低导致；状态未必被污染，可在点云恢复后清除。
    // hard_diverged_：NaN / vel 爆 / P 爆，状态已被破坏；sticky，必须重启节点。
    bool soft_diverged_ = false;
    bool hard_diverged_ = false;

    /// APEX：聚合判定 —— 任一档发散都视为 "当前不该发布"
    bool IsDiverged() const { return soft_diverged_ || hard_diverged_; }

    /// APEX：每帧 EKF 更新后调用；负责双档发散检测与软发散自动恢复
    void CheckAndUpdateDivergence();
};

}  // namespace faster_lio

#endif  // FASTER_LIO_LASER_MAPPING_H