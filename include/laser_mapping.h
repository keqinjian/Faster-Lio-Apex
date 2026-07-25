#ifndef FASTER_LIO_LASER_MAPPING_H
#define FASTER_LIO_LASER_MAPPING_H

#include <livox_ros_driver/CustomMsg.h>
#include <nav_msgs/Path.h>
#include <pcl/filters/voxel_grid.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Bool.h>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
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
    ~LaserMapping();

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
    /// 调用方已持 fast_state_mtx_；只推进镜像状态，不发布。用于正常 IMU 回调及 LiDAR anchor 后重放。
    bool PropagateFastStateLocked(const sensor_msgs::Imu::ConstPtr &msg);
    /// APEX：发布 nav_msgs/Odometry 到 odom_imu_topic_（twist.linear 为世界系线速度）。
    /// 形参为 fast_state_ 快照；最终发布门会校验 anchor 代次，拒绝重锚后的旧快照。
    void PublishOdometryIMU(const ros::Time &stamp, const Eigen::Vector3d &pos,
                            const Eigen::Quaterniond &rot, const Eigen::Vector3d &vel,
                            const Eigen::Matrix<double, 6, 6> &pose_cov,
                            const Eigen::Matrix<double, 6, 6> &twist_cov);

    void SubAndPubToROS(ros::NodeHandle &nh);
    /// 传感器时间轴发生不可恢复错误时锁定停发；不在飞行中自动重置 EKF/地图。
    void LatchSensorTimeFault(const char *reason);
    /// 清空当前同步包，避免旧点云或旧 IMU 被下一帧复用。
    void ClearCurrentMeasure();
    /// 失效高频镜像状态；调用方不需要持有 fast_state_mtx_。
    void InvalidateFastState();
    /// 将空点云/过少点等早退路径纳入与 No Effective Points 相同的安全计数。
    void HandleLidarObservationFailure(const char *reason);

    bool LoadParams(ros::NodeHandle &nh);
    bool LoadParamsFromYAML(const std::string &yaml);
    bool ValidateParams() const;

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
    double filter_size_surf_min_ = 0.5;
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
    /// APEX：逐点匹配结果。并行匹配时每个执行通道只写自己的下标，帧末再顺序汇总，避免共享计数器竞态。
    enum class MatchStatus : unsigned char {
        kNoNeighbor = 0,   // iVox 近邻不足
        kPlaneFail = 1,    // 近邻足够，但无法拟合可靠平面
        kResidualFail = 2, // 平面成立，但点面残差门限未通过
        kEffective = 3,    // 最终成为有效点面约束
    };
    std::vector<MatchStatus> match_status_;
    int match_no_neighbor_num_ = 0;
    int match_plane_fail_num_ = 0;
    int match_residual_fail_num_ = 0;

    /// ros pub and sub stuffs
    ros::Subscriber sub_pcl_;
    ros::Subscriber sub_imu_;
    ros::Subscriber sub_imu_init_stationary_;
    // IMU 使用独立回调队列/线程，避免耗时 LiDAR IEKF 阻塞 200 Hz 高频里程计。
    // LiDAR 与控制类回调仍由主线程 spinOnce 串行处理，不并发访问 kf_/地图。
    ros::CallbackQueue imu_callback_queue_;
    std::unique_ptr<ros::AsyncSpinner> imu_spinner_;
    ros::Publisher pub_laser_cloud_world_;
    ros::Publisher pub_laser_cloud_body_;
    ros::Publisher pub_laser_cloud_effect_world_;
    ros::Publisher pub_odom_aft_mapped_;
    ros::Publisher pub_path_;
    std::string tf_imu_frame_;
    std::string tf_world_frame_;

    std::mutex mtx_buffer_;
    // 严格串行化“进入停发状态”和最终发布/地图写入，消除 check-then-act 并发窗口。
    std::mutex output_gate_mtx_;
    std::deque<double> time_buffer_;
    std::deque<PointCloudType::Ptr> lidar_buffer_;
    std::deque<sensor_msgs::Imu::ConstPtr> imu_buffer_;
    nav_msgs::Odometry odom_aft_mapped_;

    /// options
    bool time_sync_en_ = false;
    std::atomic<double> timediff_lidar_wrt_imu_{0.0};
    double last_timestamp_lidar_ = 0;
    double lidar_end_time_ = 0;
    double last_timestamp_imu_ = -1.0;
    double first_lidar_time_ = 0.0;
    bool lidar_pushed_ = false;
    std::atomic<bool> sensor_time_fault_pending_{false};  // 故障线程等待输出门期间也立即阻止新操作
    std::atomic<bool> sensor_time_fault_{false};  // IMU/LiDAR 时间回跳后 sticky，重启节点才能清除
    std::size_t max_lidar_buffer_size_ = 20;
    std::size_t max_imu_buffer_size_ = 2000;
    double max_sensor_buffer_age_ = 2.0;

    /// statistics and flags ///
    int scan_count_ = 0;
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
        double acc_scale = 1.0;                                     // LiDAR anchor 时快照，避免 IMU 线程访问 p_imu_
        Eigen::Matrix<double, 6, 6> pose_cov = Eigen::Matrix<double, 6, 6>::Identity();
        Eigen::Matrix<double, 6, 6> twist_cov = Eigen::Matrix<double, 6, 6>::Identity();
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
    std::uint64_t fast_state_generation_ = 0;    // anchor/失效代次；拒绝重锚后才到达发布门的旧快照
    double last_imu_integrate_time_ = -1.0;     // 上一 IMU 积分时刻，用于 dt；与 lidar_end 对齐防乱序
    double last_lidar_anchor_time_ = -1.0;      // 最近一次通过健康检查的 LiDAR iEKF anchor 时间
    double odom_imu_max_anchor_age_ = 0.2;      // 高频里程计允许脱离 LiDAR anchor 的最长时间（秒）
    bool anchor_timeout_logged_ = false;

    bool odom_imu_pub_en_ = false;               // YAML/ROS：publish/odom_imu_pub_en，默认关
    std::string odom_imu_topic_ = "/Odometry_imu";  // YAML/ROS：publish/odom_imu_topic
    std::string odom_imu_velocity_frame_ = "world"; // 兼容 APEX 既有接口；仅允许 world
    double odom_imu_pos_cov_floor_ = 1e-4;          // 位置方差下限（m²）
    double odom_imu_rot_cov_floor_ = 1e-4;          // 姿态方差下限（rad²）
    double odom_imu_vel_cov_floor_ = 2.5e-3;        // 世界系速度方差下限（(m/s)²）
    double odom_imu_pos_cov_growth_ = 0.02;         // 脱离 anchor 后位置方差增长率（m²/s）
    double odom_imu_rot_cov_growth_ = 0.01;         // 姿态方差增长率（rad²/s）
    double odom_imu_vel_cov_growth_ = 0.05;         // 速度方差增长率（(m/s)²/s）
    int imu_init_min_samples_ = 200;
    int imu_init_max_samples_ = 2000;
    double imu_init_min_duration_sec_ = 1.0;
    double imu_init_gyr_mean_max_ = 0.15;
    double imu_init_gyr_std_max_ = 0.02;
    double imu_init_acc_std_max_ = 0.05;
    double imu_init_acc_norm_min_ = 8.0;
    double imu_init_acc_norm_max_ = 12.0;
    bool imu_init_require_external_stationary_ = false;
    std::string imu_init_stationary_topic_ = "/faster_lio/imu_init_stationary";
    double imu_init_stationary_timeout_sec_ = 0.5;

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
    bool div_fail_stop_en_ = false;                 // YAML：divergence/fail_stop_en；严格失效模式，触发后永久停发
    double div_startup_grace_sec_ = 3.0;           // YAML：divergence/startup_grace_sec；启动期仅冻坏帧地图，不关断
    int div_no_effective_consecutive_ = 3;         // YAML：divergence/no_effective_consecutive；连续零有效点触发阈值

    int low_eff_consecutive_ = 0;                  // 软发散计数器（连续低 eff_pts 帧数）
    int high_eff_consecutive_ = 0;                 // 恢复计数器（连续高 eff_pts 帧数）
    int soft_diverged_age_ = 0;                    // 软发散持续帧数（用于 timeout 升级到硬发散）
    int no_effective_consecutive_ = 0;             // 严格模式：启动宽限期后连续 effect_feat_num_ == 0 的帧数

    // ----- 双档发散标志 -----
    // soft_diverged_：仅 effect_feat_num 持续过低导致；状态未必被污染，可在点云恢复后清除。
    // hard_diverged_：NaN / vel 爆 / P 爆，状态已被破坏；sticky，必须重启节点。
    std::atomic<bool> soft_diverged_{false};
    std::atomic<bool> hard_diverged_{false};

    /// APEX：聚合判定 —— 任一档发散都视为 "当前不该发布"
    bool IsDiverged() const { return soft_diverged_.load() || hard_diverged_.load(); }
    /// APEX：统一主里程计、高频里程计与 anchor 的关断条件。
    /// 严格模式一旦锁定即强制停发，不再受 action=warn 影响。
    bool ShouldStopOutput() const {
        return sensor_time_fault_pending_.load() || sensor_time_fault_.load() ||
               (divergence_check_en_ && IsDiverged() &&
                (div_fail_stop_en_ || divergence_action_ == DivergenceAction::kStopPub));
    }

    /// APEX：每帧 EKF 更新后调用；负责双档发散检测与软发散自动恢复
    void CheckAndUpdateDivergence();
};

}  // namespace faster_lio

#endif  // FASTER_LIO_LASER_MAPPING_H