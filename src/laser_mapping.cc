#include <tf/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>
#include <execution>
#include <fstream>

#include "laser_mapping.h"
#include "utils.h"

namespace faster_lio {

bool LaserMapping::InitROS(ros::NodeHandle &nh) {
    LoadParams(nh);
    SubAndPubToROS(nh);

    // localmap init (after LoadParams)
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    // esekf init
    std::vector<double> epsi(23, 0.001);
    kf_.init_dyn_share(
        get_f, df_dx, df_dw,
        [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) { ObsModel(s, ekfom_data); },
        options::NUM_MAX_ITERATIONS, epsi.data());

    return true;
}

bool LaserMapping::InitWithoutROS(const std::string &config_yaml) {
    LOG(INFO) << "init laser mapping from " << config_yaml;
    if (!LoadParamsFromYAML(config_yaml)) {
        return false;
    }

    // localmap init (after LoadParams)
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    // esekf init
    std::vector<double> epsi(23, 0.001);
    kf_.init_dyn_share(
        get_f, df_dx, df_dw,
        [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) { ObsModel(s, ekfom_data); },
        options::NUM_MAX_ITERATIONS, epsi.data());

    if (std::is_same<IVoxType, IVox<3, IVoxNodeType::PHC, pcl::PointXYZI>>::value == true) {
        LOG(INFO) << "using phc ivox";
    } else if (std::is_same<IVoxType, IVox<3, IVoxNodeType::DEFAULT, pcl::PointXYZI>>::value == true) {
        LOG(INFO) << "using default ivox";
    }

    return true;
}

bool LaserMapping::LoadParams(ros::NodeHandle &nh) {
    // get params from param server
    int lidar_type, ivox_nearby_type;
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;
    double filter_size_surf_min;
    common::V3D lidar_T_wrt_IMU;
    common::M3D lidar_R_wrt_IMU;

    nh.param<bool>("path_save_en", path_save_en_, true);
    nh.param<bool>("publish/path_publish_en", path_pub_en_, true);
    nh.param<bool>("publish/scan_publish_en", scan_pub_en_, true);
    nh.param<bool>("publish/dense_publish_en", dense_pub_en_, false);
    nh.param<bool>("publish/scan_bodyframe_pub_en", scan_body_pub_en_, true);
    nh.param<bool>("publish/scan_effect_pub_en", scan_effect_pub_en_, false);
    nh.param<std::string>("publish/tf_imu_frame", tf_imu_frame_, "body");
    nh.param<std::string>("publish/tf_world_frame", tf_world_frame_, "camera_init");
    // APEX：是否发布 IMU 速率高频里程计；话题名见 odom_imu_topic（默认 /Odometry_imu，与 /Odometry 并存）
    nh.param<bool>("publish/odom_imu_pub_en", odom_imu_pub_en_, false);
    nh.param<std::string>("publish/odom_imu_topic", odom_imu_topic_, std::string("/Odometry_imu"));

    nh.param<int>("max_iteration", options::NUM_MAX_ITERATIONS, 4);
    nh.param<float>("esti_plane_threshold", options::ESTI_PLANE_THRESHOLD, 0.1);
    nh.param<std::string>("map_file_path", map_file_path_, "");
    nh.param<bool>("common/time_sync_en", time_sync_en_, false);
    nh.param<double>("filter_size_surf", filter_size_surf_min, 0.5);
    nh.param<double>("filter_size_map", filter_size_map_min_, 0.0);
    nh.param<double>("cube_side_length", cube_len_, 200);
    nh.param<float>("mapping/det_range", det_range_, 300.f);
    nh.param<double>("mapping/gyr_cov", gyr_cov, 0.1);
    nh.param<double>("mapping/acc_cov", acc_cov, 0.1);
    nh.param<double>("mapping/b_gyr_cov", b_gyr_cov, 0.0001);
    nh.param<double>("mapping/b_acc_cov", b_acc_cov, 0.0001);
    nh.param<double>("preprocess/blind", preprocess_->Blind(), 0.01);
    nh.param<float>("preprocess/time_scale", preprocess_->TimeScale(), 1e-3);
    nh.param<int>("preprocess/lidar_type", lidar_type, 1);
    nh.param<int>("preprocess/scan_line", preprocess_->NumScans(), 16);
    nh.param<int>("point_filter_num", preprocess_->PointFilterNum(), 2);
    nh.param<bool>("feature_extract_enable", preprocess_->FeatureEnabled(), false);
    nh.param<bool>("runtime_pos_log_enable", runtime_pos_log_, true);
    nh.param<bool>("mapping/extrinsic_est_en", extrinsic_est_en_, true);
    nh.param<bool>("pcd_save/pcd_save_en", pcd_save_en_, false);
    nh.param<int>("pcd_save/interval", pcd_save_interval_, -1);
    nh.param<std::vector<double>>("mapping/extrinsic_T", extrinT_, std::vector<double>());
    nh.param<std::vector<double>>("mapping/extrinsic_R", extrinR_, std::vector<double>());

    nh.param<float>("ivox_grid_resolution", ivox_options_.resolution_, 0.2);
    nh.param<int>("ivox_nearby_type", ivox_nearby_type, 18);
    // APEX：iVox 体素 LRU 上限（机载长时可显式调小防 OOM）；未配置则沿用 ivox 库默认 1e6
    int ivox_capacity = static_cast<int>(ivox_options_.capacity_);
    nh.param<int>("ivox_capacity", ivox_capacity, ivox_capacity);
    if (ivox_capacity > 0) {
        ivox_options_.capacity_ = static_cast<std::size_t>(ivox_capacity);
    }

    // APEX：发散检测开关与阈值；默认关闭以保持向后兼容
    nh.param<bool>("divergence/enable", divergence_check_en_, false);
    std::string divergence_action_str;
    nh.param<std::string>("divergence/action", divergence_action_str, std::string("warn"));
    divergence_action_ =
        (divergence_action_str == "stop_pub") ? DivergenceAction::kStopPub : DivergenceAction::kWarn;
    nh.param<double>("divergence/vel_max", div_vel_max_, 30.0);
    nh.param<double>("divergence/pos_cov_max", div_pos_cov_max_, 1.0);
    nh.param<int>("divergence/min_eff_pts", div_min_eff_pts_, 50);
    nh.param<int>("divergence/min_eff_consecutive", div_min_eff_consecutive_, 10);
    // APEX v1.2：软发散是否允许自动恢复。false 时退化为 v1.0 行为（一旦触发即 sticky）
    nh.param<bool>("divergence/soft_recovery_en", div_soft_recovery_en_, true);
    // APEX：软发散自动恢复参数；recover_eff_pts 应 >= min_eff_pts 以避免阈值边缘抖动
    nh.param<int>("divergence/recover_eff_pts", div_recover_eff_pts_, 100);
    nh.param<int>("divergence/recover_consecutive", div_recover_consecutive_, 20);
    nh.param<int>("divergence/soft_timeout_consecutive", div_soft_timeout_consecutive_, 600);
    // APEX v1.2 安全加固：恢复时同时校验 ICP 残差均值（防错位地图假恢复）
    nh.param<double>("divergence/recover_residual_max", div_recover_residual_max_, 0.05);
    if (div_recover_eff_pts_ < div_min_eff_pts_) {
        LOG(WARNING) << "[divergence] recover_eff_pts (" << div_recover_eff_pts_
                     << ") < min_eff_pts (" << div_min_eff_pts_ << "), forcing equal to avoid hysteresis loop";
        div_recover_eff_pts_ = div_min_eff_pts_;
    }

    LOG(INFO) << "lidar_type " << lidar_type;
    if (lidar_type == 1) {
        preprocess_->SetLidarType(LidarType::AVIA);
        LOG(INFO) << "Using AVIA Lidar (livox_ros_driver::CustomMsg)";
    } else if (lidar_type == 2) {
        preprocess_->SetLidarType(LidarType::VELO32);
        LOG(INFO) << "Using Velodyne 32 Lidar";
    } else if (lidar_type == 3) {
        preprocess_->SetLidarType(LidarType::OUST64);
        LOG(INFO) << "Using OUST 64 Lidar";
    } else if (lidar_type == 4) {
        preprocess_->SetLidarType(LidarType::HESAIxt32);
        LOG(INFO) << "Using Hesai Pandar 32 Lidar";
    } else if (lidar_type == 5) {
        preprocess_->SetLidarType(LidarType::ROBOSENSE);
        LOG(INFO) << "Using Robosense Lidar";
    } else if (lidar_type == 6) {
        preprocess_->SetLidarType(LidarType::LIVOX);
        LOG(INFO) << "Using Livox Lidar (sensor_msgs::PointCloud2)";
    } else {
        LOG(WARNING) << "unknown lidar_type";
        return false;
    }

    if (ivox_nearby_type == 0) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
    } else if (ivox_nearby_type == 6) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    } else if (ivox_nearby_type == 18) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    } else if (ivox_nearby_type == 26) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
    } else {
        LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    }

    path_.header.stamp = ros::Time::now();
    path_.header.frame_id = tf_world_frame_;

    voxel_scan_.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);

    lidar_T_wrt_IMU = common::VecFromArray<double>(extrinT_);
    lidar_R_wrt_IMU = common::MatFromArray<double>(extrinR_);

    p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
    p_imu_->SetGyrCov(common::V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu_->SetAccCov(common::V3D(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(common::V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(common::V3D(b_acc_cov, b_acc_cov, b_acc_cov));
    return true;
}

bool LaserMapping::LoadParamsFromYAML(const std::string &yaml_file) {
    // get params from yaml
    int lidar_type, ivox_nearby_type;
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;
    double filter_size_surf_min;
    common::V3D lidar_T_wrt_IMU;
    common::M3D lidar_R_wrt_IMU;

    auto yaml = YAML::LoadFile(yaml_file);
    try {
        path_pub_en_ = yaml["publish"]["path_publish_en"].as<bool>();
        scan_pub_en_ = yaml["publish"]["scan_publish_en"].as<bool>();
        dense_pub_en_ = yaml["publish"]["dense_publish_en"].as<bool>();
        scan_body_pub_en_ = yaml["publish"]["scan_bodyframe_pub_en"].as<bool>();
        scan_effect_pub_en_ = yaml["publish"]["scan_effect_pub_en"].as<bool>();
        tf_imu_frame_ = yaml["publish"]["tf_imu_frame"].as<std::string>("body");
        tf_world_frame_ = yaml["publish"]["tf_world_frame"].as<std::string>("camera_init");
        // APEX：YAML 中可选；缺省则保持构造函数/上次 LoadParams 的默认值
        if (yaml["publish"]["odom_imu_pub_en"]) {
            odom_imu_pub_en_ = yaml["publish"]["odom_imu_pub_en"].as<bool>();
        }
        if (yaml["publish"]["odom_imu_topic"]) {
            odom_imu_topic_ = yaml["publish"]["odom_imu_topic"].as<std::string>();
        }
        path_save_en_ = yaml["path_save_en"].as<bool>();

        options::NUM_MAX_ITERATIONS = yaml["max_iteration"].as<int>();
        options::ESTI_PLANE_THRESHOLD = yaml["esti_plane_threshold"].as<float>();
        time_sync_en_ = yaml["common"]["time_sync_en"].as<bool>();

        filter_size_surf_min = yaml["filter_size_surf"].as<float>();
        filter_size_map_min_ = yaml["filter_size_map"].as<float>();
        cube_len_ = yaml["cube_side_length"].as<int>();
        det_range_ = yaml["mapping"]["det_range"].as<float>();
        gyr_cov = yaml["mapping"]["gyr_cov"].as<float>();
        acc_cov = yaml["mapping"]["acc_cov"].as<float>();
        b_gyr_cov = yaml["mapping"]["b_gyr_cov"].as<float>();
        b_acc_cov = yaml["mapping"]["b_acc_cov"].as<float>();
        preprocess_->Blind() = yaml["preprocess"]["blind"].as<double>();
        preprocess_->TimeScale() = yaml["preprocess"]["time_scale"].as<double>();
        lidar_type = yaml["preprocess"]["lidar_type"].as<int>();
        preprocess_->NumScans() = yaml["preprocess"]["scan_line"].as<int>();
        preprocess_->PointFilterNum() = yaml["point_filter_num"].as<int>();
        preprocess_->FeatureEnabled() = yaml["feature_extract_enable"].as<bool>();
        extrinsic_est_en_ = yaml["mapping"]["extrinsic_est_en"].as<bool>();
        pcd_save_en_ = yaml["pcd_save"]["pcd_save_en"].as<bool>();
        pcd_save_interval_ = yaml["pcd_save"]["interval"].as<int>();
        extrinT_ = yaml["mapping"]["extrinsic_T"].as<std::vector<double>>();
        extrinR_ = yaml["mapping"]["extrinsic_R"].as<std::vector<double>>();

        // APEX：发散检测段，YAML 无此键时沿用 LoadParams / 构造函数默认值
        if (yaml["divergence"]) {
            const auto &div = yaml["divergence"];
            if (div["enable"]) divergence_check_en_ = div["enable"].as<bool>();
            if (div["action"]) {
                const std::string a = div["action"].as<std::string>();
                divergence_action_ =
                    (a == "stop_pub") ? DivergenceAction::kStopPub : DivergenceAction::kWarn;
            }
            if (div["vel_max"]) div_vel_max_ = div["vel_max"].as<double>();
            if (div["pos_cov_max"]) div_pos_cov_max_ = div["pos_cov_max"].as<double>();
            if (div["min_eff_pts"]) div_min_eff_pts_ = div["min_eff_pts"].as<int>();
            if (div["min_eff_consecutive"]) div_min_eff_consecutive_ = div["min_eff_consecutive"].as<int>();
            if (div["soft_recovery_en"]) div_soft_recovery_en_ = div["soft_recovery_en"].as<bool>();
            if (div["recover_eff_pts"]) div_recover_eff_pts_ = div["recover_eff_pts"].as<int>();
            if (div["recover_consecutive"]) div_recover_consecutive_ = div["recover_consecutive"].as<int>();
            if (div["soft_timeout_consecutive"])
                div_soft_timeout_consecutive_ = div["soft_timeout_consecutive"].as<int>();
            // APEX v1.2 安全加固
            if (div["recover_residual_max"]) div_recover_residual_max_ = div["recover_residual_max"].as<double>();
            if (div_recover_eff_pts_ < div_min_eff_pts_) {
                div_recover_eff_pts_ = div_min_eff_pts_;
            }
        }

        ivox_options_.resolution_ = yaml["ivox_grid_resolution"].as<float>();
        ivox_nearby_type = yaml["ivox_nearby_type"].as<int>();
        // APEX：根键 ivox_capacity，与 ROS 参数 ivox_capacity 语义一致
        if (yaml["ivox_capacity"]) {
            const int ivox_capacity = yaml["ivox_capacity"].as<int>();
            if (ivox_capacity > 0) {
                ivox_options_.capacity_ = static_cast<std::size_t>(ivox_capacity);
            }
        }
    } catch (...) {
        LOG(ERROR) << "bad conversion";
        return false;
    }

    LOG(INFO) << "lidar_type " << lidar_type;
    if (lidar_type == 1) {
        preprocess_->SetLidarType(LidarType::AVIA);
        LOG(INFO) << "Using AVIA Lidar (livox_ros_driver::CustomMsg)";
    } else if (lidar_type == 2) {
        preprocess_->SetLidarType(LidarType::VELO32);
        LOG(INFO) << "Using Velodyne 32 Lidar";
    } else if (lidar_type == 3) {
        preprocess_->SetLidarType(LidarType::OUST64);
        LOG(INFO) << "Using OUST 64 Lidar";
    } else if (lidar_type == 4) {
        preprocess_->SetLidarType(LidarType::HESAIxt32);
        LOG(INFO) << "Using Hesai Pandar 32 Lidar";
    } else if (lidar_type == 5) {
        preprocess_->SetLidarType(LidarType::ROBOSENSE);
        LOG(INFO) << "Using Robosense Lidar";
    } else if (lidar_type == 6) {
        preprocess_->SetLidarType(LidarType::LIVOX);
        LOG(INFO) << "Using Livox Lidar (sensor_msgs::PointCloud2)";
    } else {
        LOG(WARNING) << "unknown lidar_type";
        return false;
    }

    if (ivox_nearby_type == 0) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::CENTER;
    } else if (ivox_nearby_type == 6) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY6;
    } else if (ivox_nearby_type == 18) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    } else if (ivox_nearby_type == 26) {
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY26;
    } else {
        LOG(WARNING) << "unknown ivox_nearby_type, use NEARBY18";
        ivox_options_.nearby_type_ = IVoxType::NearbyType::NEARBY18;
    }

    voxel_scan_.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);

    lidar_T_wrt_IMU = common::VecFromArray<double>(extrinT_);
    lidar_R_wrt_IMU = common::MatFromArray<double>(extrinR_);

    p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
    p_imu_->SetGyrCov(common::V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu_->SetAccCov(common::V3D(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(common::V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(common::V3D(b_acc_cov, b_acc_cov, b_acc_cov));

    run_in_offline_ = true;
    return true;
}

void LaserMapping::SubAndPubToROS(ros::NodeHandle &nh) {
    // ROS subscribe initialization
    std::string lidar_topic, imu_topic;
    nh.param<std::string>("common/lid_topic", lidar_topic, "/livox/lidar");
    nh.param<std::string>("common/imu_topic", imu_topic, "/livox/imu");

    if (preprocess_->GetLidarType() == LidarType::AVIA) {
        sub_pcl_ = nh.subscribe<livox_ros_driver::CustomMsg>(
            lidar_topic, 200000, [this](const livox_ros_driver::CustomMsg::ConstPtr &msg) { LivoxPCLCallBack(msg); });
    } else {
        sub_pcl_ = nh.subscribe<sensor_msgs::PointCloud2>(
            lidar_topic, 200000, [this](const sensor_msgs::PointCloud2::ConstPtr &msg) { StandardPCLCallBack(msg); });
    }

    sub_imu_ = nh.subscribe<sensor_msgs::Imu>(imu_topic, 200000,
                                              [this](const sensor_msgs::Imu::ConstPtr &msg) { IMUCallBack(msg); });

    // ROS publisher init
    path_.header.stamp = ros::Time::now();
    path_.header.frame_id = tf_world_frame_;

    pub_laser_cloud_world_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 100000);
    pub_laser_cloud_body_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_body", 100000);
    pub_laser_cloud_effect_world_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_effect_world", 100000);
    pub_odom_aft_mapped_ = nh.advertise<nav_msgs::Odometry>("/Odometry", 100000);
    pub_path_ = nh.advertise<nav_msgs::Path>("/path", 100000);
    // APEX：仅当 odom_imu_pub_en 为真时注册发布器，避免无效话题与下游误订阅
    if (odom_imu_pub_en_) {
        pub_odom_imu_ = nh.advertise<nav_msgs::Odometry>(odom_imu_topic_, 2000);
        LOG(INFO) << "High-freq IMU odometry enabled, topic: " << odom_imu_topic_;
    }
}

LaserMapping::LaserMapping() {
    preprocess_.reset(new PointCloudPreprocess());
    p_imu_.reset(new ImuProcess());
}

void LaserMapping::Run() {
    if (!SyncPackages()) {
        return;
    }

    /// IMU process, kf prediction, undistortion
    p_imu_->Process(measures_, kf_, scan_undistort_);
    if (scan_undistort_->empty() || (scan_undistort_ == nullptr)) {
        LOG(WARNING) << "No point, skip this scan!";
        return;
    }

    /// the first scan
    if (flg_first_scan_) {
        state_point_ = kf_.get_x();
        scan_down_world_->resize(scan_undistort_->size());
        for (int i = 0; i < scan_undistort_->size(); i++) {
            PointBodyToWorld(&scan_undistort_->points[i], &scan_down_world_->points[i]);
        }
        ivox_->AddPoints(scan_down_world_->points);
        first_lidar_time_ = measures_.lidar_bag_time_;
        flg_first_scan_ = false;
        return;
    }
    flg_EKF_inited_ = (measures_.lidar_bag_time_ - first_lidar_time_) >= options::INIT_TIME;

    /// downsample
    Timer::Evaluate(
        [&, this]() {
            voxel_scan_.setInputCloud(scan_undistort_);
            voxel_scan_.filter(*scan_down_body_);
        },
        "Downsample PointCloud");

    int cur_pts = scan_down_body_->size();
    if (cur_pts < 5) {
        LOG(WARNING) << "Too few points, skip this scan!" << scan_undistort_->size() << ", " << scan_down_body_->size();
        return;
    }
    scan_down_world_->resize(cur_pts);
    nearest_points_.resize(cur_pts);
    residuals_.resize(cur_pts, 0);
    point_selected_surf_.resize(cur_pts, true);
    plane_coef_.resize(cur_pts, common::V4F::Zero());

    // ICP and iterated Kalman filter update
    Timer::Evaluate(
        [&, this]() {
            // iterated state estimation
            double solve_H_time = 0;
            // update the observation model, will call nn and point-to-plane residual computation
            kf_.update_iterated_dyn_share_modified(options::LASER_POINT_COV, solve_H_time);
            // save the state
            state_point_ = kf_.get_x();
            euler_cur_ = SO3ToEuler(state_point_.rot);
            pos_lidar_ = state_point_.pos + state_point_.rot * state_point_.offset_T_L_I;

            // APEX：在 anchor 之前先做双档发散检测
            //   - 硬发散（NaN / vel 爆 / P 爆）：sticky，永不自动清除，需重启节点
            //   - 软发散（仅 effect_pts 不足）：可恢复，effect_pts 持续高于 recover 阈值后自动清除
            CheckAndUpdateDivergence();

            // APEX：本帧 LiDAR iEKF 更新后，用当前 EKF 状态重置高频镜像；帧间漂移由此截断
            // 任一档发散且 stop_pub 时跳过 anchor；软发散自恢复后此处会重新 anchor，让 fast_state_ 跟上 EKF
            // anchor 是单步对齐，has_prev_imu = false 保证下一条 IMU 走 Euler 兜底，无跳变
            if (odom_imu_pub_en_ && flg_EKF_inited_ &&
                !(IsDiverged() && divergence_action_ == DivergenceAction::kStopPub)) {
                std::lock_guard<std::mutex> lk(fast_state_mtx_);
                fast_state_.pos = state_point_.pos;
                fast_state_.rot = Eigen::Quaterniond(state_point_.rot.matrix()).normalized();
                fast_state_.vel = state_point_.vel;
                fast_state_.bg = state_point_.bg;
                fast_state_.ba = state_point_.ba;
                fast_state_.grav = Eigen::Vector3d(state_point_.grav[0], state_point_.grav[1], state_point_.grav[2]);
                fast_state_.time = lidar_end_time_;
                fast_state_.valid = true;
                // anchor 后 bias 已被 EKF 更新，旧的 (omega_prev, acc_body_prev) 不再适用，需失效
                // 下一条 IMU 走 Forward Euler 兜底 1 步，再恢复中点积分
                fast_state_.has_prev_imu = false;
                // 与 lidar_end_time_ 对齐，减少 IMU 时间戳略早于本帧末端时的负 dt
                last_imu_integrate_time_ = lidar_end_time_;
            }
        },
        "IEKF Solve and Update");

    // APEX：发散且 stop_pub 时冻结地图增量。否则用「漂移的 state」继续写 iVox 会污染地图，
    //      让软发散无法可靠恢复，甚至自我升级到硬发散。warn 模式保留原行为，由用户自担风险。
    const bool freeze_map = divergence_check_en_ && IsDiverged() &&
                            divergence_action_ == DivergenceAction::kStopPub;
    if (!freeze_map) {
        Timer::Evaluate([&, this]() { MapIncremental(); }, "    Incremental Mapping");
    }

    LOG(INFO) << "[ mapping ]: In num: " << scan_undistort_->points.size() << " downsamp " << cur_pts
              << " Map grid num: " << ivox_->NumValidGrids() << " effect num : " << effect_feat_num_;

    // publish or save map pcd
    if (run_in_offline_) {
        if (pcd_save_en_) {
            PublishFrameWorld();
        }
        if (path_save_en_) {
            PublishPath(pub_path_);
        }
    } else {
        if (pub_odom_aft_mapped_) {
            PublishOdometry(pub_odom_aft_mapped_);
        }
        if (path_pub_en_ || path_save_en_) {
            PublishPath(pub_path_);
        }
        if (scan_pub_en_ || pcd_save_en_) {
            PublishFrameWorld();
        }
        if (scan_pub_en_ && scan_body_pub_en_) {
            PublishFrameBody(pub_laser_cloud_body_);
        }
        if (scan_pub_en_ && scan_effect_pub_en_) {
            PublishFrameEffectWorld(pub_laser_cloud_effect_world_);
        }
    }

    // Debug variables
    frame_num_++;
}

void LaserMapping::StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    mtx_buffer_.lock();
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            if (msg->header.stamp.toSec() < last_timestamp_lidar_) {
                LOG(ERROR) << "lidar loop back, clear buffer";
                lidar_buffer_.clear();
            }

            PointCloudType::Ptr ptr(new PointCloudType());
            preprocess_->Process(msg, ptr);
            lidar_buffer_.push_back(ptr);
            time_buffer_.push_back(msg->header.stamp.toSec());
            last_timestamp_lidar_ = msg->header.stamp.toSec();
        },
        "Preprocess (Standard)");
    mtx_buffer_.unlock();
}

void LaserMapping::LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg) {
    mtx_buffer_.lock();
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            if (msg->header.stamp.toSec() < last_timestamp_lidar_) {
                LOG(WARNING) << "lidar loop back, clear buffer";
                lidar_buffer_.clear();
            }

            last_timestamp_lidar_ = msg->header.stamp.toSec();

            if (!time_sync_en_ && abs(last_timestamp_imu_ - last_timestamp_lidar_) > 10.0 && !imu_buffer_.empty() &&
                !lidar_buffer_.empty()) {
                LOG(INFO) << "IMU and LiDAR not Synced, IMU time: " << last_timestamp_imu_
                          << ", lidar header time: " << last_timestamp_lidar_;
            }

            if (time_sync_en_ && !timediff_set_flg_ && abs(last_timestamp_lidar_ - last_timestamp_imu_) > 1 &&
                !imu_buffer_.empty()) {
                timediff_set_flg_ = true;
                timediff_lidar_wrt_imu_ = last_timestamp_lidar_ + 0.1 - last_timestamp_imu_;
                LOG(INFO) << "Self sync IMU and LiDAR, time diff is " << timediff_lidar_wrt_imu_;
            }

            PointCloudType::Ptr ptr(new PointCloudType());
            preprocess_->Process(msg, ptr);
            lidar_buffer_.emplace_back(ptr);
            time_buffer_.emplace_back(last_timestamp_lidar_);
        },
        "Preprocess (Livox)");

    mtx_buffer_.unlock();
}

void LaserMapping::IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in) {
    publish_count_++;
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

    if (abs(timediff_lidar_wrt_imu_) > 0.1 && time_sync_en_) {
        msg->header.stamp = ros::Time().fromSec(timediff_lidar_wrt_imu_ + msg_in->header.stamp.toSec());
    }

    double timestamp = msg->header.stamp.toSec();

    mtx_buffer_.lock();
    if (timestamp < last_timestamp_imu_) {
        LOG(WARNING) << "imu loop back, clear buffer";
        imu_buffer_.clear();
    }

    last_timestamp_imu_ = timestamp;
    imu_buffer_.emplace_back(msg);
    mtx_buffer_.unlock();

    // APEX：入队后立刻用本帧 IMU 推进 fast_state_ 并发布（与主线程顺序 spin，无并发写 kf_）
    if (odom_imu_pub_en_) {
        IntegrateImuAndPublish(msg);
    }
}

bool LaserMapping::SyncPackages() {
    if (lidar_buffer_.empty() || imu_buffer_.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if (!lidar_pushed_) {
        measures_.lidar_ = lidar_buffer_.front();
        measures_.lidar_bag_time_ = time_buffer_.front();

        if (measures_.lidar_->points.size() <= 1) {
            LOG(WARNING) << "Too few input point cloud!";
            lidar_end_time_ = measures_.lidar_bag_time_ + lidar_mean_scantime_;
        } else if (measures_.lidar_->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime_) {
            lidar_end_time_ = measures_.lidar_bag_time_ + lidar_mean_scantime_;
        } else {
            scan_num_++;
            lidar_end_time_ = measures_.lidar_bag_time_ + measures_.lidar_->points.back().curvature / double(1000);
            lidar_mean_scantime_ +=
                (measures_.lidar_->points.back().curvature / double(1000) - lidar_mean_scantime_) / scan_num_;
        }

        measures_.lidar_end_time_ = lidar_end_time_;
        lidar_pushed_ = true;
    }

    if (last_timestamp_imu_ < lidar_end_time_) {
        return false;
    }

    /*** push imu_ data, and pop from imu_ buffer ***/
    double imu_time = imu_buffer_.front()->header.stamp.toSec();
    measures_.imu_.clear();
    while ((!imu_buffer_.empty()) && (imu_time < lidar_end_time_)) {
        imu_time = imu_buffer_.front()->header.stamp.toSec();
        if (imu_time > lidar_end_time_) break;
        measures_.imu_.push_back(imu_buffer_.front());
        imu_buffer_.pop_front();
    }

    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_pushed_ = false;
    return true;
}

void LaserMapping::PrintState(const state_ikfom &s) {
    LOG(INFO) << "state r: " << s.rot.coeffs().transpose() << ", t: " << s.pos.transpose()
              << ", off r: " << s.offset_R_L_I.coeffs().transpose() << ", t: " << s.offset_T_L_I.transpose();
}

void LaserMapping::MapIncremental() {
    PointVector points_to_add;
    PointVector point_no_need_downsample;

    int cur_pts = scan_down_body_->size();
    points_to_add.reserve(cur_pts);
    point_no_need_downsample.reserve(cur_pts);

    std::vector<size_t> index(cur_pts);
    for (size_t i = 0; i < cur_pts; ++i) {
        index[i] = i;
    }

    std::for_each(std::execution::unseq, index.begin(), index.end(), [&](const size_t &i) {
        /* transform to world frame */
        PointBodyToWorld(&(scan_down_body_->points[i]), &(scan_down_world_->points[i]));

        /* decide if need add to map */
        PointType &point_world = scan_down_world_->points[i];
        if (!nearest_points_[i].empty() && flg_EKF_inited_) {
            const PointVector &points_near = nearest_points_[i];

            Eigen::Vector3f center =
                ((point_world.getVector3fMap() / filter_size_map_min_).array().floor() + 0.5) * filter_size_map_min_;

            Eigen::Vector3f dis_2_center = points_near[0].getVector3fMap() - center;

            if (fabs(dis_2_center.x()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.y()) > 0.5 * filter_size_map_min_ &&
                fabs(dis_2_center.z()) > 0.5 * filter_size_map_min_) {
                point_no_need_downsample.emplace_back(point_world);
                return;
            }

            bool need_add = true;
            float dist = common::calc_dist(point_world.getVector3fMap(), center);
            if (points_near.size() >= options::NUM_MATCH_POINTS) {
                for (int readd_i = 0; readd_i < options::NUM_MATCH_POINTS; readd_i++) {
                    if (common::calc_dist(points_near[readd_i].getVector3fMap(), center) < dist + 1e-6) {
                        need_add = false;
                        break;
                    }
                }
            }
            if (need_add) {
                points_to_add.emplace_back(point_world);
            }
        } else {
            points_to_add.emplace_back(point_world);
        }
    });

    Timer::Evaluate(
        [&, this]() {
            ivox_->AddPoints(points_to_add);
            ivox_->AddPoints(point_no_need_downsample);
        },
        "    IVox Add Points");
}

/**
 * Lidar point cloud registration
 * will be called by the eskf custom observation model
 * compute point-to-plane residual here
 * @param s kf state
 * @param ekfom_data H matrix
 */
void LaserMapping::ObsModel(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) {
    int cnt_pts = scan_down_body_->size();

    std::vector<size_t> index(cnt_pts);
    for (size_t i = 0; i < index.size(); ++i) {
        index[i] = i;
    }

    Timer::Evaluate(
        [&, this]() {
            auto R_wl = (s.rot * s.offset_R_L_I).cast<float>();
            auto t_wl = (s.rot * s.offset_T_L_I + s.pos).cast<float>();

            /** closest surface search and residual computation **/
            std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
                PointType &point_body = scan_down_body_->points[i];
                PointType &point_world = scan_down_world_->points[i];

                /* transform to world frame */
                common::V3F p_body = point_body.getVector3fMap();
                point_world.getVector3fMap() = R_wl * p_body + t_wl;
                point_world.intensity = point_body.intensity;

                auto &points_near = nearest_points_[i];
                if (ekfom_data.converge) {
                    /** Find the closest surfaces in the map **/
                    points_near.clear();
                    ivox_->GetClosestPoint(point_world, points_near, options::NUM_MATCH_POINTS);
                    point_selected_surf_[i] = points_near.size() >= options::MIN_NUM_MATCH_POINTS;
                    if (point_selected_surf_[i]) {
                        point_selected_surf_[i] =
                            common::esti_plane(plane_coef_[i], points_near, options::ESTI_PLANE_THRESHOLD);
                    }
                }

                if (point_selected_surf_[i]) {
                    auto temp = point_world.getVector4fMap();
                    temp[3] = 1.0;
                    float pd2 = plane_coef_[i].dot(temp);

                    bool valid_corr = p_body.norm() > 81 * pd2 * pd2;
                    if (valid_corr) {
                        point_selected_surf_[i] = true;
                        residuals_[i] = pd2;
                    } else {
                        point_selected_surf_[i] = false;
                    }
                }
            });
        },
        "    ObsModel (Lidar Match)");

    effect_feat_num_ = 0;

    corr_pts_.resize(cnt_pts);
    corr_norm_.resize(cnt_pts);
    for (int i = 0; i < cnt_pts; i++) {
        if (point_selected_surf_[i]) {
            corr_norm_[effect_feat_num_] = plane_coef_[i];
            corr_pts_[effect_feat_num_] = scan_down_body_->points[i].getVector4fMap();
            corr_pts_[effect_feat_num_][3] = residuals_[i];

            effect_feat_num_++;
        }
    }
    corr_pts_.resize(effect_feat_num_);
    corr_norm_.resize(effect_feat_num_);

    if (effect_feat_num_ < 1) {
        ekfom_data.valid = false;
        LOG(WARNING) << "No Effective Points!";
        return;
    }

    Timer::Evaluate(
        [&, this]() {
            /*** Computation of Measurement Jacobian matrix H and measurements vector ***/
            ekfom_data.h_x = Eigen::MatrixXd::Zero(effect_feat_num_, 12);  // 23
            ekfom_data.h.resize(effect_feat_num_);

            index.resize(effect_feat_num_);
            const common::M3F off_R = s.offset_R_L_I.toRotationMatrix().cast<float>();
            const common::V3F off_t = s.offset_T_L_I.cast<float>();
            const common::M3F Rt = s.rot.toRotationMatrix().transpose().cast<float>();

            std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
                common::V3F point_this_be = corr_pts_[i].head<3>();
                common::M3F point_be_crossmat = SKEW_SYM_MATRIX(point_this_be);
                common::V3F point_this = off_R * point_this_be + off_t;
                common::M3F point_crossmat = SKEW_SYM_MATRIX(point_this);

                /*** get the normal vector of closest surface/corner ***/
                common::V3F norm_vec = corr_norm_[i].head<3>();

                /*** calculate the Measurement Jacobian matrix H ***/
                common::V3F C(Rt * norm_vec);
                common::V3F A(point_crossmat * C);

                if (extrinsic_est_en_) {
                    common::V3F B(point_be_crossmat * off_R.transpose() * C);
                    ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], B[0],
                        B[1], B[2], C[0], C[1], C[2];
                } else {
                    ekfom_data.h_x.block<1, 12>(i, 0) << norm_vec[0], norm_vec[1], norm_vec[2], A[0], A[1], A[2], 0.0,
                        0.0, 0.0, 0.0, 0.0, 0.0;
                }

                /*** Measurement: distance to the closest surface/corner ***/
                ekfom_data.h(i) = -corr_pts_[i][3];
            });
        },
        "    ObsModel (IEKF Build Jacobian)");
}

/////////////////////////////////////  debug save / show /////////////////////////////////////////////////////

void LaserMapping::PublishPath(const ros::Publisher pub_path) {
    SetPosestamp(msg_body_pose_);
    msg_body_pose_.header.stamp = ros::Time().fromSec(lidar_end_time_);
    msg_body_pose_.header.frame_id = tf_world_frame_;

    /*** if path is too large, the rvis will crash ***/
    path_.poses.push_back(msg_body_pose_);
    if (run_in_offline_ == false) {
        pub_path.publish(path_);
    }
}

void LaserMapping::PublishOdometry(const ros::Publisher &pub_odom_aft_mapped) {
    // APEX：发散检测开启 + 动作为 stop_pub 时，停止发布主里程计
    // 任一档发散（软/硬）都触发；软发散会在 effect_feat_num 恢复后自动清除，硬发散需重启节点
    if (divergence_check_en_ && IsDiverged() && divergence_action_ == DivergenceAction::kStopPub) {
        return;
    }

    odom_aft_mapped_.header.frame_id = tf_world_frame_;
    odom_aft_mapped_.child_frame_id = tf_imu_frame_;
    odom_aft_mapped_.header.stamp = ros::Time().fromSec(lidar_end_time_);  // ros::Time().fromSec(lidar_end_time_);
    SetPosestamp(odom_aft_mapped_.pose);

    // APEX 修复上游 bug：原版 publish 在协方差赋值之前，导致每帧发布的协方差实际是上一帧的值（滞后 1 帧）。
    // 现在调换顺序：先写协方差，再发布，保证 pose.covariance 与本帧 pose 时间同步。
    auto P = kf_.get_P();
    for (int i = 0; i < 6; i++) {
        int k = i < 3 ? i + 3 : i - 3;
        odom_aft_mapped_.pose.covariance[i * 6 + 0] = P(k, 3);
        odom_aft_mapped_.pose.covariance[i * 6 + 1] = P(k, 4);
        odom_aft_mapped_.pose.covariance[i * 6 + 2] = P(k, 5);
        odom_aft_mapped_.pose.covariance[i * 6 + 3] = P(k, 0);
        odom_aft_mapped_.pose.covariance[i * 6 + 4] = P(k, 1);
        odom_aft_mapped_.pose.covariance[i * 6 + 5] = P(k, 2);
    }
    pub_odom_aft_mapped.publish(odom_aft_mapped_);

    static tf::TransformBroadcaster br;
    tf::Transform transform;
    tf::Quaternion q;
    transform.setOrigin(tf::Vector3(odom_aft_mapped_.pose.pose.position.x, odom_aft_mapped_.pose.pose.position.y,
                                    odom_aft_mapped_.pose.pose.position.z));
    q.setW(odom_aft_mapped_.pose.pose.orientation.w);
    q.setX(odom_aft_mapped_.pose.pose.orientation.x);
    q.setY(odom_aft_mapped_.pose.pose.orientation.y);
    q.setZ(odom_aft_mapped_.pose.pose.orientation.z);
    transform.setRotation(q);
    br.sendTransform(tf::StampedTransform(transform, odom_aft_mapped_.header.stamp, tf_world_frame_, tf_imu_frame_));
}

void LaserMapping::CheckAndUpdateDivergence() {
    // 未启用 / EKF 还在 INIT 阶段：清零计数器后放行
    if (!divergence_check_en_ || !flg_EKF_inited_) {
        low_eff_consecutive_ = 0;
        high_eff_consecutive_ = 0;
        soft_diverged_age_ = 0;
        return;
    }

    // ===== 已硬发散：sticky，直接返回（保护强度 = v1.0） =====
    if (hard_diverged_) {
        return;
    }

    // ----- 收集硬故障证据 -----
    bool hard_fail = false;
    const Eigen::Vector3d pos(state_point_.pos[0], state_point_.pos[1], state_point_.pos[2]);
    const Eigen::Vector3d vel(state_point_.vel[0], state_point_.vel[1], state_point_.vel[2]);
    if (!pos.allFinite() || !vel.allFinite()) {
        LOG(ERROR) << "[divergence] non-finite pos/vel: pos=" << pos.transpose()
                   << " vel=" << vel.transpose();
        hard_fail = true;
    }
    const double q_norm = Eigen::Quaterniond(state_point_.rot.matrix()).norm();
    if (!std::isfinite(q_norm)) {
        LOG(ERROR) << "[divergence] non-finite rotation";
        hard_fail = true;
    }
    const double vmag = vel.norm();
    if (vmag > div_vel_max_) {
        LOG(ERROR) << "[divergence] vel " << vmag << " m/s exceeds vel_max " << div_vel_max_;
        hard_fail = true;
    }

    auto P = kf_.get_P();
    const double sx = std::sqrt(std::max(0.0, P(3, 3)));
    const double sy = std::sqrt(std::max(0.0, P(4, 4)));
    const double sz = std::sqrt(std::max(0.0, P(5, 5)));
    if (!std::isfinite(sx) || !std::isfinite(sy) || !std::isfinite(sz)) {
        LOG(ERROR) << "[divergence] non-finite position covariance";
        hard_fail = true;
    } else if (std::max({sx, sy, sz}) > div_pos_cov_max_) {
        LOG(ERROR) << "[divergence] pos sigma (" << sx << ", " << sy << ", " << sz
                   << ") exceeds pos_cov_max " << div_pos_cov_max_;
        hard_fail = true;
    }

    if (hard_fail) {
        hard_diverged_ = true;
        LOG(ERROR) << "[divergence] LIO HARD-DIVERGED (state corrupted), action="
                   << (divergence_action_ == DivergenceAction::kStopPub ? "stop_pub" : "warn")
                   << " (sticky; restart node to clear)";
        return;
    }

    // ----- 计算本帧 ICP 残差均值（用于软发散恢复门槛与一致性校验）-----
    // corr_pts_[i][3] = 该 inlier 的 point-to-plane 距离（在 ObsModel 里写入）
    double residual_mean = 0.0;
    if (effect_feat_num_ > 0) {
        double sum = 0.0;
        for (int i = 0; i < effect_feat_num_; ++i) {
            sum += std::fabs(corr_pts_[i][3]);
        }
        residual_mean = sum / effect_feat_num_;
    }

    // ===== 软发散：仅观测信息暂时不足；状态未必污染，可在点云 + 残差同时健康后清除 =====
    if (effect_feat_num_ < div_min_eff_pts_) {
        ++low_eff_consecutive_;
        high_eff_consecutive_ = 0;

        if (!soft_diverged_ && low_eff_consecutive_ == div_min_eff_consecutive_) {
            // 软发散自动恢复关闭时（首飞/极保守）：触发即升级硬发散，行为 = v1.0
            // 这是 "v1.2 保护强度 ≥ v1.0" 的可证明保证：用户始终可以通过此开关退回 v1.0 行为
            if (!div_soft_recovery_en_) {
                hard_diverged_ = true;
                LOG(ERROR) << "[divergence] LIO DIVERGED (effect_feat_num low for "
                           << low_eff_consecutive_ << " frames, soft_recovery disabled)"
                           << " -> sticky, restart node to clear";
                return;
            }
            soft_diverged_ = true;
            soft_diverged_age_ = 0;
            LOG(WARNING) << "[divergence] LIO SOFT-DIVERGED: effect_feat_num low for "
                         << low_eff_consecutive_ << " frames (< " << div_min_eff_pts_ << ")"
                         << " -> stop publishing & freeze map, waiting for recovery";
        }
    } else {
        low_eff_consecutive_ = 0;

        if (soft_diverged_) {
            // 恢复双门槛（关键安全加固）：
            //   1) effect_feat_num >= recover_eff_pts（点数恢复，门槛比触发更严）
            //   2) ICP 残差均值 <= recover_residual_max（地图一致，避免错位地图的「假高 inlier」）
            //   两者必须同时满足才算「健康帧」，连续 recover_consecutive 帧才解除软发散。
            //   为什么需要 #2：飞机在软发散期间可能漂到了新位置，点云回来时若 ICP 把新观测错配到
            //   冻结的旧地图上，effect_feat_num 也可能很高，但匹配残差会显著大于平时（几 cm vs <1cm）。
            const bool eff_ok = (effect_feat_num_ >= div_recover_eff_pts_);
            const bool resid_ok = (residual_mean > 0.0 && residual_mean <= div_recover_residual_max_);
            if (eff_ok && resid_ok) {
                ++high_eff_consecutive_;
                if (high_eff_consecutive_ >= div_recover_consecutive_) {
                    soft_diverged_ = false;
                    high_eff_consecutive_ = 0;
                    soft_diverged_age_ = 0;
                    LOG(WARNING) << "[divergence] LIO SOFT-RECOVERED after "
                                 << div_recover_consecutive_ << " healthy frames"
                                 << " (eff=" << effect_feat_num_ << ", resid=" << residual_mean
                                 << ") -> resume publishing & map updates";
                }
            } else {
                // 任一指标不达标都视为「未恢复」，归零恢复计数；防止「3 帧好 + 1 帧坏 + 3 帧好」抖动通过
                if (!eff_ok || residual_mean > div_recover_residual_max_) {
                    high_eff_consecutive_ = 0;
                }
            }
        }
    }

    // 软发散兜底：长时间卡住（含灰区死锁、残差长期偏大）→ 升级硬发散，让外层守护节点重启 LIO
    if (soft_diverged_) {
        ++soft_diverged_age_;
        if (soft_diverged_age_ >= div_soft_timeout_consecutive_) {
            hard_diverged_ = true;
            LOG(ERROR) << "[divergence] SOFT divergence timed out after " << soft_diverged_age_
                       << " frames without recovery -> escalate to HARD-DIVERGED (sticky; restart node)";
        }
    }
}

// 用旋转向量 phi（rad）构造对应单位四元数 dq = Exp(phi)；小角度时退化为线性近似避免数值损失
static inline Eigen::Quaterniond ExpQuat(const Eigen::Vector3d &phi) {
    const double ang = phi.norm();
    if (ang > 1e-12) {
        return Eigen::Quaterniond(Eigen::AngleAxisd(ang, phi / ang));
    }
    return Eigen::Quaterniond(1.0, 0.5 * phi.x(), 0.5 * phi.y(), 0.5 * phi.z());
}

void LaserMapping::IntegrateImuAndPublish(const sensor_msgs::Imu::ConstPtr &msg) {
    // APEX：任一档发散且动作为 stop_pub → 高频里程计与主里程计同步静默
    // 注意 soft_diverged_ / hard_diverged_ 由 LiDAR 帧路径写、IMU 帧路径只读，单线程 spin 下无需加锁
    if (IsDiverged() && divergence_action_ == DivergenceAction::kStopPub) {
        return;
    }

    // 用 unique_lock：函数尾部需要在持锁内拷贝快照后再 unlock()，把 publish 留到锁外
    std::unique_lock<std::mutex> lk(fast_state_mtx_);
    if (!fast_state_.valid || p_imu_ == nullptr || !p_imu_->IMUInited()) {
        return;
    }

    const double t = msg->header.stamp.toSec();
    if (last_imu_integrate_time_ < 0) {
        last_imu_integrate_time_ = t;
        return;
    }
    const double dt = t - last_imu_integrate_time_;
    // dt 异常分两类处理，避免「时钟被回跳的脏 IMU 拖坏」：
    //   1) dt <= 0：时间戳回跳 / 重复（驱动重排序、USB 抖动等）。完全丢弃当前条，
    //      但 **保留旧时钟**，等待时间戳追上；若直接前移会让下一条正常 IMU 出现
    //      虚假大 dt 而再被丢弃，导致高频里程计间歇性冻结。
    //   2) dt > 0.1：合理的大间隔（IMU 真丢包/暂停）。前移时钟，缓存失效，下一条
    //      走 Forward Euler 兜底 1 步。
    if (dt <= 0.0) {
        return;
    }
    if (dt > 0.1) {
        last_imu_integrate_time_ = t;
        fast_state_.has_prev_imu = false;
        return;
    }

    const double mean_acc_norm = p_imu_->GetMeanAcc().norm();
    if (mean_acc_norm < 1e-6) {
        return;
    }
    // 与 imu_processing 中 UndistortPcl 一致：把驱动原始加计缩放到 ~g 量级再减 ba
    const double acc_scale = common::G_m_s2 / mean_acc_norm;

    Eigen::Vector3d acc_raw(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    Eigen::Vector3d gyr_raw(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    acc_raw *= acc_scale;

    // 当前 IMU 已扣零偏的角速度与机体系比力（不带重力）
    const Eigen::Vector3d acc_body_curr = acc_raw - fast_state_.ba;
    const Eigen::Vector3d omega_curr = gyr_raw - fast_state_.bg;

    // ===== 中点积分（Midpoint）=====
    // 思路：用前一拍与当前拍 IMU 的「平均」做角速度 / 比力，且把比力转世界系时使用「半步姿态」(rot_mid)，
    //      再用平均世界系加速度推 vel/pos，姿态做整步更新。
    //   - 与 Forward Euler 相比，旋转/机动场景下减少了「姿态先动 / 比力后转」的半步偏差。
    //   - anchor 后或 dt 异常后，前一拍缓存失效，本帧自动退化为 Forward Euler，仅 1 步过渡，无跳变。
    Eigen::Vector3d omega_avg, acc_body_avg;
    if (fast_state_.has_prev_imu) {
        omega_avg = 0.5 * (fast_state_.omega_prev + omega_curr);
        acc_body_avg = 0.5 * (fast_state_.acc_body_prev + acc_body_curr);
    } else {
        // 退化分支：等价于原 Forward Euler 行为
        omega_avg = omega_curr;
        acc_body_avg = acc_body_curr;
    }

    // 半步姿态：rot_mid = rot_k * Exp(omega_avg * dt/2)，用于把机体系比力转到「时间中点」的世界系
    const Eigen::Quaterniond dq_half = ExpQuat(omega_avg * (0.5 * dt));
    const Eigen::Quaterniond rot_mid = (fast_state_.rot * dq_half).normalized();

    // 时间中点的世界系加速度（机体比力 + 重力）
    const Eigen::Vector3d acc_world_mid = rot_mid * acc_body_avg + fast_state_.grav;

    // 速度先算新值；位置用「平均速度」推进（数学上 = v_k*dt + 0.5*a*dt^2，但更稳）
    const Eigen::Vector3d vel_new = fast_state_.vel + acc_world_mid * dt;
    fast_state_.pos += 0.5 * (fast_state_.vel + vel_new) * dt;
    fast_state_.vel = vel_new;

    // 姿态做整步更新：rot_{k+1} = rot_k * Exp(omega_avg * dt)
    fast_state_.rot = (fast_state_.rot * ExpQuat(omega_avg * dt)).normalized();

    fast_state_.time = t;
    last_imu_integrate_time_ = t;

    // 缓存当前拍，供下一次中点积分用
    fast_state_.omega_prev = omega_curr;
    fast_state_.acc_body_prev = acc_body_curr;
    fast_state_.has_prev_imu = true;

    // 持锁期内只「快照」当前 fast_state_ 到栈，发布动作放到锁外，避免
    // ros::Publisher::publish 的序列化/IO 阻塞 anchor 写。当前单线程 spin 不会
    // 真正并发，但留好接口防止未来切到 AsyncSpinner 时退化。
    const Eigen::Vector3d pos_snap = fast_state_.pos;
    const Eigen::Quaterniond rot_snap = fast_state_.rot;
    const Eigen::Vector3d vel_snap = fast_state_.vel;
    lk.unlock();

    PublishOdometryIMU(msg->header.stamp, pos_snap, rot_snap, vel_snap);
}

void LaserMapping::PublishOdometryIMU(const ros::Time &stamp, const Eigen::Vector3d &pos,
                                      const Eigen::Quaterniond &rot, const Eigen::Vector3d &vel) {
    // 注意：本函数不再读 fast_state_，全部走调用方传入的快照，避免 publish() IO 阻塞 fast_state_mtx_。
    odom_imu_msg_.header.frame_id = tf_world_frame_;
    odom_imu_msg_.child_frame_id = tf_imu_frame_;
    odom_imu_msg_.header.stamp = stamp;
    odom_imu_msg_.pose.pose.position.x = pos.x();
    odom_imu_msg_.pose.pose.position.y = pos.y();
    odom_imu_msg_.pose.pose.position.z = pos.z();
    odom_imu_msg_.pose.pose.orientation.w = rot.w();
    odom_imu_msg_.pose.pose.orientation.x = rot.x();
    odom_imu_msg_.pose.pose.orientation.y = rot.y();
    odom_imu_msg_.pose.pose.orientation.z = rot.z();
    // 注意：twist.linear 为「世界系」线速度；若下游按 ROS 惯例期望机体系速度，需在转发节点旋转
    odom_imu_msg_.twist.twist.linear.x = vel.x();
    odom_imu_msg_.twist.twist.linear.y = vel.y();
    odom_imu_msg_.twist.twist.linear.z = vel.z();
    if (pub_odom_imu_) {
        pub_odom_imu_.publish(odom_imu_msg_);
    }
}

void LaserMapping::PublishFrameWorld() {
    if (!(run_in_offline_ == false && scan_pub_en_) && !pcd_save_en_) {
        return;
    }

    PointCloudType::Ptr laserCloudWorld;
    if (dense_pub_en_) {
        PointCloudType::Ptr laserCloudFullRes(scan_undistort_);
        int size = laserCloudFullRes->points.size();
        laserCloudWorld.reset(new PointCloudType(size, 1));
        for (int i = 0; i < size; i++) {
            PointBodyToWorld(&laserCloudFullRes->points[i], &laserCloudWorld->points[i]);
        }
    } else {
        laserCloudWorld = scan_down_world_;
    }

    if (run_in_offline_ == false && scan_pub_en_) {
        sensor_msgs::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time_);
        laserCloudmsg.header.frame_id = tf_world_frame_;
        pub_laser_cloud_world_.publish(laserCloudmsg);
        publish_count_ -= options::PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    if (pcd_save_en_) {
        *pcl_wait_save_ += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num++;
        if (pcl_wait_save_->size() > 0 && pcd_save_interval_ > 0 && scan_wait_num >= pcd_save_interval_) {
            pcd_index_++;
            std::string all_points_dir(std::string(std::string(ROOT_DIR) + "PCD/scans_") + std::to_string(pcd_index_) +
                                       std::string(".pcd"));
            pcl::PCDWriter pcd_writer;
            LOG(INFO) << "current scan saved to /PCD/" << all_points_dir;
            pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
            pcl_wait_save_->clear();
            scan_wait_num = 0;
        }
    }
}

void LaserMapping::PublishFrameBody(const ros::Publisher &pub_laser_cloud_body) {
    int size = scan_undistort_->points.size();
    PointCloudType::Ptr laser_cloud_imu_body(new PointCloudType(size, 1));

    for (int i = 0; i < size; i++) {
        PointBodyLidarToIMU(&scan_undistort_->points[i], &laser_cloud_imu_body->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laser_cloud_imu_body, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time_);
    laserCloudmsg.header.frame_id = "body";
    pub_laser_cloud_body.publish(laserCloudmsg);
    publish_count_ -= options::PUBFRAME_PERIOD;
}

void LaserMapping::PublishFrameEffectWorld(const ros::Publisher &pub_laser_cloud_effect_world) {
    int size = corr_pts_.size();
    PointCloudType::Ptr laser_cloud(new PointCloudType(size, 1));

    for (int i = 0; i < size; i++) {
        PointBodyToWorld(corr_pts_[i].head<3>(), &laser_cloud->points[i]);
    }
    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laser_cloud, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time_);
    laserCloudmsg.header.frame_id = tf_world_frame_;
    pub_laser_cloud_effect_world.publish(laserCloudmsg);
    publish_count_ -= options::PUBFRAME_PERIOD;
}

void LaserMapping::Savetrajectory(const std::string &traj_file) {
    std::ofstream ofs;
    ofs.open(traj_file, std::ios::out);
    if (!ofs.is_open()) {
        LOG(ERROR) << "Failed to open traj_file: " << traj_file;
        return;
    }

    ofs << "#timestamp x y z q_x q_y q_z q_w" << std::endl;
    for (const auto &p : path_.poses) {
        ofs << std::fixed << std::setprecision(6) << p.header.stamp.toSec() << " " << std::setprecision(15)
            << p.pose.position.x << " " << p.pose.position.y << " " << p.pose.position.z << " " << p.pose.orientation.x
            << " " << p.pose.orientation.y << " " << p.pose.orientation.z << " " << p.pose.orientation.w << std::endl;
    }

    ofs.close();
}

///////////////////////////  private method /////////////////////////////////////////////////////////////////////
template <typename T>
void LaserMapping::SetPosestamp(T &out) {
    out.pose.position.x = state_point_.pos(0);
    out.pose.position.y = state_point_.pos(1);
    out.pose.position.z = state_point_.pos(2);
    out.pose.orientation.x = state_point_.rot.coeffs()[0];
    out.pose.orientation.y = state_point_.rot.coeffs()[1];
    out.pose.orientation.z = state_point_.rot.coeffs()[2];
    out.pose.orientation.w = state_point_.rot.coeffs()[3];
}

void LaserMapping::PointBodyToWorld(const PointType *pi, PointType *const po) {
    common::V3D p_body(pi->x, pi->y, pi->z);
    common::V3D p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) +
                         state_point_.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void LaserMapping::PointBodyToWorld(const common::V3F &pi, PointType *const po) {
    common::V3D p_body(pi.x(), pi.y(), pi.z());
    common::V3D p_global(state_point_.rot * (state_point_.offset_R_L_I * p_body + state_point_.offset_T_L_I) +
                         state_point_.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = std::abs(po->z);
}

void LaserMapping::PointBodyLidarToIMU(PointType const *const pi, PointType *const po) {
    common::V3D p_body_lidar(pi->x, pi->y, pi->z);
    common::V3D p_body_imu(state_point_.offset_R_L_I * p_body_lidar + state_point_.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void LaserMapping::Finish() {
    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save_->size() > 0 && pcd_save_en_) {
        std::string file_name = std::string("scans.pcd");
        std::string all_points_dir(std::string(std::string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        LOG(INFO) << "current scan saved to /PCD/" << file_name;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
    }

    LOG(INFO) << "finish done";
}
}  // namespace faster_lio