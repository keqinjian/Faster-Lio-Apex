#include <tf/transform_broadcaster.h>
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <execution>
#include <fstream>

#include "laser_mapping.h"
#include "utils.h"

namespace faster_lio {

bool LaserMapping::InitROS(ros::NodeHandle &nh) {
    if (!LoadParams(nh)) {
        LOG(ERROR) << "Failed to load/validate ROS parameters";
        return false;
    }
    SubAndPubToROS(nh);

    // localmap init (after LoadParams)
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    // esekf init
    std::vector<double> epsi(23, 0.001);
    kf_.init_dyn_share(
        get_f, df_dx, df_dw,
        [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) { ObsModel(s, ekfom_data); },
        options::NUM_MAX_ITERATIONS, epsi.data());

    // 所有状态和发布器完成初始化后再启动专用 IMU 线程，避免构造期回调。
    imu_spinner_.reset(new ros::AsyncSpinner(1, &imu_callback_queue_));
    imu_spinner_->start();
    LOG(INFO) << "Dedicated IMU callback thread started for high-rate odometry";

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
    nh.param<std::string>("publish/odom_imu_velocity_frame", odom_imu_velocity_frame_, std::string("world"));
    nh.param<double>("publish/odom_imu_max_anchor_age", odom_imu_max_anchor_age_, 0.2);
    nh.param<double>("publish/odom_imu_pos_cov_floor", odom_imu_pos_cov_floor_, 1e-4);
    nh.param<double>("publish/odom_imu_rot_cov_floor", odom_imu_rot_cov_floor_, 1e-4);
    nh.param<double>("publish/odom_imu_vel_cov_floor", odom_imu_vel_cov_floor_, 2.5e-3);
    nh.param<double>("publish/odom_imu_pos_cov_growth", odom_imu_pos_cov_growth_, 0.02);
    nh.param<double>("publish/odom_imu_rot_cov_growth", odom_imu_rot_cov_growth_, 0.01);
    nh.param<double>("publish/odom_imu_vel_cov_growth", odom_imu_vel_cov_growth_, 0.05);

    nh.param<int>("max_iteration", options::NUM_MAX_ITERATIONS, 4);
    nh.param<float>("esti_plane_threshold", options::ESTI_PLANE_THRESHOLD, 0.1);
    nh.param<std::string>("map_file_path", map_file_path_, "");
    nh.param<bool>("common/time_sync_en", time_sync_en_, false);
    nh.param<double>("filter_size_surf", filter_size_surf_min_, 0.5);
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
    nh.param<int>("imu_init/min_samples", imu_init_min_samples_, 200);
    nh.param<int>("imu_init/max_samples", imu_init_max_samples_, 2000);
    nh.param<double>("imu_init/min_duration_sec", imu_init_min_duration_sec_, 1.0);
    nh.param<double>("imu_init/gyr_mean_max", imu_init_gyr_mean_max_, 0.15);
    nh.param<double>("imu_init/gyr_std_max", imu_init_gyr_std_max_, 0.02);
    nh.param<double>("imu_init/acc_std_max", imu_init_acc_std_max_, 0.05);
    nh.param<double>("imu_init/acc_norm_min", imu_init_acc_norm_min_, 8.0);
    nh.param<double>("imu_init/acc_norm_max", imu_init_acc_norm_max_, 12.0);
    // 在线安全默认 fail-closed：没有外部“未解锁且已着陆”确认就不初始化。
    nh.param<bool>("imu_init/require_external_stationary", imu_init_require_external_stationary_, true);
    nh.param<std::string>("imu_init/stationary_topic", imu_init_stationary_topic_,
                          std::string("/faster_lio/imu_init_stationary"));
    nh.param<double>("imu_init/stationary_timeout_sec", imu_init_stationary_timeout_sec_, 0.5);
    int max_lidar_buffer_size = static_cast<int>(max_lidar_buffer_size_);
    int max_imu_buffer_size = static_cast<int>(max_imu_buffer_size_);
    nh.param<int>("common/max_lidar_buffer_size", max_lidar_buffer_size, max_lidar_buffer_size);
    nh.param<int>("common/max_imu_buffer_size", max_imu_buffer_size, max_imu_buffer_size);
    nh.param<double>("common/max_sensor_buffer_age", max_sensor_buffer_age_, 2.0);
    if (max_lidar_buffer_size <= 0 || max_imu_buffer_size <= 0) {
        LOG(ERROR) << "common sensor buffer sizes must be positive";
        return false;
    }
    max_lidar_buffer_size_ = static_cast<std::size_t>(max_lidar_buffer_size);
    max_imu_buffer_size_ = static_cast<std::size_t>(max_imu_buffer_size);

    nh.param<float>("ivox_grid_resolution", ivox_options_.resolution_, 0.2);
    nh.param<int>("ivox_nearby_type", ivox_nearby_type, 18);
    // APEX：iVox 体素 LRU 上限（机载长时可显式调小防 OOM）；未配置则沿用 ivox 库默认 1e6
    int ivox_capacity = static_cast<int>(ivox_options_.capacity_);
    nh.param<int>("ivox_capacity", ivox_capacity, ivox_capacity);
    if (ivox_capacity <= 0) {
        LOG(ERROR) << "ivox_capacity must be positive";
        return false;
    }
    ivox_options_.capacity_ = static_cast<std::size_t>(ivox_capacity);

    // APEX：发散检测开关与阈值；默认关闭以保持向后兼容
    nh.param<bool>("divergence/enable", divergence_check_en_, false);
    std::string divergence_action_str;
    nh.param<std::string>("divergence/action", divergence_action_str, std::string("warn"));
    if (divergence_action_str == "stop_pub") {
        divergence_action_ = DivergenceAction::kStopPub;
    } else if (divergence_action_str == "warn") {
        divergence_action_ = DivergenceAction::kWarn;
    } else {
        LOG(ERROR) << "divergence/action must be 'warn' or 'stop_pub', got: " << divergence_action_str;
        return false;
    }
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
    // APEX：严格失效模式。开启后，启动宽限期结束后的连续零有效点或持续低有效点会永久关断输出。
    nh.param<bool>("divergence/fail_stop_en", div_fail_stop_en_, false);
    nh.param<double>("divergence/startup_grace_sec", div_startup_grace_sec_, 3.0);
    nh.param<int>("divergence/no_effective_consecutive", div_no_effective_consecutive_, 3);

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
        LOG(ERROR) << "ivox_nearby_type must be one of 0, 6, 18, 26";
        return false;
    }

    if (!std::isfinite(gyr_cov) || gyr_cov < 0.0 ||
        !std::isfinite(acc_cov) || acc_cov < 0.0 ||
        !std::isfinite(b_gyr_cov) || b_gyr_cov < 0.0 ||
        !std::isfinite(b_acc_cov) || b_acc_cov < 0.0) {
        LOG(ERROR) << "mapping IMU covariance parameters must be finite and non-negative";
        return false;
    }
    if (!ValidateParams()) {
        return false;
    }
    path_.header.stamp = ros::Time::now();
    path_.header.frame_id = tf_world_frame_;

    voxel_scan_.setLeafSize(filter_size_surf_min_, filter_size_surf_min_, filter_size_surf_min_);

    lidar_T_wrt_IMU = common::VecFromArray<double>(extrinT_);
    lidar_R_wrt_IMU = common::MatFromArray<double>(extrinR_);

    p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
    p_imu_->SetGyrCov(common::V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu_->SetAccCov(common::V3D(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(common::V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(common::V3D(b_acc_cov, b_acc_cov, b_acc_cov));
    p_imu_->SetInitMinSamples(imu_init_min_samples_);
    p_imu_->SetInitMaxSamples(imu_init_max_samples_);
    p_imu_->SetInitMinDuration(imu_init_min_duration_sec_);
    p_imu_->SetInitGyrMeanMax(imu_init_gyr_mean_max_);
    p_imu_->SetInitGyrStdMax(imu_init_gyr_std_max_);
    p_imu_->SetInitAccStdMax(imu_init_acc_std_max_);
    p_imu_->SetInitAccNormRange(imu_init_acc_norm_min_, imu_init_acc_norm_max_);
    p_imu_->SetExternalStationaryRequired(imu_init_require_external_stationary_);
    p_imu_->SetExternalStationaryTimeout(imu_init_stationary_timeout_sec_);
    return true;
}

bool LaserMapping::LoadParamsFromYAML(const std::string &yaml_file) {
    // get params from yaml
    int lidar_type, ivox_nearby_type;
    double gyr_cov, acc_cov, b_gyr_cov, b_acc_cov;
    common::V3D lidar_T_wrt_IMU;
    common::M3D lidar_R_wrt_IMU;

    try {
        auto yaml = YAML::LoadFile(yaml_file);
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
        if (yaml["publish"]["odom_imu_velocity_frame"])
            odom_imu_velocity_frame_ = yaml["publish"]["odom_imu_velocity_frame"].as<std::string>();
        if (yaml["publish"]["odom_imu_max_anchor_age"])
            odom_imu_max_anchor_age_ = yaml["publish"]["odom_imu_max_anchor_age"].as<double>();
        if (yaml["publish"]["odom_imu_pos_cov_floor"])
            odom_imu_pos_cov_floor_ = yaml["publish"]["odom_imu_pos_cov_floor"].as<double>();
        if (yaml["publish"]["odom_imu_rot_cov_floor"])
            odom_imu_rot_cov_floor_ = yaml["publish"]["odom_imu_rot_cov_floor"].as<double>();
        if (yaml["publish"]["odom_imu_vel_cov_floor"])
            odom_imu_vel_cov_floor_ = yaml["publish"]["odom_imu_vel_cov_floor"].as<double>();
        if (yaml["publish"]["odom_imu_pos_cov_growth"])
            odom_imu_pos_cov_growth_ = yaml["publish"]["odom_imu_pos_cov_growth"].as<double>();
        if (yaml["publish"]["odom_imu_rot_cov_growth"])
            odom_imu_rot_cov_growth_ = yaml["publish"]["odom_imu_rot_cov_growth"].as<double>();
        if (yaml["publish"]["odom_imu_vel_cov_growth"])
            odom_imu_vel_cov_growth_ = yaml["publish"]["odom_imu_vel_cov_growth"].as<double>();
        path_save_en_ = yaml["path_save_en"].as<bool>();

        options::NUM_MAX_ITERATIONS = yaml["max_iteration"].as<int>();
        options::ESTI_PLANE_THRESHOLD = yaml["esti_plane_threshold"].as<float>();
        time_sync_en_ = yaml["common"]["time_sync_en"].as<bool>();

        filter_size_surf_min_ = yaml["filter_size_surf"].as<float>();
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
        if (yaml["imu_init"]) {
            const auto &init = yaml["imu_init"];
            if (init["min_samples"]) imu_init_min_samples_ = init["min_samples"].as<int>();
            if (init["max_samples"]) imu_init_max_samples_ = init["max_samples"].as<int>();
            if (init["min_duration_sec"]) imu_init_min_duration_sec_ = init["min_duration_sec"].as<double>();
            if (init["gyr_mean_max"]) imu_init_gyr_mean_max_ = init["gyr_mean_max"].as<double>();
            if (init["gyr_std_max"]) imu_init_gyr_std_max_ = init["gyr_std_max"].as<double>();
            if (init["acc_std_max"]) imu_init_acc_std_max_ = init["acc_std_max"].as<double>();
            if (init["acc_norm_min"]) imu_init_acc_norm_min_ = init["acc_norm_min"].as<double>();
            if (init["acc_norm_max"]) imu_init_acc_norm_max_ = init["acc_norm_max"].as<double>();
            if (init["require_external_stationary"])
                imu_init_require_external_stationary_ = init["require_external_stationary"].as<bool>();
            if (init["stationary_topic"])
                imu_init_stationary_topic_ = init["stationary_topic"].as<std::string>();
            if (init["stationary_timeout_sec"])
                imu_init_stationary_timeout_sec_ = init["stationary_timeout_sec"].as<double>();
        }
        if (yaml["common"]["max_lidar_buffer_size"]) {
            const int value = yaml["common"]["max_lidar_buffer_size"].as<int>();
            if (value <= 0) {
                LOG(ERROR) << "common/max_lidar_buffer_size must be positive";
                return false;
            }
            max_lidar_buffer_size_ = static_cast<std::size_t>(value);
        }
        if (yaml["common"]["max_imu_buffer_size"]) {
            const int value = yaml["common"]["max_imu_buffer_size"].as<int>();
            if (value <= 0) {
                LOG(ERROR) << "common/max_imu_buffer_size must be positive";
                return false;
            }
            max_imu_buffer_size_ = static_cast<std::size_t>(value);
        }
        if (yaml["common"]["max_sensor_buffer_age"])
            max_sensor_buffer_age_ = yaml["common"]["max_sensor_buffer_age"].as<double>();

        // APEX：发散检测段，YAML 无此键时沿用 LoadParams / 构造函数默认值
        if (yaml["divergence"]) {
            const auto &div = yaml["divergence"];
            if (div["enable"]) divergence_check_en_ = div["enable"].as<bool>();
            if (div["action"]) {
                const std::string a = div["action"].as<std::string>();
                if (a == "stop_pub") {
                    divergence_action_ = DivergenceAction::kStopPub;
                } else if (a == "warn") {
                    divergence_action_ = DivergenceAction::kWarn;
                } else {
                    LOG(ERROR) << "divergence/action must be 'warn' or 'stop_pub', got: " << a;
                    return false;
                }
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
            if (div["fail_stop_en"]) div_fail_stop_en_ = div["fail_stop_en"].as<bool>();
            if (div["startup_grace_sec"]) div_startup_grace_sec_ = div["startup_grace_sec"].as<double>();
            if (div["no_effective_consecutive"])
                div_no_effective_consecutive_ = div["no_effective_consecutive"].as<int>();
        }

        ivox_options_.resolution_ = yaml["ivox_grid_resolution"].as<float>();
        ivox_nearby_type = yaml["ivox_nearby_type"].as<int>();
        // APEX：根键 ivox_capacity，与 ROS 参数 ivox_capacity 语义一致
        if (yaml["ivox_capacity"]) {
            const int ivox_capacity = yaml["ivox_capacity"].as<int>();
            if (ivox_capacity <= 0) {
                LOG(ERROR) << "ivox_capacity must be positive";
                return false;
            }
            ivox_options_.capacity_ = static_cast<std::size_t>(ivox_capacity);
        }
    } catch (...) {
        LOG(ERROR) << "failed to load YAML or bad conversion: " << yaml_file;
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
        LOG(ERROR) << "ivox_nearby_type must be one of 0, 6, 18, 26";
        return false;
    }

    if (imu_init_require_external_stationary_) {
        LOG(ERROR) << "offline mode cannot satisfy imu_init/require_external_stationary; "
                   << "set it false only for a bag known to start stationary";
        return false;
    }
    if (!std::isfinite(gyr_cov) || gyr_cov < 0.0 ||
        !std::isfinite(acc_cov) || acc_cov < 0.0 ||
        !std::isfinite(b_gyr_cov) || b_gyr_cov < 0.0 ||
        !std::isfinite(b_acc_cov) || b_acc_cov < 0.0) {
        LOG(ERROR) << "mapping IMU covariance parameters must be finite and non-negative";
        return false;
    }
    if (!ValidateParams()) {
        return false;
    }
    voxel_scan_.setLeafSize(filter_size_surf_min_, filter_size_surf_min_, filter_size_surf_min_);

    lidar_T_wrt_IMU = common::VecFromArray<double>(extrinT_);
    lidar_R_wrt_IMU = common::MatFromArray<double>(extrinR_);

    p_imu_->SetExtrinsic(lidar_T_wrt_IMU, lidar_R_wrt_IMU);
    p_imu_->SetGyrCov(common::V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu_->SetAccCov(common::V3D(acc_cov, acc_cov, acc_cov));
    p_imu_->SetGyrBiasCov(common::V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu_->SetAccBiasCov(common::V3D(b_acc_cov, b_acc_cov, b_acc_cov));
    p_imu_->SetInitMinSamples(imu_init_min_samples_);
    p_imu_->SetInitMaxSamples(imu_init_max_samples_);
    p_imu_->SetInitMinDuration(imu_init_min_duration_sec_);
    p_imu_->SetInitGyrMeanMax(imu_init_gyr_mean_max_);
    p_imu_->SetInitGyrStdMax(imu_init_gyr_std_max_);
    p_imu_->SetInitAccStdMax(imu_init_acc_std_max_);
    p_imu_->SetInitAccNormRange(imu_init_acc_norm_min_, imu_init_acc_norm_max_);
    p_imu_->SetExternalStationaryRequired(imu_init_require_external_stationary_);
    p_imu_->SetExternalStationaryTimeout(imu_init_stationary_timeout_sec_);

    run_in_offline_ = true;
    return true;
}

bool LaserMapping::ValidateParams() const {
    const auto finite_nonnegative = [](double value) {
        return std::isfinite(value) && value >= 0.0;
    };
    if (extrinT_.size() != 3 || extrinR_.size() != 9 ||
        !std::all_of(extrinT_.begin(), extrinT_.end(),
                     [](double value) { return std::isfinite(value); }) ||
        !std::all_of(extrinR_.begin(), extrinR_.end(),
                     [](double value) { return std::isfinite(value); })) {
        LOG(ERROR) << "mapping/extrinsic_T must contain 3 finite values and extrinsic_R 9";
        return false;
    }
    Eigen::Matrix3d extrinsic_rotation;
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            extrinsic_rotation(row, col) = extrinR_[row * 3 + col];
        }
    }
    if ((extrinsic_rotation.transpose() * extrinsic_rotation - Eigen::Matrix3d::Identity()).norm() > 1e-3 ||
        std::fabs(extrinsic_rotation.determinant() - 1.0) > 1e-3) {
        LOG(ERROR) << "mapping/extrinsic_R must be an orthonormal right-handed rotation matrix";
        return false;
    }
    if (!std::isfinite(filter_size_surf_min_) || filter_size_surf_min_ <= 0.0 ||
        !std::isfinite(filter_size_map_min_) || filter_size_map_min_ <= 0.0 ||
        !std::isfinite(ivox_options_.resolution_) || ivox_options_.resolution_ <= 0.0 ||
        ivox_options_.capacity_ == 0 || !std::isfinite(det_range_) || det_range_ <= 0.0 ||
        !std::isfinite(cube_len_) || cube_len_ <= 0.0) {
        LOG(ERROR) << "filter sizes, iVox resolution/capacity, det_range and cube size must be positive";
        return false;
    }
    if (preprocess_->PointFilterNum() <= 0 || preprocess_->NumScans() <= 0 ||
        !std::isfinite(preprocess_->Blind()) || preprocess_->Blind() < 0.0 ||
        !std::isfinite(preprocess_->TimeScale()) || preprocess_->TimeScale() <= 0.0 ||
        options::NUM_MAX_ITERATIONS <= 0 || !std::isfinite(options::ESTI_PLANE_THRESHOLD) ||
        options::ESTI_PLANE_THRESHOLD <= 0.0) {
        LOG(ERROR) << "invalid preprocess or ICP parameters";
        return false;
    }
    if (tf_world_frame_.empty() || tf_imu_frame_.empty() || odom_imu_topic_.empty() ||
        (imu_init_require_external_stationary_ && imu_init_stationary_topic_.empty()) ||
        odom_imu_velocity_frame_ != "world") {
        LOG(ERROR) << "frame/topic names must be non-empty and odom_imu_velocity_frame must be 'world'";
        return false;
    }
    if (!std::isfinite(odom_imu_max_anchor_age_) || odom_imu_max_anchor_age_ <= 0.0 ||
        !finite_nonnegative(odom_imu_pos_cov_floor_) ||
        !finite_nonnegative(odom_imu_rot_cov_floor_) ||
        !finite_nonnegative(odom_imu_vel_cov_floor_) ||
        !finite_nonnegative(odom_imu_pos_cov_growth_) ||
        !finite_nonnegative(odom_imu_rot_cov_growth_) ||
        !finite_nonnegative(odom_imu_vel_cov_growth_)) {
        LOG(ERROR) << "invalid high-rate odometry timeout/covariance parameters";
        return false;
    }
    if (imu_init_min_samples_ < 10 || imu_init_max_samples_ < imu_init_min_samples_ ||
        !std::isfinite(imu_init_min_duration_sec_) ||
        imu_init_min_duration_sec_ <= 0.0 ||
        !std::isfinite(imu_init_gyr_mean_max_) || imu_init_gyr_mean_max_ <= 0.0 ||
        !std::isfinite(imu_init_gyr_std_max_) || imu_init_gyr_std_max_ <= 0.0 ||
        !std::isfinite(imu_init_acc_std_max_) || imu_init_acc_std_max_ <= 0.0 ||
        !std::isfinite(imu_init_acc_norm_min_) || imu_init_acc_norm_min_ <= 0.0 ||
        !std::isfinite(imu_init_acc_norm_max_) ||
        imu_init_acc_norm_max_ <= imu_init_acc_norm_min_ ||
        !std::isfinite(imu_init_stationary_timeout_sec_) ||
        imu_init_stationary_timeout_sec_ <= 0.0) {
        LOG(ERROR) << "invalid imu_init stationary-window parameters";
        return false;
    }
    if (max_lidar_buffer_size_ == 0 || max_imu_buffer_size_ == 0 ||
        !std::isfinite(max_sensor_buffer_age_) || max_sensor_buffer_age_ <= 0.0) {
        LOG(ERROR) << "sensor buffer limits must be positive";
        return false;
    }
    if (divergence_check_en_ &&
        (!std::isfinite(div_vel_max_) || div_vel_max_ <= 0.0 ||
         !std::isfinite(div_pos_cov_max_) || div_pos_cov_max_ <= 0.0 ||
         div_min_eff_pts_ < 1 || div_min_eff_consecutive_ < 1 ||
         div_recover_eff_pts_ < div_min_eff_pts_ || div_recover_consecutive_ < 1 ||
         div_soft_timeout_consecutive_ < 1 ||
         !std::isfinite(div_recover_residual_max_) || div_recover_residual_max_ < 0.0 ||
         !std::isfinite(div_startup_grace_sec_) || div_startup_grace_sec_ < 0.0 ||
         div_no_effective_consecutive_ < 1)) {
        LOG(ERROR) << "invalid divergence thresholds";
        return false;
    }
    if (pcd_save_en_ && pcd_save_interval_ <= 0) {
        LOG(ERROR) << "pcd_save enabled with unbounded/non-positive interval; use a positive bounded interval";
        return false;
    }
    return true;
}

void LaserMapping::SubAndPubToROS(ros::NodeHandle &nh) {
    // ROS subscribe initialization
    std::string lidar_topic, imu_topic;
    nh.param<std::string>("common/lid_topic", lidar_topic, "/livox/lidar");
    nh.param<std::string>("common/imu_topic", imu_topic, "/livox/imu");

    if (preprocess_->GetLidarType() == LidarType::AVIA) {
        sub_pcl_ = nh.subscribe<livox_ros_driver::CustomMsg>(
            lidar_topic, static_cast<uint32_t>(max_lidar_buffer_size_),
            [this](const livox_ros_driver::CustomMsg::ConstPtr &msg) { LivoxPCLCallBack(msg); });
    } else {
        sub_pcl_ = nh.subscribe<sensor_msgs::PointCloud2>(
            lidar_topic, static_cast<uint32_t>(max_lidar_buffer_size_),
            [this](const sensor_msgs::PointCloud2::ConstPtr &msg) { StandardPCLCallBack(msg); });
    }

    ros::NodeHandle imu_nh(nh);
    imu_nh.setCallbackQueue(&imu_callback_queue_);
    // 专用线程正常情况下不会积压；ROS 入口队列仍限制为约 0.25 s @ 200 Hz，
    // 过载时丢旧数据，禁止把秒级陈旧 IMU 依次发布给飞控。
    const uint32_t imu_ros_queue_size =
        static_cast<uint32_t>(std::min<std::size_t>(max_imu_buffer_size_, 50));
    sub_imu_ = imu_nh.subscribe<sensor_msgs::Imu>(
        imu_topic, imu_ros_queue_size,
        [this](const sensor_msgs::Imu::ConstPtr &msg) { IMUCallBack(msg); });
    if (imu_init_require_external_stationary_) {
        sub_imu_init_stationary_ = nh.subscribe<std_msgs::Bool>(
            imu_init_stationary_topic_, 1,
            [this](const std_msgs::Bool::ConstPtr &msg) {
                if (p_imu_->SetExternalStationaryConfirmed(msg->data)) {
                    // 外部确认刚开始、变 false 或曾超时：候选静止窗口必须从此刻重新收集，
                    // 因此同时清掉确认前积压的 IMU/LiDAR，不能让历史运动样本混入初始化。
                    std::lock_guard<std::mutex> lk(mtx_buffer_);
                    imu_buffer_.clear();
                    lidar_buffer_.clear();
                    time_buffer_.clear();
                    lidar_pushed_ = false;
                    ClearCurrentMeasure();
                    InvalidateFastState();
                }
            });
        LOG(INFO) << "IMU initialization waits for external stationary confirmation on "
                  << imu_init_stationary_topic_;
    }

    // ROS publisher init
    path_.header.stamp = ros::Time::now();
    path_.header.frame_id = tf_world_frame_;

    pub_laser_cloud_world_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered", 2);
    pub_laser_cloud_body_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_body", 2);
    pub_laser_cloud_effect_world_ = nh.advertise<sensor_msgs::PointCloud2>("/cloud_registered_effect_world", 2);
    pub_odom_aft_mapped_ = nh.advertise<nav_msgs::Odometry>("/Odometry", 10);
    pub_path_ = nh.advertise<nav_msgs::Path>("/path", 2);
    // APEX：仅当 odom_imu_pub_en 为真时注册发布器，避免无效话题与下游误订阅
    if (odom_imu_pub_en_) {
        // 高频控制链路只保留最新消息；20 深度在下游暂时变慢时可制造约 100 ms 的陈旧积压。
        pub_odom_imu_ = nh.advertise<nav_msgs::Odometry>(odom_imu_topic_, 2);
        LOG(INFO) << "High-freq IMU odometry enabled, topic: " << odom_imu_topic_
                  << "; twist.linear frame=world (APEX compatibility, non-standard nav_msgs convention)";
    }
}

LaserMapping::LaserMapping() {
    preprocess_.reset(new PointCloudPreprocess());
    p_imu_.reset(new ImuProcess());
}

LaserMapping::~LaserMapping() {
    // 必须先停止专用回调线程，再销毁它会访问的状态和点云。
    if (imu_spinner_) {
        imu_spinner_->stop();
    }
    imu_callback_queue_.clear();
    scan_down_body_ = nullptr;
    scan_undistort_ = nullptr;
    scan_down_world_ = nullptr;
    LOG(INFO) << "laser mapping deconstruct";
}

void LaserMapping::InvalidateFastState() {
    std::lock_guard<std::mutex> lk(fast_state_mtx_);
    ++fast_state_generation_;
    fast_state_.valid = false;
    fast_state_.has_prev_imu = false;
    fast_state_.time = -1.0;
    last_imu_integrate_time_ = -1.0;
}

void LaserMapping::ClearCurrentMeasure() {
    measures_.imu_.clear();
    measures_.lidar_.reset(new PointCloudType());
    measures_.lidar_bag_time_ = 0.0;
    measures_.lidar_end_time_ = 0.0;
}

void LaserMapping::LatchSensorTimeFault(const char *reason) {
    // 先公布 pending，避免故障线程等待输出门时主线程抢先开始下一次发布/地图写入。
    sensor_time_fault_pending_.store(true);
    std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
    const bool was_faulted = sensor_time_fault_.exchange(true);
    InvalidateFastState();
    if (!was_faulted) {
        LOG(ERROR) << "[sensor-time] " << reason
                   << "; permanently stop odometry until node restart";
    }
}

void LaserMapping::HandleLidarObservationFailure(const char *reason) {
    std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
    effect_feat_num_ = 0;
    match_no_neighbor_num_ = static_cast<int>(scan_down_body_ ? scan_down_body_->size() : 0);
    match_plane_fail_num_ = 0;
    match_residual_fail_num_ = 0;
    corr_pts_.clear();
    corr_norm_.clear();
    nearest_points_.clear();
    scan_down_world_->clear();
    scan_down_body_->clear();

    LOG(WARNING) << "[lidar-observation] " << reason
                 << "; frame rejected, map and LiDAR anchor unchanged";

    if (!divergence_check_en_ || !flg_EKF_inited_ || hard_diverged_) {
        return;
    }
    const double elapsed = measures_.lidar_bag_time_ - first_lidar_time_;
    if (elapsed < div_startup_grace_sec_) {
        no_effective_consecutive_ = 0;
        low_eff_consecutive_ = 0;
        return;
    }

    ++no_effective_consecutive_;
    ++low_eff_consecutive_;
    high_eff_consecutive_ = 0;

    if (div_fail_stop_en_) {
        if (no_effective_consecutive_ >= div_no_effective_consecutive_ ||
            low_eff_consecutive_ >= div_min_eff_consecutive_) {
            hard_diverged_ = true;
            InvalidateFastState();
            LOG(ERROR) << "[divergence] STRICT FAIL-STOP: rejected LiDAR observations for "
                       << no_effective_consecutive_
                       << " consecutive frames -> permanently stop output until restart";
        }
        return;
    }

    if (!soft_diverged_ && low_eff_consecutive_ >= div_min_eff_consecutive_) {
        if (!div_soft_recovery_en_) {
            hard_diverged_ = true;
            InvalidateFastState();
            LOG(ERROR) << "[divergence] rejected LiDAR observations with recovery disabled"
                       << " -> permanently stop output until restart";
            return;
        }
        soft_diverged_ = true;
        soft_diverged_age_ = 0;
    }
    if (soft_diverged_ && ++soft_diverged_age_ >= div_soft_timeout_consecutive_) {
        hard_diverged_ = true;
        InvalidateFastState();
        LOG(ERROR) << "[divergence] rejected LiDAR observations timed out"
                   << " -> permanently stop output until restart";
    }
}

void LaserMapping::Run() {
    // 时间轴回跳后继续预测会产生负 dt 或跨时间纪元配对。飞行中禁止内部自动重置，
    // 因此锁定停发并等待外层在 disarmed 状态重启节点。
    if (sensor_time_fault_.load()) {
        return;
    }
    if (!SyncPackages()) {
        return;
    }

    /// IMU process, kf prediction, undistortion
    // 每帧处理前主动清空，保证 ImuProcess 的任何早退都不可能复用上一帧点云。
    if (scan_undistort_ == nullptr) {
        LOG(ERROR) << "scan_undistort_ is null";
        HandleLidarObservationFailure("null undistorted cloud pointer");
        return;
    }
    scan_undistort_->clear();
    p_imu_->Process(measures_, kf_, scan_undistort_);
    if (scan_undistort_->empty()) {
        LOG(WARNING) << "No point, skip this scan!";
        HandleLidarObservationFailure("empty undistorted cloud");
        return;
    }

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
        HandleLidarObservationFailure("fewer than 5 downsampled points");
        return;
    }

    /// the first valid scan：同样经过降采样和最少点数门槛，禁止 1~4 点直接污染初始地图。
    if (flg_first_scan_) {
        state_point_ = kf_.get_x();
        scan_down_world_->resize(cur_pts);
        for (int i = 0; i < cur_pts; i++) {
            PointBodyToWorld(&scan_down_body_->points[i], &scan_down_world_->points[i]);
        }
        {
            std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
            if (ShouldStopOutput()) {
                return;
            }
            ivox_->AddPoints(scan_down_world_->points);
        }
        first_lidar_time_ = measures_.lidar_bag_time_;
        flg_first_scan_ = false;
        return;
    }
    flg_EKF_inited_ = (measures_.lidar_bag_time_ - first_lidar_time_) >= options::INIT_TIME;

    scan_down_world_->resize(cur_pts);
    nearest_points_.resize(cur_pts);
    residuals_.resize(cur_pts, 0);
    point_selected_surf_.resize(cur_pts, true);
    plane_coef_.resize(cur_pts, common::V4F::Zero());
    // 每个 LiDAR 帧重新初始化逐点匹配状态；后续 par_unseq 仅写各自下标，线程安全。
    match_status_.assign(cur_pts, MatchStatus::kNoNeighbor);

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
            const bool anchor_observation_healthy =
                !divergence_check_en_ || effect_feat_num_ >= div_min_eff_pts_;
            if (odom_imu_pub_en_ && flg_EKF_inited_ && anchor_observation_healthy && !ShouldStopOutput()) {
                const auto P = kf_.get_P();
                const double mean_acc_norm = p_imu_->GetMeanAcc().norm();
                if (!P.allFinite() || !std::isfinite(mean_acc_norm) || mean_acc_norm < 1e-6) {
                    {
                        std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
                        hard_diverged_ = true;
                        InvalidateFastState();
                    }
                    LOG(ERROR) << "[high-rate-odom] invalid EKF covariance/IMU scale; reject LiDAR anchor";
                } else {
                    // 独立 IMU 线程可能已把镜像状态推进到 lidar_end_time_ 之后。按固定锁顺序
                    // buffer -> output -> fast 暂停新 IMU/旧快照发布，先回到新 LiDAR anchor，
                    // 再重放队列中的未来 IMU；
                    // 否则直接回拨会丢失 IEKF 计算期间已经消费过的 5~10 个 IMU 样本。
                    std::lock_guard<std::mutex> buffer_lk(mtx_buffer_);
                    std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
                    std::lock_guard<std::mutex> fast_lk(fast_state_mtx_);
                    ++fast_state_generation_;
                    fast_state_.pos = state_point_.pos;
                    fast_state_.rot = Eigen::Quaterniond(state_point_.rot.matrix()).normalized();
                    fast_state_.vel = state_point_.vel;
                    fast_state_.bg = state_point_.bg;
                    fast_state_.ba = state_point_.ba;
                    fast_state_.grav =
                        Eigen::Vector3d(state_point_.grav[0], state_point_.grav[1], state_point_.grav[2]);
                    // p_imu_ 仅由 LiDAR 主线程访问；专用 IMU 线程只读取这份受锁保护的比例快照。
                    fast_state_.acc_scale = common::G_m_s2 / mean_acc_norm;

                    // nav_msgs/PoseWithCovariance 与 IKFoM 前 6 维顺序均为
                    // [position(0..2), rotation(3..5)]。
                    fast_state_.pose_cov.setZero();
                    fast_state_.pose_cov = P.block<6, 6>(0, 0);

                    // 兼容既有 APEX：twist.linear 是世界系速度。未发布角速度，因此把角速度
                    // 方差设为很大，防止下游把默认 0 当作高可信角速度。
                    fast_state_.twist_cov.setZero();
                    fast_state_.twist_cov.block<3, 3>(0, 0) = P.block<3, 3>(12, 12);
                    fast_state_.twist_cov.block<3, 3>(3, 3) =
                        Eigen::Matrix3d::Identity() * 1e3;

                    fast_state_.time = lidar_end_time_;
                    fast_state_.valid = true;
                    last_lidar_anchor_time_ = lidar_end_time_;
                    anchor_timeout_logged_ = false;
                    // anchor 后 bias 已被 EKF 更新，旧的 (omega_prev, acc_body_prev) 不再适用，需失效
                    fast_state_.has_prev_imu = false;
                    last_imu_integrate_time_ = lidar_end_time_;
                    for (const auto &future_imu : imu_buffer_) {
                        if (future_imu->header.stamp.toSec() > lidar_end_time_ &&
                            !PropagateFastStateLocked(future_imu)) {
                            if (!fast_state_.valid) {
                                break;
                            }
                        }
                    }
                }
            }
        },
        "IEKF Solve and Update");

    // APEX：统一地图保护：
    //   1) 已进入输出关断状态时永久冻图；
    //   2) 严格模式下，任一零有效点帧立即禁止入图（包括启动 3 秒宽限期），阻断坏状态污染 iVox。
    const bool freeze_map = ShouldStopOutput() ||
                            (divergence_check_en_ && div_fail_stop_en_ && effect_feat_num_ == 0);
    if (!freeze_map) {
        Timer::Evaluate(
            [&, this]() {
                std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
                if (!ShouldStopOutput() &&
                    !(divergence_check_en_ && div_fail_stop_en_ && effect_feat_num_ == 0)) {
                    MapIncremental();
                }
            },
            "    Incremental Mapping");
    }

    // 机载只需低频健康摘要；逐帧同步日志可能触发磁盘/终端 IO 抖动并阻塞主线程。
    LOG_EVERY_N(INFO, 10) << "[ mapping ]: In num: " << scan_undistort_->points.size()
                          << " downsamp " << cur_pts
                          << " Map grid num: " << ivox_->NumValidGrids()
                          << " effect num : " << effect_feat_num_;

    // 发散/时间轴故障时，主里程计、路径及调试点云统一静默，避免下游误用旧状态。
    if (ShouldStopOutput()) {
        frame_num_++;
        return;
    }

    // 最终检查与实际发布处于同一个门内；异步时间故障只能发生在整批发布之前或之后，
    // 不会在 stop 条件已锁定后继续发出同帧的路径/点云。
    {
        std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
        if (!ShouldStopOutput()) {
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
        }
    }

    // Debug variables
    frame_num_++;
}

void LaserMapping::StandardPCLCallBack(const sensor_msgs::PointCloud2::ConstPtr &msg) {
    std::lock_guard<std::mutex> lk(mtx_buffer_);
    if (!std::isfinite(msg->header.stamp.toSec())) {
        lidar_buffer_.clear();
        time_buffer_.clear();
        imu_buffer_.clear();
        lidar_pushed_ = false;
        ClearCurrentMeasure();
        LatchSensorTimeFault("standard LiDAR timestamp is non-finite");
        return;
    }
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            if (msg->header.stamp.toSec() < last_timestamp_lidar_) {
                lidar_buffer_.clear();
                time_buffer_.clear();
                imu_buffer_.clear();
                lidar_pushed_ = false;
                ClearCurrentMeasure();
                last_timestamp_lidar_ = msg->header.stamp.toSec();
                LatchSensorTimeFault("standard LiDAR timestamp moved backwards");
                return;
            }

            PointCloudType::Ptr ptr(new PointCloudType());
            preprocess_->Process(msg, ptr);
            lidar_buffer_.push_back(ptr);
            time_buffer_.push_back(msg->header.stamp.toSec());
            last_timestamp_lidar_ = msg->header.stamp.toSec();
            bool dropped = false;
            while (!time_buffer_.empty() &&
                   (lidar_buffer_.size() > max_lidar_buffer_size_ ||
                    last_timestamp_lidar_ - time_buffer_.front() > max_sensor_buffer_age_)) {
                lidar_buffer_.pop_front();
                time_buffer_.pop_front();
                dropped = true;
            }
            if (dropped) {
                lidar_pushed_ = false;
                ClearCurrentMeasure();
                InvalidateFastState();
                LOG(WARNING) << "Dropped stale Standard LiDAR scans to bound latency/memory";
            }
        },
        "Preprocess (Standard)");
}

void LaserMapping::LivoxPCLCallBack(const livox_ros_driver::CustomMsg::ConstPtr &msg) {
    std::lock_guard<std::mutex> lk(mtx_buffer_);
    if (!std::isfinite(msg->header.stamp.toSec())) {
        lidar_buffer_.clear();
        time_buffer_.clear();
        imu_buffer_.clear();
        lidar_pushed_ = false;
        ClearCurrentMeasure();
        LatchSensorTimeFault("Livox LiDAR timestamp is non-finite");
        return;
    }
    Timer::Evaluate(
        [&, this]() {
            scan_count_++;
            if (msg->header.stamp.toSec() < last_timestamp_lidar_) {
                lidar_buffer_.clear();
                time_buffer_.clear();
                imu_buffer_.clear();
                lidar_pushed_ = false;
                ClearCurrentMeasure();
                last_timestamp_lidar_ = msg->header.stamp.toSec();
                LatchSensorTimeFault("Livox LiDAR timestamp moved backwards");
                return;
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
                const double timediff = last_timestamp_lidar_ + 0.1 - last_timestamp_imu_;
                timediff_lidar_wrt_imu_.store(timediff);
                LOG(INFO) << "Self sync IMU and LiDAR, time diff is " << timediff;
            }

            PointCloudType::Ptr ptr(new PointCloudType());
            preprocess_->Process(msg, ptr);
            lidar_buffer_.emplace_back(ptr);
            time_buffer_.emplace_back(last_timestamp_lidar_);
            bool dropped = false;
            while (!time_buffer_.empty() &&
                   (lidar_buffer_.size() > max_lidar_buffer_size_ ||
                    last_timestamp_lidar_ - time_buffer_.front() > max_sensor_buffer_age_)) {
                lidar_buffer_.pop_front();
                time_buffer_.pop_front();
                dropped = true;
            }
            if (dropped) {
                lidar_pushed_ = false;
                ClearCurrentMeasure();
                InvalidateFastState();
                LOG(WARNING) << "Dropped stale Livox scans to bound latency/memory";
            }
        },
        "Preprocess (Livox)");
}

void LaserMapping::IMUCallBack(const sensor_msgs::Imu::ConstPtr &msg_in) {
    const auto &acc = msg_in->linear_acceleration;
    const auto &gyr = msg_in->angular_velocity;
    if (!std::isfinite(msg_in->header.stamp.toSec()) ||
        !std::isfinite(acc.x) || !std::isfinite(acc.y) || !std::isfinite(acc.z) ||
        !std::isfinite(gyr.x) || !std::isfinite(gyr.y) || !std::isfinite(gyr.z)) {
        LOG(ERROR) << "Reject non-finite IMU sample and invalidate high-rate odometry";
        InvalidateFastState();
        return;
    }
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

    const double timediff = timediff_lidar_wrt_imu_.load();
    if (std::abs(timediff) > 0.1 && time_sync_en_) {
        msg->header.stamp = ros::Time().fromSec(timediff + msg_in->header.stamp.toSec());
    }

    double timestamp = msg->header.stamp.toSec();

    {
        std::lock_guard<std::mutex> lk(mtx_buffer_);
        if (timestamp < last_timestamp_imu_) {
            imu_buffer_.clear();
            lidar_buffer_.clear();
            time_buffer_.clear();
            lidar_pushed_ = false;
            last_timestamp_imu_ = timestamp;
            LatchSensorTimeFault("IMU timestamp moved backwards");
            return;
        }

        last_timestamp_imu_ = timestamp;
        imu_buffer_.emplace_back(msg);
        bool dropped = false;
        while (!imu_buffer_.empty() &&
               (imu_buffer_.size() > max_imu_buffer_size_ ||
                timestamp - imu_buffer_.front()->header.stamp.toSec() > max_sensor_buffer_age_)) {
            imu_buffer_.pop_front();
            dropped = true;
        }
        if (dropped) {
            InvalidateFastState();
            LOG(WARNING) << "Dropped stale IMU samples to bound latency/memory";
        }
    }

    // APEX：入队后立刻用本帧 IMU 推进 fast_state_ 并发布（与主线程顺序 spin，无并发写 kf_）
    if (odom_imu_pub_en_) {
        IntegrateImuAndPublish(msg);
    }
}

bool LaserMapping::SyncPackages() {
    std::lock_guard<std::mutex> lk(mtx_buffer_);
    if (sensor_time_fault_.load() || lidar_buffer_.empty() || time_buffer_.empty() || imu_buffer_.empty()) {
        return false;
    }
    // 两个 LiDAR deque 必须严格一一对应；若不一致，不能猜测配对关系。
    if (lidar_buffer_.size() != time_buffer_.size()) {
        imu_buffer_.clear();
        lidar_buffer_.clear();
        time_buffer_.clear();
        lidar_pushed_ = false;
        ClearCurrentMeasure();
        LatchSensorTimeFault("LiDAR cloud/time buffers lost alignment");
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
    measures_.imu_.clear();
    while (!imu_buffer_.empty()) {
        const double imu_time = imu_buffer_.front()->header.stamp.toSec();
        if (imu_time > lidar_end_time_) break;
        measures_.imu_.push_back(imu_buffer_.front());
        imu_buffer_.pop_front();
    }

    // 当前扫描末端早于队列中第一条 IMU，说明该扫描没有任何可用于预测/去畸变的 IMU。
    // 丢弃扫描但绝不把空包交给 ImuProcess，也不复用上一帧 scan_undistort_。
    if (measures_.imu_.empty()) {
        LOG(WARNING) << "Drop LiDAR scan without an IMU sample in its time span";
        HandleLidarObservationFailure("LiDAR scan has no synchronized IMU sample");
        lidar_buffer_.pop_front();
        time_buffer_.pop_front();
        lidar_pushed_ = false;
        ClearCurrentMeasure();
        InvalidateFastState();
        return false;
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

    // APEX 修复：这里会向 points_to_add / point_no_need_downsample 执行 emplace_back。
    // std::execution::unseq 允许编译器向量化/重排循环体，对同一个 std::vector 写入属于未定义行为；
    // 地图增量写入必须确定、稳定，因此改为普通顺序循环。
    for (const size_t &i : index) {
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
                continue;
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
    }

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
                    if (!point_selected_surf_[i]) {
                        match_status_[i] = MatchStatus::kNoNeighbor;
                    } else {
                        point_selected_surf_[i] =
                            common::esti_plane(plane_coef_[i], points_near, options::ESTI_PLANE_THRESHOLD);
                        if (!point_selected_surf_[i]) {
                            match_status_[i] = MatchStatus::kPlaneFail;
                        }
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
                        match_status_[i] = MatchStatus::kEffective;
                    } else {
                        point_selected_surf_[i] = false;
                        match_status_[i] = MatchStatus::kResidualFail;
                    }
                }
            });
        },
        "    ObsModel (Lidar Match)");

    effect_feat_num_ = 0;
    match_no_neighbor_num_ = 0;
    match_plane_fail_num_ = 0;
    match_residual_fail_num_ = 0;

    corr_pts_.resize(cnt_pts);
    corr_norm_.resize(cnt_pts);
    for (int i = 0; i < cnt_pts; i++) {
        if (point_selected_surf_[i]) {
            corr_norm_[effect_feat_num_] = plane_coef_[i];
            corr_pts_[effect_feat_num_] = scan_down_body_->points[i].getVector4fMap();
            corr_pts_[effect_feat_num_][3] = residuals_[i];

            effect_feat_num_++;
        } else {
            switch (match_status_[i]) {
                case MatchStatus::kNoNeighbor:
                    ++match_no_neighbor_num_;
                    break;
                case MatchStatus::kPlaneFail:
                    ++match_plane_fail_num_;
                    break;
                case MatchStatus::kResidualFail:
                    ++match_residual_fail_num_;
                    break;
                case MatchStatus::kEffective:
                    // 防御性分支：最终选择标志优先；正常情况下不会进入。
                    ++match_residual_fail_num_;
                    break;
            }
        }
    }
    corr_pts_.resize(effect_feat_num_);
    corr_norm_.resize(effect_feat_num_);

    if (effect_feat_num_ < 1) {
        ekfom_data.valid = false;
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
    if (ShouldStopOutput()) {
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
        for (int j = 0; j < 6; ++j) {
            odom_aft_mapped_.pose.covariance[i * 6 + j] = P(i, j);
        }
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
    std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
    // 未启用：清零所有观测质量计数器，保持上游行为。
    if (!divergence_check_en_) {
        low_eff_consecutive_ = 0;
        high_eff_consecutive_ = 0;
        soft_diverged_age_ = 0;
        no_effective_consecutive_ = 0;
        return;
    }

    // 普通 v1.2 模式保持原行为：INIT_TIME 前不检测。
    // 严格失效模式例外：硬故障始终检测，启动 3 秒宽限只豁免观测质量触发。
    if (!div_fail_stop_en_ && !flg_EKF_inited_) {
        low_eff_consecutive_ = 0;
        high_eff_consecutive_ = 0;
        soft_diverged_age_ = 0;
        no_effective_consecutive_ = 0;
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
    const double pxx = P(0, 0);
    const double pyy = P(1, 1);
    const double pzz = P(2, 2);
    if (!std::isfinite(pxx) || !std::isfinite(pyy) || !std::isfinite(pzz) ||
        pxx < 0.0 || pyy < 0.0 || pzz < 0.0) {
        LOG(ERROR) << "[divergence] invalid position covariance diagonal: "
                   << pxx << ", " << pyy << ", " << pzz;
        hard_fail = true;
    } else {
        const double sx = std::sqrt(pxx);
        const double sy = std::sqrt(pyy);
        const double sz = std::sqrt(pzz);
        if (std::max({sx, sy, sz}) > div_pos_cov_max_) {
            LOG(ERROR) << "[divergence] pos sigma (" << sx << ", " << sy << ", " << sz
                       << ") exceeds pos_cov_max " << div_pos_cov_max_;
            hard_fail = true;
        }
    }

    if (hard_fail) {
        hard_diverged_ = true;
        LOG(ERROR) << "[divergence] LIO HARD-DIVERGED (state corrupted), action="
                   << (ShouldStopOutput() ? "stop_pub" : "warn")
                   << " (sticky; restart node to clear)";
        return;
    }

    // 严格模式在 INIT_TIME 前仍检查硬故障，但观测质量计数要等 EKF 初始化完成。
    if (!flg_EKF_inited_) {
        low_eff_consecutive_ = 0;
        high_eff_consecutive_ = 0;
        soft_diverged_age_ = 0;
        no_effective_consecutive_ = 0;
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

    // 每个低质量 LiDAR 帧只输出一条原因汇总；控制逻辑直接读统计量，不解析日志字符串。
    if (effect_feat_num_ < div_min_eff_pts_) {
        LOG(WARNING) << "[lidar-match] total=" << scan_down_body_->size()
                     << " effective=" << effect_feat_num_
                     << " no_neighbor=" << match_no_neighbor_num_
                     << " plane_fail=" << match_plane_fail_num_
                     << " residual_fail=" << match_residual_fail_num_
                     << (effect_feat_num_ == 0 ? " (No Effective Points)" : "");
    }

    // ===== 严格失效模式：无自动恢复，触发后直接锁定为硬发散 =====
    if (div_fail_stop_en_) {
        const double elapsed_from_first_map = measures_.lidar_bag_time_ - first_lidar_time_;

        // 启动宽限期：允许初始化阶段偶发零有效点，不触发停发；但 Run() 仍会禁止该坏帧入图。
        if (elapsed_from_first_map < div_startup_grace_sec_) {
            low_eff_consecutive_ = 0;
            high_eff_consecutive_ = 0;
            soft_diverged_age_ = 0;
            no_effective_consecutive_ = 0;
            return;
        }

        if (effect_feat_num_ == 0) {
            ++no_effective_consecutive_;
        } else {
            no_effective_consecutive_ = 0;
        }

        if (no_effective_consecutive_ >= div_no_effective_consecutive_) {
            hard_diverged_ = true;
            LOG(ERROR) << "[divergence] STRICT FAIL-STOP: zero effective points for "
                       << no_effective_consecutive_ << " consecutive LiDAR frames"
                       << " -> permanently stop odometry and freeze map until node restart";
            return;
        }

        // 完全失配走上面的 3 帧快触发；仍有少量约束时保留原低有效点慢触发，但直接 sticky。
        if (effect_feat_num_ < div_min_eff_pts_) {
            ++low_eff_consecutive_;
            if (low_eff_consecutive_ >= div_min_eff_consecutive_) {
                hard_diverged_ = true;
                LOG(ERROR) << "[divergence] STRICT FAIL-STOP: effect_feat_num < "
                           << div_min_eff_pts_ << " for " << low_eff_consecutive_
                           << " consecutive LiDAR frames"
                           << " -> permanently stop odometry and freeze map until node restart";
            }
        } else {
            low_eff_consecutive_ = 0;
        }
        return;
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
            const bool resid_ok = std::isfinite(residual_mean) &&
                                  residual_mean <= div_recover_residual_max_;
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
                // 无条件清零可同时覆盖 NaN 残差；旧写法对 NaN 的比较恒为 false，会错误保留旧计数。
                high_eff_consecutive_ = 0;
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

bool LaserMapping::PropagateFastStateLocked(const sensor_msgs::Imu::ConstPtr &msg) {
    if (!fast_state_.valid) {
        return false;
    }
    if (!fast_state_.pos.allFinite() || !fast_state_.vel.allFinite() ||
        !fast_state_.bg.allFinite() || !fast_state_.ba.allFinite() ||
        !fast_state_.grav.allFinite() || !fast_state_.rot.coeffs().allFinite() ||
        !std::isfinite(fast_state_.rot.norm()) || fast_state_.rot.norm() < 1e-6 ||
        !std::isfinite(fast_state_.acc_scale) || fast_state_.acc_scale <= 0.0 ||
        !fast_state_.pose_cov.allFinite() || !fast_state_.twist_cov.allFinite()) {
        fast_state_.valid = false;
        fast_state_.has_prev_imu = false;
        LOG(ERROR) << "[high-rate-odom] invalid mirror state; stop publishing until next healthy anchor";
        return false;
    }

    const double t = msg->header.stamp.toSec();
    if (last_imu_integrate_time_ < 0) {
        last_imu_integrate_time_ = t;
        return false;
    }
    const double dt = t - last_imu_integrate_time_;
    // 重复/回跳样本完全丢弃；真实大间隔只前移时钟，并让下一拍退化为 Euler。
    if (dt <= 0.0) {
        return false;
    }
    if (dt > 0.1) {
        last_imu_integrate_time_ = t;
        fast_state_.has_prev_imu = false;
        return false;
    }

    Eigen::Vector3d acc_raw(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z);
    Eigen::Vector3d gyr_raw(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z);
    acc_raw *= fast_state_.acc_scale;

    const Eigen::Vector3d acc_body_curr = acc_raw - fast_state_.ba;
    const Eigen::Vector3d omega_curr = gyr_raw - fast_state_.bg;
    if (!acc_body_curr.allFinite() || !omega_curr.allFinite()) {
        fast_state_.valid = false;
        fast_state_.has_prev_imu = false;
        LOG(ERROR) << "[high-rate-odom] non-finite bias-corrected IMU; invalidate mirror state";
        return false;
    }

    Eigen::Vector3d omega_avg, acc_body_avg;
    if (fast_state_.has_prev_imu) {
        omega_avg = 0.5 * (fast_state_.omega_prev + omega_curr);
        acc_body_avg = 0.5 * (fast_state_.acc_body_prev + acc_body_curr);
    } else {
        omega_avg = omega_curr;
        acc_body_avg = acc_body_curr;
    }

    const Eigen::Quaterniond dq_half = ExpQuat(omega_avg * (0.5 * dt));
    const Eigen::Quaterniond rot_mid = (fast_state_.rot * dq_half).normalized();
    const Eigen::Vector3d acc_world_mid = rot_mid * acc_body_avg + fast_state_.grav;
    const Eigen::Vector3d vel_new = fast_state_.vel + acc_world_mid * dt;
    fast_state_.pos += 0.5 * (fast_state_.vel + vel_new) * dt;
    fast_state_.vel = vel_new;
    fast_state_.rot = (fast_state_.rot * ExpQuat(omega_avg * dt)).normalized();
    if (!fast_state_.pos.allFinite() || !fast_state_.vel.allFinite() ||
        !fast_state_.rot.coeffs().allFinite()) {
        fast_state_.valid = false;
        fast_state_.has_prev_imu = false;
        LOG(ERROR) << "[high-rate-odom] propagation produced non-finite state; stop publishing";
        return false;
    }

    fast_state_.time = t;
    last_imu_integrate_time_ = t;
    fast_state_.omega_prev = omega_curr;
    fast_state_.acc_body_prev = acc_body_curr;
    fast_state_.has_prev_imu = true;
    return true;
}

void LaserMapping::IntegrateImuAndPublish(const sensor_msgs::Imu::ConstPtr &msg) {
    // APEX：任一档发散且动作为 stop_pub → 高频里程计与主里程计同步静默
    // soft_diverged_ / hard_diverged_ 为原子标志，可安全跨 LiDAR/IMU 两线程读取。
    if (ShouldStopOutput()) {
        return;
    }

    // 先持锁推进并生成快照；最终发布前按 output -> fast 顺序重新校验快照代次。
    std::unique_lock<std::mutex> lk(fast_state_mtx_);
    if (ShouldStopOutput() || !fast_state_.valid) {
        return;
    }

    const double t = msg->header.stamp.toSec();
    if (last_lidar_anchor_time_ < 0.0 ||
        t - last_lidar_anchor_time_ > odom_imu_max_anchor_age_) {
        fast_state_.valid = false;
        fast_state_.has_prev_imu = false;
        last_imu_integrate_time_ = -1.0;
        if (!anchor_timeout_logged_) {
            LOG(ERROR) << "[high-rate-odom] LiDAR anchor age exceeded "
                       << odom_imu_max_anchor_age_ << " s; stop /Odometry_imu until a healthy LiDAR update";
            anchor_timeout_logged_ = true;
        }
        return;
    }
    if (!PropagateFastStateLocked(msg)) {
        return;
    }

    // 快照生成后暂时释放 fast 锁，让 LiDAR anchor 可以先完成；最终发布时若代次已改变，
    // 该旧快照会被丢弃而不是在新 anchor 之后发出。
    const Eigen::Vector3d pos_snap = fast_state_.pos;
    const Eigen::Quaterniond rot_snap = fast_state_.rot;
    const Eigen::Vector3d vel_snap = fast_state_.vel;
    Eigen::Matrix<double, 6, 6> pose_cov_snap = fast_state_.pose_cov;
    Eigen::Matrix<double, 6, 6> twist_cov_snap = fast_state_.twist_cov;
    const std::uint64_t generation_snap = fast_state_generation_;
    const double anchor_age = std::max(0.0, t - last_lidar_anchor_time_);
    for (int i = 0; i < 3; ++i) {
        pose_cov_snap(i, i) =
            std::max(pose_cov_snap(i, i), odom_imu_pos_cov_floor_) +
            odom_imu_pos_cov_growth_ * anchor_age;
        pose_cov_snap(i + 3, i + 3) =
            std::max(pose_cov_snap(i + 3, i + 3), odom_imu_rot_cov_floor_) +
            odom_imu_rot_cov_growth_ * anchor_age;
        twist_cov_snap(i, i) =
            std::max(twist_cov_snap(i, i), odom_imu_vel_cov_floor_) +
            odom_imu_vel_cov_growth_ * anchor_age;
    }
    if (!pose_cov_snap.allFinite() || !twist_cov_snap.allFinite()) {
        fast_state_.valid = false;
        fast_state_.has_prev_imu = false;
        LOG(ERROR) << "[high-rate-odom] covariance inflation produced invalid values";
        return;
    }
    lk.unlock();

    // 固定 output -> fast 锁序：重锚使用 buffer -> output -> fast，因此旧代次快照
    // 不可能在新 anchor 完成后才越过发布门。
    std::lock_guard<std::mutex> output_lk(output_gate_mtx_);
    std::lock_guard<std::mutex> fast_lk(fast_state_mtx_);
    if (!ShouldStopOutput() && fast_state_.valid &&
        generation_snap == fast_state_generation_) {
        PublishOdometryIMU(msg->header.stamp, pos_snap, rot_snap, vel_snap,
                           pose_cov_snap, twist_cov_snap);
    }
}

void LaserMapping::PublishOdometryIMU(const ros::Time &stamp, const Eigen::Vector3d &pos,
                                      const Eigen::Quaterniond &rot, const Eigen::Vector3d &vel,
                                      const Eigen::Matrix<double, 6, 6> &pose_cov,
                                      const Eigen::Matrix<double, 6, 6> &twist_cov) {
    // 本函数只使用调用方快照；调用方在发布门内持有 fast_state_mtx_，保证快照代次不被重锚替换。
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
    odom_imu_msg_.twist.twist.angular.x = 0.0;
    odom_imu_msg_.twist.twist.angular.y = 0.0;
    odom_imu_msg_.twist.twist.angular.z = 0.0;
    for (int row = 0; row < 6; ++row) {
        for (int col = 0; col < 6; ++col) {
            odom_imu_msg_.pose.covariance[row * 6 + col] = pose_cov(row, col);
            odom_imu_msg_.twist.covariance[row * 6 + col] = twist_cov(row, col);
        }
    }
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
    // 停机保存/打印统计前先终止 IMU 回调，保证退出阶段不再发布或修改共享状态。
    if (imu_spinner_) {
        imu_spinner_->stop();
    }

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