# Faster-LIO 代码结构与原理讲解

> 本文档对 Faster-LIO（基于 FAST-LIO2 改进的紧耦合激光-惯性里程计）代码进行结构性讲解，帮助快速理解各模块的职责、数据流和关键实现。
> 参考路径基于仓库根目录 `faster-lio/`。

---

## 1. 项目概览

Faster-LIO 是一个 **紧耦合的 LiDAR-IMU 里程计与建图系统**，使用 **iEKF（迭代误差状态卡尔曼滤波）** 做状态估计，核心创新是将 FAST-LIO2 中的 `ikd-Tree` 换成了自研的 **iVox（增量稀疏体素结构）**，因此速度相比 FAST-LIO2 提升约 1.5–2 倍：固态激光雷达可达 1–2 kHz，32 线机械激光雷达超过 100 Hz。

### 1.1 顶层目录

```text
faster-lio/
├── app/                        # 可执行程序入口（online / offline）
├── cmake/                      # CMake 依赖管理
├── config/                     # 各类雷达对应的 YAML 配置
├── doc/                        # 论文 PDF 与图片
├── docker/                     # Docker 构建脚本
├── include/                    # 主要头文件（核心算法）
│   ├── IKFoM_toolkit/          # 流形卡尔曼滤波工具库
│   ├── ivox3d/                 # 增量稀疏体素结构 iVox
│   ├── common_lib.h            # 常用类型与工具
│   ├── imu_processing.hpp      # IMU 前向传播与点云去畸变
│   ├── laser_mapping.h         # 主类 LaserMapping 声明
│   ├── options.h               # 全局参数
│   ├── pointcloud_preprocess.h # 多雷达点云预处理
│   ├── so3_math.h              # SO(3) 数学工具
│   ├── use-ikfom.hpp           # 状态流形/过程模型定义
│   └── utils.h                 # Timer 等工具
├── launch/                     # roslaunch 启动脚本
├── msg/                        # 自定义 ROS 消息（Pose6D 等）
├── rviz_cfg/                   # RViz 显示配置
├── src/                        # 主要源文件实现
│   ├── laser_mapping.cc        # LaserMapping 实现
│   ├── options.cc              # options.h 中 extern 变量定义
│   ├── pointcloud_preprocess.cc# 点云预处理实现
│   └── utils.cc                # Timer 静态成员定义
├── thirdparty/                 # tbb、livox_ros_driver 等第三方库
├── CMakeLists.txt              # 顶层 CMake
└── README.MD
```

### 1.2 构建系统

- 顶层 `CMakeLists.txt` 用 C++17、`-O3`，添加 `ROOT_DIR` 宏以便运行时定位工程路径。
- `src/CMakeLists.txt` 把核心代码编成 `libfaster_lio.so`。
- `app/CMakeLists.txt` 生成 `run_mapping_online`、`run_mapping_offline` 两个可执行文件。
- 选项 `WITH_IVOX_NODE_TYPE_PHC` 控制 iVox 节点类型（默认线性，启用则使用希尔伯特曲线索引的 PHC 节点）。

---

## 2. 程序入口

### 2.1 在线模式 `app/run_mapping_online.cc`

`main()` 的核心流程（约 50 行）：

```13:51:app/run_mapping_online.cc
void SigHandle(int sig) {
    faster_lio::options::FLAG_EXIT = true;
    ROS_WARN("catch sig %d", sig);
}

int main(int argc, char **argv) {
    // ... glog / gflags 初始化 ...
    ros::init(argc, argv, "faster_lio");
    ros::NodeHandle nh;

    auto laser_mapping = std::make_shared<faster_lio::LaserMapping>();
    laser_mapping->InitROS(nh);

    signal(SIGINT, SigHandle);
    ros::Rate rate(5000);

    while (ros::ok()) {
        if (faster_lio::options::FLAG_EXIT) break;
        ros::spinOnce();         // 触发雷达/IMU 回调，向 buffer 灌数据
        laser_mapping->Run();    // 主处理函数
        rate.sleep();
    }
    laser_mapping->Finish();
    faster_lio::Timer::PrintAll();
    laser_mapping->Savetrajectory(FLAGS_traj_log_file);
}
```

- `InitROS` 里完成参数加载、ROS 订阅/发布绑定、iVox 初始化、iEKF 初始化。
- 主循环 5kHz：`spinOnce()` 累积消息，`Run()` 在同步到足够 IMU 后做一帧处理。

### 2.2 离线模式 `app/run_mapping_offline.cc`

直接读 `rosbag`，按帧时序分发消息给对应回调，适合性能评测。关键片段：

```50:72:app/run_mapping_offline.cc
for (const rosbag::MessageInstance &m : rosbag::View(bag)) {
    auto livox_msg = m.instantiate<livox_ros_driver::CustomMsg>();
    if (livox_msg) {
        faster_lio::Timer::Evaluate(
            [&laser_mapping, &livox_msg]() {
                laser_mapping->LivoxPCLCallBack(livox_msg);
                laser_mapping->Run();
            },
            "Laser Mapping Single Run");
        continue;
    }
    auto point_cloud_msg = m.instantiate<sensor_msgs::PointCloud2>();
    // ...类似处理 PointCloud2 / IMU
}
```

对每一帧调用 `Run()` 并用 `Timer::Evaluate` 计时，最后打印平均 FPS。

---

## 3. 核心主类 `LaserMapping`

声明在 `include/laser_mapping.h`，实现在 `src/laser_mapping.cc`。它是系统的"协调者"。

### 3.1 持有的模块

```84:108:include/laser_mapping.h
/// modules
IVoxType::Options ivox_options_;
std::shared_ptr<IVoxType> ivox_ = nullptr;                    // localmap in ivox
std::shared_ptr<PointCloudPreprocess> preprocess_ = nullptr;  // point cloud preprocess
std::shared_ptr<ImuProcess> p_imu_ = nullptr;                 // imu process

/// point clouds data
CloudPtr scan_undistort_{new PointCloudType()};   // scan after undistortion
CloudPtr scan_down_body_{new PointCloudType()};   // downsampled scan in body
CloudPtr scan_down_world_{new PointCloudType()};  // downsampled scan in world
std::vector<PointVector> nearest_points_;         // nearest points of current scan
common::VV4F corr_pts_;                           // inlier pts
common::VV4F corr_norm_;                          // inlier plane norms
pcl::VoxelGrid<PointType> voxel_scan_;            // voxel filter for current scan
```

- `preprocess_`：多格式 LiDAR → 统一 `pcl::PointXYZINormal`。
- `p_imu_`：IMU 初始化 + 前向传播 + 点云反向去畸变。
- `ivox_`：在线局部地图。
- `kf_`：iEKF 滤波器（来自 IKFoM toolkit）。

### 3.2 初始化路径

```11:51:src/laser_mapping.cc
bool LaserMapping::InitROS(ros::NodeHandle &nh) {
    LoadParams(nh);
    SubAndPubToROS(nh);
    ivox_ = std::make_shared<IVoxType>(ivox_options_);

    std::vector<double> epsi(23, 0.001);
    kf_.init_dyn_share(
        get_f, df_dx, df_dw,
        [this](state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) { ObsModel(s, ekfom_data); },
        options::NUM_MAX_ITERATIONS, epsi.data());
    return true;
}
```

- `get_f / df_dx / df_dw` 在 `include/use-ikfom.hpp` 中定义，分别给 iEKF 过程模型 $f$、$\partial f/\partial x$、$\partial f/\partial w$。
- 观测模型 `ObsModel`（见 3.4）通过 lambda 注入到 `kf_`，这是 IKFoM 的"动态共享数据"接口。
- `LoadParams`（ROS 版）和 `LoadParamsFromYAML`（离线版）填充参数并决定雷达类型、iVox 近邻类型、外参和噪声协方差。

### 3.3 主循环 `Run()`

```286:379:src/laser_mapping.cc
void LaserMapping::Run() {
    if (!SyncPackages()) return;

    p_imu_->Process(measures_, kf_, scan_undistort_);    // ① IMU 传播 + 点云去畸变
    if (scan_undistort_->empty()) return;

    if (flg_first_scan_) {                                // ② 第一帧：直接入图
        state_point_ = kf_.get_x();
        scan_down_world_->resize(scan_undistort_->size());
        for (int i = 0; i < scan_undistort_->size(); i++)
            PointBodyToWorld(&scan_undistort_->points[i], &scan_down_world_->points[i]);
        ivox_->AddPoints(scan_down_world_->points);
        first_lidar_time_ = measures_.lidar_bag_time_;
        flg_first_scan_ = false;
        return;
    }
    flg_EKF_inited_ = (measures_.lidar_bag_time_ - first_lidar_time_) >= options::INIT_TIME;

    // ③ 降采样 body 系点云
    voxel_scan_.setInputCloud(scan_undistort_);
    voxel_scan_.filter(*scan_down_body_);
    // ...调整容器大小

    // ④ 观测驱动的 iEKF 更新（会调用 ObsModel）
    double solve_H_time = 0;
    kf_.update_iterated_dyn_share_modified(options::LASER_POINT_COV, solve_H_time);
    state_point_ = kf_.get_x();
    pos_lidar_ = state_point_.pos + state_point_.rot * state_point_.offset_T_L_I;

    // ⑤ 增量插入局部地图
    MapIncremental();

    // ⑥ 按需发布/保存结果
}
```

一帧的关键阶段：

| 阶段 | 作用 | 主要函数 |
|------|------|----------|
| 同步 | 等到 IMU 覆盖完整雷达帧 | `SyncPackages()` |
| IMU 传播 | 根据 IMU 积分做状态预测，同时把点云反向补偿到帧末时刻 | `ImuProcess::Process` |
| 下采样 | PCL VoxelGrid 压缩 scan | `voxel_scan_.filter` |
| iEKF 更新 | 多次迭代最近邻+点到面残差，求解位姿 | `kf_.update_iterated_dyn_share_modified` → `ObsModel` |
| 增量建图 | 把新 scan 融入 iVox | `MapIncremental()` |
| 可视化/保存 | 发布里程计、TF、点云；离线模式写 PCD | `PublishXxx`, `Savetrajectory` |

### 3.4 `SyncPackages()` —— 雷达与 IMU 消息同步

```457:501:src/laser_mapping.cc
bool LaserMapping::SyncPackages() {
    if (lidar_buffer_.empty() || imu_buffer_.empty()) return false;

    if (!lidar_pushed_) {
        measures_.lidar_ = lidar_buffer_.front();
        measures_.lidar_bag_time_ = time_buffer_.front();
        // 利用每个点的 curvature（=相对帧头时间，ms）估计帧尾时间
        lidar_end_time_ = measures_.lidar_bag_time_ +
                          measures_.lidar_->points.back().curvature / 1000.0;
        measures_.lidar_end_time_ = lidar_end_time_;
        lidar_pushed_ = true;
    }
    if (last_timestamp_imu_ < lidar_end_time_) return false;  // IMU 还没覆盖这一帧

    // 把该帧区间内的 IMU 采样塞进 measures_.imu_
    while (!imu_buffer_.empty() && imu_time < lidar_end_time_) {
        measures_.imu_.push_back(imu_buffer_.front());
        imu_buffer_.pop_front();
    }
    lidar_buffer_.pop_front();
    time_buffer_.pop_front();
    lidar_pushed_ = false;
    return true;
}
```

核心想法是：**每个点的 `curvature` 字段存了"相对帧头的时间（单位 ms）"**，这样就能确定帧末时刻，再把这个窗口内的 IMU 抽出来一起处理。

### 3.5 观测模型 `ObsModel()` —— iEKF 的核心

```575:687:src/laser_mapping.cc
void LaserMapping::ObsModel(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data) {
    // ① 并行对每个下采样点做最近邻和点到面判定
    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
        // body -> world
        point_world.getVector3fMap() = R_wl * p_body + t_wl;

        if (ekfom_data.converge) {
            ivox_->GetClosestPoint(point_world, points_near, options::NUM_MATCH_POINTS);
            point_selected_surf_[i] = points_near.size() >= options::MIN_NUM_MATCH_POINTS;
            if (point_selected_surf_[i])
                point_selected_surf_[i] = common::esti_plane(plane_coef_[i], points_near, options::ESTI_PLANE_THRESHOLD);
        }

        if (point_selected_surf_[i]) {
            float pd2 = plane_coef_[i].dot(point_world_vec4);     // 点到平面距离
            // 带距离阈值的 outlier 剔除
        }
    });

    // ② 收集有效对应点
    for (int i = 0; i < cnt_pts; i++) {
        if (point_selected_surf_[i]) {
            corr_norm_[effect_feat_num_] = plane_coef_[i];
            corr_pts_[effect_feat_num_]  = scan_down_body_->points[i].getVector4fMap();
            corr_pts_[effect_feat_num_][3] = residuals_[i];
            effect_feat_num_++;
        }
    }

    // ③ 并行构造 H 矩阵和残差向量
    std::for_each(std::execution::par_unseq, index.begin(), index.end(), [&](const size_t &i) {
        common::V3F C(Rt * norm_vec);
        common::V3F A(point_crossmat * C);
        if (extrinsic_est_en_) {
            common::V3F B(point_be_crossmat * off_R.transpose() * C);
            ekfom_data.h_x.block<1, 12>(i, 0) << n[0], n[1], n[2], A[0], A[1], A[2],
                                                  B[0], B[1], B[2], C[0], C[1], C[2];
        } else {
            // 不估外参
        }
        ekfom_data.h(i) = -corr_pts_[i][3];
    });
}
```

要点：
1. **点到面 ICP** 作为观测：在 iVox 里查 5 近邻 → 估计平面 → 计算点到面距离 `pd2`。
2. 所有 per-point 计算都用 `std::execution::par_unseq` 并行，这是 Faster-LIO 加速的重要来源之一（需要 TBB）。
3. `H_x` 维度 `(effect_feat_num, 12)`，对应 15 维误差状态中 [pos, rot, R_L_I, t_L_I] 的雅可比（剩余维度为 0，被 IKFoM 内部扩展）。

### 3.6 `MapIncremental()` —— 只把"需要"的点写入地图

```508:566:src/laser_mapping.cc
std::for_each(std::execution::unseq, index.begin(), index.end(), [&](const size_t &i) {
    PointBodyToWorld(&scan_down_body_->points[i], &scan_down_world_->points[i]);
    PointType &point_world = scan_down_world_->points[i];

    if (!nearest_points_[i].empty() && flg_EKF_inited_) {
        // 计算该点所在 filter_size 体素的中心
        Eigen::Vector3f center =
            ((point_world.getVector3fMap() / filter_size_map_min_).array().floor() + 0.5) * filter_size_map_min_;
        Eigen::Vector3f dis_2_center = points_near[0].getVector3fMap() - center;

        // 最近点远离中心 => 当前点应直接加入
        if (fabs(dis_2_center.x()) > 0.5 * filter_size_map_min_ && ...) {
            point_no_need_downsample.emplace_back(point_world);
            return;
        }
        // 否则比较距离，更接近体素中心才加入
        bool need_add = true;
        float dist = common::calc_dist(point_world.getVector3fMap(), center);
        for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i++) {
            if (common::calc_dist(points_near[readd_i]..., center) < dist + 1e-6) {
                need_add = false; break;
            }
        }
        if (need_add) points_to_add.emplace_back(point_world);
    } else {
        points_to_add.emplace_back(point_world);
    }
});

ivox_->AddPoints(points_to_add);
ivox_->AddPoints(point_no_need_downsample);
```

思路与 FAST-LIO2 一致：维持地图的**每体素一代表点**密度，减少冗余，避免 iVox 无限膨胀。

---

## 4. iVox：增量稀疏体素 `include/ivox3d/`

iVox 是 Faster-LIO 的核心数据结构，由 3 个文件构成：

- `eigen_types.h`：`KeyType` 的哈希（`hash_vec<dim>`）。
- `ivox3d.h`：模板类 `IVox<dim, node_type, PointT>` 本体。
- `ivox3d_node.hpp`：两种体素节点 `IVoxNode`（线性数组）和 `IVoxNodePhc`（希尔伯特曲线）。
- `hilbert.hpp`：D. Moore 实现的希尔伯特曲线索引。

### 4.1 数据布局（核心）

```99:105:include/ivox3d/ivox3d.h
std::unordered_map<KeyType,
                   typename std::list<std::pair<KeyType, NodeType>>::iterator,
                   hash_vec<dim>>
    grids_map_;                                        // voxel hash map
std::list<std::pair<KeyType, NodeType>> grids_cache_;  // voxel cache
std::vector<KeyType> nearby_grids_;                    // nearbys
```

- `grids_cache_`：**双向链表**按使用顺序维护体素（最前为最近使用）。
- `grids_map_`：哈希表，`KeyType(int3)` → 链表迭代器。
- `nearby_grids_`：根据 `NearbyType`（CENTER / NEARBY6 / 18 / 26）预生成的相邻 voxel 偏移。

这就是一个典型的 **LRU 式空间哈希**，容量 `options_.capacity_`（默认 1e6）满时从链表尾部淘汰最旧体素。

### 4.2 插入 `AddPoints`

```257:281:include/ivox3d/ivox3d.h
std::for_each(std::execution::unseq, points_to_add.begin(), points_to_add.end(), [this](const auto& pt) {
    auto key = Pos2Grid(ToEigen<float, dim>(pt));

    auto iter = grids_map_.find(key);
    if (iter == grids_map_.end()) {
        // 新建体素，放到 LRU 头部
        grids_cache_.push_front({key, NodeType(center, options_.resolution_)});
        grids_map_.insert({key, grids_cache_.begin()});
        grids_cache_.front().second.InsertPoint(pt);

        if (grids_map_.size() >= options_.capacity_) {
            grids_map_.erase(grids_cache_.back().first);
            grids_cache_.pop_back();   // 淘汰最老体素
        }
    } else {
        // 已存在：插点并提升到 LRU 头部
        iter->second->second.InsertPoint(pt);
        grids_cache_.splice(grids_cache_.begin(), grids_cache_, iter->second);
        grids_map_[key] = grids_cache_.begin();
    }
});
```

### 4.3 KNN 查询 `GetClosestPoint`

```132:204:include/ivox3d/ivox3d.h
for (const KeyType& delta : nearby_grids_) {
    auto dkey = key + delta;
    auto iter = grids_map_.find(dkey);
    if (iter != grids_map_.end()) {
        iter->second->second.KNNPointByCondition(candidates, pt, max_num, max_range);
    }
}
// 部分排序，取前 K 个
std::nth_element(candidates.begin(), candidates.begin() + max_num - 1, candidates.end());
std::nth_element(candidates.begin(), candidates.begin(), candidates.end());
```

相比 `ikd-Tree`：
- 只查固定数量（7 / 19 / 27）的邻域体素，每个体素内部再线性找 K 近邻。
- 无需平衡树、无需递归，缓存友好；但对体素尺寸敏感（README 中也提醒）。

### 4.4 两种节点实现

- `IVoxNode`：简单 `std::vector<PointT>`，`KNNPointByCondition` 逐点算距离。
- `IVoxNodePhc`：把体素再细分成 `2^(3·order)` 个子立方体，按希尔伯特曲线编号，利用空间局部性和有序插入快速找最近点。开启需要编译时 `-DWITH_IVOX_NODE_TYPE_PHC=ON`。

---

## 5. IMU 处理 `include/imu_processing.hpp`

`ImuProcess` 同时负责三件事：**静止初始化、正向传播、反向去畸变**。

### 5.1 静止初始化 `IMUInit`

```113:163:include/imu_processing.hpp
for (const auto &imu : meas.imu_) {
    mean_acc_ += (cur_acc - mean_acc_) / N;
    mean_gyr_ += (cur_gyr - mean_gyr_) / N;
    cov_acc_ = cov_acc_ * (N - 1.0) / N + (cur_acc - mean_acc_).cwiseProduct(cur_acc - mean_acc_) * (N - 1.0) / (N * N);
    // ... 协方差递推
    N++;
}

state_ikfom init_state = kf_state.get_x();
init_state.grav = S2(-mean_acc_ / mean_acc_.norm() * common::G_m_s2);
init_state.bg = mean_gyr_;
init_state.offset_T_L_I = Lidar_T_wrt_IMU_;
init_state.offset_R_L_I = Lidar_R_wrt_IMU_;
kf_state.change_x(init_state);
```

- 前若干帧累积算 acc/gyro 均值和协方差。
- 重力方向取 `-mean_acc` 的单位向量乘以 9.81，即**假设前 20 帧处于静止**。
- 将 IMU-Lidar 外参也一并写入状态。

### 5.2 正向传播 `UndistortPcl` 的第一段

对 `v_imu` 中每一对相邻 IMU：
```215:234:include/imu_processing.hpp
in.acc = acc_avr;
in.gyro = angvel_avr;
Q_.block<3, 3>(0, 0).diagonal() = cov_gyr_;
Q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
Q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
Q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;
kf_state.predict(dt, Q_, in);

imu_state = kf_state.get_x();
IMUpose_.emplace_back(common::set_pose6d(offs_t, acc_s_last_, angvel_last_, imu_state.vel, imu_state.pos,
                                         imu_state.rot.toRotationMatrix()));
```

- `kf_state.predict` 由 IKFoM 实现，调用到 `use-ikfom.hpp` 中的 `get_f`、`df_dx`、`df_dw`。
- 每步传播后把 IMU 姿态存到 `IMUpose_`，给下面的去畸变用。

### 5.3 反向去畸变

```250:285:include/imu_processing.hpp
for (auto it_kp = IMUpose_.end() - 1; it_kp != IMUpose_.begin(); it_kp--) {
    for (; it_pcl->curvature / 1000.0 > head->offset_time; it_pcl--) {
        dt = it_pcl->curvature / 1000.0 - head->offset_time;
        M3D R_i = R_imu * Exp(angvel_avr, dt);
        V3D T_ei = pos_imu + vel_imu*dt + 0.5*acc_imu*dt*dt - imu_state.pos;
        V3D p_compensate =
            imu_state.offset_R_L_I.conjugate() *
            (imu_state.rot.conjugate() *
                (R_i * (imu_state.offset_R_L_I * P_i + imu_state.offset_T_L_I) + T_ei)
             - imu_state.offset_T_L_I);
        it_pcl->x = p_compensate(0); // ...
    }
}
```

其中 $P_i$ 是原 Lidar 系点，先变到 IMU 系，再应用 $R_i, T_{ei}$ 变到帧末 IMU 系，最后反投回 Lidar 系。变换方向与运动方向相反（把扫描过程中各点补偿到"帧末时刻的位姿"）。

---

## 6. 状态流形 `include/use-ikfom.hpp`

使用 MTK 的 `MTK_BUILD_MANIFOLD` 宏定义 iEKF 的几何对象：

```14:19:include/use-ikfom.hpp
MTK_BUILD_MANIFOLD(state_ikfom, ((vect3, pos))((SO3, rot))((SO3, offset_R_L_I))((vect3, offset_T_L_I))((vect3, vel))(
                                    (vect3, bg))((vect3, ba))((S2, grav)));
MTK_BUILD_MANIFOLD(input_ikfom, ((vect3, acc))((vect3, gyro)));
MTK_BUILD_MANIFOLD(process_noise_ikfom, ((vect3, ng))((vect3, na))((vect3, nbg))((vect3, nba)));
```

状态维度 24 / 误差维度 23（重力用 `S2`，2 维切空间）：

| 分量 | 含义 | 流形类型 |
|------|------|----------|
| `pos` | 世界系下 IMU 位置 | $\mathbb{R}^3$ |
| `rot` | 世界系下 IMU 姿态 | $SO(3)$ |
| `offset_R_L_I`, `offset_T_L_I` | Lidar → IMU 外参（在线估计） | $SO(3), \mathbb{R}^3$ |
| `vel` | 世界系速度 | $\mathbb{R}^3$ |
| `bg`, `ba` | 陀螺 / 加计零偏 | $\mathbb{R}^3$ |
| `grav` | 重力方向 | $S^2$ |

`get_f` 构造连续时间动力学 $\dot x = f(x, u)$：
```35:46:include/use-ikfom.hpp
res(i)   = s.vel[i];                                  // d pos / dt
res(i+3) = omega[i];                                  // d rot / dt (tangent)
res(i+12)= a_inertial[i] + s.grav[i];                 // d vel / dt
```

`df_dx / df_dw` 是雅可比解析式，交给 IKFoM 做一阶/RK 式离散化和协方差传播。

---

## 7. 点云预处理 `pointcloud_preprocess.{h,cc}`

核心职责：**把 Livox、Velodyne、Ouster、Hesai、RoboSense 等多种格式统一成 `pcl::PointXYZINormal`**，并给每个点塞一个"相对帧头时间"到 `curvature` 字段（单位 ms），供 `SyncPackages` 和 `UndistortPcl` 使用。

头文件里为每种厂家定义 EIGEN_ALIGN16 的 POD 结构并用 `POINT_CLOUD_REGISTER_POINT_STRUCT` 注册给 PCL：

```14:32:include/pointcloud_preprocess.h
namespace velodyne_ros {
struct EIGEN_ALIGN16 Point {
    PCL_ADD_POINT4D;
    float intensity;
    float time;
    std::uint16_t ring;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};
}
POINT_CLOUD_REGISTER_POINT_STRUCT(velodyne_ros::Point, ...)
```

实现文件的分发：

- `AviaHandler / LivoxHandler`：并行过滤 tag、blind 范围，`curvature = offset_time / 1e6` 转成 ms。
- `VelodyneHandler / HesaiHandler`：若厂商没给出 `time` 字段则根据点所在 ring 与扫描角速度 `omega_l` 估计偏移时间（`given_offset_time_ == false` 分支）。
- 所有 handler 都按 `point_filter_num_` 做稀疏采样（每 N 个点留 1 个）。

---

## 8. 工具层

### 8.1 `include/utils.h`：`Timer`

所有 `Timer::Evaluate([&]{...}, "Name")` 调用都会把耗时存进 `static std::map<string, TimerRecord>`，结束时 `Timer::PrintAll()` 或 `DumpIntoFile` 把各阶段耗时表输出到 log。`src/utils.cc` 只定义这个静态成员。

### 8.2 `include/common_lib.h`

- 统一类型别名：`V3D / V3F / M3D / M4D / VV4F` 等。
- `MeasureGroup`：一帧同步包 `{lidar_bag_time_, lidar_end_time_, lidar_, imu_}`。
- `esti_plane`：从 5 个点用 QR 分解拟合平面 $Ax + By + Cz + D = 0$，并用 `threshold` 剔除非平面。
- `calc_dist`、`set_pose6d` 等内联工具。

### 8.3 `include/options.{h,cc}`

拆分 `constexpr`（编译期）和 `extern`（可由 yaml 覆盖）两类参数：

```9:22:include/options.h
constexpr double INIT_TIME = 0.1;
constexpr double LASER_POINT_COV = 0.001;
constexpr int PUBFRAME_PERIOD = 20;
constexpr int NUM_MATCH_POINTS = 5;
constexpr int MIN_NUM_MATCH_POINTS = 3;

extern int   NUM_MAX_ITERATIONS;
extern float ESTI_PLANE_THRESHOLD;
extern bool  FLAG_EXIT;
```

### 8.4 `include/so3_math.h`

Rodrigues 指数/对数映射、反对称矩阵 `SKEW_SYM_MATRIX` 宏等，供 `use-ikfom.hpp` 和 `imu_processing.hpp` 使用。

---

## 9. 配置文件与雷达模型

`config/*.yaml` 统一结构：

```yaml
common:                 # 话题名、时间同步开关
preprocess:             # lidar_type / scan_line / blind / time_scale
mapping:                # IMU 协方差、外参 extrinsic_T / extrinsic_R、det_range、在线外参估计
publish:                # path / scan / body / effect / dense 发布开关
path_save_en:           # 是否保存轨迹
pcd_save:               # 是否保存 pcd、间隔
feature_extract_enable: # 是否做特征提取（Faster-LIO 默认 false，直接用全体点）
point_filter_num:       # 预处理稀疏采样因子
max_iteration:          # iEKF 迭代次数
filter_size_surf:       # scan 下采样体素
filter_size_map:        # 建图时体素距离判据
cube_side_length:       # 地图立方体边长（Faster-LIO 里不用于裁剪，但保留读取）
ivox_grid_resolution:   # iVox 分辨率
ivox_nearby_type:       # 0/6/18/26 邻域
esti_plane_threshold:   # esti_plane 的阈值
```

`lidar_type` 数字含义对应 `enum class LidarType { AVIA=1, VELO32, OUST64, HESAIxt32, ROBOSENSE, LIVOX }`。

---

## 10. 整体数据流总结

```text
                       ┌──────────────────────────────────────┐
 ROS / rosbag          │                                      │
 ┌──────────┐   IMU    │      ImuProcess (hpp)                │
 │ IMU msg  │────────▶ │  - IMUInit                           │
 └──────────┘          │  - UndistortPcl (forward predict +   │
                       │    backward de-skew)                 │
 ┌──────────┐  LiDAR   │                                      │
 │ PC msg   │────────┐ │      iEKF (IKFoM::esekf)             │
 └──────────┘        │ │  state = [pos,rot,R_LI,t_LI,v,bg,    │
                     │ │           ba,grav]                   │
                     │ └──────────────────────────────────────┘
                     ▼
          ┌────────────────────────┐
          │ PointCloudPreprocess   │  多厂家格式 -> PointXYZINormal
          │ (Avia/Velo/Oust/Hesai/ │  curvature = 相对帧头时间 (ms)
          │  RoboSense/Livox)      │
          └────────────┬───────────┘
                       │
                       ▼
        ┌──────────────────────────────┐
        │ LaserMapping::SyncPackages   │  把同一时间窗的 LiDAR+IMU 打包
        └──────────────┬───────────────┘
                       ▼
        ┌──────────────────────────────┐
        │ LaserMapping::Run            │
        │  1. IMU 前向 + 去畸变 (p_imu_)│
        │  2. VoxelGrid 下采样         │
        │  3. kf_.update_iterated_... ─┼──▶ ObsModel: 并行 iVox KNN + 点到面
        │  4. MapIncremental ─────────┼──▶ ivox_->AddPoints
        │  5. Publish / Save          │
        └──────────────────────────────┘
                       │
                       ▼
              ┌──────────────────┐
              │ iVox local map   │  LRU 哈希体素 + 邻域查询
              └──────────────────┘
```

---

## 11. 并行 & 性能要点

1. **`std::execution::par_unseq` / `unseq`** 在点云预处理、`ObsModel`、`MapIncremental`、`ivox_->AddPoints` 中广泛使用，底层靠 TBB 并行。
2. iVox 的 **LRU + 固定 19/27 邻域查询** 去除了树形结构的指针追逐，在数百万点的局部地图下依然 $O(1)$ 摊销。
3. 点到面残差的**两阶段**：先并行标记 `point_selected_surf_`，再串行压缩成 `corr_pts_/corr_norm_`，最后并行构造雅可比，避免并行里的竞态写入。
4. 点云一律用 `pcl::PointXYZINormal`，把 `curvature` 复用为"点到帧头相对时间"，省掉自定义字段。
5. 发布/保存可以逐项关闭（`scan_pub_en_`、`pcd_save_en_` 等），离线模式下只保存 trajectory 以便跑分。

---

## 12. 延伸阅读建议

- 若想修改/扩展本仓：
  - 新增雷达：在 `pointcloud_preprocess.{h,cc}` 加厂家 POD + handler，在 `LoadParams` / YAML 中加枚举值。
  - 换地图结构：实现满足 `AddPoints` / `GetClosestPoint` 接口的类即可替换 `ivox_`。
  - 调试数值：`PrintState` 可打印完整状态；`Timer::DumpIntoFile` 会把所有阶段耗时写成 CSV。
- 若想理解数学：
  - IKFoM 流形 iEKF：`include/IKFoM_toolkit/` 下的 `esekfom.hpp` 是入口。
  - 点到面 ICP 雅可比推导：对照 `ObsModel` 中 `A = crossmat * R_w^T * n`，与 FAST-LIO2 论文 Eq.(14)(15) 一致。

---

*文档基于当前仓库代码梳理，如代码后续有调整请据实更新。*
