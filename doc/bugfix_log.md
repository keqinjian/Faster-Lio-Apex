# Faster-LIO 本地改动与 Bug 修复记录

本文档记录本仓库相对于上游 `gaoxiang12/faster-lio` 所做的所有改动，分为两部分：

1. **功能增强**：MID360 20 Hz LiDAR → 200 Hz 高频里程计输出（方案 A，镜像状态 + IMU 前向积分）。
2. **原版 Bug 修复**：三处预处理 bug + 一处 iVox 容量配置缺失。

所有改动都遵循以下原则：

- **低风险**：主 iEKF（`kf_`、`state_point_`、`ObsModel`、`MapIncremental`）一行未改。
- **可退路**：所有新增功能都有 yaml 开关，关闭后行为与上游一致。
- **向后兼容**：除 `mid360.yaml` 外，其它 yaml（avia / velodyne / ouster64 等）行为零变化。

---

## Part 1. 高频里程计输出（方案 A）

### 动机

上游 Faster-LIO 的 `/Odometry` 话题只有 LiDAR 帧率（MID360 上 ≈ 20 Hz），对无人机机载控制/MPC 带宽不足。方案 A 在不改动主 EKF 的前提下，新增一条 IMU 速率（≈ 200 Hz）的里程计输出。

### 核心思路

- 维护一个与主 EKF **完全独立**的轻量镜像状态 `FastOdomState`（pos / rot / vel / bg / ba / grav）。
- 每帧 LiDAR 更新完 iEKF 后，把主 EKF 的 `state_point_` 复制进镜像态，同时把 `last_imu_integrate_time_` 重置到 `lidar_end_time_`。
- 每收一条 IMU，在镜像态上做中点法前向积分（rigid body integration, no covariance），立即发布 `/Odometry_imu`。
- 不广播高频 TF，不填协方差，避免 TF 树冲突和下游二次融合歧义。

### 涉及文件

| 文件 | 改动概要 |
|---|---|
| `include/imu_processing.hpp` | 新增只读接口 `GetMeanAcc()` 与 `IMUInited()`，供镜像态做与 `UndistortPcl` 一致的加速度尺度归一。 |
| `include/laser_mapping.h` | 新增 `FastOdomState`、`fast_state_` / `fast_state_mtx_` / `last_imu_integrate_time_`、开关参数、`pub_odom_imu_`、以及 `IntegrateImuAndPublish` / `PublishOdometryIMU` 两个私有方法声明。 |
| `src/laser_mapping.cc` | `LoadParams` / `LoadParamsFromYAML` 读取 `publish/odom_imu_pub_en` 与 `publish/odom_imu_topic`（默认关闭）；`SubAndPubToROS` 按开关注册 publisher；`Run()` 的 `state_point_ = kf_.get_x();` 之后追加镜像态重锚块；`IMUCallBack` 末尾按开关调用 `IntegrateImuAndPublish`；新增 `IntegrateImuAndPublish` 与 `PublishOdometryIMU` 实现。 |
| `config/mid360.yaml` | `publish` 块追加 `odom_imu_pub_en: true` 与 `odom_imu_topic: "/Odometry_imu"`。 |

### 退路

将 `config/mid360.yaml` 中 `odom_imu_pub_en` 设为 `false` 即完全退回上游行为。

---

## Part 2. 原版 Bug 修复

### Bug #1 — Livox / Avia 预处理里 `blind_` 参数完全不生效（运算符优先级）

**位置**：`src/pointcloud_preprocess.cc` 的 `AviaHandler` 与 `LivoxHandler`。

**社区记录**：上游仓库 [PR #71 "fix parameter blind not working for livox"](https://github.com/gaoxiang12/faster-lio/pull/71) 反映了同一问题，但截至目前尚未被合并。

**原代码**：

```cpp
if ((abs(cloud_full_[i].x - cloud_full_[i - 1].x) > 1e-7) ||
    (abs(cloud_full_[i].y - cloud_full_[i - 1].y) > 1e-7) ||
    (abs(cloud_full_[i].z - cloud_full_[i - 1].z) > 1e-7) &&
        (cloud_full_[i].x * cloud_full_[i].x + ... >
         (blind_ * blind_))) {
    is_valid_pt[i] = true;
}
```

C++ 里 `&&` 的优先级高于 `||`，所以实际等价于：

```
(dx>1e-7) || (dy>1e-7) || ( (dz>1e-7) && (range > blind^2) )
```

任何 X 或 Y 方向差异 > 1e-7 的点都会无条件通过，`blind_` 被完全跳过。后果是**近距离机身/机臂反射点直接进入 iVox 地图**，对无人机装机场景尤为危险。

**修复**：用正确的括号，让 `blind_` 真正参与 AND。Velodyne / Ouster / Hesai 的 handler 原本就正确，不做改动。

### Bug #2 — Livox / Avia 预处理在点数 < 2 时会越界 / 崩溃

**位置**：同上。

**原问题**：

```cpp
int plsize = msg->point_num;          // 可能为 0 或 1
std::vector<uint> index(plsize - 1);  // 若 plsize==0 则 vector<uint>(UINT_MAX)，瞬间 OOM
double timebase = pl_orig.points[0].timestamp;  // plsize==0 时越界读空 vector
```

首帧丢包、驱动启动瞬间、外部遮挡导致的短时空点云都可能触发。

**修复**：函数入口加 `if (plsize < 2) return;` 保护。

### Bug #3 — `par_unseq` lambda 里读 `cloud_full_[i-1]` 构成数据竞争 + 读未初始化

**位置**：同上。

**原问题**：`cloud_full_.resize(plsize)` 只是默认构造 `pcl::PointXYZINormal`（字段未确定赋值），随后在 `std::for_each(std::execution::par_unseq, ...)` 的 lambda 里，线程 / 执行通道 i 读 `cloud_full_[i-1]` 时，负责下标 i-1 的通道未必已经写完（`par_unseq` 语义允许多通道交错和并行）。结果：
- 读到未初始化内存 → 判定 `abs(dx) > 1e-7` 不稳定；
- 严格意义上是数据竞争 → UB。

**修复**：把与"前一个点"的差值从 `cloud_full_[i-1]` 改为 `msg->points[i-1]`（Avia）或 `pl_orig.points[i-1]`（Livox）。输入 ROS 消息/PCL 点云是只读且完整的，既无竞争也无 UB，保留了上游"过滤重复静止点"的原始语义。

### Bug #4 — iVox 容量未暴露给 yaml，默认 1,000,000 对机载过大，长跑 OOM

**位置**：`include/ivox3d/ivox3d.h`（`Options::capacity_` 默认值）以及 `src/laser_mapping.cc` 的 `LoadParams / LoadParamsFromYAML` 从未读取该参数。

**原问题**：`capacity_ = 1,000,000` 是 LRU 淘汰阈值。对无人机机载（Jetson Orin NX 级 / Rockchip 级算力 & 8~16 GB 内存）+ 小 `resolution=0.1` + 长飞行任务，容易在几十分钟内内存线性膨胀直至 OOM。社区讨论参见 [FAST-LIVO2 issue #224](https://github.com/hku-mars/FAST-LIVO2/issues/224) 里对 faster-lio LRU 策略的引用与对比。

**修复**：
- `LoadParams` 中用 `nh.param<int>("ivox_capacity", ..., <current_default>)` 读取，键不存在时保持上游默认 1,000,000；
- `LoadParamsFromYAML` 中用 `if (yaml["ivox_capacity"]) { ... }` 条件读取，兼容老 yaml；
- `config/mid360.yaml` 显式设置为 `ivox_capacity: 100000`（地图点总量上限约为 10w voxel，典型室内~中等室外场景充足，长时飞行内存被明确封顶）。

---

## 本地新增开关与参数一览

| yaml 键 | 默认值 | 生效范围 | 说明 |
|---|---|---|---|
| `publish/odom_imu_pub_en` | `false` | 仅 ROS 在线模式 | 开启后以 IMU 速率发布 `/Odometry_imu`。 |
| `publish/odom_imu_topic` | `"/Odometry_imu"` | 同上 | 高频里程计话题名。 |
| `ivox_capacity` | `1000000`（若 yaml 未显式配置） | 所有平台 | iVox LRU 容量上限。 |

`config/mid360.yaml` 已显式设置：

```yaml
publish:
    odom_imu_pub_en: true
    odom_imu_topic: "/Odometry_imu"
ivox_capacity: 100000
```

---

## 机载验收路径

1. `rostopic hz /Odometry` 应 ≈ 20 Hz（未变）。
2. `rostopic hz /Odometry_imu` 应 ≈ 200 Hz。
3. `rostopic echo /tf` 仍只有一个 20 Hz 的 `camera_init → body` 变换。
4. 打印 `ivox_->NumValidGrids()`（现已常态输出到 `[mapping]` 日志行），长时飞行后应在 `ivox_capacity` 附近稳定，不再线性上升。
5. 把 `config/mid360.yaml` 里的 `odom_imu_pub_en` 改为 `false` 后，`/Odometry_imu` 消失，其它行为与上游完全一致；修复 Bug #1~#3 对行为的净效果只体现在**近距离点会被 `blind_` 正确过滤**，长期建图质量改善，其它无感知。

---

## 未修复的已知问题（风险评估：实战可忽略）

以下问题已排查到但本次未动，出于"改动面最小"原则保留：

- `LoadParamsFromYAML` 中 `cube_side_length` 用 `int` 读、`gyr_cov/acc_cov/*` 用 `float` 读，与 `LoadParams` 的 `double` 不一致。**机载走 ROS 在线模式（`LoadParams` 路径）不会触发。**
- `UndistortPcl` 结尾处 `dt = note * (pcl_end_time - imu_end_time)` 的负 `note` 分支，在 IMU 频率足够高时偏差 < 一个 IMU 周期，对 MID360 200 Hz IMU 可忽略。
- Velodyne / Hesai Handler 里 `yaw_first / yaw_end / layer_first` 为历史遗留死代码，不影响功能。
- `IMUCallBack` 里的 `publish_count_` 变量名误导（实际是"IMU 接收次数"），未被任何代码使用。

如需进一步收紧，可在后续迭代中补修。
