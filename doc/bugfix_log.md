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

- 维护一个与主 EKF **完全独立**的轻量镜像状态 `FastOdomState`（pos / rot / vel / bg / ba / grav + 上一拍 IMU 缓存）。
- 每帧 LiDAR 更新完 iEKF 后，把主 EKF 的 `state_point_` 复制进镜像态，同时把 `last_imu_integrate_time_` 重置到 `lidar_end_time_`，并把 `has_prev_imu` 置为 false（bias 已变，旧缓存失效）。
- 每收一条 IMU，在镜像态上做**中点法**前向积分，并以 LiDAR anchor 的 EKF 协方差为
  基线按外推时间保守增大，立即发布 `/Odometry_imu`。
- 不广播高频 TF；填写位姿/世界系速度协方差，避免默认全零被下游误认为完美测量。

#### 中点积分细节

- 缓存上一拍已扣零偏的 `omega_prev` / `acc_body_prev`，本拍取与当前的算术平均 `omega_avg` / `acc_body_avg`。
- 用「半步姿态」`rot_mid = rot_k * Exp(omega_avg * dt/2)` 把 `acc_body_avg` 转到时间中点的世界系，再加 `grav` 得到 `acc_world_mid`。
- 速度先算新值；位置用 `0.5 * (vel_old + vel_new) * dt` 推进（与 `v*dt + 0.5*a*dt^2` 等价但数值更稳）。
- 姿态做整步更新 `rot_{k+1} = rot_k * Exp(omega_avg * dt)`。
- **退化兜底**：anchor 后第一条 IMU、或 `dt` 异常被丢弃后第一条 IMU，`has_prev_imu = false`，本帧自动退回 Forward Euler，仅 1 步过渡，无跳变；从下一条起恢复中点积分。

#### dt 异常的两类分开处理（飞行安全相关）

中点积分上线后审查发现：若把 `dt <= 0` 与 `dt > 0.1` 合并处理（都做「前移时钟 + 缓存失效」），在 IMU 时间戳出现回跳/重复（USB 抖动、驱动重排序）时会把 `last_imu_integrate_time_` 拉到一个**比上一条更早**的时间，从而使下一条正常 IMU 出现虚假的大 dt（甚至再次被 0.1s 阈值丢掉），表现为高频里程计**间歇性冻结**。

修复后语义：

- `dt <= 0`：完全丢弃当前条，**保留旧时钟**，等待时间戳追上。
- `dt > 0.1`：合理的大间隔（IMU 真丢包/暂停），前移时钟 + `has_prev_imu = false`，下一条走 Euler 兜底 1 步。

#### 持锁期间不做 publish IO

`IntegrateImuAndPublish` 由 `lock_guard` 改为 `unique_lock`，在更新完 `fast_state_` 后把 pos / rot / vel 拷贝到栈再 `unlock()`，最后调用 `PublishOdometryIMU(..., pos_snap, rot_snap, vel_snap)`。`PublishOdometryIMU` 形参也由「读取成员」改为「接受快照」。当前单线程 spin 不会真正并发，此改动是为防止未来切到 `AsyncSpinner` 时序列化/IO 阻塞 anchor 写。

---

## Part 3. 上游 Bug：`PublishOdometry` 协方差发布顺序与索引

**位置**：`src/laser_mapping.cc::PublishOdometry`

原版代码：

```cpp
SetPosestamp(odom_aft_mapped_.pose);
pub_odom_aft_mapped.publish(odom_aft_mapped_);   // ← 先发布
auto P = kf_.get_P();
for (int i = 0; i < 6; i++) {                    // ← 然后才填 covariance
    ...
    odom_aft_mapped_.pose.covariance[i * 6 + ...] = P(...);
}
```

ROS publisher 在 `publish()` 内同步序列化消息字节，所以每帧实际发出去的协方差是**上一帧**写入的。下游若依赖 `pose.covariance` 做融合判断，会拿到滞后 1 帧（≈ 50 ms）的协方差。

**修复**：

1. 把 publish 调用挪到协方差填完之后；
2. 按 IKFoM 的真实顺序 `position[0..2], rotation[3..5]` 复制前 6×6 块。

旧映射还把位置和姿态索引互换，使“位置协方差发散检测”实际检查到姿态块；现已同步修正
主 `/Odometry`、高频 `/Odometry_imu` 与 `CheckAndUpdateDivergence()`。

---

## Part 4. 发散检测（不含自动重启）

**动机**：LIO 在长走廊、纯白墙、剧烈遮挡或外参错误时可能解发散，给出"高自信但错"的位姿；下游 PX4 EKF2 一旦相信，飞机会撞墙。

**为什么不在 LIO 内部做自动重启**：

- 飞行中清空 iVox 地图 → LIO 需要数秒才能重建局部地图；
- EKF 重新初始化必须依赖**静止**的 IMU 样本，飞行中没有；
- 重启瞬间位置跳到 (0,0,0)，PX4 会触发 innovation reject，可能直接进 RTL/landing；
- 误判一次的代价远大于"不重启只静默"。

**正确分层**：LIO 只负责 *detect + 静默 / 警告*；真正的"重启"应由外层守护节点根据 PX4 `armed` 状态决定，**只在 disarmed + 地面**时通过 `rosnode kill` + 重启 launch 完成。

**实现摘要**：

| 项 | 说明 |
|---|---|
| 触发条件 | NaN/Inf；vel > `vel_max`；位置 1-sigma > `pos_cov_max`；有效点数连续 N 帧低于 `min_eff_pts` |
| 动作 `"warn"` (默认) | 仅 LOG ERROR，照常发布 `/Odometry` 与 `/Odometry_imu` |
| 动作 `"stop_pub"` | 发散后立刻停止发布两个里程计话题；fast_state_ 也不再 anchor。PX4 自己 IMU 推算回退 |
| sticky | `diverged_` 一旦置 true 永不自动清除，需重启节点。避免阈值边缘振荡 |
| 写入路径 | `Run()` 中 `kf_.get_x()` 之后调用 `CheckAndUpdateDivergence()` |
| 读取路径 | `PublishOdometry` 与 `IntegrateImuAndPublish` 入口短路 |

**新 YAML 段**（`mid360.yaml`，缺省值见代码 `LoadParams`）：

```yaml
divergence:
    enable: true
    action: "warn"           # "warn" | "stop_pub"
    vel_max: 30.0            # m/s
    pos_cov_max: 1.0         # m
    min_eff_pts: 50
    min_eff_consecutive: 10  # 帧
```

**调参建议**：
- 地面 / RoboMaster 场景：`vel_max` 调到 5~10 m/s 更敏感。
- 首次部署：`action: "warn"` + 录 rosbag 看 ERROR 日志会不会误报；确认后再切 `"stop_pub"`。
- `pos_cov_max` 是相对宽松的兜底（1m），主要捕获"EKF 自己已经怀疑"的发散；正常飞行 P 对角元远低于此。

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

## v1.2 安全加固（2026-04，发散保护回归与增强）

> 背景：v1.1 加入了"软发散自动恢复"，但相对 v1.0/原版存在**潜在保护弱化**——v1.0 任何发散均 sticky，v1.2 软发散可恢复，极端情况下可能在错位地图上"假恢复"。本次 v1.2 在不牺牲恢复能力的前提下加两道安全门，让"v1.2 保护强度 ≥ v1.0"可证明，同时**不引入推测性逻辑**（如 σ 增长率），保持代码量克制。

### 加固 1：软发散恢复需 ICP 残差校验（最关键）

**问题**：v1.1 仅靠 `effect_feat_num >= recover_eff_pts` 判定恢复。若飞机在软发散期漂到新区域，新观测可能在「冻结的旧地图」上产生大量错位 inlier，`effect_feat_num` 也会很高 → 误判恢复 → 发布错误位姿。

**修复**：恢复条件升级为「effect_feat_num 达标」**且**「ICP 残差均值 ≤ `recover_residual_max`（默认 5 cm）」。正常贴地飞行残差 1~3 cm，错位匹配残差通常 ≥ 10 cm，能可靠区分。残差直接读 `corr_pts_[i][3]`（ObsModel 已写入 point-to-plane 距离），零额外计算。

### 加固 2：软发散自动恢复总开关 `soft_recovery_en`

**保证**：用户可在 yaml 设 `divergence/soft_recovery_en: false` → 软发散触发即升级硬发散（sticky），行为**完全等同 v1.0**。这是 "v1.2 保护强度 ≥ v1.0" 的可证明退路：

| 模式 | 软发散行为 | 等价于 |
|---|---|---|
| `soft_recovery_en: false` | 触发即 sticky 硬发散 | v1.0（保守） |
| `soft_recovery_en: true`（默认） | 双门槛恢复 + 残差校验 + 超时升级 | v1.2 智能模式 |

**首飞 / 阈值未调好时强烈建议 `false`，确认 ICP 残差均值实测分布后再开 `true`。**

### 新增 yaml 参数（向后兼容，未提供则默认值生效）

```yaml
divergence:
    soft_recovery_en: true        # false 退化为 v1.0 行为
    recover_residual_max: 0.05    # m，ICP 残差均值上限（地图一致性安全门）
```

### 受影响代码

- `include/laser_mapping.h`：新增 `div_soft_recovery_en_`、`div_recover_residual_max_` 两个成员。
- `src/laser_mapping.cc`：
  - `LoadParams` / `LoadParamsFromYAML` 读取 2 个新参数。
  - `CheckAndUpdateDivergence` 增加 ICP 残差均值计算、双门槛恢复、`soft_recovery_en` 短路。
- `config/mid360.yaml`：补全 2 个新参数及详细中文注释。

### 行为等价性矩阵（**完全可证明**）

| 配置 | publish | anchor | MapIncremental | 等价于 |
|---|---|---|---|---|
| `enable: false` | 始终 | 始终 | 始终 | **原版**（CheckAndUpdate 提前 return） |
| `enable: true, action: warn` | 始终 | 始终 | 始终 | **原版**（仅多发散日志，所有 stop 分支需要 `kStopPub`） |
| `enable: true, action: stop_pub, soft_recovery_en: false` | 发散后停 | 同上 | 同上 | **v1.0**（任何触发即 sticky） |
| `enable: true, action: stop_pub, soft_recovery_en: true` | 发散后停，恢复后续 | 同上 | 软发散冻结 | v1.2 智能模式 |

后两档下，所有 v1.0 触发的硬条件（NaN / `vel_max` / `pos_cov_max`）均 sticky 不可恢复；新增的恢复路径必须同时穿过双门槛 + 残差校验 + 超时兜底。

> **设计取舍说明（2026-04 复审决议）**：
> 曾设计 σ 增长率检测（`pos_cov_grow_ratio`），后因「未实测验证 faster-lio EKF 的 σ 是否真的会暴涨」+「`pos_sigma_min_` 历史极小值有沉默式失效风险」而**主动删除**。坚持只保留有把握的检测路径，避免"看着唬人但抓不到的死代码"。

---

## No Effective Points 严格失效保护

### 触发机理

`No Effective Points` 不代表输入点云为空，而是当前扫描中的点全部在以下阶段被拒绝：

1. `no_neighbor`：iVox 中不足 3 个近邻；
2. `plane_fail`：近邻足够，但无法拟合可靠平面；
3. `residual_fail`：平面成立，但点面残差门限未通过。

此时 `ekfom_data.valid=false`，本帧没有 LiDAR 校正，状态仅靠 IMU 预测。若继续按漂移状态
写入地图，容易形成「匹配失败 → IMU 漂移 → 地图污染 → 更难匹配」的正反馈。

代码现在为每个点记录独立失败原因，再在并行循环结束后顺序汇总。低有效点帧会输出：

```text
[lidar-match] total=1200 effective=0 no_neighbor=1050 plane_fail=100 residual_fail=50 (No Effective Points)
```

控制逻辑直接读取 `effect_feat_num_`，不会解析日志字符串。

### 严格模式参数

```yaml
divergence:
    fail_stop_en: false
    startup_grace_sec: 3.0
    no_effective_consecutive: 3
```

- `fail_stop_en=false`：保留现有 v1.2 行为，兼容原配置。
- `fail_stop_en=true`：启用严格失效模式；触发后永久停发 `/Odometry` 和 `/Odometry_imu`，
  永久冻结地图并跳过高频 anchor，不考虑 `action` 或 `soft_recovery_en`，只有重启节点可清除。
- `startup_grace_sec=3.0`：从第一帧地图建立开始计时。宽限期内零有效点不触发永久停发，
  但对应坏帧仍禁止写入 iVox。NaN、Inf、超速和协方差异常不受宽限期保护。
- `no_effective_consecutive=3`：宽限期后连续 3 个 LiDAR 帧零有效点即永久关断；
  中间出现非零有效点会清零该计数。
- 若尚有少量有效点但持续低于 `min_eff_pts`，仍使用 `min_eff_consecutive` 慢触发；
  严格模式下该触发同样直接永久关断，不进入自动恢复。

### 输出与地图的一致关断

`ShouldStopOutput()` 统一控制主里程计、高频里程计和高频 anchor；地图保护使用同一关断结果。
严格模式下，单帧零有效点会立即禁止本帧 `MapIncremental()`，达到连续阈值后则永久冻图。
节点不会主动退出，避免 launch 在飞行中自动重启并重新初始化；对下游表现为定位源永久超时。

### 回退方式

将 `fail_stop_en` 设为 `false` 即完全回到原 v1.2 软/硬发散状态机；将
`divergence/enable` 设为 `false` 则关闭全部 APEX 发散保护。

---

## 机载验收路径

1. `rostopic hz /Odometry` 应 ≈ 20 Hz（未变）。
2. `rostopic hz /Odometry_imu` 应 ≈ 200 Hz。
3. `rostopic echo /tf` 仍只有一个 20 Hz 的 `camera_init → body` 变换。
4. 打印 `ivox_->NumValidGrids()`（现已常态输出到 `[mapping]` 日志行），长时飞行后应在 `ivox_capacity` 附近稳定，不再线性上升。
5. 断开 LiDAR 超过 `odom_imu_max_anchor_age` 后，`/Odometry_imu` 必须停止；只有健康 LiDAR
   匹配重新完成后才恢复 anchor。
6. 注入空点云、空 IMU 同步包、NaN/Inf、IMU/LiDAR 时间回跳，确认旧点云不会复用，
   且时间回跳会永久停发直至节点重启。

---

## v1.3 飞行安全阻断项修复

### 地图与同步

- `IVox::AddPoints()` 改为顺序写入，消除 `unseq` 同时修改哈希表、LRU 链表和 voxel
  点容器的未定义行为。`ObsModel` 查询仍保留并行纯读。
- LiDAR 点云队列与时间队列必须等长；时间回跳或队列错位被视为 sticky 传感器时间故障，
  节点不自动重置 EKF，而是永久停发等待 disarmed 后外层重启。
- `SyncPackages()` 只有在当前扫描确实收集到 IMU 时才提交；`ImuProcess::Process()` 和
  `Run()` 均会先清空输出，彻底阻止上一帧点云复用。

### 高频里程计失效边界

- 新增 `publish/odom_imu_max_anchor_age`。超过最后一次健康 LiDAR iEKF 更新后立即停发
  `/Odometry_imu`，不再无限纯 IMU 外推。
- 空点云、少于 5 个降采样点、零有效点和持续低有效点进入同一严格失效计数；
  早退帧不得 anchor、入图或发布旧状态。
- 高频位姿/速度协方差从主 EKF anchor 快照，并随纯 IMU 外推时间保守增长。
- 为兼容现有 `vins_to_mavros`，`/Odometry_imu.twist.linear` 继续表示**世界系速度**。
  这不是 `nav_msgs/Odometry` 的标准 child-frame twist 语义；配置必须显式写
  `odom_imu_velocity_frame: "world"`，转发节点必须按世界系处理，禁止直接接通用融合器。

### 初始化、输入与资源

- IMU 初始化改为连续静止窗口，必须同时满足样本数、持续时间、陀螺均值/标准差和
  加速度标准差/模长；移动窗口会被拒绝并重新计时。由于纯 IMU 无法区分重力与恒定
  线加速度，MID360 机载配置还要求 `/faster_lio/imu_init_stationary` 外部确认：
  飞控桥只能在 `disarmed && landed` 时发布 `std_msgs/Bool=true`，其他状态发布 false。
  没有确认时 LIO 保持未初始化且不发布。
- 所有 IMU 和雷达入口过滤 NaN/Inf；Velodyne/Hesai 补齐空帧与 ring 越界保护。
- 参数错误不再静默修正或退回 `warn`；外参维度/旋转矩阵、滤波尺寸、队列、发散阈值等
  任一非法时 `InitROS()` 失败，在线节点以非零状态退出。
- ROS 与内部传感器队列均有界，过载时丢旧保新并失效高频 anchor。
- 机载配置关闭 PCD、路径和调试点云，启用 `stop_pub + fail_stop` 并关闭自动软恢复。
- 修正主/高频里程计及发散检测的 IKFoM 协方差索引：状态顺序为
  `position[0..2], rotation[3..5], velocity[12..14]`；头文件实现补 `inline`，避免多翻译
  单元链接时的 ODR/multiple-definition 风险。

地面手动验证可在确认飞机完全静止且未解锁后临时执行：

```bash
rostopic pub -r 10 /faster_lio/imu_init_stationary std_msgs/Bool "data: true"
```

正式机载不能使用永久 `true` 发布器，必须由飞控状态桥动态生成。

### 回滚说明

这些改动属于安全不变量，不建议整体回滚。若只需关闭高频输出，可设置
`publish/odom_imu_pub_en: false`；这不会关闭时间轴、输入有限性、iVox 顺序写和参数校验。

---

## 高频里程计调度与实时性加固

飞行日志中 `/Odometry_imu` 的延迟基线约为 2–8 ms，但会周期性尖峰到 30–50 ms。根因是
原在线循环用同一线程依次执行 `ros::spinOnce()` 和 LiDAR `Run()`：IEKF、近邻搜索及增量
建图运行期间，200 Hz IMU 回调无法执行，结束后才集中处理带旧时间戳的积压消息。

本轮改动：

- IMU subscriber 使用独立 `ros::CallbackQueue` 和单线程 `ros::AsyncSpinner`；LiDAR、外部静止
  确认和 `kf_/iVox` 仍由原主线程串行处理。
- 专用 IMU 线程不再读取会被主线程修改的 `ImuProcess`；加速度比例在每次健康 LiDAR anchor
  时写入受 `fast_state_mtx_` 保护的快照。
- LiDAR IEKF 计算期间 IMU 线程可继续实时外推和发布；新 anchor 到来时按
  `buffer -> output -> fast_state` 固定锁顺序回到扫描末时刻，并重放缓冲区中的未来 IMU，
  避免并发版直接回拨状态而漏积分已经发布过的样本。每次 anchor/失效同时递增状态代次，
  最终发布门会丢弃重锚前生成但延后到达的旧快照。
- 发散标志与软件时间差改为原子变量；IMU 时间回跳线程不再并发清理主线程正在使用的
  `measures_`。
- 新增统一输出门，严格串行化时间故障/发散停发状态切换与最终里程计发布、路径/点云发布、
  地图写入，消除“检查通过后、实际操作前”故障状态改变的并发窗口。
- `/Odometry_imu` publisher 队列由 20 降为 2，过载时丢旧保新，避免制造约 100 ms 的
  ROS 发送积压；IMU ROS 入口队列限制为 50。
- 每帧 mapping INFO 日志改为每 10 帧一次；Timer 使用单调时钟并最多保留 4096 个原始样本，
  同时继续累计全程平均值，防止长航时 vector 无界扩容。
- 删除没有控制作用、且多线程后会形成共享写入的 `publish_count_`。
- `Finish()` 和析构函数都先停止 IMU spinner，避免退出保存阶段继续发布或访问已销毁状态。

实机验收重点：

1. `rostopic hz /Odometry_imu` 应稳定接近 IMU 输入频率，不再每个 LiDAR 帧周期出现空洞；
2. 记录 `ros::Time::now() - msg.header.stamp` 的 P99/最大值，并与改动前同航线比较；
3. PX4 `Visual Odometry Latency` 的 30–50 ms 周期尖峰应显著减少；
4. 若仍有尖峰，继续检查 MAVROS/MAVLink 调度、CPU 降频及网卡 IRQ，而不是改写测量时间戳。

---

## 仍需关注的非阻断问题

- `LoadParamsFromYAML` 中 `cube_side_length` 用 `int` 读、`gyr_cov/acc_cov/*` 用 `float` 读，与 `LoadParams` 的 `double` 不一致。**机载走 ROS 在线模式（`LoadParams` 路径）不会触发。**
- `UndistortPcl` 结尾处 `dt = note * (pcl_end_time - imu_end_time)` 的负 `note` 分支，在 IMU 频率足够高时偏差 < 一个 IMU 周期，对 MID360 200 Hz IMU 可忽略。

上述项目不属于本轮阻断/高风险范围，仍需在 Linux ROS 实机构建与故障注入后再决定是否调整。
