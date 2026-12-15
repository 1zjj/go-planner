# `/home/roy/go_planner` 核心架构与关键实现总结

- **文档版本**：2026-12-13（基于当前 `/home/roy/go_planner` 最新已验证基线：196/196 C++ GTest + 6/6 Python 单测通过，零仿真真值订阅，严格保持 3 cm 硬净空红线）
- **适用平台**：Go2W 轮足底盘 + Piper 6-DOF 机械臂 + `long_rod_1500`（`0.045 × 1.50 × 0.045 m`, `1.2 kg`）异构件，传感器完全依赖 FAST-LIO2（Livox Mid-360S）。

---

## 1. 系统整体架构与数据流

### 1.1 多速率异步分层架构

```mermaid
flowchart LR
  S["Mid-360S / FAST-LIO2<br/>10 Hz 点云 + 100 Hz /lio/odom"] --> P["感知与 GPU 3D 环形地图<br/>200×200×80 @ 5 cm (10 Hz)"]
  S --> D["动态障碍聚类 + CV-KF<br/>go_planner_dynamic_tracker (10 Hz)"]
  P -- "40 KB 2D 投影快照" --> G["后台全局 2.5D 记忆图 + A*<br/>500×500 @ 10 cm (7 Hz 独立线程)"]
  P -- "L1 GPU 显存零拷贝视图" --> M["9-DOF Spline-DIAL-MPPI<br/>K=512, H=25 / 3.20 s (30 Hz)"]
  D --> M
  G -- "安全前瞻子目标 + w_ahead" --> M
  M -- "/planning/candidates/clearance_checked" --> H["50 Hz 原始点云安全护盾<br/>safety_shield_node (20 ms)"]
  S -- "最新原始点云" --> H
  H -- "/cmd_vel + /piper_trajectory_controller/command" --> B["执行桥接 / 仿真<br/>go2w_move_bridge → go2w_kinematic_sim"]
```

### 1.2 核心 ROS 节点、话题与频率契约

| ROS 节点 | 源码入口 | 订阅话题（类型） | 发布话题（类型） | 频率 |
|---|---|---|---|---:|
| `/mid360_style_sensor` | [mid360_sim.py](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/mid360_sim.py) | `/sim/ground_truth/odom` (`Odometry`), `/sim/test_obstacle` (`Marker`) | `/livox/lidar` (`CustomMsg`), `/livox/imu` (`Imu`), `/planning/dynamic_event_active` (`Bool`) | LiDAR 10 Hz<br>IMU 100 Hz |
| `/fastlio_mapping` | `third_party/FAST_LIO` | `/livox/lidar`, `/livox/imu` | `/fastlio/odometry`, `/fastlio/cloud_registered`, `/tf` | 10 Hz |
| `/fastlio_world_bridge` | [fastlio_world_bridge.py](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/fastlio_world_bridge.py) | `/fastlio/odometry`, `/fastlio/cloud_registered`, `/livox/imu` | `/lio/odom` (`Odometry`), `/lio/lidar_pose` (`PoseStamped`), `/cloud_registered` (`PointCloud2`), `/tf` (`world→base`) | Odom 100 Hz<br>Cloud 10 Hz |
| `/go_planner_dynamic_tracker` | [dynamic_tracker_node.cpp](file:///home/roy/go_planner/src/go_planner_perception/src/dynamic_tracker_node.cpp) | `/cloud_registered`, `/lio/odom` | `/planning/dynamic_obstacles` (`DynamicObstacleArray`) | 10 Hz |
| `/whole_body_planner_node` | [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp) | `/cloud_registered`, `/lio/lidar_pose`, `/lio/odom`, `/joint_states`, `/planning/goal_3d`, `/planning/dynamic_obstacles`, `/planning/FORCE_REPLAN` | `/planning/candidates/clearance_checked` (`WholeBodyTraj`), `/planning/candidates/unverified`, `/planning/state` (`PlannerState`), `/planning/markers` (`MarkerArray`) | MPPI **30 Hz**<br>A* **7 Hz** |
| `/go_planner_safety_shield` | [safety_shield_node.cpp](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp) | `/cloud_registered`, `/lio/odom`, `/joint_states`, `/planning/candidates/clearance_checked`, `/planning/goal_3d` | `/cmd_vel` (`Twist`), `/piper_trajectory_controller/command` (`JointTrajectory`), `/planning/FORCE_REPLAN` (`Bool`), `/planning/control/shield_state` (`String`) | **50 Hz** |
| `/go2w_move_bridge` | [go2w_move_bridge.py](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_move_bridge.py) | `/cmd_vel` (`Twist`) | `/go2w/move_command` (`Twist`) | 50 Hz |
| `/go2w_kinematic_sim` | [go2w_kinematic_sim.py](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_kinematic_sim.py) | `/go2w/move_command`, `/piper_trajectory_controller/command` | `/sim/ground_truth/odom`, `/joint_states` (`JointState`) | 100 Hz |
| `/go2w_piper_state_publisher` | `robot_state_publisher` | `/joint_states` | `/tf`, `/tf_static` | 100 Hz |

### 1.3 TF 树结构
- **动态 TF（`/tf`）**：`world → base`（由 `/fastlio_world_bridge` 发布），以及 `base → {FL,FR,RL,RR}_{hip,thigh,calf,foot}`、`piper_base_link → piper_link1..6`（由 `robot_state_publisher` 消费 `/joint_states` 发布）。
- **静态 TF（`/tf_static`）**：`base → imu / radar / Head_upper / livox_support_link → livox_head_adapter_link → lidar_link`、`base → piper_bracket_link → piper_base_link`、`{FL,FR,RL,RR}_calf → calflower / foot_motor`。
- **零真值红线**：`/whole_body_planner_node`、`/go_planner_safety_shield`、`/go_planner_dynamic_tracker` 均**严禁订阅任何 `/sim/*` 话题**。

---

## 2. 感知与 2.5D / 3D 地图模块

### 2.1 GPU 3D 环形地图与 ESDF（[gpu_circular_map.cu](file:///home/roy/go_planner/src/go_planner_perception/src/gpu_circular_map.cu)）
- **窗口尺寸与分辨率**：`kNx = 200, kNy = 200, kNz = 80 @ 0.05 m`（`10 m × 10 m × 4 m`；[unverified_candidate_node.cpp:L161](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L161)）。Z 轴底部锚定于 `odom.z - 0.90 m`，相对脚底覆盖 `[-0.50 m, +3.50 m]`（满足 8 级下楼与 1.82 m 竖杆顶余量）。
- **零拷贝与动态残影根治**：
  - `cloudCallback()` 在入图前将活跃动态障碍外推至 `cloud->header.stamp`，对落入外扩 `0.08 m` 动态包围盒（且 `z > ground + 0.12 m`）的回波标记 `dynamic_return = true`（允许 `carve_rays_kernel` 雕刻终点前自由空间，禁止 `hit_rays_kernel` 写入静态占据），并调用 `clear_dynamic_boxes()` 衰减历史动态残影；
  - `extend_fov_clipped_columns(fov_min_z, fov_max_z)` 将受 Mid-360S 前倾视场截断的墙体柱向上延伸至 `ground + 2.05 m`（[unverified_candidate_node.cpp:L571-L573](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L571-L573)），防止 1.82 m 竖杆越过截断墙顶；
  - MPPI 直接零拷贝借用持久化显存指针 `device_observed / device_esdf_cm / device_self_mask / device_support_*`，正常帧零 3D D2H 拷贝（实测全图 ESDF `< 3.5 ms`）。
- **GPU 2D 高度带投影（`project_2d_layer_kernel`，[gpu_circular_map.cu:L231-L263](file:///home/roy/go_planner/src/go_planner_perception/src/gpu_circular_map.cu#L231-L263)）**：
  - 按每格 `ground = support_valid ? support_z : fallback_ground_z` 扫描 `[ground + z_floor_margin, ground + 0.80 m]` 仅输出 `40 KB` 的 `observed_2d / occupied_2d` 供后台 7 Hz A* 消费；
  - `z_floor_margin` 在 `near_stair == 1` 时为 `0.16f`，非楼梯区已提升至 **`0.08f`**（L245，越过 `0.06 m` 单级台阶踢面而仍完整保留真实墙体与低矮障碍）。

### 2.2 2.5D 支撑高程层与地形状态机
- **支撑层（[elevation_stair_layer.cuh](file:///home/roy/go_planner/src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh)）**：
  - `cloudCallback`（[unverified_candidate_node.cpp:L546-L556](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L546-L556)）采集 `z ∈ [ground - 0.12, ground + 0.70] m` 的最低点入 `ElevationStairLayer::observe()`（已放宽至 `+0.70 m` 以覆盖完整 8 级 `+0.48 m` 上楼梯与二楼平台边缘），并对新高度变化要求连续 2 帧确认（`±0.03 m`）；脚底通过 `seedDualCylinderFootprint()` 仅补齐当前支撑面（永不伪造 3D free）。
  - `deriveTerrainSupport()`（[unverified_candidate_node.cpp:L1469-L1603](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1469-L1603)）结合 `compute_wall_above_2d`（检查 `[gz+0.22, gz+0.42]`）检测满足 `tread <= 0.03 m && rise ∈ [0.04, 0.18] m` 的台阶栅格，当 `1.5 m` 内连续台阶格 `>= 25` 且高差 `>= 0.10 m` 时标记 `local_continuous_stairs`，并在 `±0.20 m` 窗口做局部平面拟合输出平滑 `support_z / roll / pitch`。
- **地形迟滞状态机（[terrain_fsm.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/terrain_fsm.hpp)）**：
  - `FLAT → STAIR`：`continuous_stairs && |slope| > 12° (0.209 rad)` 持续 `0.2 s`；
  - `STAIR → FLAT`：`!continuous_stairs && |slope| < 6° (0.105 rad)` 持续 `0.4 s`。

### 2.3 持久化全局 2.5D 记忆图与居中 A*（[global_2p5d_map.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp)）
- **规格与线程归属**：`500 × 500 @ 0.10 m`（`50 m × 50 m`），为 `astarLoop()` 后台 7 Hz 线程私有对象（零 `map_mutex_` 竞争），预分配全部搜索与 EDT 缓冲（零动态内存分配）。
- **核心参数（`Config`, L39-L49）**：
  - `hard_clearance_m = 0.30 m`、`soft_clearance_m = 0.65 m`、`centering_weight = 2.5`；
  - `unknown_cost_multiplier = 6.5`（抑制未知区绕行穿墙）；
  - `max_step_m = 0.18 m`、`max_slope_rad = 0.45 rad`。
- **关键机制**：
  - `fuseLocalGrid()`（L106-L189）：增量融合 `40 KB` 2D 投影与支撑层并刷新局部 Felzenszwalb-Huttenlocher 2D EDT；当栅格确认为 `stair_` 或具备有效 `support_valid` 且局部无墙（`!any_occ`）时自动清除历史误写 `occupied_`；
  - `plan()`（L385-L574）：8 邻域斜向护角检查；当相邻两格中至少有一格为 `stair_` 时仅校验硬高差 `dz <= 0.18 m`（L500-L505），豁免 `0.10 m` 栅格上 `0.06 m` 台阶达 `0.54 rad > 0.45 rad` 的格间坡度硬拒；对 `5.0 s` 连续重规划窗口内上一帧有效路径周边 `0.30 m` 施加 `0.88×` 滞回折扣，**且严格限制仅对已观测栅格（`observed_ != 0`）生效**（L514-L516）；
  - `extractSafeLookahead()`（L580-L820）：单调索引窗口 `[last_idx, last_idx+25]`、曲率自适应前瞻上限 `0.80~1.40 m`、`40° (0.70 rad)` 拐角截断（保底 `>= 0.55 m`）、`isSegmentClear()` `0.05 m` 步进视线/净空（窄道 `0.20 m` / 常规 `0.28 m`）/ Tabu / 非楼梯 `0.16 m` 高差校验、`0.12 m` 空间滞回，并前扫 `0~2.0 m` 走廊最小净宽 `w_ahead_m`。

---

## 3. 30 Hz 全身 MPPI 局部规划（[spline_dial_mppi.cuh](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh) / [spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu)）

| 维度 / 机制 | 当前实现与默认参数 | 代码位置 |
|---|---|---|
| **控制与样条参数化** | 9-DOF 控制空间 `[vx, vy, wz, dq1..dq6]`，5 个 B 样条控制点（`kControlDim=9, kSplineKnots=5`）；轮足非完整约束 `max_vy = 0.0, control_noise[1] = 0.0, w_vy = 10.0` | `spline_dial_mppi.cuh:L8-L10, L73-L74, L101` |
| **采样与非均匀视界** | 闭环 `K = 512, iterations = 3`（每轮单次 `rollout_kernel`，共 3 次），`H = 25` 步；运行时开启 `use_nonuniform_dt = true`（前 10 步 `0.08 s` + 后 15 步 `0.16 s` = **`3.20 s`** 视界）；实测 RTX 4090 Laptop P50 `2.0–3.5 ms` | `spline_dial_mppi.cuh:L70`; `unverified_candidate_node.cpp:L115`; `spline_dial_mppi.cu:L366-L560` |
| **混合先验池 + 热启动** | 70% 围绕时移热启动 nominal（按物理 `elapsed_s` 插值移位，每帧递增 `seed`；目标跳变 `> 0.30 m`、子目标跳变 `> 0.65 m`、跟踪误差 `> 0.15 m` 或 `FORCE_REPLAN` 冷启动）；30% 确定性先验：Pool A 沿引导+6 轴居中竖杆/低梁纵置姿、Pool B 减速悬停摆臂、Pool C 倒车先验（默认 `enable_reverse_prior=false` 禁盲区倒车，仅 `BACKTRACK` 或动态逼近放开至 `-0.20 / -0.30 m/s`） | `spline_dial_mppi.cu:L250-L355, L700-L760`; `unverified_candidate_node.cpp:L1195-L1275` |
| **碰撞球与 3 cm 硬红线** | 底盘 3 球（`r=0.26 m`）+ Piper 7 连杆球（`r=0.095..0.040 m`）+ 长杆 96 个表面球（`r≈0.035 m`）；正常安全起步（`start_static_min >= 0.03 m`）对全部未来步 `step 1..25` 严格硬拒 `< 0.03 m`；异常贴边起步仅允许向外拉出逃逸轨迹（`step 1..3 >= start_static_min - 0.002 m` 且 `step >= 4` 单调恢复）；`[0.03, 0.22) m` 施加二次软净空排斥（`w_soft_clearance = 80.0`）；含长杆到去末端底盘/近端连杆 `min_self_clearance = 0.02 m` 自碰撞检查 | `spline_dial_mppi.cu:L171-L245, L490-L520` |
| **未知空间与坡度一致性** | 未知体素计为软风险代价（`w_unknown = 4.0`），暴露比例 `>= 0.10` 时仅对该候选执行限速 `0.25 m/s` 重积分与动态障碍时间复核；世界系地形梯度 `(gx, gy)` 经 `world_gradient_to_body_rp()` 按机体 `yaw` 旋至机体系求 `roll/pitch` | `spline_dial_mppi.cu:L80-L87, L115-L131, L381-L420` |
| **载荷耦合与 WBC 质心代价** | 载荷质心水平进度 `payload_progress_weight = 0.15 * goal_pos`；机体系质心死区铰链代价（死区 `|x_base| <= 0.25 m, |y_base| <= 0.15 m` 内为 0，超限二次罚 `w_com_hinge = 0.4f`，`MODE_STAIR` 下乘 **`2.5× = 1.0f`**）；转向惯量耦合代价 `w_com_inertia = 0.3f * (x_base² + y_base²) * wz²` | `spline_dial_mppi.cuh:L93-L97`; `spline_dial_mppi.cu:L458-L475`; `unverified_candidate_node.cpp:L1315` |

---

## 4. 连续全身协同与脱困状态机

核心逻辑位于 [deadend_escape_fsm.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp) 与 [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp)：

1. **前瞻窄门换姿与头顶净空门控**：
   - `kNarrowCorridorAheadThresholdM = 0.65 m`（覆盖 `1.05 m` 窄门 `gate_9` 的 `0.525 m` 半宽及 `1.12 m` L 型走廊）；
   - `isOverheadClear()`（[deadend_escape_fsm.hpp:L43-L57](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L43-L57)）检查最近 25 帧点云在 `[z_base + 0.80, z_base + 1.95] m, r_xy <= 0.35 m` 内无遮挡；
   - 仅当 `!on_stairs_mode && overhead_clear && (narrow_ahead || large_heading_turn)` 时引导臂姿收拢至 6 轴居中竖杆态 `kVertPosArm = [-0.0870, 1.4143, -1.7817, 0.3970, 0.4873, 1.2160]`（`arm_goal_weight = 0.60 / 0.65`），并解除开阔区 `0.35×` 臂部采样噪声衰减。
2. **连续航向调速与臂姿配合降速**（取消二值 `max_vx = 0` 硬锁）：
   - `continuousHeadingVxScale(Δψ) = max(0, cos(Δψ))^1.5`（L68-L71）；
   - `armConvergenceBaseScale(stowing, e_arm) = clamp(1 - (e_arm - 0.25) / 1.50, 0.30, 1.0)`（L75-L78）；
   - 运行时 `solve_params.max_vx = parameters_.max_vx * vx_scale * arm_scale`，`max_wz = parameters_.max_wz * arm_scale`（`unverified_candidate_node.cpp:L1292-L1294`）。
3. **全身净进展看门狗与动态冻结（`WholeBodyProgressWatchdog`，L97-L202）**：
   - 新目标下发后享有 **`2.5 s` 起步宽限期**（`kGoalStartupGraceS = 2.5`，期间不触发看门狗与 Tabu）；
   - 平地常规检测窗 **`3.0 s`**（当 `vx_scale * arm_scale < 0.60` 时按减速比例平滑延至上限 **`4.5 s`**），楼梯模式 **`6.0 s`**；窗口内底盘位移 `>= 0.05 m`、偏航变化 `>= 0.15 rad` 或臂姿净收敛 `>= 0.15 rad` 均重置窗口；
   - 换姿总超时兜底 `max(window_limit_s, (Δq_max / min(v_arm_max, 0.80)) * 1.5 + 0.5 s)`，叠加 `8.0 s` 平地纯位移 `< 0.08 m` 兜底（防死胡同原地摆头无限重置）；
   - 检测到 `3.5 m` 内动态障碍或 `1.2 s` 内近期动态事件时自动冻结计时、禁写 Tabu 并抬升 `w_arm_vel >= 0.55f`。
4. **60 s Tabu 阶梯缩圈与 `BACKTRACK → COMPACT_TURN` 脱困**：
   - 触发脱困首轮写入 `radius = 0.60 m, peak_penalty = 4.0, ttl = 45.0 s`（不封死 `1.05 m` 窄门），`60.0 s` 窗口内同 `1.0 m` 邻域第 2 次缩至 `r<=0.60 / ttl<=30 s`、第 3 次及以上 `r<=0.45 / ttl<=15 s`；
   - `pose_history_` 仅在 `IDLE` 态按 `>= 0.12 m` 间距记录，`BACKTRACK` 结束时调用 `trimConsumedPoseHistory()` 裁切已消费末尾点；
   - `BACKTRACK` 期间保持当前安全低姿（`escape_backtrack_arm_ = start.arm`，`arm_goal_weight = 0.15f`，不再强抬 1.82 m 竖杆撞低梁）并按航点在前后动态设定 `prefer_reverse`；`COMPACT_TURN` 仅在 `overhead_clear == true` 时切向 `kVertPosArm` 且具备 `10 s` 超时与 `>= 0.90 rad` 离困选向校验；状态变化输出边沿触发 `[PlannerFSM] / [PlannerTurn] / [PlannerTabu]` 日志。

---

## 5. 50 Hz 安全护盾与已知边界/历史待修项状态

### 5.1 50 Hz 原始点云安全护盾（[safety_shield_node.cpp](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp) & [safety_core.hpp](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/safety_core.hpp)）
- **新鲜度门槛**：点云新鲜度 `kCloudFreshnessS = 0.35 s`（`safety_core.hpp:L10` / `safety_shield_node.cpp:L139`，匹配 10 Hz 雷达 `76–150 ms` 实测链路延迟，实测回归 `hold_cloud_stale = 0`）、里程计 `0.15 s`、关节 `0.08 s`；
- **非完整航向跟踪与平滑**：强制 `command.linear.y = 0.0`，将横向误差 `e_lat` 转为温和航向纠偏叠加至 `angular.z`（`±0.30 rad/s`）；机械臂关节速度经 `±0.80 rad/s` 速度限幅与 `±2.0 rad/s²` 加速度限幅；
- **原始点云前瞻校验与急停**：每 20 ms 周期用最新 `/cloud_registered` 对当前及未来 `0.20 s` 全身+长杆碰撞球计算 `rawPreviewClearance`（精确 AABB 剪枝）；净空 `< 0.03 m` 硬停并置位 `FORCE_REPLAN = true`（静止起步贴边满足 `startupEscapeAllowed()` 允许不加深穿透的低速拉出逃逸）；`[0.03, 0.10) m` 线性平滑减速且不误杀 MPPI 热启动；距目标 `<= 0.05 m` 时若净空安全输出 `goal_reached`；跟踪误差超限（XY `> 0.20 m`、yaw `> 0.35 rad`、臂角 `> 0.25 rad`）立即 `halt()`。

### 5.2 楼梯中段阻断项状态与剩余已知边界（引用 [stair_detour_audit_report.md](file:///home/roy/go_planner/docs/stair_detour_audit_report.md)）
- **已完成修复并回归通过项**：[stair_detour_audit_report.md](file:///home/roy/go_planner/docs/stair_detour_audit_report.md) 定位的 3 项直上阻断根因（`support_layer_` 上界 `0.24 → 0.70 m`、`project_2d_layer_kernel` 非楼梯 `z_floor_margin 0.05 → 0.08 m`、`fuseLocalGrid` 清除伪墙残留以及 `Global2p5dMap::plan()` `stair_` 单格坡度豁免）**均已合入当前代码库**，196/196 C++ GTest 与 `t2_ascent`（4/4 一次性直上 `+0.480 m`、0 误脱困、0 重叠）已全部通过。
- **剩余已知待完善项（非阻断性边界）**：
  1. **全局 A* 跨未知区高差守恒缺失**（[stair_detour_audit_report.md §4](file:///home/roy/go_planner/docs/stair_detour_audit_report.md)、[global_2p5d_map.hpp:L498-L505](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L498-L505)）：当局部区域出现极端未观测断崖时，因 `support_valid_[top.id] && support_valid_[nid]` 在未知格不成立，A* 仍允许经 `support_valid_ == 0` 未知区跨越 `0.48 m` 平台高差（需结合三维目标高度或已观测断崖封边进一步收紧）；
  2. **非完整底盘近目标纯横向残差**：当目标距机器人落在 `(0.05 m, 0.35 m)` 且几乎为纯横向偏移时，`max_vy = 0` 无法横移微调且超出护盾 `0.05 m` `goal_reached` 判据（`safety_shield_node.cpp:L148`），会以零速驻停在目标旁约 `5–10 cm`。
