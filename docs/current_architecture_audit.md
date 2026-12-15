# `/home/roy/go_planner` 当前生效导航与全身控制架构只读梳理报告

- **生成日期**：2026-12-14
- **基准配置**：`src/go_planner_bringup/launch/task1_mujoco_rviz.launch`（1F/两层 MuJoCo 物理闭环，全链路 100% FAST-LIO2 驱动、零 `/sim/*` 真值订阅、`3 cm` 硬净空红线完整保留）
- **核对方式**：严格只读逐行核对当前源码与 launch 文件，所有参数、公式、阈值均标注精确 `文件:行号`，未修改任何代码或配置，未触碰运行中的 `11419` 进程、`/home/roy/go_local_ws` 与 `11314` 端口。

---

## 1. 端到端控制链路与频率 / 接口总览

### 1.1 完整数据流与闭环反馈拓扑

```mermaid
flowchart LR
  subgraph Sim["MuJoCo 物理仿真 & 传感层"]
    MJ["go2w_mujoco_sim.py\n200 Hz 物理 / 100 Hz RL+臂伺服"]
    MID["mid360_sim.py\n10 Hz 点云 / 200 Hz IMU"]
    FLIO["fastlio_mapping + fastlio_world_bridge.py\n10 Hz 配准点云 / 100 Hz IMU 传播里程计"]
    MJ -- "/sim/ground_truth/odom (100 Hz, 仅传感器)" --> MID
    MID -- "/livox/lidar + /livox/imu" --> FLIO
  end

  subgraph Perc["感知与局部/全局地图"]
    DT["go_planner_dynamic_tracker\n10 Hz 动态椭圆追踪"]
    GPU["GpuCircularMap + ElevationStairLayer\n10 Hz 3D ESDF (200x200x80 @ 5 cm)\n2D 投影 40 KB (零 3D D2H)"]
    G25["Global2p5dMap + 2D A*\n7 Hz 异步线程 (500x500 @ 10 cm)"]
    FLIO -- "/cloud_registered + /lio/lidar_pose (10 Hz)" --> GPU
    FLIO -- "/cloud_registered + /lio/odom" --> DT
    GPU -- "astar_input_ (2D 40 KB + support_z)" --> G25
  end

  subgraph Plan["规划器节点 whole_body_planner_node (unverified_candidate_node.cpp)"]
    FSM["TerrainFsm + DeadendEscapeFsm\n+ OBB z_ceil_m + WholeBodyProgressWatchdog\n30 Hz 定时器 + 事件触发 (≥0.10 s)"]
    MPPI["SplineDialMppi (GPU CUDA)\n512 samples × 3 iters × 25 非均匀步 (3.20 s)\n零拷贝借用 GPU ESDF 指针"]
    G25 -- "GuideSnapshot (≤0.5 s 有效)\nsafe_lookahead + w_ahead + local_clr" --> FSM
    DT -- "/planning/dynamic_obstacles (≤0.25 s)" --> FSM
    FSM -- "solver_goal + solve_params + warm_start" --> MPPI
  end

  subgraph Ctrl["安全护盾与执行桥接"]
    SH["go_planner_safety_shield\n(safety_shield_node.cpp)\n50 Hz 原始点云前瞻校验"]
    BR["go2w_move_bridge.py\n50 Hz Watchdog (0.30 s)"]
    MPPI -- "/planning/candidates/clearance_checked\n(30 Hz WholeBodyTraj)" --> SH
    FLIO -- "/cloud_registered + /lio/odom" --> SH
    MJ -- "/joint_states (100 Hz)" --> SH
    MJ -- "/joint_states (100 Hz)" --> FSM
    FLIO -- "/lio/odom (100 Hz)" --> FSM
    SH -- "/cmd_vel (50 Hz Twist)" --> BR
    BR -- "/go2w/move_command (50 Hz Twist)" --> MJ
    SH -- "/piper_trajectory_controller/command (50 Hz JointTrajectory)" --> MJ
    SH -. "/planning/FORCE_REPLAN (Bool, 仅 1 bit!)" .-> FSM
  end
```

### 1.2 核心节点、运行频率与 ROS 接口契约

| 节点 / 模块 | 源码位置 | 生效频率 / 周期 | 主要订阅 | 主要发布 |
|---|---|---:|---|---|
| `go2w_mujoco_sim` | `go_planner_sim_assets/scripts/go2w_mujoco_sim.py:122-123,469-475` | 200 Hz 物理 (`dt=5 ms`) / 100 Hz 策略 (`decimation=2`) | `/go2w/move_command`, `/piper_trajectory_controller/command` | `/joint_states` (100 Hz), `/sim/ground_truth/odom` (100 Hz, 仅传感器), `/sim/mujoco_metrics` (10 Hz) |
| `fastlio_world_bridge` | `sensor_fastlio_only.launch:26-35` | 100 Hz 传播 (`propagation_hz=100.0`) / 10 Hz 点云转发 | `/fastlio/odometry`, `/fastlio/cloud_registered`, `/livox/imu` | `/lio/odom`, `/lio/lidar_pose`, `/cloud_registered`, `/planning/fastlio_ready`, `world->base` TF |
| `go_planner_dynamic_tracker` | `task1_mujoco_rviz.launch:64-67` | 10 Hz（点云驱动） | `/cloud_registered`, `/lio/odom` | `/planning/dynamic_obstacles` |
| `whole_body_planner_node` | `unverified_candidate_node.cpp:65-99,145-149,682-775` | 主规划 **30 Hz** (`candidate_hz=30.0`, `task1_mujoco_rviz.launch:17,76`)；异步全局 A* **7 Hz** (`astar_hz_=7.0`, `:146`)；建图 **10 Hz**（`ApproximateTime` `cloud_pose_tolerance_s=0.005 s`, `:70-71`）；`AsyncSpinner(3)` (`:2224`) | `/cloud_registered` + `/lio/lidar_pose`（同步）, `/lio/odom`, `/joint_states`, `/planning/goal_3d`, `/planning/dynamic_obstacles`, `/planning/FORCE_REPLAN` | `/planning/candidates/unverified`, `/planning/candidates/clearance_checked`, `/planning/markers`, `/planning/state` |
| `go_planner_safety_shield` | `safety_shield_node.cpp:40-47` | **50 Hz** (`ros::Duration(0.02)`, `:47`) | `/cloud_registered`, `/lio/odom`, `/joint_states`, `/planning/candidates/clearance_checked`, `/planning/goal_3d` | `/cmd_vel`, `/piper_trajectory_controller/command` (`official_sdk_backend.hpp:11-13`), `/planning/FORCE_REPLAN`, `/planning/control/shield_state` |
| `go2w_move_bridge` | `go2w_move_bridge.py:27-29`, `task1_mujoco_rviz.launch:43-50` | **50 Hz** Watchdog 轮询 (`0.02 s`, 超时 `0.30 s`) | `/cmd_vel` | `/go2w/move_command` |

### 1.3 关键架构断层：规划器是否读取护盾状态（`shield_state`）？

- **明确结论：规划器完全不订阅、不读取 `/planning/control/shield_state`！**
- 核对 `unverified_candidate_node.cpp:66-92` 的全部订阅列表：规划器从护盾接收的**唯一反馈信号**是 1-bit 布尔话题 `/planning/FORCE_REPLAN`（`unverified_candidate_node.cpp:79-92`），且消费行为**仅有两项**：
  1. 置位 `force_replan_reset_warm_start_ = true`（下一帧丢弃 MPPI `warm_start`，强制冷启动，`:85,936,1522`）；
  2. 限频 `>= 0.10 s` 立即事件触发一次 `solveCallback()`（`:88-90`）。
- **由此导致的信息断层（核心冲突点）**：
  1. **护盾真实净空不可见**：护盾用原始点云算得 `raw_preview_clearance = 0.019 m < 0.03 m` 并 100% 硬停 `/cmd_vel = (0, 0)`，但规划器只看 5 cm 体素 ESDF 的 `candidate.predicted_clearance` 与 `consecutive_mppi_failures_`；只要 MPPI 侵入逃逸吐出 `nominal_valid = 1`，规划器完全不知道护盾正在连续硬停（`consecutive_mppi_failures_ == 0`），导致 `inPlaceAdjustMaxReverseVx` 永不解锁倒车；
  2. **护盾限速 / 硬停 / 脱困原因不可见**：规划器无法区分“护盾正常跟踪”、“护盾因原始点云减速（`raw_cloud_slowdown`）”、“护盾启动原地逃逸（`raw_cloud_startup_escape`）”还是“护盾硬停（`below_clearance_force_replan`）”，也无法区分 `FORCE_REPLAN` 是源于跟踪误差（`hold_trajectory_tracking_error`）、轨迹过期还是 `< 3 cm` 原始点云硬停；
  3. **高频 `FORCE_REPLAN=true` 持续摧毁热启动**：护盾在 `< 0.03 m` 硬停时以 50 Hz 连续发 `FORCE_REPLAN=true`，每帧清零 MPPI `warm_start_valid_`，迫使 MPPI 反复冷启动。

---

## 2. 状态机（FSM）完整状态表与转移逻辑

源文件：`src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp`、`src/go_planner_runtime/src/unverified_candidate_node.cpp`（另有地形状态机 `src/go_planner_topology/include/go_planner_topology/terrain_fsm.hpp`：`FLAT↔STAIR` 迟滞切换，进楼梯 `continuous_stairs && |slope| > 12° (0.2094 rad)` 保持 `0.2 s`，退平地 `!continuous_stairs && |slope| < 6° (0.1047 rad)` 保持 `0.4 s`，`:15-35`）。

> 枚举定义：`deadend_escape_fsm.hpp:11-13`：`IDLE=0, FIND_BACKTRACK=1, BACKTRACK=2, COMPACT_TURN=3, REPLAN=4, FAILED=5, IN_PLACE_ADJUST=6`。
> 在 `task1_mujoco_rviz.launch:82` 中 `prefer_low_longitudinal_narrow = true`，故平地时 `use_low_long_mode = true`（`unverified_candidate_node.cpp:1071`）。

### 2.1 `DeadendEscapeFsm` 全状态表

| 状态（枚举值） | 精确进入条件 | 精确退出条件 & 下一状态 | 超时时间 | 行为与关键控制覆写 |
|---|---|---|---|---|
| **`IDLE (0)`** | 初始态；新目标 `goal_changed` 重置 (`:942`)；`IN_PLACE_ADJUST` 恢复成功或预算耗尽重置 (`:1318,1341`)；`COMPACT_TURN` 完成后 `posture_compact(true)` 紧接 `reset()` (`:1465-1466`)；`FIND_BACKTRACK` 失败重置 (`:1409`) | 需满足 `dist_to_user_goal > 0.35 && !in_goal_startup_grace (2.5 s)` (`:1199-1200`)，满足以下任一即调用 `beginEscapeFromIdle()` (`:1190-1198`)：<br>① **静态卡阻计时器**（`!dynamic_freeze` 时）：`blocked_now`（平地 `astar_blocked \|\| consecutive_mppi_failures_ >= 6`，楼梯 `>= 8`，`:1203-1207`）持续无位移（`moved < 0.06 m`）达到 **`1.2 s`**（楼梯 `2.5 s`，`:1214-1218`）；<br>② **全身净进展看门狗**（见 2.2，跳过条件为 `initial_start_stow_grace`，`:1228-1233`）：`progress_watchdog_.update() == true` (`:1249-1252`)。<br>→ `use_low_long_mode == true` 时进入 **`IN_PLACE_ADJUST (6)`**；否则（`task15`）进入 **`FIND_BACKTRACK (1)`** (`deadend_escape_fsm.hpp:603-609`) | 无 | 正常导航；以 `>= 0.12 m` 步距记录 `pose_history_`（上限 160 点，`:962-969`）；调用 `backtrack_budget_.observeIdleProgress()` (`:1185-1187`)；连续航向与收臂调速 |
| **`IN_PLACE_ADJUST (6)`** | 从 `IDLE` 在 `use_low_long_mode == true` 下触发 (`:1191-1197`)；进入时记录 `escape_phase_since_=now`、`in_place_anchor_xy_=(x,y)`、`warm_start_valid_=false` | ① **前向恢复**：沿机身前向投影位移 `forward_disp = cos(yaw)*dx + sin(yaw)*dy >= 0.12 m` (`:1310-1314`) → 若 `need_vert_in_place` 则置位 `vert_in_low_long_active_=true`，退出回 **`IDLE (0)`** (`:1315-1322`)；<br>② **超时 (`>= 4.5 s`) 且 `backtrack_budget_.canBacktrack()`**：→ **`FIND_BACKTRACK (1)`** (`:1323-1325`)；<br>③ **超时 (`>= 4.5 s`) 且预算耗尽**：若 `!dynamic_freeze && !(use_low_long_mode && pose_history_.size()<=1)` 写软 Tabu (`r=0.55, ttl=30 s, p=4.0`)，直接 `reset()` → **`IDLE (0)`** (`:1326-1346`) | **`4.5 s`** (`:1323`) | 目标航向持续跟踪 `chooseLookaheadBearingYaw()` (`:1297-1299`)；`max_vx = 0.65 * parameters_.max_vx = 0.091 m/s`，`max_wz >= 0.50`，`goal_yaw_weight = 5.0` (`:1663-1665`)；仅在 `consecutive_mppi_failures_ >= 3 && adjust_clearance_m < 0.03` 时解锁 `max_reverse_vx = 0.10 m/s` (`:1655-1662`) |
| **`FIND_BACKTRACK (1)`** | ① `IN_PLACE_ADJUST` 超时且有预算 (`:1325`)；② `task15` 下从 `IDLE` 直接触发 (`:1191`) | **同帧瞬态执行** (`:1352-1413`)：写入 Tabu (`r=0.60, ttl=45 s, p=4.0`，受 60 s 邻域防自封收缩)；从 `pose_history_` 逆序抽取回退路径（步距累计上限 `round_limit_m = backtrack_budget_.remainingForNextRound()`，最小有效 `min_accum = 0.10 m`）；<br>① `found_anchor == true` → **`BACKTRACK (2)`** (`:1407`)；<br>② `found_anchor == false` → `FAILED (5)` 并立即 `reset()` → **`IDLE (0)`** (`:1408-1411`) | 0 s（单周期完成） | 设置 `backtrack_start_xy_`、标记 `backtrack_budget_.markBacktrackAnchor()`、锁定 `escape_backtrack_arm_`、清零 `warm_start_valid_` (`:1366-1412`) |
| **`BACKTRACK (2)`** | `FIND_BACKTRACK` 找到回退锚点 (`:1407`) | 满足任一退出条件 (`:1428-1449`)：<br>① 超时 **`>= 4.0 s`**（`use_low_long_mode`；`task15` 为 `12.0 s`，`:1428-1430`）；<br>② 实退距离 `retreated_m >= backtrack_round_limit_m_` (`:1431-1434`)；<br>③ 到达末点 `<= 0.15 m`（`task15` 为 `0.22 m`，`:1435-1438`）。<br>→ 扣减 `backtrack_budget_.recordBacktrackResult()`，裁切 `pose_history_` 已消费尾部 (`trimConsumedPoseHistory`, `:1445`)，进入 **`COMPACT_TURN (3)`** (`:1447`) | **`4.0 s`** (`:1428`) | 禁止写 `pose_history_`；`max_reverse_vx = 0.10 m/s`（`task15` 为 `0.20`），`prefer_reverse = backtrack_target_behind`（`wp_dot <= 0.15`，`:1427`），`w_wz = 0.5`，`goal_yaw_weight = 1.0` (`:1672-1680`) |
| **`COMPACT_TURN (3)`** | `BACKTRACK` 完成 (`:1447`) | 满足任一 (`:1461-1470`)：<br>① 超时 **`>= 10.0 s`**；<br>② `turn_elapsed_s >= 0.10 s && |rem| <= 0.35 rad`（`rem = wrap(escape_turn_yaw_ - start.yaw)`）。<br>→ 调用 `posture_compact(true)`（瞬时经 `REPLAN (4)`）并紧接 `reset()` → **`IDLE (0)`** | **`10.0 s`** (`:1463`) | 原地锁点 `solver_goal.(x,y)=start.(x,y)`，单步限幅 `yaw = start.yaw + clamp(rem, -1.2, 1.2)` (`:1474-1476`)；`use_low_long_mode` 下严格 `max_reverse_vx = 0.0`、`goal_yaw_weight = 6.0`、`max_wz >= 0.5` (`:1681-1694`) |
| **`REPLAN (4)` / `FAILED (5)`** | 分别由 `posture_compact(true)` (`:1465`) 与 `direction_found(false)` (`:1407-1408`) 瞬时进入 | 同帧立即被 `escape_fsm_.reset()` 重置回 **`IDLE (0)`** (`:1409,1466`)，不跨帧驻留 | 0 s | 瞬时过渡标记态 |

### 2.2 `WholeBodyProgressWatchdog` 精确判定阈值（`deadend_escape_fsm.hpp:382-495`）

- **宽限与冻结**：
  - 新目标起步宽限：`kGoalStartupGraceS = 2.5 s`（`in_startup_grace == true` 时每帧 `reset()` 返回 `false`，`:339,406-409`）；
  - 起点折叠特例宽限：`initial_start_stow_grace = initial_low_long_stow && pose_history_.size() <= 1 && elapsed < 20.0 s`（`unverified_candidate_node.cpp:1228-1233`，**注意：只要走了 `>= 0.12 m` 记入第 2 个 `pose_history_` 点，`pose_history_.size() > 1`，该宽限立刻失效**）；
  - 动态障碍冻结：`dynamic_blocking == true`（3.5 m 内有动态障碍或 1.2 s 内曾观测到，`unverified_candidate_node.cpp:971-980`）冻结 3 个计时器，解除后无跳变续算（`deadend_escape_fsm.hpp:410-418,434-439`）。
- **进展刷新判据**（`:440-470`）：
  - **底盘进展** `base_progress`：`moved >= 0.05 m || yaw_delta >= 0.15 rad` → 同时重置短窗 `window_since_s_` 与总时长 `episode_since_s_`；
  - **平移进展** `pos_moved >= 0.08 m` → 重置防原地晃头计时器 `pos_since_s_`；
  - **纯臂收敛进展** `arm_progress`：`stowing_arm && (anchor_arm_err_ - arm_max_err_rad) >= 0.15 rad` → 仅重置 `window_since_s_`，**不重置** `episode_since_s_` 与 `pos_since_s_`。
- **3 条超时触发线**（任一满足返回 `true`，`:396-400,459-485`）：
  1. **短窗停滞**：平地 `window_limit_s = flatWindowLimitS(speed_scale)`——`speed_scale >= 0.60` 时为 **`3.0 s`**；`< 0.60` 时按 `min(4.5, 3.0 * 0.60 / clamp(speed_scale, 0.25, 0.60))` 线性放宽至最高 **`4.5 s`**；楼梯固定 **`6.0 s`**；
  2. **收臂总上限**（仅平地 `stowing_arm`）：`t_max = max(window_limit_s, (episode_initial_arm_err_ / max(0.10, max_arm_vel)) * 1.5 + 0.5)`（`max_arm_vel = min(0.75, 0.80) = 0.75 rad/s`，`:360-363,475-481`, `unverified_candidate_node.cpp:1244`）；
  3. **平地零平移防摇头兜底**：`!on_stairs && (now_s - pos_since_s_) >= 8.0 s`（即使一直有 `yaw_delta >= 0.15` 也会在 8 s 后强行触发，`:459,482`）。

### 2.3 状态切换时的记忆变量清零 / 保留矩阵

| 记忆变量 | 新目标 `goal_changed` (`:941-959`) | `IDLE → IN_PLACE_ADJUST` (`:1190-1197`) | `IN_PLACE_ADJUST → IDLE` (`:1314-1346`) | `IN_PLACE_ADJUST → FIND_BACKTRACK → BACKTRACK` (`:1325-1413`) | `BACKTRACK → COMPACT_TURN` (`:1436-1449`) | `COMPACT_TURN → IDLE` (`:1464-1470`) |
|---|---|---|---|---|---|---|
| **`vert_in_low_long_active_`** | **清零 (`false`)** | 保留（注：任何时候 `!overhead_clear` 均立即清零，`:1081`） | 成功且 `need_vert_in_place` 时**置 `true`**；预算耗尽退出时保留 | 保留（仅 `!overhead_clear` 清零） | 保留 | 保留（回 `IDLE` 后满足直道+开阔才退出，`:1105-1110`） |
| **`backtrack_budget_`** | **清零**（`reset()` + `onNewGoal(gen)`） | 保留 | 保留 | `markBacktrackAnchor()` 记点 | **扣减** `recordBacktrackResult()` | 保留 |
| **Tabu（`Global2p5dMap`）** | **保留**（自然 TTL 衰减，不清零） | 保留 | 预算耗尽时**写入** `r=0.55, ttl=30 s, p=4.0` | `FIND_BACKTRACK` **写入** `r=0.60, ttl=45 s, p=4.0`（60 s 1 m 邻域内第 2 次缩至 `r<=0.60, ttl<=30 s`，第 3+ 次 `r<=0.45, ttl<=15 s`，`global_2p5d_map.hpp:211-238`） | 保留 | 保留 |
| **`warm_start_valid_`** | 经 `warm_goal_generation_ != generation` 失效 (`:1523`) | **清零 (`false`)** | **清零 (`false`)** | **清零 (`false`)** | **清零 (`false`)** | **清零 (`false`)** |
| **`pose_history_`** | **保留**（未清空！） | 停止追加 | 恢复追加（`>= 0.12 m`） | 停止追加 | **裁切尾部** `trimConsumedPoseHistory(escape_waypoint_index_)` (`:1445`) | 恢复追加 |
| **`progress_watchdog_`** | **清零** | 触发后立即 `reset()` (`:1251`) | **清零** | 保持重置态 | 保持重置态 | **清零** |
| **`low_ceiling_debounce_`** | **清零** (`:957`) | 保留 | 保留 | 保留 | 保留 | 保留 |

### 2.4 `BacktrackBudget` 扣减、耗尽行为与重置条件（`deadend_escape_fsm.hpp:501-599`）

- **参数默认值**：单轮上限 `max_single_m = 0.45 m`、累计上限 `max_cumulative_m = 0.80 m`、超时保底扣费 `min_timeout_charge_m = 0.25 m`、连续无进展最大次数 `max_no_progress_attempts = 3`、前进重置距 `forward_reset_m = 0.50 m`、脱离卡死邻域重置距 `reset_displacement_m = 1.50 m`（`:502-507`）。
- **扣减公式**（每次 `BACKTRACK` 结束调用 `recordBacktrackResult`，`:583-594`）：
  $$\text{charged} = \begin{cases}\max(\text{retreated\_m},\; 0.25) & \text{if } \text{timed\_out} \\ \text{retreated\_m} & \text{otherwise}\end{cases}$$
  `cumulative_used_m += charged`，`++consecutive_no_progress_attempts`，`has_forward_anchor = false`，更新 `last_backtrack_(x,y)`。
  - **关键现象**：若机器人被护盾硬停导致 4 s `BACKTRACK` 实退 `0.00 m`，超时保底仍扣 `0.25 m` 并 `+1` 次；3 轮后即达 `0.75 / 0.80 m, attempts = 3/3`。
- **可用判定**：`canBacktrack(min_useful_m = 0.08)` 返回 `consecutive_no_progress_attempts < 3 && min(0.45, max(0, 0.80 - cumulative_used_m)) >= 0.08`（`:573-581`）。
- **耗尽行为**：`IN_PLACE_ADJUST` 4.5 s 超时后发现 `!canBacktrack()`，不再进入 `FIND_BACKTRACK`，而是写一次软 Tabu (`r=0.55, ttl=30 s, p=4.0`) 后直接 `reset()` 回 `IDLE`（`unverified_candidate_node.cpp:1326-1346`）。若卡死点依然动不了，就会陷入 `IDLE (3 s) → IN_PLACE_ADJUST (4.5 s) → exhausted → IDLE` 的 7.5 s 死循环。
- **重置条件（3 条）**：
  1. 新目标生成号变化：`onNewGoal(generation)`（`:530-536`）或 `goal_changed`（`unverified_candidate_node.cpp:956`）；
  2. `IDLE` 下距 `last_backtrack_(x,y)` 欧氏位移 `>= 1.50 m`（`:551-558`）；
  3. `IDLE` 下到最终目标距离较锚点缩短 `>= 0.50 m`（`:565-570`）。

---

## 3. 3D 头顶感知与机械臂姿态仲裁（`z_ceil_m` & `arm_nominal`）

### 3.1 `z_ceil_m` 双区前向 OBB、点云预过滤与防抖分级

1. **点云缓存与竖墙预过滤**（`unverified_candidate_node.cpp:617-657`）：
   - 仅保留 10 Hz 扫描中满足 `!ret.self`、`z ∈ [z_base + 0.45, z_base + 2.05] m`、水平距机身 `<= 3.0 m` (`dx^2+dy^2 <= 9.0`) 的点；
   - **竖墙剔除**：查 5 cm `occupied_2d` 的 `3×3` 邻域（`±0.05 m`），若任意格 `occupied_2d == 1` 则视为通高竖墙直接剔除，只留下方悬空（`occupied_2d == 0`）的横梁/吊顶/电视点；
   - 滑动窗口 `recent_overhead_scans_` 保留最近 **25 帧**（约 **2.5 s** 历史扫描，`:655-656`）。
2. **双区机体系前向非对称 OBB**（`unverified_candidate_node.cpp:989-996` + `deadend_escape_fsm.hpp:76-123`）：
   - 对 `recent_overhead_scans_` 中每一帧独立计算以下两区的离地高度 `pz - (z_base - base_height_m)`（其中 `base_height_m = 0.439 m`，且仅采纳 `pz >= z_base + 0.45 m`），取跨 25 帧与两区的最小值作为 `raw_z_ceil_m`：
     - **近身区**：`x_local ∈ [-0.85, +0.65] m`，`|y_local| <= 0.32 m`，**`min_cluster_points = 3`**（命中 `< 3` 点返回 `+∞`，否则用 `std::nth_element` 取第 3 低点）；
     - **远区前瞻**：`x_local ∈ [+0.65, +1.55] m`，`|y_local| <= 0.72 m`，**`min_cluster_points = 5`**（命中 `< 5` 点返回 `+∞`，否则取第 5 低点，越过 `+45°` 下倾 Mid-360 的中心盲锥）。
3. **防抖滤波**（`LowCeilingDebounce`，`deadend_escape_fsm.hpp:128-150`，调用处 `unverified_candidate_node.cpp:997`）：
   - 若 `raw_z_ceil_m <= 1.25 m`，累加 `low_streak`：仅当连续 **`>= 2` 帧**才输出 `raw_z_ceil_m`，首帧保持上一非 `LOW` 值 `last_non_low_z`；
   - 若 `raw_z_ceil_m > 1.25 m`（含 `+∞`），立即清零 `low_streak` 并更新 `last_non_low_z`。
4. **三档分级**（`classifyCeilingRegime(z_ceil_m)`，`deadend_escape_fsm.hpp:49-66`）：
   - **`OPEN (HIGH)`**：`!isfinite(z_ceil_m) || z_ceil_m > 1.85 m`（`overhead_clear = true`）；
   - **`MID`**：`1.25 m < z_ceil_m <= 1.85 m`（`mid_ceiling_zone = true`）；
   - **`LOW`**：`z_ceil_m <= 1.25 m`。

### 3.2 `ahead_turn_angle_rad` 前瞻急弯计算与抬杆触发 / 保持 / 退出

- **计算方式**（`computeAheadTurnAngleRad`，`deadend_escape_fsm.hpp:244-291`，调用处 `unverified_candidate_node.cpp:1073-1074`）：
  - 在全局 A* `guide_world_path` 上找距机器人最近点 `best_idx`（若 `dist^2 > 2.25` 即 `> 1.5 m` 返回 `0`）；
  - 沿路径前扫弧长 **`[0.30, 1.60] m`**，每累计弦长 `>= 0.25 m` 取一段切线航向 `tangents[i]`；
  - 对 `accum >= 0.30 m` 的每段切线，计算 `max(|wrap(t[i] - entry_yaw)|, |wrap(t[i] - robot_yaw)|, |wrap(t[i] - t[i-1])|)`，取最大值作为 `ahead_turn_angle_rad`。
- **窄道前瞻宽度**（`global_2p5d_map.hpp:663-681`、`deadend_escape_fsm.hpp:338-344`）：
  - `local_clearance_2d_m = min(clr(start), clr(path[best_idx]))`；`w_ahead_m` 为沿路径前方 `0.0 ~ 2.0 m` 的最小 2D EDT 离墙距；
  - `isNarrowCorridorAhead` 阈值 `kNarrowCorridorAheadThresholdM = 0.65 m`（`w_ahead_m < 0.65 || local_clearance_2d_m < 0.65`）。
- **`vert_in_low_long_active_` 抬杆记忆触发 / 保持 / 退出**（`unverified_candidate_node.cpp:1077-1112`）：
  - **开阔去抖**：`overhead_clear_sustained` 要求 `overhead_clear == true` 持续 `>= 0.40 s` (`:1083-1085`)；
  - **触发条件** (`sharp_sbend_enter_cond`, `:1092-1102`)：`use_low_long_mode && overhead_clear_sustained && dist_to_user_goal > 0.35` 且满足以下之一：
    1. `narrow_turn_ahead`（`isNarrowCorridorAhead(< 0.65 m) && ahead_turn_angle_rad > 0.70 rad`），去抖 **`0.15 s`**；
    2. `in_tight_sbend`（`guide_local_clearance_2d_m < 0.60 m`）且（`yaw_err_abs > 0.55 rad || consecutive_mppi_failures_ >= 3`），去抖 **`0.25 s`**；
    - 另：`IN_PLACE_ADJUST` 恢复退出时若 `need_vert_in_place` 也置位 `vert_in_low_long_active_ = true` (`:1315-1317`)。
  - **保持**：跨越 `IN_PLACE_ADJUST` / `BACKTRACK` / `COMPACT_TURN` 全程保持（只要 `overhead_clear == true`）；
  - **退出清零** (`:1080-1081,1105-1110`)：① `!overhead_clear`（头顶出现 `<= 1.85 m` 障碍）**立即清零**；② `!use_low_long_mode` 或 `dist_to_user_goal <= 0.35`；③ 处于 `IDLE` 且 `yaw_err_abs < 0.35 && ahead_turn_angle_rad < 0.45 && guide_local_clearance_2d_m >= 0.65`。

### 3.3 全状态 × 全头顶档位 `arm_nominal` 与 `arm_goal_weight` 仲裁表（`use_low_long_mode == true`）

先定义公共辅助量：
- **强制压杆触发** `ceiling_height_exceeded = shouldThrottleForCeilingHeight(z_ceil_m, rod_z_max_above_floor, low_arm_max_err, effective_clearance_m, 0.08)`（`deadend_escape_fsm.hpp:182-193`，`unverified_candidate_node.cpp:1139-1141`）：当 `isfinite(z_ceil_m)` 且 `rod_z_max_above_floor > z_ceil_m - 0.08`（且未满足 `low_arm_max_err < 0.25 && effective_clearance_m >= 0.03`）时为 `true`；
- **净空自适应臂权重** `adaptive_arm_w = clearanceAdaptiveArmWeight(effective_clearance_m, is_in_place_adjust, ceiling_height_exceeded)`（`deadend_escape_fsm.hpp:228-239`，`unverified_candidate_node.cpp:1596-1600`）：
  $$\text{adaptive\_arm\_w} = \begin{cases} 3.5 & \text{if } \text{ceiling\_height\_exceeded} \\ 0.35 & \text{else if } \text{IN\_PLACE\_ADJUST} \\ 0.20 + 0.30 \cdot \text{clamp}\!\left(\frac{c - 0.03}{0.12}, 0, 1\right) & \text{else if } c < 0.15\text{ m} \\ 1.50 + 0.80 \cdot \text{clamp}\!\left(\frac{c - 0.15}{0.15}, 0, 1\right) & \text{else } (c \ge 0.15\text{ m}) \end{cases}$$
  其中 `effective_clearance_m = has_last_clearance_ ? last_predicted_clearance_ : (guide_local_clearance_2d_m >= 0.45 ? 0.25 : 0.08)`（`unverified_candidate_node.cpp:1130-1132`）。

| FSM 状态 | `OPEN` (`z_ceil > 1.85 m`) | `MID` (`1.25 < z_ceil <= 1.85 m`) | `LOW` (`z_ceil <= 1.25 m`) |
|---|---|---|---|
| **`IDLE (0)`**<br>(`:1112-1124,1514-1516,1611-1635`) | • 若 `vert_in_low_long_active_ == true`：`arm_nominal = kHomotopicVertArm`，`arm_goal_weight = ceiling_height_exceeded ? adaptive_arm_w (3.5) : max(adaptive_arm_w, 1.20)`<br>• 若 `vert_in_low_long_active_ == false`：`arm_nominal = kHomotopicLowArm`，`arm_goal_weight = adaptive_arm_w`（起步折叠 `initial_low_long_stow && c > 0.12` 时抬至 `max(w, 2.5)` 且 `w_arm_vel <= 0.05`） | `arm_nominal = kMidHeightCenteredArm`；`arm_goal_weight = adaptive_arm_w`（贴障碍 `< 0.15 m` 降为 `0.20–0.50` 以便 MPPI 自由 3D 借空间；若 `rod_z_max > z_ceil - 0.08` 触发 `ceiling_height_exceeded`，强制覆盖为 **`3.5`** 且 `w_arm_vel <= 0.08`） | `arm_nominal = kHomotopicLowArm`；`arm_goal_weight = adaptive_arm_w`（未压平时 `ceiling_height_exceeded == true` → **`3.5`** 且 `w_arm_vel <= 0.08`；已压平 `low_err < 0.25 && c >= 0.03` 后解除覆盖，回归 `0.20–2.30`） |
| **`IN_PLACE_ADJUST (6)`**<br>(`:1302-1307,1349,1666-1668`) | • 若 `vert_in_low_long_active_ \|\| yaw_err > 0.55 \|\| failures >= 3`：`arm_nominal = kHomotopicVertArm`；否则 `kHomotopicLowArm`<br>• `arm_goal_weight`：若 `vert_in_low_long_active_` 为 **`1.0`**，否则 `adaptive_arm_w`（常规 **`0.35`**，越顶高时 `3.5`） | `arm_nominal = kMidHeightCenteredArm`；`arm_goal_weight = adaptive_arm_w`（常规 **`0.35`**，越顶高时 **`3.5`**） | `arm_nominal = kHomotopicLowArm`；`arm_goal_weight = adaptive_arm_w`（常规 **`0.35`**，越顶高时 **`3.5`**） |
| **`BACKTRACK (2)`**<br>(`:1398-1404,1456,1680`) | `arm_nominal = start.arm`（进入 `FIND_BACKTRACK` 时冻结的当前臂姿）；`arm_goal_weight = adaptive_arm_w`（`0.20–2.30`，越顶高时 `3.5`） | `arm_nominal = kMidHeightCenteredArm`；`arm_goal_weight = adaptive_arm_w`（常规 `0.20–2.30`，越顶高时 `3.5`） | `arm_nominal = kHomotopicLowArm`；`arm_goal_weight = adaptive_arm_w`（未压平时 `3.5`，压平后 `0.20–2.30`） |
| **`COMPACT_TURN (3)`**<br>(`:1479-1486,1692`) | • 若 `vert_in_low_long_active_ \|\| (in_narrow_corridor && (\|rem\| > 0.55 \|\| failures >= 3))`：`arm_nominal = kHomotopicVertArm`；否则 `kHomotopicLowArm`<br>• `arm_goal_weight = adaptive_arm_w`（`0.20–2.30`） | `arm_nominal = kMidHeightCenteredArm`；`arm_goal_weight = adaptive_arm_w` | `arm_nominal = kHomotopicLowArm`；`arm_goal_weight = adaptive_arm_w` |
| **楼梯模式 `TerrainMode::STAIR`** (`:1071,1643-1651`) | `use_low_long_mode = false`、`want_compact_idle = false`；`arm_nominal = goal.arm`（保持发目标时的携带姿），`arm_goal_weight = max(0.05, 0.20) = 0.20` | 同左 | 同左 |

---

## 4. 速度限幅与静摩擦死区叠加链路（核心冲突排查区）

按严格执行顺序自顶向下梳理所有对 `vx`、`vy`、`wz` 及 `max_reverse_vx` 的缩放、截断、覆写与死区：

### 第 1 层：规划器层（`unverified_candidate_node.cpp` + `deadend_escape_fsm.hpp`）

1. **基础参数**（`task1_mujoco_rviz.launch:18,79-80`，`unverified_candidate_node.cpp:111-116,133-134`）：
   - `parameters_.max_vx = 0.14 m/s`，`parameters_.max_vy = 0.0 m/s`（`control_noise[1] = 0.0`、`w_vy = 10.0` 彻底禁横移），`parameters_.max_wz = 0.50 rad/s`，`parameters_.max_reverse_vx = 0.0 m/s`（默认禁盲倒），`limits_.velocity = 0.75 rad/s`（6 轴臂速上限）。
2. **`IDLE` 连续航向缩放**（`unverified_candidate_node.cpp:1150-1152`，`deadend_escape_fsm.hpp:347-350`）：
   - 当 `dist_to_user_goal > 0.35 m`：`vx_heading_scale_idle = max(0, cos(yaw_err_abs))^1.5`（如 `yaw_err = 45°` → `0.595`；`60°` → `0.354`；`>= 90°` → **`0.0`**）。
3. **`IDLE` 臂姿收敛与头顶缩放 `arm_base_scale_idle`**（`unverified_candidate_node.cpp:1153-1180`）：
   - 初值：`armConvergenceBaseScale(want_compact_idle, max_arm_err_vert)` = `max_arm_err <= 0.25 ? 1.0 : clamp(1 - (err - 0.25)/1.50, 0.30, 1.0)`（`deadend_escape_fsm.hpp:354-357`）；
   - 按 `if / else if` 优先级覆写：
     1. **`initial_low_long_stow`**（`want_low_long_idle && err > 0.35 && (pose_hist <= 1 || t_goal < 12 s)`，`:1143-1146,1155-1165`）：
        - `c > 0.12 && !(narrow_ahead && err > 0.75)` → `max(scale, 0.55)`（`>= 0.077 m/s`）；
        - `c < 0.08` → `min(scale, 0.05)`（**`<= 0.007 m/s` — 跌入底层 `0.015 m/s` 死区！**）；
        - 其余 `[0.08, 0.12]` → `min(scale, 0.25)`（`<= 0.035 m/s`）；
     2. **`ceiling_height_exceeded`**（`:1166-1171`，`deadend_escape_fsm.hpp:199-204`）：
        - `ceilingTransitionBaseScale(scale, 0.14, 0.06)` → 锁定 `floor_scale = clamp(0.06 / 0.14, 0.25, 1.0) = 0.4286`（**`0.060 m/s`**）；
     3. **`want_low_long_idle || want_mid_height_idle`**（`:1172-1176`，`deadend_escape_fsm.hpp:161-174`）：
        - 调用 `idleMidLowArmBaseScale(want_mid_height_idle, effective_clearance_m, max_arm_err_vert)`：
          - `c >= 0.08 || err <= 0.45` → `1.0`；
          - `want_mid_height_idle && c >= 0.03` → **`0.65`**（`0.091 m/s`）；
          - 其余（`want_low_long_idle` 且 `c < 0.08 && err > 0.45`，或 `MID` 且 `c < 0.03`）→ **`0.05`（`0.007 m/s` — 跌入底层死区！）**；
     4. **`allow_vert_in_low_long && c > 0.12`**（`:1177-1180`）：`max(scale, 0.55)`（`>= 0.077 m/s`）。
   - **最终 `IDLE` 限幅**（`:1602-1605`）：
     - `solve_params.max_vx = 0.14 * vx_heading_scale_idle * arm_base_scale_idle`；
     - `solve_params.max_wz = 0.50 * arm_base_scale_idle`（**冲突点**：当 `arm_base_scale_idle = 0.05` 时，`max_wz` 也被压成 `0.025 rad/s`，刚过 `0.02 rad/s` 死区但远低于实机静摩擦转向门槛 `~0.18 rad/s`！）；
     - **当前版本已移除后处理 `msg.points.vx` 抬升**（`unverified_candidate_node.cpp:1788`，直接输出 `p.vx = u[0]`，确保与 MPPI 碰撞校验一致）。
4. **脱困态 & 动态障碍的 `max_vx` / `max_reverse_vx` 覆写**（`:1591-1595,1654-1694`）：
   - 动态障碍非空：`max_reverse_vx = 0.30 m/s`，`enable_reverse_prior = true`；
   - **`IN_PLACE_ADJUST`**：`max_vx = 0.14 * 0.65 = 0.091 m/s`，`max_wz >= 0.50`；`max_reverse_vx = inPlaceAdjustMaxReverseVx(use_low_long_mode, consecutive_mppi_failures_, adjust_clearance_m)`（`deadend_escape_fsm.hpp:211-219`）——**仅当 `consecutive_mppi_failures_ >= 3 && adjust_clearance_m < 0.03` 时返回 `0.10 m/s`，否则严格 `0.0 m/s`**；
   - **`BACKTRACK`**：`max_reverse_vx = 0.10 m/s`（`use_low_long_mode`），`max_vx = 0.14 m/s`；
   - **`COMPACT_TURN`**：`use_low_long_mode` 下 `max_reverse_vx = 0.0 m/s`，`max_vx = 0.14 m/s`，`max_wz >= 0.50`。

### 第 2 层：MPPI 层（`spline_dial_mppi.cu`）

- 采样节点与逐时刻控制截断（`:258-261,454-465,671-675`）：
  - `u[0] ∈ [-max_reverse_vx, max_vx]`，`u[1] ∈ [-0.0, 0.0]`，`u[2] ∈ [-max_wz, max_wz]`，`u[3..8] ∈ [-0.75, 0.75] rad/s`；
- 未知区限速（`:456-460,600-603,677-681`）：若 `unknown_fraction >= 0.10` 且 `hypot(u[0], u[1]) > 0.25 m/s`，按 `0.25 / speed` 等比缩速（当前 `max_vx = 0.14 < 0.25`，对前向不起作用，仅对 `0.30 m/s` 动态倒车可能生效）；
- 平滑代价（`:496`）：`smoothness_weight * Σ(u[d] - prev[d])^2`（`smoothness_weight = 0.60`，`u` 初值 `previous[9] = 0`，故 `step=0` 额外惩罚 `0.60 * u[d]^2`）。

### 第 3 层：50 Hz 安全护盾层（`safety_shield_node.cpp` + `safety_core.hpp`）

1. **轨迹跟踪前馈 + 反馈**（`safety_shield_node.cpp:170-183`）：
   - `requested.vx = desired.vx + 1.2 * e_lon`，`requested.vy = 0.0`；
   - `wz_lat = (|desired.vx| >= 0.02) ? clamp(sign(desired.vx) * 1.0 * e_lat, -0.30, 0.30) : 0.0`；
   - `requested.wz = clamp(desired.wz + 1.2 * angleDiff(desired.yaw, yaw) + wz_lat, -0.50, 0.50)`；
   - 速度上限截断：前进 `<= max_speed_ (0.14 m/s)`，倒车 `<= max(0.14, 0.30) = 0.30 m/s`；
   - 机械臂：`target_dq[j] = scale * clamp(desired.dq[j] + 2.0 * (desired.q[j] - arm_[j]), -0.80, 0.80)`（`:230`）。
2. **`protectionScale(clearance)` 减速曲线**（`safety_core.hpp:142-146`）：
   $$\text{scale}(c) = \begin{cases} 0.0 & c < 0.03\text{ m 或 NaN} \\ 0.25 + 0.75 \cdot \dfrac{c - 0.03}{0.07} & 0.03 \le c < 0.10\text{ m} \\ 1.0 & c \ge 0.10\text{ m} \end{cases}$$
   - **联动缩放**：底盘 `target_vx = scale * requested.vx`、`raw_target_wz = scale * requested.wz` 与机械臂 `target_dq = scale * ...` 同步乘 `scale`（`:216-217,230`）；
   - **冲突风险**：当 `requested.vx = 0.05 m/s` 且 `c = 0.035 m`（`scale = 0.30`）时，`target_vx = 0.015 m/s`，恰好落入 `go2w_mujoco_sim.py` 的 `<= 0.015 m/s` 死区被抹零！
3. **`raw_cloud_startup_escape` 缩放与最小角速度下限**（`safety_shield_node.cpp:200-227`，`safety_core.hpp:150-165`）：
   - 触发：`from_rest`（`|prev_vx| < 0.02 && |prev_wz| < 0.05`）且 `current_clearance < 0.03 m`，且未来 `0.20 s` 末点净空严格增 `> +3 mm` 且中间步不加深 `> 2 mm`；
   - `scale = max(scale, 0.35)`（`:204,280`）；
   - `applyStartupEscapeWzFloor(target_vx, raw_target_wz, 0.18, 0.50)`：仅当 `|target_vx| < 0.015 && |raw_target_wz| >= 0.045` 时，将 `|target_wz|` 抬升至 **`0.18 rad/s`**（同时放宽单步角加速度限幅至 `max(0.8*dt, 0.20)`，若 0.20 s 校验失败则关闭 `allow_wz_boost` 回退原值重试，`:218-227,283-284`）。
4. **加减速限幅**（`safety_shield_node.cpp:222,226-227,231`）：
   - 底盘线加速度 `±0.5 m/s²`（每 20 ms 步长 `±0.01 m/s`）；角加速度 `±0.8 rad/s²`（`±0.016 rad/s`，`wz_boosted` 时 `±0.20 rad/s`）；机械臂关节角加速度 `±2.0 rad/s²`（`±0.04 rad/s`）。
5. **`FORCE_REPLAN` 硬停**：`scale == 0` 或 4 次缩放迭代未收敛 → `halt()` 立即输出 `/cmd_vel = (0, 0, 0)`、臂锁当前角 `arm_` 并发布 `FORCE_REPLAN = true`（`:128-132,205,285,291`）。

### 第 4 层：桥接与底层 MuJoCo 仿真层（`go2w_move_bridge.py` + `go2w_mujoco_sim.py`）

1. **`go2w_move_bridge.py`**（`task1_mujoco_rviz.launch:43-50`，`mobile_control.py:392-401`）：
   - 截断 `vx ∈ [-0.30, 0.30]`、`vy ∈ [-0.15, 0.15]`、`vyaw ∈ [-0.40, 0.40]`（**注意：护盾上限 `0.50 rad/s` 在桥接层会被削顶到 `0.40 rad/s`！**）；超 `0.30 s` 无指令自动发 `(0, 0, 0)`。
2. **`go2w_mujoco_sim.py` 速度死区、前馈补偿与反失速积分**（`go2w_mujoco_sim.py:324-357`）：
   - 着陆静止期：`data.time < 1.50 s` 强锁 `commands = [0, 0, 0]`、`arm_target = start_arm`；
   - Watchdog：超 `0.30 s` 无 `/go2w/move_command` 置零（`:503-506`）；
   - **硬速度死区与偏置映射**（`:330-350`）：
     - **`|cmd_vx| <= 0.015 m/s` → `eff_vx = 0.0`**（硬死区归零！）；
     - `cmd_vx > +0.015 m/s` → `eff_vx = 0.115 + 1.05 * (cmd_vx + _vx_trim)`；其中反失速积分 `_vx_trim` 仅在 `cmd_vx >= 0.06 && v_act < 0.06` 时按 `+0.0045 * (cmd_vx - v_act)` 累积至上限 `0.16`，否则每步衰减 `-0.004`；
     - `cmd_vx < -0.015 m/s` → `eff_vx = -(0.185 + 1.05 * |cmd_vx|)`（`_vx_trim` 清零）；
     - `eff_vy = 0.0`（强制丢弃横移）；
     - **`|cmd_wz| <= 0.02 rad/s` → `eff_wz = 0.0`**；否则 `eff_wz = 1.15 * cmd_wz`（**注意：`wz` 无静摩擦偏置补偿！**）；
   - **`traced_actor.pt` 实机静摩擦起步门槛**（由上述死区与实测结论可知）：
     - 线速度：输入 `cmd_vx <= 0.015 m/s` 被死区直接抹零；`cmd_vx > 0.015 m/s` 经 `+0.115` 前馈偏置后可起步（倒车经 `-0.185` 起步）；但在 `[0.016, 0.030] m/s` 低速区，实测物理推进仍常落入 `< 0.03 m/s` 蠕行并触发看门狗；
     - 角速度：由于 `eff_wz = 1.15 * cmd_wz` 无偏置补偿，叠加 `1.2 kg` 1.5 m 木杆惯量与四轮地面对抗，**`|cmd_wz| < 0.12–0.18 rad/s` 在纯原地转向时基本拧不动机身**（这也是 `applyStartupEscapeWzFloor` 专门把逃逸下限标定为 `0.18 rad/s` 的原因，`safety_core.hpp:159-160`）。

---

## 5. MPPI 代价函数、多模态采样池与拒样 / 侵入逃逸机制

源文件：`src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh`、`src/go_planner_mppi/src/spline_dial_mppi.cu`、`src/go_planner_common/include/go_planner_common/robot_kinematics.cuh`。

### 5.1 视界与优化配置（`task1_mujoco_rviz.launch` 生效值）
- `samples = 512`，`iterations = 3`，`kSplineKnots = 5`（Catmull-Rom 样条，`:88-100`），`kHorizonSteps = 25`；
- 非均匀时域（`use_nonuniform_dt = true`，`:752-761`）：前 `10 × 0.08 s = 0.80 s` + 后 `15 × 0.16 s = 2.40 s` = **`3.20 s`**；
- 退火调度（`:988-992`）：第 `iter` 轮温度 `T = 8.0 / (1 + 0.35 * iter)`，噪声 `sigma * 0.65^iter`（初始 `control_noise = [0.18, 0.0, 0.35, 0.20, 0.20, 0.20, 0.18, 0.18, 0.18]`，窄区/切姿时臂噪声底线抬升至 `0.42`，`unverified_candidate_node.cpp:1625-1627`）；
- 权重更新（`:701-721`）：`nominal_new = clamp(nominal + 0.65 * Σ(w_i * (u_i - nominal)) / Σw_i)`，`w_i = exp(-min(80, (J_i - J_min) / T))`，**仅累加 `valid[i] == 1` 的样本**；最终输出 3 轮迭代中代价最低的单个 `valid` 样本（`record_best_kernel`, `:658-682`）。

### 5.2 全部代价项公式、当前生效权重与典型量级

设总步长 $H = 25$、总时域 $T_H = 3.20\text{ s}$、几何球数 $G = 10 + N_{\text{payload}}$（3 底盘球 + 7 臂连杆球 + 约 96 木杆采样球 $\approx 106$ 球），总时空检查点数 $N_{\text{chk}} = (H+1)\cdot G \approx 2756$。

| 代价项 | 精确公式（源码行号） | `task1` 当前生效权重 | 典型量级（单条 3.2 s 轨迹） |
|---|---|---|---|
| **过程位置跟踪** | $\sum_{t=0}^{24} w_{\text{pos}} \cdot d_{xy,t}^2 \cdot \Delta t_t$ (`spline_dial_mppi.cu:502-503`) | `goal_position_weight = 12.0` (`unverified_candidate_node.cpp:123`) | 子目标距 `0.8–1.4 m` 时约 **`20 ~ 60`** |
| **终端 3D 位置** | $w_{\text{pos}} \cdot (\Delta x_H^2 + \Delta y_H^2 + \Delta z_H^2)$ (`:605-611`) | `12.0` | `0.5–1.0 m` 残差时约 **`3 ~ 12`** |
| **木杆质心耦合进度** | $w_{\text{pp}} w_{\text{pos}} \left[\sum_{t} d_{\text{com},t}^2 \Delta t_t + d_{\text{com},H}^2\right]$ (`:504-507,612-615`) | `payload_progress_weight = 0.15` → 有效权重 `1.8` (`cuh:93`) | 约 **`3 ~ 10`** |
| **终端航向误差** | $w_{\text{yaw}} \cdot \text{wrap}(\psi_{\text{goal}} - \psi_H)^2$ (`:611`) | `IDLE` 默认 `1.5` (`cuh:91`)；`yaw_err > 0.52` 渐增至 `5.0` (`node.cpp:1606-1610`)；`IN_PLACE_ADJUST=5.0`；`BACKTRACK=1.0`；`COMPACT_TURN=6.0` | 偏航 `0.5–1.5 rad` 时 **`0.4 ~ 13.5`** |
| **终端 6 轴臂姿** | $w_{\text{arm}} \sum_{j=0}^{5} (q_{\text{goal},j} - q_{H,j})^2$ (`:616`) | `launch` 默认 `0.05`，但运行时由 `adaptive_arm_w` 覆盖：贴障 **`0.20–0.50`**，`IN_PLACE_ADJUST` **`0.35`**，开阔 **`1.50–2.30`**，竖杆保持 **`>= 1.20`**，越顶高 **`3.5`** | `ΣΔq² = 1.0–4.0` 时：贴障 **`0.2–2.0`**；开阔 **`1.5–9.2`**；越顶高 **`3.5–14.0`** |
| **软净空排斥** | $w_{\text{soft}} \left[\frac{1}{N_{\text{chk}}}\sum_{c \in [0.03, s)} (s - c)^2 + 0.5 \cdot \max(0, s - \max(c_{\min}, 0.03))^2\right]$ (`:545-548,607-608`) | `soft_clearance_m = 0.18 m`，`w_soft_clearance = 60.0` (`launch:83-84`) | 贴壁 `c_min = 0.03 m` 时第二项 **`0.675`**，全轨迹紧贴总计上限约 **`~1.3–2.0`** |
| **控制平滑度** | $w_{\text{sm}} \sum_{t=0}^{24} \sum_{d=0}^{8} (u_{t,d} - u_{t-1,d})^2$（$u_{-1}=0$，`cu:496`） | `smoothness_weight = 0.60` (`launch:85`；楼梯 `0.05`) | 平稳行驶 **`0.05 ~ 0.8`**；剧烈抖动可达 **`2 ~ 5`** |
| **底盘控制正则** | $\sum_{t=0}^{24} (w_{vx} u_0^2 + w_{vy} u_1^2 + w_{wz} u_2^2)$（无 `sdt` 因子，`:522`） | `w_vx = 0.02`，`w_vy = 10.0`，`w_wz = 0.22` (`launch:86`；`BACKTRACK=0.5`, 楼梯 `0.60`) | `vx=0.14` 约 `0.01`；`wz=0.5` 约 **`1.38`** |
| **臂关节速度阻尼** | $w_{\text{av}} \sum_{t=0}^{24} \left(\sum_{j=0}^{5} u_{3+j}^2\right) \Delta t_t$ (`:523-527`) | `w_arm_vel = 0.22` (`launch:88`；越顶高 `<= 0.08`；起步 `<= 0.05`；动态 `>= 0.55`) | 快速转臂 `0.5 rad/s` 时 **`0.2 ~ 1.0`** |
| **WBC 质心死区铰链** | $w_{\text{hinge}} \sum_t (\max(0, |x_b|-0.25)^2 + \max(0, |y_b|-0.15)^2)\Delta t_t$ (`:513-517`) | `w_com_hinge = 0.4`（楼梯 `1.0`，`cuh:96`, `node.cpp:1649`） | 约 **`0.0 ~ 0.2`** |
| **WBC 转向惯量耦合** | $w_{\text{iner}} \sum_t (x_b^2 + y_b^2) u_2^2 \Delta t_t$ (`:518-520`) | `w_com_inertia = 0.3` (`cuh:97`) | 约 **`0.0 ~ 0.15`** |
| **未知区风险** | $w_{\text{unk}} \cdot \text{unknown\_fraction}$ (`:599,610`) | `w_unknown = 4.0` (`node.cpp:139`) | 未知占比 `15%` 时 **`0.60`** |
| **侵入 / 硬约束惩罚** | 静态/动态 `c < 0.03` (`step>0`) 每球每次 `+200 + 1500*(0.03-c)` (`:541-544`)；自碰 `+120 + 300*(0.02-d)` (`:567`)；关节越界 `+100 + 25*over` (`:463`)；无支撑 `+500` (`:471`)；地形超坡/高差 `+250` (`:492`) | 固定常量（注：侵入逃逸合法样本虽 `valid=1`，仍承担 `200+` 惩罚迫使其尽快拉出 `< 0.03 m`！） | 触发即 **`200 ~ 5000+`** |

### 5.3 8 组 6-DOF 种子姿态与 Pools A / B / C 样本分配

**8 组验证种子**（FK 计算基准：`base_z = 0.439 m`，水平机身，`robot_kinematics.cuh:95-118` & `spline_dial_mppi.cu:282-319`）：

| 种子名 | 6 轴关节角 `[q1, q2, q3, q4, q5, q6]` (rad) | 木杆中心线高度 `rod_z` (m) | 木杆横向 `rod_y` (m) | 层级定位 |
|---|---|---|---|---|
| `kHomoLow` | `[-2.3115, 0.0832, -0.0400, 1.6444, 0.7351, 1.5456]` | `[0.776, 0.777]` | `[-0.173, -0.165]` | **LOW**（XZ 矢状面同伦低平杆） |
| `kLowRight` | `[-0.5784, 0.0800, -0.0800, 1.5355, -0.9888, 1.5168]` | `[0.785, 0.786]` | `[-0.174, -0.174]` | **LOW**（右侧低平杆） |
| `kMidCentered` | `[0.0000, 0.3731, -1.0261, 0.0000, -0.8040, 1.5708]` | `[1.161, 1.201]` | `[-0.000, +0.000]` | **MID**（居中收肘越台） |
| `kMidSideRight` | `[-1.0866, 1.3856, -1.7811, 1.1268, -0.6947, 1.4646]` | `[1.141, 1.261]` | `[-0.600, -0.040]` | **MID**（右偏借空间） |
| `kMidSideLeft` | `[0.9866, 1.4535, -1.7136, -0.5744, -0.6654, 0.7711]` | `[1.141, 1.261]` | `[+0.216, +0.424]` | **MID**（左偏借空间） |
| `kHomoVert` | `[-2.4500, 0.0400, -0.7640, 1.5083, 1.1494, 1.1410]` | `[0.284, 1.640]` | `[-0.173, -0.016]` | **HIGH**（XZ 矢状面同伦竖杆） |
| `kVertPos` | `[-0.0870, 1.4143, -1.7817, 0.3970, 0.4873, 1.2160]` | `[0.331, 1.831]` | `[-0.000, -0.000]` | **HIGH**（传统全竖杆 +） |
| `kVertNeg` | `[-0.0967, 1.4120, -1.7795, 0.4377, 0.4950, -1.9614]` | `[0.331, 1.831]` | `[+0.000, +0.000]` | **HIGH**（传统全竖杆 -） |

**样本分配比例**（总样本 `N = 512`，`spline_dial_mppi.cu:264-388`）：
- **Sample `0`**（1 条，无噪声）：当前 `nominal`（热启动前移或冷启动直线/转角种子），其 `valid[0]` 记为 `nominal_valid`（`:626-631,999`）；
- **Nominal 探索池**（`sample ∈ [1, 357]`，**70% = 358 条**含 Sample 0）：`nominal + N(0, sigma)`；
- **Pool A（10% = 51 条，`sample ∈ [358, 408]`，`:321-342`）**：A* 巡航（`cold_vx, 0, cold_wz`）+ 12 种多高度换姿先验（含 4 种前 2 个样条节停步收臂 `tuck_then_go`），覆盖 `kHomoLow` (0,2)、`kHomoVert` (1,3)、`kMidCentered` (4,7)、`kMidSideRight` (5)、`kMidSideLeft` (6)、`kVertPos` (8,9)、`kVertNeg` (10)、`kLowRight` (11)；前 12 条零噪声，其余底盘 `0.5x` / 臂 `1.0x` 噪声；
- **Pool B（10% = 51 条，`sample ∈ [409, 459]`，`:343-360`）**：紧急停底盘（`vx=vy=wz=0`，零噪声）+ 9 种纯避障变姿（0=保持当前臂姿，1..8 对应上述 8 组种子）；前 9 条零噪声，其余臂 `1.3x` 噪声；
- **Pool C（10% = 52 条，`sample ∈ [460, 511]`，`:361-386`）**：
  - 仅当 `enable_reverse_prior && max_reverse_vx > 1e-4` 时启用（7 种倒车 + 变姿先验，`base_vx ∈ [-0.9*rev, -0.8*rev]`，前 7 条零噪声）；
  - 正常前向导航（`enable_reverse_prior == false`）时，**自动并回 Nominal 探索池**（此时 Nominal 实际占 **80%**）。

### 5.4 硬约束拒样与“为何 `clearance < 3 cm` 时仍返回 `nominal_valid = 1`”

1. **五类硬拒样判据**（`first_failure` 原因码：`1=unknown` [现仅作代价不硬拒], `2=no_support`, `3=below_clearance`, `4=other/bounds/joint_limit`, `5=self_collision`）：
   - **关节限位（`reason=4`，`:461-465`）**：任意步积分 `next = q + dq * sdt` 超出 URDF 限位 `[-2.618..2.168, 0..3.14, -2.967..0, -1.745..1.745, -1.22..1.22, -2.0944..2.0944]` 即 `path_bad = 1`；
   - **支撑面与地形（`reason=2`，`:470-494`）**：`support_valid == 0`、单步高差 `> 0.18 m`、`normal_slope > 0.45 rad`、或（非 `<= 3.5 cm` 减速带且）`edge_slope > 0.45 rad` 即 `path_bad = 1`；
   - **自碰撞（`reason=5`，`:551-570`）**：每个木杆球 (`i >= 10`) 与 3 底盘球 + 5 近端连杆球 (`j = 0..7`，排除 `link5/link6`) 的球面间距需 `>= min_self_clearance (0.02 m)`；`step == 0` 仅拒绝真穿透 (`self_dist < 0`)，所有 `step > 0` 严格拒绝 `< 0.02 m`；
   - **越界（`reason=4`，`:218-219`）**：离开 `10 m × 10 m × 4 m` 局部体素窗即拒绝；
   - **动态椭圆（`reason=3`，`:221-242`）**：`step <= 1` 允许 `>= -0.05 m`，`step >= 2` 严格要求 `>= 0.03 m`。
2. **静态 ESDF 硬净空与侵入逃逸逻辑（为何 `clearance < 3 cm` 仍可能 `nominal_valid = 1`！）**（`spline_dial_mppi.cu:199-220,433-447,617-618`）：
   - Rollout 开始前先计算不可变当前帧 `step = 0` 所有球在 3D ESDF 中的最小净空 `start_static_min`（`:436-447`）；
   - `check_sphere()` 的逐帧硬门槛 `static_hard_min` 为（`:210-217`）：
     $$\text{static\_hard\_min}(\text{step}) = \begin{cases} -0.15\text{ m} & \text{step} = 0 \\ 0.03\text{ m} & \text{step} \ge 1 \text{ 且 } \text{start\_static\_min} \ge 0.03\text{ m} \\ \text{start\_static\_min} - 0.002\text{ m} & 1 \le \text{step} \le 3 \text{ 且 } \text{start\_static\_min} < 0.03\text{ m} \\ \min(0.03,\; \text{start\_static\_min} + 0.03)\text{ m} & \text{step} \ge 4 \text{ 且 } \text{start\_static\_min} < 0.03\text{ m} \end{cases}$$
   - **关键机制后果**：
     - 当机器人贴壁使 `start_static_min = 0.015 m < 0.03 m` 时，只要 Sample 0（`nominal`）在第 1–3 步维持 `>= 0.013 m` 且第 4–25 步恢复到 `>= 0.03 m`（例如微幅原地扭转或摆臂），`sphere_safe` 全程为 `true` → **`valid[0] == 1`（`nominal_valid = 1`）**，`candidate.valid = true`，且上报的全轨迹最小净空 `predicted_clearance = min(step 0..25) = 0.015 m`（包含 `step=0`）！
     - 由此与 FSM 产生**直接架构冲突**：规划器看到 `candidate.valid == true` 后将 **`consecutive_mppi_failures_` 清零为 `0`**（`unverified_candidate_node.cpp:1763`），导致 `inPlaceAdjustMaxReverseVx`（要求 `consecutive_mppi_failures_ >= 3 && clearance < 0.03`）永远以为“MPPI 有解、未顶墙”，从而**拒绝解锁倒车**；与此同时，50 Hz 护盾在更精细的原始点云上检出 `raw_preview_clearance = 0.019–0.025 m < 0.03 m`，直接把 MPPI 的前向逃逸轨拦成 `(0, 0)`，形成死锁。

---

## 6. 50 Hz 安全护盾（`safety_shield_node`）仲裁规则

源文件：`src/go_planner_control/src/safety_shield_node.cpp`、`src/go_planner_control/include/go_planner_control/safety_core.hpp`。

### 6.1 护盾净空计算方式 vs MPPI 3D ESDF 的核心差异

| 维度 | 50 Hz 安全护盾（`rawPreviewClearance`, `safety_core.hpp:105-138`） | 30 Hz MPPI（`lookup_clearance`, `spline_dial_mppi.cu:102-113`） |
|---|---|---|
| **数据源** | 最新一帧 `/cloud_registered` **原始连续 3D 点云**（未体素化、无时序衰减） | `GpuCircularMap` **5 cm 离散体素 3D ESDF**（`uint8_t` 厘米量化，最大 2.55 m） |
| **地面过滤** | 硬截断丢弃 `p.z <= (odom.z - nominal_height_) + 0.03 m`（`safety_core.hpp:119`） | 依赖建图 log-odds 与 `support_layer`；地面点仍可能写入低层 ESDF |
| **自身滤波** | 强制 `filter_current_self_returns_ = false`（启用执行时禁止开启，`:33-34`） | 仅把 `self_mask` 作为语义豁免（不污染 ESDF，但也不标记为自由空间） |
| **几何模型** | 相同 106 球（3 底盘 `r=0.26` + 7 臂连杆 + 96 木杆采样球，`:95-107`） | 相同 106 球（`spline_dial_mppi.cu:171-191`） |
| **前瞻时域** | **2 阶段共 `0.20 s`**：名义轨迹前瞻 `4 × 0.05 s` (`:188-195`) + 实际加减速后指令前瞻 `8 × 0.025 s`（正常模式下额外叠加 1 周期延迟分支 `delayed`，`:237-269`） | 全视界 **`3.20 s`**（25 步），基于 `step_dt` 离散节点 |
| **精度偏差** | 连续毫米级精确欧氏距离，常比 5 cm 量化 ESDF 严格 `1–3 cm`（例如 ESDF 报 `0.035–0.040 m`，原始点云实测 `0.019–0.025 m`） | 5 cm 栅格中心量化 + 厘米截断，存在 `±2.5 cm` 离散误差 |

### 6.2 护盾全部输出状态仲裁表（按 `timerCallback` 严格执行顺序，`safety_shield_node.cpp:133-296`）

| 优先级 | `shield_state` `reason` 字符串 | 精确触发条件（行号） | `/cmd_vel` 动作 | 机械臂指令动作 | `FORCE_REPLAN` |
|---:|---|---|---|---|---|
| 1 | `disabled_no_actuation` | `enable_actuation == false` (`:137`) | 不发布 | 不发布 | `false` |
| 2 | `hold_cloud_stale` | `!have_cloud_` 或点云龄 `> 0.35 s` (`kCloudFreshnessS=0.35`，注：回调入口 `:52` 仍校验入站瞬时龄 `<= 0.20 s`!) (`:139`) | 立即置 `(0,0,0)` | 锁当前 `arm_` (`dq=0`) | **`true`** |
| 3 | `hold_odom_stale` | `!have_odom_` 或 `/lio/odom` 龄 `> 0.15 s` (`:140`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 4 | `hold_joints_stale` | `!have_joints_` 或 `/joint_states` 龄 `> 0.08 s`（回调入口 `<= 0.10 s`）(`:73,141`) | `(0,0,0)` | 不发（关节过旧） | **`true`** |
| 5 | `goal_reached` / `raw_cloud_stationary_below_clearance_force_replan` | `have_goal_ && dist_xy(pos, goal) <= 0.05 m` (`:148-154`) | `(0,0,0)` | 锁当前 `arm_` | `c < 0.10` 时 `true`，否则 `false` |
| 6 | `hold_candidate_stale_or_missing` / `hold_candidate_stale_raw_hazard_force_replan` | `!have_trajectory_` 或轨迹龄 `> 0.40 s` (`max_trajectory_age_`) (`:155-160`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 7 | `hold_trajectory_suffix_exhausted` | `elapsed + 0.20 >= trajectoryDuration` (`:162-163`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 8 | `hold_trajectory_tracking_error` | `hypot(des.xy - pos.xy) > 0.20 m \|\| \|yaw_err\| > 0.35 rad` (`:165-166`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 9 | `hold_arm_tracking_error` | 任一关节 `\|des.q[j] - arm_[j]\| > 0.25 rad` (`:167-168`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 10 | `raw_cloud_below_clearance_force_replan` | 名义前瞻净空经 `protectionScale` 后 `scale == 0`（即 `nominal_clearance < 0.03 m` 且不满足 `nominal_startup_escape`）(`:199-205`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 11 | `raw_cloud_actual_command_below_clearance_force_replan` | 经加减速限幅后的 0.20 s 实际前瞻 `revised_scale <= 0`（且 `wz_boosted` 回退后仍失败）(`:283-287`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 12 | `raw_cloud_scaling_unsettled_force_replan` | 4 次 `scale` 迭代未收敛 (`:211,291`) | `(0,0,0)` | 锁当前 `arm_` | **`true`** |
| 13 | **`raw_cloud_startup_escape`** | `from_rest && current_clearance < 0.03` 且名义与实际前瞻均满足 `end > cur + 3 mm && min >= cur - 2 mm` (`:200,274-282,294`) | 按 `scale >= 0.35` 输出，纯转向时 `\|wz\|` 抬升至 `>= 0.18 rad/s` | 按 `scale` 联动执行 `q, dq` | **`false`** |
| 14 | **`raw_cloud_slowdown`** | 通过前瞻校验且 `0.25 <= scale < 1.0`（对应 `0.03 <= clearance < 0.10 m`）(`:295`) | 按 `scale ∈ [0.25, 1.0)` 缩放 + 加速度限幅输出 | 按同 `scale` 联动缩放 `dq` | **`false`**（仅 `scale <= 0 \|\| clearance < 0.03` 才为 `true`，`:293`） |
| 15 | **`tracking_discrete_candidate`** | 通过前瞻校验且 `scale == 1.0`（`clearance >= 0.10 m`）(`:295`) | 全速前馈+反馈跟踪（限幅 `vx <= 0.14`, `\|wz\| <= 0.50`） | 全速 `dq = clamp(des.dq + 2*(des.q - arm), ±0.80)` | **`false`** |

---

## 附录：当前架构中已暴露的 4 处显式跨层冲突摘要（供架构师重点审阅）

1. **护盾硬停 ↔ MPPI 侵入逃逸 ↔ FSM 倒车门控三方死锁**：
   - `spline_dial_mppi.cu:214-216` 允许 `start_static_min < 0.03 m` 时吐出 `valid=1`（`nominal_valid=1`），导致 `unverified_candidate_node.cpp:1763` 把 `consecutive_mppi_failures_` 归零；
   - `deadend_escape_fsm.hpp:211-219` 要求 `consecutive_mppi_failures_ >= 3 && clearance < 0.03` 才在 `IN_PLACE_ADJUST` 解锁倒车，而规划器不读 `shield_state`，不知道 50 Hz 护盾正因原始点云 `0.019–0.025 m < 0.03 m` 持续 100% 硬停 `/cmd_vel = (0, 0)`；
   - 3 轮超时后 `BacktrackBudget`（`3/3`）耗尽且不再重置，进入永久 `IDLE ↔ IN_PLACE_ADJUST` 零速死循环。
2. **规划器 `0.05x` 限速 ↔ 护盾 `0.25x` 缩放 ↔ 底层 `0.015 m/s` / `~0.18 rad/s` 静摩擦死区叠加**：
   - `LOW` 模式（含起点折叠期）在 `c < 0.08 && err > 0.45` 时把 `max_vx` 压到 `0.007 m/s`、`max_wz` 压到 `0.025 rad/s`，直接落入 `go2w_mujoco_sim.py:330` 的 `<= 0.015 m/s` 硬死区和 `traced_actor.pt` 转向静摩擦区，造成起步短停与看门狗拉锯。
3. **护盾 `cloudCallback` 入站门槛 (`0.20 s`) 与 `timerCallback` 新鲜度门槛 (`0.35 s`) 不一致**：
   - `safety_shield_node.cpp:52` 仍写死 `.20`，而 `:139` 已放宽至 `kCloudFreshnessS = 0.35`（`safety_core.hpp:10`）；当 10 Hz 雷达链路抖动在 `201–349 ms` 时，入站回调直接丢帧置 `have_cloud_ = false`，导致 `:139` 仍触发 `hold_cloud_stale`。
4. **护盾与桥接层 `max_wz` 上限不对齐**：
   - 规划器与护盾允许 `|wz| <= 0.50 rad/s`（`unverified_candidate_node.cpp:114`，`safety_shield_node.cpp:180`），但 `go2w_move_bridge`（`task1_mujoco_rviz.launch:48`）硬截断在 `max_vyaw = 0.40 rad/s`，导致护盾按 `0.50 rad/s` 做的 0.20 s 前瞻轨迹与实际送入 MuJoCo 的角速度存在削顶偏差。
