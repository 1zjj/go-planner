# New 1F 5-Stage Layout — Strictly Read-Only Full Diagnosis Report

- **Session**: `ROS_MASTER_URI=http://127.0.0.1:11419` (`roslaunch` PID `1767966`, log dir `/home/roy/.ros/log/d6e73df8-f77a-11f1-9f1c-59164b2ecfee`, task log `task-3290.log`)
- **World Anchor Alignment**: `t = [-0.998, 0.000, -0.438]`, `dyaw = -0.001 rad` → `x_sim ≈ x_lio + 1.00`, `y_sim ≈ y_lio`, `z_sim ≈ z_lio + 0.438`
- **Goal Issued**: `t0 = 1797224294.494 s` (`Position(19.773, 2.666, 0.000)` in `world`, yaw `0.691 rad`)
- **Audit Mode**: Strictly read-only (zero code/config/scene edits; port `11419` process left running undisturbed; `/home/roy/go_local_ws` and port `11314` untouched).

---

## 1. 完整时间线切片（从起步 → 关卡 1 → 关卡 2 → 关卡 3 卡死）

> **关键发现**：机器人并非最终卡死在关卡 2，而是经历了 **阶段 A（起步原地调臂 26.7 s）→ 阶段 B（关卡 1 Z 弯停顿 50 s，随后通过）→ 阶段 C（关卡 2 横梁+交错矮墩滞留 105 s，随后通过）→ 阶段 D（关卡 3 工作台左侧 `0.90 m` 通道 `x_sim = 8.25 m` 永久卡死）**。

### 阶段 A：起步原地调臂（`t+0.0s ~ t+26.7s`，持续 `26.7 s`）

| 相对时间 | ROS 时间戳 | 位置 `lio (x, y)` / `sim (x, y)` | 事件 / 日志摘要 |
|---:|---:|---|---|
| `t+0.0s` | `1797224294.494` | `(0.00, 0.00)` / `(1.00, 0.00)` | 下发目标 `(19.773, 2.666, 0.000)`，`Unverified candidate 1: clearance 0.215 m` |
| `t+0.0s ~ t+24.2s` | `4294.5 ~ 4318.7` | `(0.00~0.02, 0.00)` / `(1.00~1.02, 0.00)` | `escape_state = 0 (IDLE)`，连续生成有效候选，预测净空 `clearance_m = 0.105 ~ 0.380 m`，但底盘 `vx/wz ≈ 0`，24.5 s 内仅移动 `0.02 m` |
| `t+24.5s` | `1797224318.996` | `(0.02, 0.00)` / `(1.02, 0.00)` | `[PlannerFSM] escape_state 0 -> 6 (IN_PLACE_ADJUST)`，`yaw=0.01`, `overhead_clear=1`, `w_ahead=0.50`, `pose_hist=1` |
| `t+26.7s` | `1797224321.229` | `(0.14, 0.00)` / `(1.14, 0.00)` | `[PlannerFSM] escape_state 6 -> 0 (IDLE)`（前移 `0.12 m` 触发 `recovered_forward`），开始正式加速起步 |

- **为什么起步底盘 24.5 s 几乎不前进？**
  1. `unverified_candidate_node.cpp:L1084-L1085`：`initial_low_long_stow = want_low_long_idle && (max_arm_err_vert > 0.35) && (pose_history_.size() <= 1)`。初始 `START_ARM`（`q1=+0.046` 横置）到 `kHomotopicLowLongArm`（`q1=-2.312` 纵置）初始臂角差 `Δq1 = 2.358 rad > 0.35 rad`，且 `pose_history_.size() == 1`；
  2. `unverified_candidate_node.cpp:L1094-L1096` 与 `L1509-L1511`：命中 `initial_low_long_stow` 时把 `arm_base_scale_idle` 强压至 `0.05`，导致 `solve_params.max_vx = 0.14 * 0.05 = 0.007 m/s`（低于 `go2w_mujoco_sim.py` 底层 `0.015 m/s` 死区），底盘被硬按在原地等待 6 轴折叠；
  3. 超过 `20.0 s` 后（`L1151` `initial_start_stow_grace` 到期），`WholeBodyProgressWatchdog` 经过 `4.5 s` 窗（`t+24.5s`）触发 `0 -> 6 (IN_PLACE_ADJUST)`，而 `IN_PLACE_ADJUST`（`L1563`）把 `max_vx` 放开到 `0.14 * 0.65 = 0.091 m/s`，底盘才立刻前移 `0.12 m`（`t+26.7s`）打破起步锁死。

---

### 阶段 B：关卡 1（Z 型 1.12 m 窄折弯）进弯停顿（`t+41.6s ~ t+91.5s`，停顿 `49.9 s`，随后于 `t+91.5s ~ t+129s` 通过）

| 相对时间 | 位置 `lio (x, y)` / `sim (x, y)` | `yaw` | `overhead_clear` | `w_ahead` | 状态转移 / 关键现象 |
|---:|---|---:|---:|---:|---|
| `t+41.6s` | `(1.89, 0.11)` / `(2.89, 0.11)` | `0.37` | **`1`** | `0.45` | `0 -> 6 (IN_PLACE_ADJUST)`，位于 Z 弯第一拐角入口（`x_sim ∈ [2.74, 3.86]`），`clearance = 0.015 m` |
| `t+46.1s` | `(1.90, 0.11)` / `(2.90, 0.11)` | `0.38` | `1` | `0.45` | 第 1 次 `[PlannerTabu] r=0.60 p=4.0 ttl=45.0`；`6 -> 2 (BACKTRACK)` |
| `t+50.1s ~ t+58.2s` | `(1.88~1.89, 0.11)` / `(2.88~2.89, 0.11)` | `0.39 -> 0.41` | `1` | `0.45` | `2 -> 3 (COMPACT_TURN)` → `3 -> 0 (IDLE)`（耗时 8.1 s） |
| `t+61.3s ~ t+69.9s` | `(1.94~1.97, 0.13~0.14)` / `(2.94~2.97, 0.14)` | `0.45 -> 0.50` | `1` | `0.50` | 第 2 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0` |
| `t+73.0s ~ t+91.5s` | `(1.98~1.93, 0.15~0.13)` / `(2.98~2.93, 0.13)` | `0.51 -> 0.62` | `1` | `0.50` | 第 3 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0`；至 `t+91.5s` 偏航转至 `yaw = 0.62 rad`，随后成功拉起竖杆穿出关卡 1（`t+91.5s ~ t+129.1s`，全程 `clearance = 0.015 ~ 0.125 m`，无 `no_candidate_passed`） |

- **停顿根因（对照当前源码）**：
  1. `overhead_clear` 全程正确为 **`1`**（OBB 过顶检测已生效，未被 `1.12 m` 两侧实墙误挡）；
  2. 但当前代码**未合入** `ahead_turn_angle_rad`（全仓检索 `0` 命中），进弯前不会提前预抬杆；
  3. 仅依赖 `unverified_candidate_node.cpp:L1049-L1059` 的**当前航向误差**触发 `vert_in_low_long_active_`（需 `yaw_err_abs > 0.55 rad` 且 `in_tight_sbend` 持续 `0.25 s`），而且在 `t+41.6s` 进入 `IN_PLACE_ADJUST` 后，`L1064` 在非 `IDLE` 状态立即把 `vert_in_low_long_active_` 复位为 `false`，导致退出 `IN_PLACE_ADJUST / COMPACT_TURN` 回到 `IDLE` 时如果 `yaw_err_abs` 尚未超过 `0.55 rad`，`want_low_long_idle` 又立即把机械臂往低平姿回拉（`arm_goal_weight = 6.0 ~ 12.0`），反复拉锯 3 轮（50 s）才完成抬杆过弯。
  4. 注：`[PlannerTurn]` 全程 0 触发（`rosout.log` 与 `task-3290.log` 均 0 条），说明 `yaw_err_abs` 在 `IDLE` 阶段始终未超过 `0.70 rad` 边沿门槛（`L1034`）。

---

### 阶段 C：关卡 2（`0.95 m` 悬空横梁 + 交错 `0.70 m` 矮墩）长时间滞留（`t+130.6s ~ t+235.4s`，持续 `104.8 s`，随后缓慢挤过）

| 相对时间 | 位置 `lio (x, y)` / `sim (x, y)` | `yaw` | `overhead_clear` | `w_ahead` | 状态转移 / 拒绝诊断 |
|---:|---|---:|---:|---:|---|
| `t+130.6s ~ t+139.3s` | `(4.73 -> 4.51, 1.44 -> 1.53)` / `sim (5.73 -> 5.51, 1.44 -> 1.53)` | `-0.28 -> -0.33` | **`0`** | `0.50~0.58` | 抵达横梁西侧（`x_sim=5.95`），第 1 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0` |
| `t+141.0s` | `(4.51, 1.53)` / `sim (5.51, 1.53)` | `-0.33` | `0` | `0.58` | 唯一 1 次 `no_candidate_passed`：`rejected(unk/no_sup/clr/self/oth)=0/0/512/0/0`，`best_rejected(sample/step/geom/reason)=483/0/2/3`（前底盘球 `gi=2` step=0 低于净空） |
| `t+149.7s ~ t+158.3s` | `(4.95 -> 4.85, 1.33 -> 1.41)` / `sim (5.95 -> 5.85, 1.33 -> 1.41)` | `-0.50 -> -0.53` | `0` | `0.54~0.57` | 第 2 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0` |
| `t+166.2s ~ t+174.9s` | `(5.05 -> 5.06, 1.27)` / `sim (6.05 -> 6.06, 1.27)` | `-0.60` | `0` | `0.58` | 第 3 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0`（已进入 `0.95 m` 横梁正下方 `x_sim ∈ [5.95, 6.30]`，消耗完 `BacktrackBudget` 3/3 次！） |
| `t+177.9s ~ t+235.4s` | `(5.06 -> 5.16, 1.27 -> 1.19)` / `sim (6.06 -> 6.16, 1.19)` | `-0.60 -> -0.63` | `0` | `0.58~0.54` | 连续 **8 轮** `0 -> 6 -> backtrack budget exhausted (0.75/0.80 m, attempts=3/3); soft tabu -> 0`，期间 `clearance = 0.015 ~ 0.035 m` 缓慢蹭行通过横梁，并于 `t+236s ~ t+258s` 穿过东侧矮墩进入关卡 3（`clearance` 恢复至 `0.065 ~ 0.135 m`） |

- **关卡 2 滞留 105 s 根因**：
  1. 机器人在 `x_sim = 5.73 ~ 6.16 m`（`0.95 m` 横梁下方）以 `yaw = -0.60 rad`（`-34.4°`）斜向对准 `f1_s2_pedestal_w`（西矮墩 `y ∈ [0.30, 0.72]`）与 `f1_s2_crossbeam_bar`（`z = 0.95 m`）之间；
  2. 此时 `kHomotopicLowLongArm` 在平地高度 `rod_z = 0.775 m`，叠加 `-2.3° ~ -5.3°` 机身俯仰与 `0.0575 m` 包络半径后，**对 `0.70 m` 矮墩顶面的实际垂向净空仅 `+0.018 m`（`< 0.03 m` 硬红线！）**，导致低平杆掠过 `0.70 m` 矮墩时触发 `clearance = 0.015 m` 紧贴护盾减速/拦截，同时正上方又是 `0.95 m` 横梁（`overhead_clear = 0`），上下垂向夹缝仅 `0.95 - 0.70 = 0.25 m`，扣除杆厚与两侧 3 cm 净空余量非常逼仄。

---

### 阶段 D（当前永久卡死现场）：关卡 3 工作台左侧 `0.90 m` 地面通道（`t+260.5s ~ 至今 t+631s+`，已卡死 `> 370 s`）

| 相对时间 | 位置 `lio (x, y)` / `sim (x, y)` | `yaw` | `overhead_clear` | `w_ahead` | 状态转移 / 拒绝统计 |
|---:|---|---:|---:|---:|---|
| `t+260.5s ~ t+279.0s` | `(7.16 -> 7.21, 1.19 -> 1.22)` / `sim (8.16 -> 8.21, 1.22)` | `+0.38 -> +0.48` | **`0`** | `0.40` | 刚进入工作台左侧通道，机头朝左北墙偏转；第 1 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0`；密集 `no_candidate_passed`：`rejected_clearance = 490~512/512`，`best_rejected = .../4/6/3`（**`gi=6` = `piper_link3` 肘部撞北墙！**） |
| `t+282.0s ~ t+300.6s` | `(7.21, 1.22)` / `sim (8.21, 1.22)` | `+0.48 -> +0.50` | `0` | `0.40` | 第 2 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0`；`best_rejected` 开始从 `gi=6`（肘部）转为 `gi=2`（**前底盘球撞北墙**）及 `step=21~24, geom=-1, reason=4`（**关节限位违例**） |
| `t+303.6s ~ t+322.2s` | `(7.21 -> 7.22, 1.22)` / `sim (8.21 -> 8.22, 1.22)` | `+0.51 -> +0.52` | `0` | `0.40` | 第 3 轮 `0 -> 6 -> Tabu -> 2 -> 3 -> 0`，`BacktrackBudget` 耗尽（`0.75/0.80 m, attempts=3/3`） |
| `t+325.0s ~ 至今` | `(7.22 -> 7.25, 1.22 -> 1.23)` / **`sim (8.22 -> 8.25, 1.27)`** | **`+0.53 -> +0.64`** | **`0`** | **`0.40`** | 陷入永久死循环：`0 -> 6 (4.5 s) -> backtrack budget exhausted; soft tabu -> 0 (3.0 s) -> 6 ...`；`clearance_m = -0.060 m`，护盾 `raw_preview_clearance = -0.059 m` 持续锁死 |

---

## 2. 当前代码状态核对（精确文件路径与行号）

| 特性 / 逻辑 | 当前状态 | 精确文件与行号 | 核心条件与参数值 |
|---|---|---|---|
| **OBB 过顶检测** | **已合入并生效** | [deadend_escape_fsm.hpp:L49-L66](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L49-L66)，调用处 [unverified_candidate_node.cpp:L983-L991](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L983-L991) | 机体系 OBB：`\|x_local\| <= 0.85 m`, `\|y_local\| <= 0.30 m`, `z ∈ [z_base + 0.45, z_base + 1.95]`（在 `z_base = 0.43 m` 时覆盖 `z ∈ [0.88, 2.38] m`，准确捕获 `0.95 m` 横梁与 `1.55 m` 吊顶梁，忽略 `1.08~1.12 m` 窄弯侧墙） |
| **前瞻急弯提前抬杆 (`ahead_turn_angle_rad`)** | **未合入** | 全仓检索 `0` 命中 | 当前仅靠实时 `yaw_err_abs` 与 `consecutive_mppi_failures_` 触发抬杆，无路径前方曲率预抬杆 |
| **`vert_in_low_long_active_` 切换** | **已合入** | [unverified_candidate_node.cpp:L1038-L1069](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1038-L1069) | **进入**：`use_low_long_mode && overhead_clear_sustained (>=0.40 s) && dist > 0.35 && IDLE && guide_local_clearance_2d_m < 0.60 && (yaw_err_abs > 0.55 \|\| consecutive_mppi_failures_ >= 3)` 持续 `>= 0.25 s`（或在 `IN_PLACE_ADJUST` 前移恢复且 `need_vert_in_place` 时置位，[L1234-L1236](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1234-L1236)）。<br>**退出**：`!overhead_clear` 立即清零（`L1042`），或非 `IDLE`（`L1064`），或 `yaw_err_abs < 0.35 && guide_local_clearance_2d_m >= 0.60`（`L1065`） |
| **`IN_PLACE_ADJUST` 进入 / 退出** | **已合入** | 进入 [L1111-L1175](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1111-L1175)，处理与退出 [L1217-L1270](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1217-L1270) | **进入**：`IDLE` 下 `astar_blocked \|\| consecutive_mppi_failures_ >= 6` 停滞 `>= 1.2 s`（`L1138`），或 `WholeBodyProgressWatchdog`（`3.0~4.5 s` 无位移/偏航/臂收敛进展，或 `8.0 s` 无 `>= 0.08 m` 平移，`L1170`）。<br>**退出**：前移 `forward_disp >= 0.12 m` → `IDLE`（`L1232-L1241`）；否则 `in_place_elapsed >= 4.5 s`：若 `backtrack_budget_.canBacktrack()` → `FIND_BACKTRACK`（`L1244`），预算耗尽则写软 Tabu 并复位回 `IDLE`（`L1245-L1265`） |
| **`arm_goal_weight` 实时控制** | **已合入** | IDLE：[L1517-L1544](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1517-L1544)<br>逃逸态：[L1559-L1592](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1559-L1592) | Launch 基础值 `0.05`（[task1_mujoco_rviz.launch:L87](file:///home/roy/go_planner/src/go_planner_bringup/launch/task1_mujoco_rviz.launch#L87)）。<br>- `IDLE + initial_low_long_stow`：`60.0`（`L1521`）<br>- `IDLE + want_low_long_idle`：**`max_arm_err_vert > 0.35` 时强制升至 `12.0`**，`narrow_ahead` 时 `6.0`，否则 `4.5`（`L1530-L1532`）<br>- `IDLE + allow_vert_in_low_long`：`2.0`（`L1536`）<br>- `IN_PLACE_ADJUST`：`3.0`（`L1566`）<br>- `BACKTRACK`：`!overhead_clear` 时 `3.5`，否则 `2.5`（`L1578`）<br>- `COMPACT_TURN`：`3.0`（`L1590`） |

---

## 3. 新 1F 场景几何精确尺寸（[build_task1_scene.py](file:///home/roy/go_planner/src/go_planner_sim_assets/mujoco/scenes/build_task1_scene.py#L281-L410)，normal 难度）

### 关卡 1：Z 型窄折弯（顶空开阔，净宽 `1.12 m`，墙高 `2.20 m`）

| 障碍物名称 | 世界坐标区间 `[x0, x1] × [y0, y1] × [z0, z1]` (m) | 长 × 宽 × 高 `(sx, sy, sz)` (m) |
|---|---|---|
| `f1_s1_zbend_south_entry` | `[2.20, 4.02] × [-4.00, -0.56] × [0.00, 2.20]` | `1.82 × 3.44 × 2.20` |
| `f1_s1_zbend_north_entry` | `[2.20, 2.74] × [+0.56, +3.90] × [0.00, 2.20]` | `0.54 × 3.34 × 2.20` |
| `f1_s1_zbend_east_turn1` | `[3.86, 4.02] × [-0.56, +0.74] × [0.00, 2.20]` | `0.16 × 1.30 × 2.20` |
| `f1_s1_zbend_north_cap` | `[2.74, 4.40] × [+1.86, +3.90] × [0.00, 2.20]` | `1.66 × 2.04 × 2.20` |
| `f1_s1_zbend_south_exit` | `[4.02, 4.40] × [+0.56, +0.74] × [0.00, 2.20]` | `0.38 × 0.18 × 2.20` |

### 关卡 2：`0.95 m` 悬空横梁 + 交错 `0.70 m` 矮墩

| 障碍物名称 | 世界坐标区间 `[x0, x1] × [y0, y1] × [z0, z1]` (m) | 长 × 宽 × 高 `(sx, sy, sz)` (m) |
|---|---|---|
| `f1_s2_flank_south` | `[6.00, 6.25] × [-4.00, +0.10] × [0.00, 2.80]` | `0.25 × 4.10 × 2.80` |
| `f1_s2_flank_north` | `[6.00, 6.25] × [+2.30, +3.90] × [0.00, 2.80]` | `0.25 × 1.60 × 2.80` |
| `f1_s2_crossbeam_pier_s` | `[5.95, 6.30] × [+0.10, +0.26] × [0.00, 1.25]` | `0.35 × 0.16 × 1.25` |
| `f1_s2_crossbeam_pier_n` | `[5.95, 6.30] × [+2.14, +2.30] × [0.00, 1.25]` | `0.35 × 0.16 × 1.25` |
| **`f1_s2_crossbeam_bar`** | `[5.95, 6.30] × [+0.26, +2.14] × [0.95, 1.18]` | `0.35 × 1.88 × 0.23` |
| `f1_s2_crossbeam_hanger_s/n` | `[6.09, 6.16] × ([0.55, 0.62] / [1.78, 1.85]) × [1.18, 2.80]` | `0.07 × 0.07 × 1.62` |
| **`f1_s2_pedestal_w`**（西矮墩） | `[5.50, 5.88] × [+0.30, +0.72] × [0.00, 0.70]` | `0.38 × 0.42 × 0.70` |
| **`f1_s2_pedestal_e`**（东矮墩） | `[6.68, 7.10] × [+1.58, +2.00] × [0.00, 0.70]` | `0.42 × 0.42 × 0.70` |

- **关卡 2 平杆姿态下的最小斜穿几何净空计算**：
  - **2D 底盘地面通道净宽**：
    - 西矮墩北侧至北立柱：`y ∈ [0.72, 2.14]`，**净宽 `1.42 m`**（欧氏角距 `1.422 m`）；
    - 横梁正下方两立柱间：`y ∈ [0.26, 2.14]`，**净宽 `1.88 m`**；
    - 东矮墩南侧至南立柱：`y ∈ [0.26, 1.58]`，**净宽 `1.32 m`**（欧氏角距 `1.374 m`）；
    - 两交错矮墩最近对角（西墩东北角 `(5.88, 0.72)` ↔ 东墩西南角 `(6.68, 1.58)`）：`dx = 0.80 m, dy = 0.86 m`，**最小斜穿角距 `1.175 m`**（减去 Go2W 底盘宽度 `0.52 m` 后双侧总余量 `0.655 m`，底盘 2D 充裕）。
  - **3D 平杆垂向净空（真正的瓶颈）**：
    - `kHomotopicLowLongArm` 水平姿态中心高度 `rod_z = 0.775 m`，碰撞球/包络半径 `r ≈ 0.032 ~ 0.0575 m`：
      - 距上方 `0.95 m` 横梁底面：`0.95 - (0.775 + 0.0575) = +0.117 m`（足够安全）；
      - **距下方 `0.70 m` 矮墩顶面**：`0.775 - 0.0575 - 0.70 = +0.018 m`（叠加实机低头/微倾后 `< 0.03 m` 硬净空红线！），因此**平杆无法直接从 `0.70 m` 矮墩正上方斜掠而过**，必须绕开两矮墩的 XY 投影区，或微幅抬高杆高至 `z ≈ 0.82 ~ 0.86 m`。

---

## 4. 实时遥测快照（5 秒 10 Hz 采样，共 50 帧，原始数据 `/tmp/diag_1f_telemetry_full.json`）

> 采样窗口：`t = 1797224863.05 ~ 1797224867.97 s`，此时机器人卡死在**关卡 3 工作台左侧通道**。

| 遥测项 | 5 秒实测统计 / 数值 |
|---|---|
| **`/lio/odom`** | `x = 7.245 -> 7.248 m`, `y = 1.231 m`, `z = 0.002 m`, `yaw = +0.634 -> +0.640 rad` (`+36.4°`), `roll = +4.49°`, `pitch = -2.25°` |
| **`/sim/ground_truth/odom`** | **`x = 8.251 -> 8.254 m`, `y = 1.268 -> 1.269 m`, `z = 0.429 -> 0.433 m`, `yaw = +0.635 -> +0.642 rad`**（位于工作台 `[7.88, 9.10] × [-0.50, +0.70]` 北侧通道 `y ∈ [0.70, 1.60]` 内） |
| **`/cmd_vel`** | `vx = 0.0000 m/s`（**100% 帧为 0**）；`vy = 0.0000 m/s`；`wz ∈ [-0.0480, 0.0000] rad/s`（仅 10/50 帧非零，来自 `raw_cloud_startup_escape` 微幅右转） |
| **`/joint_states`（6 轴臂角）** | `q = [-2.4225, +0.7850, -0.4683, +1.5045, +0.7160, +1.4705] rad`（5 s 内几乎静止，波动 `< 0.01 rad`） |
| **木杆 FK（Sim 世界系）** | 端头 1：`(9.139, 1.485, 0.817)`；中心：`(8.488, 1.114, 0.791)`；端头 2：`(7.837, 0.743, 0.765)`；**`rod_z ∈ [0.765, 0.817] m`**（距 `0.75 m` 桌面净空 **`-0.017 m`**，距 `1.55 m` 吊顶净空 **`+0.701 m`**） |
| **`/planning/state`** | `terrain=FLAT`, `escape` 在 `0 (30帧) <-> 6 (20帧)` 循环；`clearance_m = -0.0600 m`（100% 帧）；`warm_start = 0`（37/50 帧）；`nominal_failure_geometry = 2`（37/50 帧，即**前底盘球 `along=+0.22, r=0.26`**，实测 `front_y = 1.398 m`，到北墙 `y=1.60` 净空 **`-0.0584 m`**！）；`rejected_clearance = 180~485`（均值 `289.5/512`），`rejected_self_collision = 6~177`（均值 `58.0/512`），`rejected_no_support = 0`；`compute_ms = 1.85~7.15 ms`（均值 `2.79 ms`） |
| **`/planning/control/shield_state`** | `raw_preview_clearance ∈ [-0.0611, -0.0575] m`（均值 **`-0.0590 m`**）；原因分布：`raw_cloud_actual_command_below_clearance_force_replan` **39/50 帧 (78%)**，`raw_cloud_startup_escape` **10/50 帧 (20%)**，`raw_cloud_below_clearance_force_replan` **1/50 帧 (2%)** |

---

## 5. 追加核查：关卡 3 工作台上方 3D 空间未利用的精确根因

在工作台旁（`x_sim = 8.25 m`, `y_sim = 1.27 m`, `z_table = 0.75 m`, `z_ceiling = 1.55 m`）：

1. **`overhead_clear` 与生效的 `arm_nominal` 姿态类型**：
   - OBB 过顶检测垂直窗口为 `z ∈ [z_base + 0.45, z_base + 1.95] = [0.88, 2.38] m`（[deadend_escape_fsm.hpp:L54-L55](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L54-L55)），因此 `z = 1.55 m` 吊顶横梁把 **`overhead_clear` 恒定置为 `0`**。
   - `overhead_clear == 0` 直接触发 [unverified_candidate_node.cpp:L1042](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1042)（`vert_in_low_long_active_ = false`）与 `L1070`（`want_low_long_idle = true`），从而在 `IDLE`（`L1076, L1427`）、`IN_PLACE_ADJUST`（`L1226, L1268`）、`BACKTRACK`（`L1318, L1372`）、`COMPACT_TURN`（`L1400`）**全部 4 个状态中强锁 `solver_goal.arm = kHomotopicLowArm`**（`rod_z = 0.775 m`）！
2. **实时 `arm_goal_weight` 与 MPPI 代价量级对比（致命压倒）**：
   - 机械臂在当前状态其实已经尝试向上微抬（`q2 = +0.785` vs `kLow` `0.083`, `q3 = -0.468` vs `-0.040`，误差 `max_arm_err_vert = 0.702 rad > 0.35 rad`，`||q_cur - kLow||² = 0.714 rad²`）。
   - 但 `max_arm_err_vert > 0.35 rad` 反过来触发了 [unverified_candidate_node.cpp:L1530-L1532](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1530-L1532) 的强拉分支：**`arm_goal_weight` 在 `IDLE` 瞬间拉高至 `12.0`**（`IN_PLACE_ADJUST` 为 `3.0`）！
   - 按 [spline_dial_mppi.cu:L582-L591](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L582-L591) 精确计算代价量级：
     - **`arm_goal_cost`**（终端项 `w_arm * Σ(goal.q[j] - state.q[j])²`）：
       - `w_arm = 12.0`（IDLE 实测触发）：`12.0 × 0.714 = 8.57`（若再多抬 `0.4 m` 越过桌面至 `z = 1.15 m`，`||Δq||² ≈ 1.4 ~ 2.0`，代价飙升至 **`16.8 ~ 24.0`**！）；
       - `w_arm = 6.0`（narrow_ahead）：`4.28`；`w_arm = 3.0`（IN_PLACE_ADJUST）：`2.14`。
     - **`soft_clearance_cost`**（[spline_dial_mppi.cu:L520-L523, L582-L583](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L520-L523)，`w_soft = 48.0`, `soft_clearance_m = 0.17`, `min_clearance = 0.03`）：
       - 典型帧代价：`~0.32`；
       - **理论绝对上限**（所有碰撞球全部贴死 3 cm）：`48.0 × (0.14² + 0.5 × 0.14²) = 1.41`。
     - **对比结论**：`arm_goal_cost`（`8.57 ~ 24.0`）是 `soft_clearance_cost` 理论上限（`1.41`）的 **`6.1× ~ 17×`**！MPPI 的任何主动抬臂越桌行为都会被 `arm_goal_weight = 12.0` 强行按回 `z = 0.775 m`（反过来贴死 `0.75 m` 桌面，净空 `-0.017 m`）。
3. **关节限位、自碰撞与先验池缺口核查**：
   - **关节硬限位贴边（`reason = 4`）**：`kHomotopicLowArm`（`[-2.312, 0.083, -0.040, 1.644, 0.735, 1.546]`）与当前 `q_cur`（`[-2.423, 0.785, -0.468, 1.505, 0.716, 1.471]`）中，`q1 = -2.423` 距下限 `-2.618` 仅 **`0.195 rad`**，`q4 = +1.505` 距上限 `+1.745` 仅 **`0.240 rad`**（[spline_dial_mppi.cuh:L60-L61](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L60-L61)）。在 `0.35 rad/s × 3.2 s` 探索采样下频繁触及关节硬限位（日志多次出现 `best_rejected = .../21~25/-1/4`）。
   - **肘部外凸碰撞（`gi = 6` = `piper_link3`）**：当 `q1 ≈ -2.42`（肩部左偏）并试图抬起 `q2 = +0.785` 时，`piper_link3` 肘关节向机器人左侧（北墙方向）外凸至 `y = 1.511 m`（距北墙 `y = 1.60` 仅 `+0.034 m`），导致进工作台初期 `t+260~291s` 几乎全部 512 采样被 `best_rejected = .../4/6/3`（肘部撞北墙）杀光；随后底盘左偏 `yaw = +0.64 rad` 把前底盘球 `gi = 2` 挤入北墙 `-0.058 m`，彻底锁死。
   - **自碰撞与紧凑度惩罚**：当前姿态静态自碰净空 `+0.109 m`（远大于 `0.02 m` 阈值），但在 `3.2 s` 滚出采样中仍有 `6 ~ 177/512`（均值 `58`）采样因大噪声探索触发自碰（[spline_dial_mppi.cu:L526-L545](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L526-L545)）；`w_com_hinge = 0.4`（`|y_base| > 0.15 m`，[L488-L492](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L488-L492)）对横向借空间仅有温和阻力（约 `0.1 ~ 0.3`，远小于 `arm_goal_cost = 8.57`）。
   - **先验池缺少“中高度越桌”姿态**：[spline_dial_mppi.cu:L283-L355](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L283-L355) 的 Pools A/B/C 全部 6-DOF 种子要么过低（`kHomoLow` `z = 0.775 m` 刮擦 `0.75 m` 桌面），要么过高（`kHomoVert / kVertPos` `z = 1.64 ~ 1.82 m` 撞击 `1.55 m` 吊顶），**不存在任何处于 `z ∈ [1.05, 1.38] m` 窗口内的中高度水平/斜举先验种子**。
