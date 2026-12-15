# 11419 隔离环境后台健康与长杆穿墙现场只读诊断报告

- **检查时间**：2026-12-12（只读现场抓包，未修改任何源码/配置，未重启或终止任何进程，未触碰 `/home/roy/go_local_ws`）
- **目标 ROS Master**：`ROS_MASTER_URI=http://127.0.0.1:11419`
- **主启动进程**：`roslaunch -p 11419 go_planner_bringup task15_interactive_rviz.launch`（PID `473378`）

---

## 1. 后台进程与 ROS 节点健康检查

### 1.1 进程健康清单（无重复残留、无异常退出）

11419 端口下仅存在 **1 组**完整、健康的 `task15_interactive_rviz.launch` 进程树（原有 11314 端口的 `remani_task15` 独立未受干扰），全部 11 个业务节点与 `rosmaster` 均处于正常运行态，无崩溃或重复实例：

| 节点 / 角色 | PID | PPID | CPU % | MEM % | RSS (MB) | 状态 | 启动命令（节选） |
|---|---:|---:|---:|---:|---:|---|---|
| `roslaunch` | 473378 | 293437 | 0.1 | 0.0 | 44.2 | `Ssl+` | `roslaunch -p 11419 go_planner_bringup task15_interactive_rviz.launch` |
| `rosmaster` | 473423 | 473378 | 1.8 | 0.0 | 42.6 | `Ssl` | `rosmaster --core -p 11419 -w 3` |
| `/go2w_kinematic_sim` | 473440 | 473378 | 24.6 | 0.1 | 82.7 | `Ssl` | `go2w_kinematic_sim.py` |
| `/go2w_move_bridge` | 473441 | 473378 | 1.5 | 0.0 | 40.9 | `Ssl` | `go2w_move_bridge.py` |
| `/mid360_style_sensor` | 473442 | 473378 | 54.4 | 0.1 | 90.3 | `Ssl` | `mid360_sim.py` |
| `/fastlio_mapping` | 473443 | 473378 | 46.8 | 0.3 | 206.7 | `Ssl` | `fastlio_mapping` |
| `/fastlio_world_bridge` | 473444 | 473378 | 13.8 | 0.0 | 50.5 | `Ssl` | `fastlio_world_bridge.py` |
| `/go_planner_dynamic_tracker` | 473445 | 473378 | 1.5 | 0.0 | 11.4 | `Ssl` | `go_planner_dynamic_tracker_node` |
| `/whole_body_planner_node` | 473446 | 473378 | 13.7 | 0.2 | 142.4 | `Ssl` | `unverified_candidate_node` |
| `/go_planner_safety_shield` | 473448 | 473378 | 7.4 | 0.0 | 12.4 | `Ssl` | `safety_shield_node` |
| `/go2w_piper_state_publisher` | 473453 | 473378 | 1.2 | 0.0 | 16.3 | `Ssl` | `robot_state_publisher` |
| `/rviz_scene_visualizer` | 473463 | 473378 | 2.1 | 0.0 | 58.8 | `Ssl` | `rviz_scene_visualizer.py` |
| `/go_planner_interactive_rviz` | 473464 | 473378 | 10.5 | 0.6 | 398.0 | `Rsl` | `rviz -d .../go_planner_interactive.rviz` |

### 1.2 `rosnode list` 与关键话题实时帧率（3.203 s 实测窗口）

`rosnode list` 返回全部 12 个节点（含 `/rosout`）：
`/fastlio_mapping`, `/fastlio_world_bridge`, `/go2w_kinematic_sim`, `/go2w_move_bridge`, `/go2w_piper_state_publisher`, `/go_planner_dynamic_tracker`, `/go_planner_interactive_rviz`, `/go_planner_safety_shield`, `/mid360_style_sensor`, `/rosout`, `/rviz_scene_visualizer`, `/whole_body_planner_node`。

| 话题 | 3.203 s 样本数 | 实测频率 (Hz) | 状态说明 |
|---|---:|---:|---|
| `/lio/odom` | 320 | **100.04** | 正常，期间底盘位移 `0.0000 m`（已完全刹停） |
| `/cloud_registered` | 31 | **9.68** | 正常（FAST-LIO2 10 Hz 输出） |
| `/planning/state` | 122 | **38.06** | 30 Hz 定时器 + 护盾 `FORCE_REPLAN` 触发额外求解 |
| `/planning/control/shield_state` | 161 | **50.22** | 正常（50 Hz 护盾闭环周期 19.8–20.1 ms） |
| `/cmd_vel` | 160 | **50.00** | 正常，全程下发 `vx=0.0, vy=0.0, wz=0.0` |

---

## 2. 穿墙现场的真实状态与几何抓取

### 2.1 当前机器人位姿、机械臂关节与 1.5 m 长杆精确 FK 几何

- **`/lio/odom`**：
  - `world` 坐标：`x = 7.5366 m, y = 0.1621 m, z = 0.0472 m`（估算地面 `ground_z = z - 0.3921 = -0.3449 m`）
  - 对应 `sim` 坐标（`world - [9.0, 3.0, -0.392]`）：`(-1.4634, -2.8379, 0.4392)`
  - 姿态 `RPY`：`roll = -0.0036 rad (-0.21°)`, `pitch = +0.0010 rad (+0.06°)`, `yaw = +2.4334 rad (+139.42°)`
  - 3.2 s 内移动距离：`0.0000 m`
- **`/joint_states` (`piper_joint1..6`)**：
  - `q = [-0.1111, +2.7074, -2.3438, -0.0598, +0.1422, +0.1926] rad`
- **长杆方向向量（`world` 系）**：`(-0.7666, -0.6318, +0.1145)`（接近水平，与地面夹角仅 `6.6°`）
- **经 `piper_fk_from_base` + `long_rod_1500` 外参计算的精确长杆世界坐标**：

| 采样点 | `world` 坐标 `(x, y, z)` (m) | `sim` 坐标 `(x, y, z)` (m) | 离地高度 `z - ground` (m) | 与场景障碍几何关系 |
|---|---|---|---|---|
| **负端头 `end_neg`（侵入侧）** | **(7.4914, 1.2696, 0.1464)** | **(-1.5086, -1.7304, 0.5384)** | **0.4913** | **直接嵌入 `l_corridor_wall_east` 实心墙体内部** |
| **长杆质心 `center`** | (6.9164, 0.7958, 0.2323) | (-2.0836, -2.2042, 0.6243) | 0.5771 | 距 `l_corridor_wall_east` 表面 `0.324 m` |
| **正端头 `end_pos`（自由侧）** | (6.3414, 0.3219, 0.3181) | (-2.6586, -2.6781, 0.7101) | 0.6630 | 处于走廊开阔自由空间 |

> **实测几何穿透核验**：在 `task15_normal.world` 中，L 形走廊东墙 `l_corridor_wall_east` 的精确包围盒为 `sim_x ∈ [-1.76, -1.46]`、`sim_y ∈ [-2.40, -0.40]`、`sim_z ∈ [0.00, 2.80]`（墙厚 `0.30 m`）。
> 长杆侵入侧端头中心 `end_neg = (-1.5086, -1.7304, 0.5384)` 位于该墙体正内部：距东墙面深入 **`4.9 cm`**（距西墙面深入 **`25.1 cm`**）；计入长杆碰撞球半径（`0.032 m`），实体表面最小穿透深度已达 **`~7.1–8.1 cm`**。

### 2.2 连续 3.2 s 的 `/planning/state` 与 `/planning/control/shield_state` 采样统计

#### `/planning/state`（共 122 帧）

| 指标 | 实测结果 |
|---|---|
| `state_reason` 分布 | `no_candidate_passed_discrete_observed_clearance_check`: **119 / 122 (97.5%)**<br>`stale_state_or_map_snapshot`: **3 / 122 (2.5%)** |
| `clearance_m` / `unknown_fraction` | 全部为空（因 0 条候选轨迹通过检查，未发布新候选） |
| `escape_state` | **122 / 122 全部为 `2`（`ESCAPE_COMPACT_TURN`）** |
| `terrain_mode` | **122 / 122 全部为 `0`（`MODE_FLAT`）** |
| `astar_status` | **119 / 119 全部为 `success`**（`astar_guide_cells = 41`, `astar_ms = 0.10–0.26 ms`, `astar_expanded = 239–253`，终点 `(6.204, 3.565)` 全局 A* 寻路完全正常） |
| 原地转向标志（`aligning_heading` / `in_place_turn`） | `0` 次命中（当前处于 `ESCAPE_COMPACT_TURN` 且无可用候选） |
| MPPI 采样拒绝分布 | `rejected_samples(unknown/no_support/below_clearance/self_collision/other) = 0 / 0 / 512 / 0 / 0`（**512/512 全军覆没于 `below_clearance`**） |
| `best_rejected(sample/step/geometry/reason)` | 全部卡死在 **`step = 0, geometry = 48, reason = 3`**（`geometry = 48` 即长杆侵入端的第 38 号载荷碰撞球，`reason = 3` 即静态 ESDF 低于 `static_hard_min`） |

#### `/planning/control/shield_state`（共 162 帧）

| 指标 | 实测结果 |
|---|---|
| `reason` 分布 | `hold_candidate_stale_raw_hazard_force_replan`: **158 / 162 (97.5%)**<br>`hold_cloud_stale`: **4 / 162 (2.5%)** |
| `raw_preview_evaluated` | `1`（持续对静止当前姿态做原始点云前瞻监控） |
| `raw_preview_clearance` | **`-0.0122 m` ~ `-0.0104 m`**（已低于 3 cm 阈值并呈负值，持续触发 `FORCE_REPLAN`） |
| `speed` | **`0.0 m/s`**（全程锁停，`/cmd_vel` 全 0） |
| `rejection` | 空字符串（处于 `hold` 状态，最近有效轨迹停留在 `trajectory_id = 9762, snapshot = 6836`） |
| `compute_ms` / `cycle_ms` | `0.23–0.34 ms` / `19.79–20.10 ms` |

---

## 3. 穿墙处点云覆盖与 3D 地图盲区核查

抓取单帧 `/cloud_registered`（`frame_id = world`，总点数 **`5738`**，整帧 `z ∈ [-0.3698, +2.6674] m`），统计长杆三处关键位置周边 **`0.5 m` 水平半径内**的点云分布：

| 统计区域（0.5 m XY 半径） | 区域内总点数 | 点云 Z 范围 (m) | 相对地面高度 `z - ground` 范围 (m) | 墙体点数 (`z > ground + 0.12 m`) | 长杆同高 `z_rod ± 0.15 m` 内点数 | 端头 3D 球 `r <= 0.25 m` 内点数 |
|---|---:|---|---|---:|---:|---:|
| **`end_neg`（侵入侧，离地 `0.491 m`）** | **255** | `[-0.3451, +1.0618]` | `[0.000, 1.407]` | **114** | **30** | **1** |
| `center`（质心，离地 `0.577 m`） | 1292 | `[-0.3477, +2.2155]` | `[-0.003, 2.560]` | 653 | 363 | 0 |
| `end_pos`（自由侧，离地 `0.663 m`） | 383 | `[-0.3502, -0.3457]` | `[-0.005, -0.001]` | 0 | 0 | 0 |

### 关键盲区结论（澄清根因）

1. **不是 Mid-360S 前倾 45° 上视场高度盲区所致**：
   长杆侵入端离地仅 **`0.491 m`**，完全处于 Mid-360S 有效扫描视场内——其 0.5 m 水平邻域内有 **`114` 个墙体点云**（高度覆盖 `0.133 ~ 1.407 m`），且在 **`z_rod ± 0.15 m` 高度带内有 `30` 个真实激光打点**（`center` 附近更是有 `363` 个同高墙体点，最高达 `2.56 m`）。
2. **真正的感知/几何错配在于“单面射线遮挡（墙体内部无点云）+ 自掩码/离散步长穿透”**：
   - 激光雷达位于墙南侧 `sim = (-1.46, -2.84)`，射线打在 `l_corridor_wall_east` 外表面后即终止，**无法穿透 30 cm 厚实心墙内部**，因此深入墙内的 `end_neg` 周围 `0.25 m` 3D 球内仅剩 **1 个点**（且位于墙外表面附近）。
   - 这直接解释了为何 50 Hz 护盾的 `rawPreviewClearance` 仅测出 **`-0.011 m`**（到可见墙外表面点的有符号距离），而实际长杆中心线已经深入实心墙内 `4.9 cm`（表面穿透 `~7–8 cm`）；
   - 同时，在进入穿透前后的 `map=6837` 诊断日志可见 **`self_masked(base/arm/payload) = 0/0/30`**、`start_below_3cm(base/arm/payload) = 0/0/6`：当长杆靠近并擦入墙面时，运动学仿真器 `go2w_kinematic_sim.py` 无刚体物理阻挡，配合 `step <= 3` 允许 `-0.015 ~ -0.020 m` 的 ESDF 宽容窗口和离散 `dt = 0.08 s` 步进，杆端摆入墙表后迅速陷入墙体内部；一旦最深处超出 `static_hard_min = -0.02 m`，MPPI 在 `step = 0` 即彻底拒绝全部 512 条采样，系统永久锁死在“规划无解 + 护盾 `hold_candidate_stale_raw_hazard_force_replan`”。

---

## 4. 近期日志与当前生效安全阈值核对

### 4.1 穿透发生时刻与最近 50 行终端日志摘要

从 `task-1092.log` 与 `rosout.log` 提取关键事件链（两处节点均无 `ERROR`/`FATAL` 崩溃）：

1. **穿透发生精确时间线（`task-1092.log:L651–L663`）**：
   - `1797081229.816`：RViz 下发新目标 `(6.204, 3.565, 0.000), yaw = 1.474 rad`（位于走廊北侧/楼梯口方向）。
   - `1797081230.506`：`Unverified candidate 9634: 25 states, 1.9 ms, clearance 0.040 m`。
   - `1797081232.535`：`Unverified candidate 9695: 25 states, 1.9 ms, clearance 0.030 m`（随后最后一条通过候选为 `trajectory_id = 9762, snapshot = 6836`）。
   - `1797081234.541`（**首次永久锁死**）：`[WARN] no_candidate_passed_discrete_observed_clearance_check: map=6837 ... astar_guide_cells=40 astar_status=success ... self_masked(base/arm/payload)=0/0/30 start_below_3cm(base/arm/payload)=0/0/6 rejected_samples(.../below_clearance/...)=0/0/512/0/0 best_rejected(sample/step/geometry/reason)=456/0/48/3`。
   - `1797081240.571`、`1797081315.039`、`1797081321.104`、`1797081327.141`、`1797081333.205`：每次触发周期性探针均复现 `self_masked=0/0/30, start_below_3cm=0/0/5, best_rejected=*/0/48/3`。
2. **最近 50 行日志（`1797081401.0 ~ 1797081446.4`）**：
   - `whole_body_planner_node` 每 2 s 节流输出 1 条相同 `WARN`：`no_candidate_passed_discrete_observed_clearance_check`（`map=8494..8933`, `astar_status=success`, `astar_ms=0.10–0.26 ms`, `below_clearance=512/512`, `best_rejected(step=0, geometry=48, reason=3)`），期间穿插每 2 s 一次的 `scan-time self model: synchronized=true, mask_voxels=2157–2158, scan age=66.6–94.2 ms`，以及偶发 `Rejecting registered cloud without a measured lidar pose within 5.0 ms`（每 5–10 s 约 1 次）。
   - `go_planner_safety_shield` 仅在启动时输出 1 条 `WARN`（`Control enabled for isolated low-speed tests...`），运行期状态全部通过 `/planning/control/shield_state` 发布（持续 `hold_candidate_stale_raw_hazard_force_replan`）。
   - 注：多数日志行显示 `start_below_3cm(base/arm/payload)=0/0/0` 仅因诊断探针 `probeCurrentGeometryFromBuffers` 受频次节流未在当帧执行；执行探针的帧均清晰报出 `0/0/5` ~ `0/0/6`。

### 4.2 当前源码实际生效的 3 处安全参数核对

| 位置 | 精确行号 | 当前生效代码与数值 |
|---|---|---|
| `src/go_planner_mppi/src/spline_dial_mppi.cu` | **L202–L205** | `const float static_hard_min = (step <= 3) ? (allow_escape_start ? -0.02f : -0.015f) : required_clearance;`（`required_clearance = 0.03f`）；若 `clearance < static_hard_min` 则 `safe = false; failure = 3;`。**当 `step = 0` 穿透深于 `-0.02 m` 时，全部 512 条采样在 `step = 0` 即被杀光，无法产生脱困轨迹。** |
| `src/go_planner_runtime/src/unverified_candidate_node.cpp` | **L567–L569** | `fov_min_z = max(0, ceil((ground + 0.18 - oz) / res))`；`fov_max_z = min(kNz - 1, floor((ground + 1.45 - oz) / res))`；调用 `map_.extend_fov_clipped_columns(fov_min_z, fov_max_z)` 将离地 `0.18 m ~ 1.45 m` 内 FOV 截断柱体向上外推。 |
| `src/go_planner_control/src/safety_shield_node.cpp` & `include/go_planner_control/safety_core.hpp` | **L146, L199–L205, L258–L271**；`safety_core.hpp` **L104–L147** | 1. `rawPreviewClearance`（`safety_core.hpp:L104`）：忽略 `p.z <= support_z + 0.03` 的地面点，仅对当前原始点云逐点计算到各碰撞球的有符号表面距离最小值（**不包含墙体内部未被打到点的实心体积**）。<br>2. `actual_escaping`（`safety_shield_node.cpp:L263`）：`actual_future_clearance > current_clearance + 0.003 && actual_future_clearance >= 0.03`。<br>3. `startupEscapeAllowed`（`safety_core.hpp:L142–L147`，调用点 `L200, L264`）：`from_rest && current_clearance < 0.03 && preview_end_clearance > current_clearance + 0.003 && preview_min_clearance >= current_clearance - 0.002`，满足且 `nominal_startup_escape && actual_startup_escape` 时将 `scale` 保底为 `max(scale, 0.35)`。 |
