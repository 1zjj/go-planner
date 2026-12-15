# 11419 隔离环境复测现状与前期改动实效只读核查报告

- **检查时间**：2026-12-13（严格只读现场抓包与代码核查，未修改任何源码/配置/launch，未重启或终止后台进程，未触碰 `/home/roy/go_local_ws`）
- **目标 ROS Master**：`ROS_MASTER_URI=http://127.0.0.1:11419`（`roslaunch` PID `491929`）
- **历史对照基准**：`architecture_audit_report.md`、`collision_bg_check_report.md`、`post_shortcut_issue_report.md`

---

## 1. 当前实际运行与运动状态（客观实测结论：**已全程无碰撞到达二楼下楼楼梯目标，当前处于 `goal_reached` 安全驻停态**）

### 1.1 后台节点健康与关键话题帧率（5.002 s 实测窗口）

11419 端口全部 12 个 ROS 节点存活健康，无崩溃、无重复实例：`/fastlio_mapping`, `/fastlio_world_bridge`, `/go2w_kinematic_sim`, `/go2w_move_bridge`, `/go2w_piper_state_publisher`, `/go_planner_dynamic_tracker`, `/go_planner_interactive_rviz`, `/go_planner_safety_shield`, `/mid360_style_sensor`, `/rosout`, `/rviz_scene_visualizer`, `/whole_body_planner_node`。

| 话题 | 5.002 s 样本数 | 实测频率 (Hz) | 状态说明 |
|---|---:|---:|---|
| `/lio/odom` | 500 | **99.97** | 正常，5 s 内净位移 `0.0003 m`，净偏航 `0.00°`（稳定驻停） |
| `/cloud_registered` | 49 | **9.80** | 正常（10 Hz FAST-LIO2 点云） |
| `/planning/state` | 152 | **30.39** | 正常（30 Hz 规划频率稳定） |
| `/planning/control/shield_state` | 251 | **50.18** | 正常（50 Hz 周期 `19.99–20.09 ms`） |
| `/cmd_vel` | 251 | **50.18** | 全程输出 `vx = 0.0, vy = 0.0, wz = 0.0`（因 `goal_reached` 驻停） |

### 1.2 机器人当前实际所处状态（非卡死、非转圈、非 `no_candidate_passed`）

- **用户下发的目标**（`task-1298.log:L159`，`t = 1797092240.65`）：
  - `world = (15.166, 5.257, 0.000)`，`yaw = -0.064 rad (-3.67°)`（对应 `sim ≈ (6.166, 2.257)`，位于全图最远端二楼下楼楼梯 `descent_tread_4` 处，距起点 `world = (0, 0)` 直线 `~16.05 m`，沿路径 `> 20 m`）。
- **机器人当前实际位姿（`/lio/odom`）**：
  - `world = (15.1839, 5.2810, 0.2005)`（`sim ≈ (6.1839, 2.2810, 0.5926)`，估算地面 `ground_z = -0.1916 m`）
  - 姿态 `RPY`：`roll = +0.0544 rad (+3.12°)`, `pitch = +0.1528 rad (+8.75°)`, `yaw = +2.7236 rad (+156.05°)`
  - **与目标水平距离**：**`0.030 m`（3.0 cm）**，满足 `safety_shield_node.cpp:L148` 的 `<= 0.05 m` 到达门槛。
- **5 s 窗口状态机与控制统计**：
  - **50 Hz 安全护盾（`/planning/control/shield_state`）**：
    - `goal_reached`：**247 / 251（98.4%）**，`raw_preview_clearance = +0.1213 ~ +0.1226 m`，`speed = 0.0 m/s`；
    - `hold_cloud_stale`：**4 / 251（1.6%）**（对应单帧点云/位姿时间差超 5 ms 瞬时抖动，下帧立即恢复）。
  - **30 Hz 规划器（`/planning/state`）**：
    - `discrete_clearance_candidate_experimental_control`：**148 / 152（97.4%）**，`stale_state_or_map_snapshot`：`4 / 152（2.6%）`，**0 次 `no_candidate_passed`**；
    - `escape_state`：**152 / 152 全部为 `0`（`IDLE`）**；
    - `terrain_mode`：**152 / 152 全部为 `1`（`TERRAIN_STAIR`）**（准确识别位于下楼楼梯上）；
    - `warm_start`：**`147 / 148`（99.3%）为 `1`（热启动连续复用）**；
    - `clearance_m = +0.080 m`，`compute_ms = 1.78 ~ 1.88 ms`，`astar_status = success`（`astar_guide_cells = 1`，`astar_ms = 0.0014 ms`）。

### 1.3 当前 1.5 m 长杆精确 FK 几何与可见点云 / 场景障碍距离

- **`/joint_states`（5 s 内静止不变）**：`q = [-0.3938, +0.9009, -1.5939, -0.2540, -0.5749, +0.4420] rad`。
- **长杆方向向量（`world` 系）**：`(-0.5244, -0.8502, -0.0453)`（几乎水平，`pitch = -2.59°`；相对机身纵轴夹角 `82.28°`，机体横向跨度 `1.4849 m`，最大侧伸 `|y_base| = 0.7879 m`）。

| 采样点 | `world` 坐标 `(x, y, z)` (m) | 离地高度 `z - ground` (m) | 到可见墙体/护栏点云最小 3D 距离 / 表面净空 (m) | 同高 `±0.15 m` 水平最近点云距离 (m) | 最近场景几何与距离 (m) |
|---|---|---|---|---:|---|
| **负端头 `end_neg`** | `(15.2433, 6.1168, 1.0322)` | **1.224** | `0.407` / **`+0.372`** | `1.996` | `descent_rail_left_4` (`+0.370`) |
| **质心 `center`** | `(14.8499, 5.4791, 0.9983)` | **1.190** | `0.442` / **`+0.407`** | `1.086` | `descent_rail_left_3` (`+0.384`) |
| **正端头 `end_pos`** | `(14.4566, 4.8414, 0.9643)` | **1.156** | `0.371` / **`+0.336`** | `0.350` | `descent_rail_right_2` (`+0.268`) |

> **几何说明**：长杆当前虽呈横向姿态，但已被抬升至离台阶面 **`1.156 ~ 1.224 m`**，完全高于下楼楼梯两侧 `0.90 m` 高的护栏上方，与所有可见点云及实体包围盒保持 `>= 0.268 m`（点云表面净空 `>= +0.336 m`），**零穿墙、零碰撞**。

---

## 2. 对照前期改动核查当前实际行为与残余观察项

### 2.1 已生效的前期关键改动（全部在本次长程贯通中得到验证）

| 前期改动项 | 精确代码位置 | 本次实测表现验证 |
|---|---|---|
| **防正常模式穿墙 + 消除 `step = 0` 死锁** | `src/go_planner_mppi/src/spline_dial_mppi.cu:L192-L237, L375-L492` | 全程跨越窄门、低梁、L 走廊、8 级上楼、二楼平台与 4 级下楼（~12,266 规划周期），**零穿墙、零死锁**；仅出现 2 次偶发单帧 `no_candidate_passed` 且均在 `< 0.4 s` 内自愈 |
| **防抄近道前瞻 + 窄道保底（`0.20f` / `>= 0.55 m`）+ Tabu 防自封** | `src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp:L207-L237, L275-L345, L503-L750` | 彻底消除上轮在 `beam_10` / L 走廊交界处的无限绕行死循环与 Tabu 自封走廊问题，成功穿越全部走廊与两段楼梯到达最远目标 |
| **`warm_solver_goal_` 顺序修正（先覆写 `in_place_turn_active_` 后判 `> 0.65 m`）** | `src/go_planner_runtime/src/unverified_candidate_node.cpp:L1101-L1118`；`deadend_escape_fsm.hpp:L17-L24` | 消除 `IDLE`/原地转向 87.5% 冷启动重置；当前 5 s 实测 `warm_start = 1` 达 **99.3%（147/148）** |
| **`pose_history_` 仅 `IDLE` 记录（`>= 0.12 m`）+ `COMPACT_TURN` 对齐引导方向 + `2.5 s / 1.5 s` 看门狗** | `src/go_planner_runtime/src/unverified_candidate_node.cpp:L898-L905, L966-L993, L1010-L1090` | 彻底消除 `BACKTRACK` 正反往返拉锯与原地无限打圈 |
| **窄道/原地转向 6 轴竖杆 `kVertPos` + `payload_progress = 0.15f`** | `src/go_planner_runtime/src/unverified_candidate_node.cpp:L1010-L1190`；`spline_dial_mppi.cuh:L93` | 窄门/L 走廊/上楼均顺利通过且 MPPI 计算稳定在 `1.8 ms` 级、30 Hz 不掉频 |

### 2.2 客观发现的 3 项非阻塞残余现象 / 边界条件

1. **到点朝向未对齐用户拖出的目标航向（`+156.05°` vs 目标 `-3.67°`）**：
   - **代码位置**：`src/go_planner_control/src/safety_shield_node.cpp:L148-L154`
     ```cpp
     if(have_goal_&&std::hypot(position.x-goal_.pose.position.x,position.y-goal_.pose.position.y)<=.05){
       const bool hazard=current_clearance<.10;
       if(!hazard)have_trajectory_=false;
       halt(current_clearance<.03?"raw_cloud_stationary_below_clearance_force_replan":"goal_reached",
            hazard,current_clearance);
       return;
     }
     ```
   - **机制说明**：护盾的 `goal_reached` 仅检查 XY 位置误差 `<= 0.05 m`，**未检查航向误差**；当机器人以任意朝向（此处面向坡上 `+156°`）进入目标 `5 cm` 半径内时即立刻锁停报 `goal_reached`，不会继续原地调整到用户拖出的目标 `yaw = -3.67°`。
2. **楼梯上未触发窄道 `kVertPos` 竖杆（长杆横举于护栏上方 `1.19 m` 处）**：
   - **代码位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L801`（`const bool in_narrow_corridor = (guide_local_clearance_2d_m < 0.45);`）
   - **机制说明**：Task15 楼梯宽 `1.20 m`，中线距两侧护栏约 `0.54 ~ 0.60 m >= 0.45 m`，因此 `in_narrow_corridor` 在楼梯中线上为 `false`；机器人靠抬高臂姿（离台阶 `1.19 m` > 护栏顶 `0.90 m`）自然避开护栏安全通过。若后续在有更窄/更高护栏或墙体夹道的楼梯场景中期望强制竖杆，该阈值 `0.45 m` 不会在 `1.20 m` 宽楼梯中线触发。
3. **偶发 5 ms 点云/雷达位姿时间差丢帧（`~1.6%`）**：
   - **代码位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L399-L400`（`cloud_pose_tolerance_s = 0.005`）与 `safety_shield_node.cpp:L139`
   - **现象**：日志偶发 `Rejecting registered cloud without a measured lidar pose within 5.0 ms`（如 `L566`），引发约 `1.6%` 的单帧 `hold_cloud_stale`（4/251）与 `stale_state_or_map_snapshot`（4/152），下一帧 `100 ms` 扫描到达即恢复，未造成卡死或安全退化。

---

## 3. 近期日志摘要（`whole_body_planner_node` & `go_planner_safety_shield` 最近 45 行）

来自 `task-1298.log`（总 568 行，覆盖 `1797092202.5 ~ 1797092650.2`，约 7.5 分钟）：

- **全程唯一目标**：`L159 [1797092240.65]` `Setting goal: Frame:world, Position(15.166, 5.257, 0.000), Angle: -0.064`。
- **全程仅有的 2 次偶发 `no_candidate_passed` 警告（均瞬间自愈）**：
  - `L529 [1797092613.54]`：`map=4103`, `astar_guide_cells=32`, `astar_status=success (0.24 ms)`, `start_below_3cm=0/0/0`, `best_rejected(step=2, geometry=0, reason=3)` -> **0.39 s 后 `L530`** 立即恢复 `Unverified candidate 11185: 1.9 ms, clearance 0.090 m`。
  - `L540 [1797092623.87]`：`map=4206`, `astar_guide_cells=23`, `astar_status=success (0.58 ms)`, `start_below_3cm=0/0/0`, `best_rejected(step=0, geometry=1, reason=3)` -> **0.13 s 后 `L541`** 立即恢复 `Unverified candidate 11485: 4.4 ms, clearance 0.170 m`。
- **最近 45 行走势（`L524–L568`，`1797092607.9 ~ 1797092650.2`）**：
  - `1797092607.9 ~ 1797092642.2`：候选轨迹持续输出（`11012 -> 12029`，耗时 `1.8 ~ 7.8 ms`，净空 `0.040 ~ 0.170 m`），扫描自模型保持 `synchronized=true, mask_voxels=2129..2168, scan age=72.6..106.1 ms`。
  - `1797092642.2 ~ 1797092650.2`（`L559–L568`）：抵达目标 `3.0 cm` 内，规划器持续以 `1.8–1.9 ms` 产出 `clearance 0.080 m` 稳定候选（`12029 -> 12266`），期间 `L566` 出现 1 次 `Rejecting registered cloud without a measured lidar pose within 5.0 ms`；`go_planner_safety_shield` 终端无新增 `WARN`/`ERROR`，持续经 `/planning/control/shield_state` 上报 `reason=goal_reached`、`raw_preview_clearance=0.122 m`、`speed=0`。
