# 防抄近道上线后原地打转 / 停滞 / 窄道长杆贴壁问题只读诊断报告

- **检查时间**：2026-12-13（严格只读现场抓包与代码审计，未修改任何源码/配置/launch，未重启或终止后台进程，未触碰 `/home/roy/go_local_ws`）
- **目标 ROS Master**：`ROS_MASTER_URI=http://127.0.0.1:11419`（`roslaunch` PID `487601`）

---

## 1. 当前运行状态与轨迹 / 转圈实测诊断

### 1.1 后台节点存活与关键话题帧率（5.004 s 实测窗口）

11419 端口全部 12 个节点存活无崩溃、无重复残留进程：`/fastlio_mapping`, `/fastlio_world_bridge`, `/go2w_kinematic_sim`, `/go2w_move_bridge`, `/go2w_piper_state_publisher`, `/go_planner_dynamic_tracker`, `/go_planner_interactive_rviz`, `/go_planner_safety_shield`, `/mid360_style_sensor`, `/rosout`, `/rviz_scene_visualizer`, `/whole_body_planner_node`。

| 话题 | 5.004 s 样本数 | 实测频率 (Hz) | 状态说明 |
|---|---:|---:|---|
| `/lio/odom` | 500 | **99.92** | 正常（注：仿真桥接未填充 `twist`，`odom.twist` 为 0，真实运动由位姿差分与 `/cmd_vel` 反映） |
| `/cloud_registered` | 50 | **9.99** | 正常（10 Hz FAST-LIO2 点云） |
| `/planning/state` | 152 | **30.38** | 正常（30 Hz 规划频率未降） |
| `/planning/control/shield_state` | 251 | **50.16** | 正常（50 Hz 护盾周期 `19.91–20.00 ms`） |
| `/cmd_vel` | 250 | **49.96** | 正常下发控制量 |

### 1.2 实测位姿、1.5 m 长杆 FK 几何与近期轨迹行为

- **唯一用户目标**（`task-1239.log:L155`）：`1797090730.2` 下发 `world = (14.890, 5.217, 0.000), yaw = -0.111 rad`。
- **5 s 窗口末态抓取**：
  - `/lio/odom`：`world = (4.6886, 0.6455, 0.0380)`（`sim ≈ (-4.3114, -2.3545, 0.4301)`，位于 `beam_10` 东侧与 `early_corridor_north` / `l_corridor_wall_west` 交界区），`yaw = -0.3005 rad (-17.22°)`，`ground_z = -0.3541 m`。
  - `/joint_states`（抓包末态正处于 `BACKTRACK` 收臂期）：`q = [-1.5914, +0.5638, -1.4624, -0.5065, +0.4623, +0.7402] rad`。
  - **1.5 m 长杆精确世界坐标与周边可见点云 / 墙体距离**：

| 采样点 | `world` 坐标 `(x, y, z)` (m) | 离地高度 (m) | 到可见墙体点云 3D 最小表面净空 (m) | 最近场景墙体 / 距离 (m) |
|---|---:|---:|---:|---|
| 负端头 `end_neg` | `(4.1523, 0.7864, 0.5109)` | `0.865` | `+0.388`（3D 距 `0.423 m`） | `beam_10` (`0.305`), `early_corridor_north` (`0.314`) |
| 质心 `center` | `(4.8136, 0.5472, 0.7714)` | `1.126` | `+0.537`（3D 距 `0.572 m`） | — |
| 正端头 `end_pos` | `(5.4750, 0.3080, 1.0320)` | `1.386` | `+0.711`（3D 距 `0.746 m`） | `l_corridor_wall_west` (`0.346`), `l_column_1` (`0.557`) |

  - 注：抓包末态因刚进入 `BACKTRACK` 强制收臂，当前瞬时杆跨度收窄为 `0.065 m`（`q1 = -1.59 rad`）；但在 `IDLE` 巡航与原地转向阶段臂姿退回初始横向姿态（见第 3 节）。

### 1.3 状态机定性结论：**并非持续 `no_candidate_passed`，而是陷入 `IDLE -> in_place_turn(冷启动) -> 1.5 s 看门狗 -> BACKTRACK(往返拉锯) -> COMPACT_TURN(原地转圈) -> IDLE` 死循环**

1. **运行历史核查**：约 11 分钟运行期仅出现 `8` 次偶发 `no_candidate_passed`；5 s 窗口内 MPPI 有效率 **`150 / 152`（98.7%）**，`clearance_m = 0.060 ~ 0.140 m`，50 Hz 护盾 **`250 / 251` 处于 `tracking_discrete_candidate`**（`raw_preview_clearance = 0.180 ~ 0.330 m`）。
2. **实测 5 s + 12 s 连续状态轨迹铁证**：
   - **5 s 窗口**：`t = 0.0..1.0 s` 处于 `escape = 0 (IDLE)`，其中 **32 帧中有 28 帧 `warm_start = 0`（87.5% 连续冷启动重置！）**；`t = 1.01 s` 触发脱困切入 `escape = 1 (BACKTRACK)`，`/cmd_vel` 出现 `81.6%` 倒车（`vx ∈ [-0.208, 0.000]`）、`80.4%` 非零转向（`wz` 翻转 `10` 次）。
   - **12 s 连续跟踪（`0.5 s` 步长）**：
     - `t = 0.0 -> 6.5 s`（`escape = 1, BACKTRACK`）：`yaw ≈ -118° -> -178°`，机器人以 **`vx = +0.138 ~ +0.150 m/s` 正向向西行驶**（`x: 4.974 -> 4.365`）；
     - `t = 6.5 -> 8.5 s`（仍 `escape = 1, BACKTRACK`）：在 `x = 4.365` 突然反号倒车 **`vx = -0.193 ~ -0.133 m/s` 折返回东**（`x: 4.365 -> 4.676`）；
     - `t = 8.5 -> 12.0 s`（`escape = 2, COMPACT_TURN`）：停在 `(4.69..4.77, 0.42..0.47)` 以 `wz = -0.22 ~ -0.32 rad/s` 原地旋转（`yaw: -175° -> +174° -> +137.7°`），直接画出 RViz 中反复缠绕的绿色打圈轨迹。
   - **全局 A* 引导线同步表现**：`guide` 起点为 `(4.75, 0.45) -> (4.75, -0.05) -> (5.15, -0.25)`——每次脱困丢下的 Tabu 圈迫使全局路径先向**正南 `-90°` 急转 `0.5 m`** 再向东拐弯，`astar_expanded` 高达 `11434 ~ 13308` 节点（`1.8 ~ 5.5 ms`）。

---

## 2. “防抄近道”前瞻截取与下游联动逐项核查（4 处精确根因）

### 2.1 根因一（最致命 Bug）：`warm_solver_goal_` 跳变重置顺序错位，导致 `in_place_turn_active_` 期间帧帧冷启动！

- **精确位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp`
  - **L789–L794**：每帧先将 `solver_goal.(x, y)` 设为安全前瞻点 `(safe_la_x, safe_la_y)`（距 `start` 约 `0.5 ~ 1.4 m`）。
  - **L1085–L1087**（检查过早）：在 `in_place_turn_active_` 覆写之前执行：
    ```cpp
    const bool solver_goal_jumped = has_warm_solver_goal_ &&
        std::hypot(solver_goal.x - warm_solver_goal_.x, solver_goal.y - warm_solver_goal_.y) > 0.45;
    ```
  - **L1158–L1164**（覆写在后）：当 `in_place_turn_active_ == true` 时将 `solver_goal.x = start.x; solver_goal.y = start.y;`。
  - **L1266**：求解成功后保存 `warm_solver_goal_ = solver_goal;`（存下的是 `(start.x, start.y)`）。
- **直接后果**：进入 `in_place_turn_active_` 后，**每一帧** `L1085` 都在用本帧的 `safe_la`（距 `start` `> 0.45 m`）减上一帧存下的 `start`，必然判定 `solver_goal_jumped = true` 从而强制清空 `warm_start`！这就是实测 `IDLE` 阶段 **28/32 帧（87.5%）`warm_start = 0`** 的直接根因。每帧冷启动大幅拖慢原地转向收敛，导致 `1.5 s` 内偏航角变化难以达到 `0.15 rad`，随即触发 `L976–L979` 看门狗强行进入脱困！

### 2.2 根因二：`pose_history_` 在脱困期间未停止记录，造成 `BACKTRACK` 往返拉锯与打结

- **精确位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L894–L898`
  ```cpp
  if (pose_history_.empty() ||
      std::hypot(start.x - pose_history_.back()[0], start.y - pose_history_.back()[1]) >= 0.08) {
    pose_history_.push_back({{start.x, start.y, start.yaw}});
    if (pose_history_.size() > 160) pose_history_.pop_front();
  }
  ```
- **直接后果**：`pose_history_` **没有 `escape_fsm_.state() == IDLE` 门控**。一旦触发脱困，`BACKTRACK` 退回与 `COMPACT_TURN` 微移的轨迹点全部被继续追加进 `pose_history_`。下一轮触发 `FIND_BACKTRACK`（`L1013–L1027`）倒序截取 `0.75 ~ 2.2 m` 历史点时，会把上一次倒车轨迹再倒序走一遍，于是机器人出现实测的“先正向开 `0.6 m`（`+0.14 m/s`）再倒车退 `0.3 m`（`-0.19 m/s`）再原地转 180°”的无限往返打圈！

### 2.3 根因三：窄道（`1.1–1.5 m`）+ Tabu 下 `extractSafeLookahead` / `isSegmentClear` 三重紧缩与 `in_place_turn_active_` 共振

- **精确位置**：`src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp`
  - **动态前瞻上限（`L562–L580`）**：直道 `1.40 m`，急弯（`>= 0.70 rad / 40°`）缩至 `0.80 m`。
  - **拐角截断（`L649–L661`）**：仅前进 `accum >= 0.25 m` 后，若 3 格弦向量偏转 `from_init > 0.70 rad` 或 `local_bend > 0.70 rad`，立即 `break` 并置位 `path_sharp_turn = true`，把前瞻点截短在 **`0.25 ~ 0.50 m`** 处。
  - **走廊净空与 Tabu 阻断（`L275–L332`, `min_clearance_m = 0.28f`）**：
    - 在 `1.1 ~ 1.5 m` 宽窄道（半宽 `0.55 ~ 0.75 m`）叠加 `0.10 m` 网格量化下，机身稍偏中心即触碰 `clearance_2d_cm_ < 28 cm`；
    - 更关键的是 `L325–L332` 的 `check_tabu` 条件：脱困在 `start` 落下半径 `0.8 m`、TTL `45 s` 的 Tabu 圈（`unverified_candidate_node.cpp:L1006`）后，若起止连线略微经过 `tabu_penalty_ > 0.5f` 的格（或从 Tabu 内部起步在 `s_dist > 0.30` 处衰减不足 `0.10`），`isSegmentClear` 返回 `false`，迫使 `extractSafeLookahead` 掉入 **`L670–L710` 的 `0.40 ~ 0.80 m` 回退点逻辑**（极端情况退回 `best_idx + 4 ≈ 0.40 m`）。
- **下游共振链条（`unverified_candidate_node.cpp:L906–L983, L1006, L1031`）**：
  1. 脱困 `COMPACT_TURN`（`L1031`）机械地把车头转向 `start.yaw + pi`，**未对齐新全局引导路径方向**；
  2. 退回 `IDLE` 时，由于被新 Tabu 圈逼出 `90°` 正南绕行路径（`(4.75,0.45) -> (4.75,-0.05)`），前瞻点被截断/回退在机器人侧后方 `0.3 ~ 0.5 m` 处，`fov_target_yaw`（`L911–L925`）与当前车头夹角轻易超过 `60° (1.05 rad)` -> 立刻触发 `in_place_turn_active_ = true`；
  3. 触发 `in_place_turn_active_` 后叠加**根因一**（帧帧冷启动）与极短的 **`1.5 s` 原地转看门狗（`L976`）** -> 很快再次触发 `FIND_BACKTRACK` -> 在几乎同一位置再叠一层新的 `0.8 m / 45 s` Tabu 圈（`L1006` 无频次限制与去重） -> 走廊被反复 Tabu 自封，死循环彻底锁死！

---

## 3. 窄道下长杆姿态偏宽与净空表现诊断

核查 `unverified_candidate_node.cpp` 与 `src/go_planner_mppi/src/spline_dial_mppi.cu` 可见，窄道下长杆之所以在非脱困/转向期常维持较宽横向姿态而非提前收窄，源于以下 4 处代价与控制联动冲突：

1. **`IDLE` 与 `in_place_turn_active_` 均维持初始横向 `goal_.arm`，未在窄道/原地转向时切换紧凑参考臂姿**：
   - `unverified_candidate_node.cpp:L361` 收到 `goal_3d` 时固定 `goal_.arm = arm_`（初始横向宽展态，横向跨度接近 `1.50 m`）。
   - `L1158–L1164` 进入 `in_place_turn_active_` 时只锁 `max_vx = 0.0f`、抬高 `goal_yaw_weight = 6.0f`，**并未把 `solver_goal.arm` 设为紧凑竖杆/纵置态，也没有提高 `arm_goal_weight`**（仍为极小的 `0.05f`，`L124`）。在 `1.1–1.5 m` 窄道中携 `1.5 m` 横杆原地旋转，极易因杆端触碰两侧 `0.22 m` 软排斥墙而被迫减速停转，直接踩中 `1.5 s` 看门狗。
2. **开阔区噪声衰减 + 臂速阻尼与平滑惩罚压制提前换姿**：
   - `unverified_candidate_node.cpp:L1145–L1151`：当 `last_predicted_clearance_ > 0.25 m` 时将机械臂采样噪声 `control_noise[3..8]` 缩减至 **`0.35x`**；同时 `L127–L128` 叠加 `smoothness_weight = 0.35f` 与 `w_arm_vel = 0.35f`（`spline_dial_mppi.cu:L422, L435–L439`）。
   - MPPI 代价函数中**没有任何针对窄道横向宽度/长杆横展的惩罚项**；只有在长杆真正逼近墙体 `< 0.22 m`（`soft_clearance_m = 0.22f`）时软排斥才会生效，此时留给 6 轴换姿的时间窗口（需 `1.5 ~ 2.5 s`）严重不足。
3. **脱困态 `compact_turn_arm` 仍沿用旧 3 轴侧收态而非已验证的 6 轴竖杆/低梁纵置态**：
   - `unverified_candidate_node.cpp:L1041` 定义的 `compact_turn_arm = {±1.50, 0.70, -1.40, -0.60, 0.15, 0.62}` 仍会使长杆在车身前后悬伸达 `1.4 m`（实测 `end_neg_base_x = -0.554 m, end_pos_base_x = +0.851 m`，总旋转扫掠半径 `~0.86 m`，直径 `1.72 m`），在 `1.1–1.5 m` 窄道内做 `COMPACT_TURN` 旋转依然非常贴壁；而 `spline_dial_mppi.cu:L281–L284` 已验证的 6 轴居中竖杆态 `kVertPos / kVertNeg`（旋转扫掠半径 `< 0.30 m`）并未设为 `COMPACT_TURN` 或 `in_place_turn_active_` 的目标臂姿（仅占 Pool A/B 中约 `3%` 的采样比例）。
4. **载荷质心前向进度代价对收臂的反向拉扯**：
   - `spline_dial_mppi.cu:L430–L433, L517–L520` 对载荷质心施加 `0.35 * goal_pos` 欧氏引力。当横杆前伸时质心距前方子目标更近，而向机身居中/后方收拢竖杆时质心短暂后移，在刚进入窄道但尚未触发 `0.22 m` 软排斥前，会进一步延缓主动收窄。
