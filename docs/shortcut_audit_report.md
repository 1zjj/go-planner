# 全局 A* 引导路径到局部前瞻子目标截取与防抄近道现状只读审计报告

- **审计对象**：`/home/roy/go_planner` 当前最新代码（严格只读，未修改任何源码/配置/launch，未触碰 `/home/roy/go_local_ws`，未操作后台进程）
- **核心涉及文件**：
  - `src/go_planner_runtime/src/unverified_candidate_node.cpp`
  - `src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp`
  - `src/go_planner_mppi/src/spline_dial_mppi.cu`
  - `src/go_planner_perception/src/gpu_circular_map.cu`

---

## 1. 引导路径与前瞻点选取全链路

### 1.1 全局 A* 引导路径的生成、缓存与发布链路

1. **输入采集（10 Hz，`CandidateNode::cloudCallback`）**
   - 文件：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L593-L629`
   - 流程：每帧点云建图与 `deriveTerrainSupport()` 完成后，调用 `map_.project_2d_layer(near_stair, ground, origin_z, observed_2d, occupied_2d)`（实现在 `src/go_planner_perception/src/gpu_circular_map.cu:L231-L261`），将支撑面以上 `[0.05 m, 0.80 m]`（近楼梯区域 `[0.16 m, 0.80 m]`）投影为 `200 × 200 @ 0.05 m` 的 2D 栅格（`40 KB`）；在 `astar_input_mutex_` 下写入 `astar_input_`（含 `observed_2d`、`occupied_2d`、`support_z`、`support_valid`、`support_measured`、`stair`），并调用 `astar_cv_.notify_one()`。
2. **后台异步全局 A*（默认 `astar_hz_ = 7.0 Hz`，`CandidateNode::astarLoop`）**
   - 文件：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L635-L710`
   - 线程私有持久图：`go_planner_topology::Global2p5dMap global_map`（`500 × 500 @ 0.10 m = 50 m × 50 m`，`L640`）。
   - 每周期执行：
     - `L649-L655`：当 `input.map_version != last_fused_version` 时调用 `global_map.fuseLocalGrid(...)` 增量融合并刷新局部 2D 距离场 `clearance_2d_cm_`（`global_2p5d_map.hpp:L102-L183`）；
     - `L656-L663`：在 `tabu_mutex_` 下取出 `pending_tabu_` 并调用 `global_map.addTabu(...)`；
     - `L682-L683`：调用 `global_map.plan(start_x, start_y, goal.x, goal.y, fallback_z, now.toSec(), astar_budget_ms_)`（默认预算 `35.0 ms`，`L140`），生成世界系离散路径 `world_path`（相邻步距 `0.10 m` 或 `0.1414 m`，每点 `z = support_valid ? support_z : fallback_z`，`global_2p5d_map.hpp:L368`）；
     - `L684-L701`：写入 `GuideSnapshot`（含 `world_path`、`result`、`map_version`、`goal_generation`、`stamp`、`projected`），在 `guide_mutex_` 下发布到 `latest_guide_`。
3. **RViz 橙黄色引导线发布（30 Hz，`CandidateNode::publishMarkers`）**
   - 文件：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L1418-L1431`（调用点：`L1161` 失败分支、`L1190` 成功分支）
   - 将当前消费到的 `guide_world_path` 全量点（高度抬升 `p[2] + 0.03`）作为 `LINE_STRIP`（`ns = "support_astar_advisory_unverified"`, `id = 2`, 橙黄色 `rgba=(1.0, 0.65, 0.05, 0.9)`）发布到 `/planning/markers`。点数 `< 2` 时发 `DELETE`。

### 1.2 `solveCallback()` 消费引导路径与截取 `solver_goal` 规则

- **位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L764-L824` 与 `src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp:L374-L411`

| 维度 | 当前实现精确位置 | 现行规则与数值 |
|---|---|---|
| 引导路径有效性校验 | `unverified_candidate_node.cpp:L769-L776` | 要求 `latest_guide_.valid && goal_generation == generation && age ∈ [-0.05, 0.5] s`（`kGuideMaxAgeS = 0.5`, `L163`）；否则视为空路径 |
| 前瞻距离上限 | `unverified_candidate_node.cpp:L781-L782` | 固定硬编码 **`lookahead_m = 2.0 m`**，无动态缩距或曲率/拐角限幅 |
| 路径投影与索引推进 | `global_2p5d_map.hpp:L378-L395`（`extractLookahead`） | 1. 每帧从 `i = 0..path.size()-1` **全量遍历**找距 `(start_x, start_y)` 欧氏距离平方最小的点 `best_idx`（**无历史索引单调推进记忆**）；<br>2. 从 `best_idx + 1` 起累加相邻点弧长 `accum`，首次满足 `accum >= 2.0` 或到达末端时停在离散点 `path[idx]` |
| 子目标 `(x, y, z)` 赋值 | `unverified_candidate_node.cpp:L783-L789` | 仅当 `la.valid && (!la.reached_path_end || guide_projected)` 时令 `solver_goal.(x, y, z) = (la.x, la.y, la.z)`；若已到路径末端且未投影（余长 `< 2.0 m`），则沿用原始 `goal.(x, y, z)` |
| 航向 `solver_goal.yaw` 计算 | `global_2p5d_map.hpp:L401-L409`；`unverified_candidate_node.cpp:L787-L795` | 1. 截取前瞻点时：`i0 = max(0, idx-2)`, `i1 = min(size-1, idx+2)`（前后各 2 格约 `0.40 m` 弦向量）算 `tangent_yaw = atan2(tdy, tdx)`，弦长 `<= 1e-6` 时退化为 `atan2(la.y - start_y, la.x - start_x)`；<br>2. 仅当 `dist_to_final_goal >= 0.35 m` 时采用切线（或直连终点方位）；`< 0.35 m` 时才对齐用户设定的 `goal.yaw` |
| 路径不存在 / 过期 / 超界回退 | `global_2p5d_map.hpp:L241-L254`；`unverified_candidate_node.cpp:L793-L795, L811-L824` | 1. 目标超出 `50 m × 50 m` 全局图内框（留 `0.5 m` 边距）时沿直线截断至全局图边界，**不针对 `10 m × 10 m` 局部窗口做边界裁剪**；<br>2. 当 `guide_world_path.empty()`（A* `NO_PATH`/`TIMEOUT` 或 `> 0.5 s` 过期）：`solver_goal.(x, y)` 直接退回原始用户终点 `goal.(x, y)`，`yaw` 在 `>= 0.35 m` 时取直连方位；`z` 若目标在局部 `200×200` 图内且 `support_valid == 1` 取 `snapshot.support_z[gid]`，否则退回 `start.support_z` |

> **隐蔽高度回退漏洞（`L783` 与 `L811` 的衔接缝隙）**：当 `guide_world_path` 非空且 `la.reached_path_end && !guide_projected`（机器人距目标弧长 `< 2.0 m`）时，`L783` 分支不覆盖 `solver_goal.z`，而 `L811` 仅在 `guide_world_path.empty()` 时修补 `solver_goal.z`。若用户通过 RViz 2D Nav Goal 发出 `goal.z = 0.0`（相对一楼地面 `-0.39 m` 或二楼平台 `+0.41 m`），最后 `2.0 m` 内会把 `goal.z = 0.0` 直接送入 MPPI 终端高度代价。

---

## 2. 防遮挡 / 防跨角 / 防跨高差检查现状

### 2.1 占据栅格 / 墙体 / 护栏射线遮挡检查：**完全缺失**

- `Global2p5dMap::extractLookahead()`（`global_2p5d_map.hpp:L374-L411`）是 `static` 纯折线几何函数，**不接收也不访问任何占据栅格、距离场或 ESDF**。
- `solveCallback()`（`unverified_candidate_node.cpp:L779-L795`）在取得 `la` 后直接使用，且执行位置在 `L798` 获取 `map_mutex_` 之前——**未对线段 `start_xy -> candidate_xy` 做任何占据栅格射线（DDA/Bresenham）、`occupied_2d`、`clearance_2d_cm_` 或 3D ESDF 遮挡检查**。
- **直接后果**：只要全局路径经过墙角、门柱、L 型转折或楼梯护栏，2.0 m 弧长前瞻点会直接落到障碍物另一侧，`robot_xy -> solver_goal_xy` 连线横穿墙体/护栏。

### 2.2 路径切线突变 / 拐角截断：**完全缺失**

- `extractLookahead()`（`global_2p5d_map.hpp:L391-L395`）只判断 `if (accum >= lookahead_m) break;`，**完全未计算相邻路径段夹角、累计偏转角或曲率突变**。
- 在 L 型 90° 走廊拐角、U 型入口或楼梯入口/出口转折处，前瞻点不会停在拐点前，而是沿折线继续越过拐角走满 2.0 m。

### 2.3 支撑面连通性与高度一致性检查：**仅在 A* 逐格扩展存在，前瞻截取阶段完全缺失**

- **A* 搜索阶段已有逐格高差/坡度检查**（`global_2p5d_map.hpp:L328-L331`）：
  ```cpp
  if (support_valid_[top.id] && support_valid_[nid]) {
    dz = std::fabs(static_cast<double>(support_z_[nid]) - static_cast<double>(support_z_[top.id]));
    if (dz > cfg_.max_step_m || std::atan2(dz, step_dist) > cfg_.max_slope_rad) continue;
  }
  ```
  阈值：`max_step_m = 0.18 m`，`max_slope_rad = 0.45 rad`（`global_2p5d_map.hpp:L44-L45`）。此外，局部地形检测中还有 `deriveTerrainSupport`（`unverified_candidate_node.cpp:L1282, L1309, L1325`：`slope <= 0.45 rad`，台阶判断 `tread <= 0.03 m, rise ∈ [0.04, 0.18] m`，连续楼梯 `>= 25` 格且 `z_span >= 0.10 m`）。
- **前瞻点截取阶段无任何支撑面/高差校验**：
  - `extractLookahead()` 与 `solveCallback()` **未校验 `|la.z - start.support_z|` 高度差上限**；
  - **未校验 `start_xy -> la_xy` 直线连线上是否存在 `support_valid == 0` 断崖/悬空区、跨台阶护栏或楼层高差跃变**；
  - **未区分平地/楼梯过渡点**（例如机器人在楼梯外平地，2.0 m 前瞻可能直接跨过护栏落在楼梯中段或二楼平台边缘）。

---

## 3. 与局部规划器（MPPI）、原地转向与脱困/Tabu 的联动现状

### 3.1 对 `solver_goal.yaw` 与大角度原地转向门控的联动

- **关键代码**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L858-L873` 与 `L1092-L1098`
  ```cpp
  double fov_target_yaw = solver_goal.yaw;
  if (dist_to_user_goal > 0.35 &&
      escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
    const double gdx = solver_goal.x - start.x, gdy = solver_goal.y - start.y;
    if (std::hypot(gdx, gdy) > 0.10) fov_target_yaw = std::atan2(gdy, gdx);
    const double yaw_err_abs = std::fabs(std::remainder(fov_target_yaw - start.yaw, 2.0 * M_PI));
    if (!in_place_turn_active_ && yaw_err_abs > 1.05) in_place_turn_active_ = true;
    else if (in_place_turn_active_ && yaw_err_abs < 0.44) in_place_turn_active_ = false;
  }
  ```
- **联动机制与抄近道放大效应**：
  - 原地转向门控**忽略了 `la.tangent_yaw`**，强行使用**直连方位角 `atan2(solver_goal.y - start.y, solver_goal.x - start.x)`**（阈值：触发 `> 1.05 rad (60°)`，退出 `< 0.44 rad (25°)`）；触发后在 `L1092-L1098` 锁死 `max_vx = 0.0f`、`goal_yaw_weight = 6.0f`、并把 `solver_goal.(x,y)` 钉在 `start.(x,y)` 原地转。
  - 当 2.0 m 前瞻点跨过拐角落在墙后时，直连方位直接指向墙面，不仅把车头提前拧向墙角，还会在狭窄拐角触发原地转向（1.5 m 长杆扫近墙体）或直接触发原地转看门狗（`1.5 s`）。

### 3.2 对 MPPI 进度代价、终端代价与冷启动速度种子的联动

- **过程进度代价**（`src/go_planner_mppi/src/spline_dial_mppi.cu:L428-L433`）：每步计算底盘欧氏距 `remaining = hypotf(goal.x - state.x, goal.y - state.y)` 与载荷质心欧氏距 `payload_rem = hypotf(goal.x - payload_com_x, goal.y - payload_com_y)`（权重 `goal_pos = 12.0`, `payload_progress = 0.35`）。
- **终端代价**（`spline_dial_mppi.cu:L510-L520`）：同样为单点欧氏二次项 `goal_pos*(dx^2+dy^2+dz^2) + goal_yaw*dyaw^2 + payload_progress*goal_pos*(pdx^2+pdy^2)`。
- **冷启动速度与 Pool A 先验种子**（`spline_dial_mppi.cu:L803-L812, L277-L279`）：`target_yaw = atan2(goal.y - start.y, goal.x - start.x)`（直连方位），`initial_vx = min(max_vx, (dist_xy / horizon_s) * max(0, cos(yaw_error)))`，`initial_wz = clamp(yaw_error / horizon_s, -max_wz, max_wz)`，Pool A 同步使用 `cold_vx / cold_wz`。
- **本质局限**：MPPI 完全看不到全局 A* 折线，只受单点 `solver_goal` 的直线引力与 `cold_vx/cold_wz` 牵引。**只要前瞻点存在跨角遮挡，MPPI 代价与先验池就会系统性地诱发“抄近道顶墙”**。
- **Warm-start 未感知 `solver_goal` 跳变**（`unverified_candidate_node.cpp:L1025-L1026`）：热启动重置判据检查的是原始 `goal`（`hypot(goal.x - warm_goal_.x, goal.y - warm_goal_.y) <= 0.30`），而非局部子目标 `solver_goal`；当全局路径改道导致 `solver_goal` 突跳时，旧控制序列仍会沿热启动惯性继续执行若干帧。

### 3.3 与脱困 FSM / Tabu 的联动及风险点

- **当前联动流程**（`unverified_candidate_node.cpp:L877-L1023`）：
  1. 触发条件：`IDLE` 且 `dist_to_user_goal > 0.35 m` 且无近期动态障碍（`< 1.2 s`）时，若 A* 阻断/MPPI 连续失败 `>= 6` 次并停滞 `1.2 s`（楼梯 `2.5 s`），或运动看门狗 `3.0 s` 内位移 `< 0.05 m`（原地转向时 `1.5 s` 内位移 `< 0.05 m` 且偏航 `< 0.15 rad`，楼梯 `6.0 s`），触发 `escape_fsm_.trigger(...)` 进入 `FIND_BACKTRACK`。
  2. Tabu 写入：`L944-L948` 在 `tabu_mutex_` 下压入 `PendingTabu{start.x, start.y, radius=0.8, ttl=45.0, now, penalty=8.0f}` 并 `astar_cv_.notify_one()`；`astarLoop()` 唤醒后调用 `global_map.addTabu(...)` 并在同拍重新 `plan()`。
  3. 脱困执行：`BACKTRACK`（`L982-L1003`，最长 `12 s`）与 `COMPACT_TURN`（`L1004-L1023`，最长 `10 s`）会直接覆盖 `solver_goal` 为历史回退点或原地 180° 转向目标，屏蔽全局前瞻点。
- **明确存在的 3 类风险点**：
  1. **“全局线已改道，但前瞻点仍跨角指回旧障碍/Tabu 区”**：Tabu 半径仅 `0.8 m`（直径 `1.6 m`），全局 A* 绕过 Tabu 圈后，退回 `IDLE` 时 `2.0 m` 固定弧长前瞻往往直接越过弯道落在障碍/Tabu 另一侧，机器人到前瞻点的直线连线重新穿过旧障碍或 Tabu 区。
  2. **前瞻点高频跳变与原地转向抖动**：`extractLookahead` 无单调推进、无空间滞回、无遮挡裁切；当全局 7 Hz 路径在两条等代价绕行通道间来回翻跳，或机器人经过自相交/折返段使全局最近点 `best_idx` 跳变时，`solver_goal` 与 `fov_target_yaw` 会瞬间跳变并反复触发 `in_place_turn_active_`。
  3. **脱困结束瞬间方向错配**：`COMPACT_TURN` 固定转向 `start.yaw + pi`（`L971`），回到 `IDLE` 时未与新全局路径切线对齐；若此时 `solver_goal` 跨角或大幅偏离车头，叠加未按 `solver_goal` 重置的 Warm-start，易再次进入原地转向或停滞循环。

---

## 4. 截取前瞻点时可直接读取的栅格与地图接口清单

下表列出两个相关线程中可直接获取的所有占据、距离场、支撑高程与楼梯数据源：

| 可用线程 | 数据对象 / 变量与定义位置 | 可读取字段 | 坐标系 | 尺寸与分辨率 | 加锁方式与并发安全性 |
|---|---|---|---|---|---|
| **`astarLoop()` 线程**（7 Hz） | `global_map`（`Global2p5dMap`，`unverified_candidate_node.cpp:L640`；定义 `global_2p5d_map.hpp:L602-L609`） | `observed_`、`occupied_`、`stair_`、`support_valid_`、`terrain_blocked_`、`support_z_`（float）、`clearance_2d_cm_`（uint8，2D EDT 厘米）、`tabu_penalty_`（float） | `world`（首帧居中固定 `origin_x_, origin_y_`） | `500 × 500 @ 0.10 m`（`50 m × 50 m`） | **完全无锁**（线程栈私有对象，零 `map_mutex_` 争用）；注：目前仅暴露了 `occupied`/`observed`/`clearanceCm`/`tabuPenalty` 的 public getter，`support_z_`/`support_valid_`/`stair_`/`terrain_blocked_` 可直接在 `Global2p5dMap` 成员方法内访问 |
| **`astarLoop()` 线程**（7 Hz） | `input`（`CandidateNode::AstarInput`，`unverified_candidate_node.cpp:L644-L648, L1532-L1542`） | `observed_2d`、`occupied_2d`、`support_z`、`support_valid`、`support_measured`、`stair` | `world`（局部滑窗 `origin_x, origin_y`） | `200 × 200 @ 0.05 m`（`10 m × 10 m`） | 短持有 `astar_input_mutex_` 拷贝一份后立即释放 |
| **`solveCallback()` 线程**（30 Hz） | `latest_occupied_2d_`（`unverified_candidate_node.cpp:L605, L934-L937, L1566`） | `occupied_2d`（GPU `project_2d_layer` 支撑面以上 `[0.05/0.16, 0.80] m` 占据投影） | `world`（`latest_snapshot_.origin_x, origin_y`） | `200 × 200 @ 0.05 m`（`10 m × 10 m`，40 KB） | 需在 `map_mutex_` 下读取（`solveCallback` 在 `L798` 获取 `map_mutex_`，**注意现行 `extractLookahead` 在 `L781`，位于加锁之前**） |
| **`solveCallback()` 线程**（30 Hz） | `latest_snapshot_`（`GridSnapshot`，`unverified_candidate_node.cpp:L571-L604, L810`） | **CPU 可直接读**：`support_z`、`support_valid`、`support_measured`、`support_stance`、`support_interpolated`、`support_roll`、`support_pitch`、`stair`<br>**仅 GPU 指针（不可在 CPU 直接解引用）**：`device_observed`、`device_esdf_cm`、`device_self_mask`（正常帧 host 3D 数组为空） | `world`（`origin_x, origin_y, origin_z`） | 2D CPU：`200 × 200 @ 0.05 m`；3D GPU：`200 × 200 × 80 @ 0.05 m` | 已在 `L798` 持有 `map_mutex_` 期间安全可读 |

### 当前接口缺口小结

1. `solveCallback()` 当前未保存 `latest_observed_2d_`（在 `cloudCallback:L621` 被 `std::move` 进 `astar_input_`），也无法直接读取全局 2D 距离场 `clearance_2d_cm_` 与 `tabu_penalty_`。
2. `Global2p5dMap` 已经同时拥有完整的 `occupied_`、`terrain_blocked_`、`clearance_2d_cm_`、`support_valid_`、`support_z_`、`stair_`、`tabu_penalty_`，但 `extractLookahead` 目前设计为无状态的 `static` 函数，完全没有利用这些现成地图层来做视线无遮挡检查、拐角截断、安全走廊校验或支撑高差连续性校验。
