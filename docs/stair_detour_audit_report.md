# 楼梯中段橙色全局 A* 退下楼梯绕左侧未观测区上二楼 只读诊断报告

- **诊断时间**：2026-12-13 02:47 CST
- **目标系统**：`ROS_MASTER_URI=http://127.0.0.1:11419`（全程严格只读，未修改任何源码/配置/launch，未重启或终止任何后台进程，未触碰 `/home/roy/go_local_ws`）
- **核心结论预览**：楼梯中段无法直上二楼、橙色全局 A* 被迫退下楼梯绕左侧护栏外未观测区“跨崖”直连二楼平台，是由 **4 个代码级确定性机制**共同造成的：
  1. **核心阻断 1（上方台阶被 2D 投影误标为实心墙）**：`unverified_candidate_node.cpp:L546` 采集地面支撑点时硬截断了 `point.z > ground + 0.24 m`，导致高出机器人当前脚底 `0.24 m` 以上的所有上方台阶与二楼平台（`+0.48 m`）全部 `support_valid = 0`；随后 `gpu_circular_map.cu:L242-L260`（`project_2d_layer_kernel`）对 `support_valid == 0` 的格子回退使用**机器人当前较低的 `fallback_ground_z`** 扫描 `[ground + 0.05, ground + 0.80] m`，把前方更高台阶与平台边缘全部命中为 `occ = 1`，且第 258 行仅清零了 `obs = 0` 却**原样输出了 `out_occupied_2d = 1`**，经 `global_2p5d_map.hpp:L170-L172`（`fuseLocalGrid`）直接写入 `occupied_ = 1` 并经 EDT 外扩 `0.30 m` 硬净空，**在楼梯中上方横向焊死了一堵实心 2D 障碍墙**。
  2. **核心阻断 2（未膨胀到的单级 `0.06 m` 立面同样触发 2D 误占据）**：`gpu_circular_map.cu:L243` 在 `near_stair == 0` 时使用 `z_floor_margin = 0.05 m`，而 Task15 台阶单级踢面高度为 `0.06 m > 0.05 m`，在 `near_stair`（仅覆盖距机器人 `1.5 m` 内检测到 `≥ 25` 格后外扩 `0.25 m` 的区域）之外的正常台阶立面也会被直接标为 `occupied_ = 1`。
  3. **核心阻断 3（`0.10 m` 全局图单格坡度硬拒 `0.06 m` 台阶）**：`global_2p5d_map.hpp:L496-L499`（`plan()`）在任意相邻两格均有 `support_valid == 1` 时强制要求 `atan2(dz, step_dist) <= 0.45 rad`，且**未对 `stair_ == 1` 放行**；在 `0.10 m` 全局栅格上，未经平面拟合平滑的单级 `0.06 m` 台阶跳变对应的格间坡度为 `atan2(0.06, 0.10) = 0.5404 rad (30.96°) > 0.45 rad (25.78°)`，直接被硬拒绝。
  4. **左侧未观测区“无视 0.48 m 断崖跨上二楼”机制**：当直上楼梯被上述 1–3 彻底封死后，全局 A* 只能寻找任何有限代价的连通路径（即使 `unknown_cost_multiplier = 6.5`）；而 `global_2p5d_map.hpp:L496` 的高差/坡度门控仅在 **`support_valid_[top.id] && support_valid_[nid]` 同时为 1** 时执行——只要经过未观测区（`support_valid_ == 0`，且 `isHardClear` 默认 `clearance_2d_cm_ = 255` 放行），从“一楼已观测 → 左侧未知区 → 二楼未观测平台”的每一条跨层衔接边 `dz` 均被强制置为 `0.0`，**完全绕过高差与悬崖约束**！

---

## 一、 现场状态抓包与历史日志回溯

### 1.1 楼梯中段触发退下绕行的真实日志时间戳（`task-1602.log`）

```text
[1797100961.201] Setting goal: (11.701, 4.554, 0.000) yaw=+0.355       <-- ① 机器人在楼梯上，用户点击二楼平台目标
[1797100961.363] [PlannerTurn] large_turn=1 yaw_err=3.03 rad (174°)    <-- ② want_vert=0 (确认处于 MODE_STAIR!)，
                 vx_scale=0.00 want_vert=0 overhead_clear=1 w_ahead=0.50   但橙色全局 A* 立刻指向正后方 (-X) 退下楼梯！
[1797100963.904] Setting goal: (11.156, 3.018, 0.000) yaw=+0.212       <-- ③ 改点楼梯口/平台近端，航向恢复向前 (0.68 rad)
[1797100966.810] Setting goal: (11.554, 5.030, 0.000) yaw=+0.170       <-- ④ 再点二楼平台内部
[1797100966.930] [PlannerTurn] large_turn=1 yaw_err=3.06 rad (175°)    <-- ⑤ 橙色全局 A* 再次指向正后方退下楼梯！
                 vx_scale=0.00 want_vert=0 overhead_clear=1 w_ahead=0.50
[1797100975~069] 机器人沿橙色全局路径退下楼梯、绕出左侧护栏外侧 (y_lio 升至 6.96 m，即 sim y=+3.96 m 绕到二楼北外墙后方)
[1797101069~175] 在二楼北外墙外东侧 (14.84, 6.34) ~ (13.67, 7.35) 之间连续 3 轮 BACKTRACK->COMPACT_TURN（一楼无法翻墙上二楼）
```

### 1.2 当前实时抓包数据（`1797101179.01`）

- **`/lio/odom`**：`x = 14.051 m, y = 6.956 m, z = 0.110 m`（对应仿真系 `sim_x = +5.051, sim_y = +3.956`，已绕到二楼北墙 `upper_platform_outer`（`y_sim = 3.2`）外侧的一楼地面；`roll = +0.002, pitch = -0.006, yaw = -0.469 rad`）。
- **`/planning/state`**：`terrain_mode = 0 (FLAT)`, `escape_state = 0 (IDLE)`, `astar_status = success`, `astar_guide_cells = 48`, `astar_ms = 2.38 ms`, `astar_expanded = 13369`, `clearance_m = 0.100 m`, `unknown_fraction = 0.056`, `warm_start = 1`, `compute_ms = 1.87 ms`。
- **`/planning/control/shield_state`**：`reason = tracking_discrete_candidate`, `raw_preview_clearance = 0.296 m`, `speed = 0.139 m/s`, `cycle_ms = 20.00 ms`。
- **当前橙色全局引导路径（`support_astar_advisory_unverified`，共 48 点，目标 `goal_3d = (11.554, 5.030, 0.0)`）**：

| 序号 | `(x, y, z)` (m) | 栅格状态解析 |
|---:|---|---|
| `[0]` | `(14.05, 6.95, -0.267)` | 一楼北外墙外已观测地面（`support_valid = 1`） |
| `[6]` | `(14.65, 6.55, -0.249)` | 沿北墙外向东绕过墙端（`x_lio = 13.85`） |
| `[12]` | `(14.85, 5.95, -0.223)` | 墙端边缘，即将切入未观测区 |
| **`[15]`** | **`(14.75, 5.65, -0.252)`** | **进入未观测区（`z = -0.252 = fallback_z + 0.03`，`support_valid_ = 0`）** |
| `[27]` | `(13.55, 5.45, -0.252)` | 沿未观测区直接横向穿越二楼平台/下楼梯悬崖 |
| **`[47]`** | **`(11.55, 5.05, -0.252)`** | **直达二楼平台目标（实际比一楼高 `+0.48 m`，但全程 `support_valid_ = 0` 无高差校验）** |

---

## 二、 楼梯直上通道的逐格阻断机制核查

Task15 上楼梯参数（[difficulties.yaml:L35-L47](file:///home/roy/go_planner/src/go_planner_sim_assets/scenarios/task15_multi_level_long_rod_transport/difficulties.yaml#L35-L47)）：宽 `1.45 m`（左右护栏各扣 `0.30 m` 硬净空后中心可行宽 `0.85 m`，**护栏并未挤死通道**）、共 `8` 级台阶、每级踏面 `tread = 0.35 m`、踢面 `rise = 0.06 m`、总高差 `+0.48 m`（宏观坡度 `atan(0.06/0.35) = 0.170 rad = 9.7°`）。

逐项核查 `Global2p5dMap` 全部 6 个状态层，**直上楼梯被阻断的精确根因如下**：

| 状态层 | 代码位置 | 在楼梯中段的实际判定与是否卡断直上通道 |
|---|---|---|
| **`occupied_`（主阻断 1）** | `unverified_candidate_node.cpp:L546` → `gpu_circular_map.cu:L241-L260` → `global_2p5d_map.hpp:L170-L172` | **直接卡断！** 机器人处于楼梯低/中段时，高于脚底 `+0.24 m` 的上方台阶与平台被 L546 过滤导致 `support_valid = 0`；`project_2d_layer_kernel` 回退机器人脚底 `fallback_ground_z` 扫描 `[ground + 0.05, ground + 0.80] m`，将前方上方台阶全部命中为 `occ = 1` 且第 258 行只清了 `obs = 0` 未清 `occ`；`fuseLocalGrid` 在 `!stair_[gid]` 下将其直接写入 `occupied_[gid] = 1`。 |
| **`clearance_2d_cm_`（次级放大）** | `global_2p5d_map.hpp:L419-L423, L1023` | 上方台阶被标为 `occupied_ = 1` 后，2D EDT 立即将其向外膨胀 `hard_clearance_m = 0.30 m`（3 格），把“台阶误占据带”提前 `0.30 m` 推到机器人面前，彻底截断 `1.45 m` 宽楼梯的每一列。而两侧 `1.45 m` 护栏本身留有 `0.85 m` 净空（8–9 格），**并非护栏挤压所致**。 |
| **`support_z_` / 格间坡度（主阻断 2）** | `global_2p5d_map.hpp:L496-L499` | **直接卡断！** 即使上方台阶已有 `support_valid = 1`，只要落在 `deriveTerrainSupport` 局部平面拟合窗口之外（未平滑），单级 `0.06 m` 台阶在 `0.10 m` 全局栅格上的相邻格坡度为 `atan2(0.06, 0.10) = 0.5404 rad > max_slope_rad (0.45 rad)`，且第 498 行**未对 `stair_` 格放行**，逐格硬拒！ |
| **`terrain_blocked_`** | `unverified_candidate_node.cpp:L1482-L1491`；`global_2p5d_map.hpp:L181-L183` | **不是主因**：`deriveTerrainSupport` 仅对 `|Δz| <= 0.03 m` 邻格求差分梯度（L1482–1485），跨越 `0.06 m` 台阶时不计入差分，故正常踏面不会在 L1490 被误标为 `support_valid = 0` / `terrain_blocked_ = 1`。 |
| **`tabu_penalty_`** | `task-1602.log:L372-L385` | **不是初始原因**：在 `1797100961` 和 `1797100966` 两次出现 `yaw_err = 3.03 / 3.06 rad`（退下楼梯绕行）时，**日志中零 Tabu 写入**（首枚 Tabu 直到 `1797101069` 绕到北外墙后方才写入）。 |

---

## 三、 楼梯 2D 投影高度窗与地形分类代码逐行核查

### 3.1 `project_2d_layer_kernel`（[gpu_circular_map.cu:L231-L261](file:///home/roy/go_planner/src/go_planner_perception/src/gpu_circular_map.cu#L231-L261)）

```cpp
const bool valid = support_valid[id] != 0;                                       // L241
const float ground = valid ? support_z[id] : fallback_ground_z;                  // L242  <-- 缺 support 时回退到机器人当前较低高度！
const float z_floor_margin = (near_stair && near_stair[id]) ? .16f : .05f;       // L243  <-- 非 near_stair 时仅留 5 cm！
const int z0 = max(0, static_cast<int>(floorf((ground + z_floor_margin - origin_z) / resolution))); // L244
const int z1 = min(nz - 1, static_cast<int>(ceilf((ground + .80f - origin_z) / resolution)));       // L245
...
if (!valid) obs = 0;                                                             // L258  <-- 只清了 obs，未清 occ！
out_observed_2d[id] = obs;                                                       // L259
out_occupied_2d[id] = occ;                                                       // L260  <-- 上方台阶全部以 occ=1 写入全局图！
```

叠加 [unverified_candidate_node.cpp:L546](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L546)：
```cpp
if (point.self || point.z < ground - .12 || point.z > ground + .24) continue;    // L546
```
定量后果（设机器人位于第 2 级台阶 `ground = z_floor + 0.12 m`）：
- **第 5~8 级台阶与二楼平台**（高出 `z_floor` `+0.30 ~ +0.48 m`，相对机器人 `ground` 为 **`+0.18 ~ +0.36 m`**）：
  - 高于 `+0.24 m`（第 7、8 级台阶及平台）直接被 L546 过滤 → `support_valid = 0` → `project_2d_layer_kernel` 使用 `fallback_ground_z = ground` 扫描 `[ground + 0.05, ground + 0.80]` → **100% 命中台阶实体体素并输出 `out_occupied_2d = 1`**！
  - 处于 `[+0.05, +0.24 m]` 的台阶即使有 `support_valid = 1`，只要距检测到的局部踏面超过 `0.25 m` 膨胀半径（`near_stair = 0`，[unverified_candidate_node.cpp:L1536](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1536)），`z_floor_margin = 0.05 m < rise (0.06 m)` 同样会把单级立面标为 `out_occupied_2d = 1`！
- **更严重的是持久污染**：一旦远处的上方台阶在机器人还在楼梯底部/中段时被 `fuseLocalGrid`（[global_2p5d_map.hpp:L170-L172](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L170-L172)）写入 `occupied_[gid] = 1`，由于 `stair_[gid]` 此时为 `0`，该“伪墙”会持久化在全局图中，直到机器人靠得很近后 `stair_` 才有可能在未来覆盖它——但在那之前全局 A* 早已因为伪墙掉头退下楼梯！

### 3.2 `deriveTerrainSupport` 与 `ElevationStairLayer` 边界核查

- [unverified_candidate_node.cpp:L1502-L1533](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1502-L1533)：台阶检测要求沿 X/Y 连续 4 格满足 `tread_a <= 0.03 && tread_b <= 0.03 && rise ∈ [0.04, 0.18]` 且 `wall_above_2d[i2] == 0`，且仅统计距机器人 `<= 1.5 m` 内 `local_stair_cells >= 25` 才触发 `local_continuous_stairs` 和 `near_stair`（`dilate = 5` 格 = `0.25 m`）及平面拟合（`r_fit = 4` 格 = `±0.20 m`）。
- 这导致 **1.5 m 之外的台阶**、以及**台阶顶部与二楼平台衔接处**（因 L546 `+0.24 m` 截断丢失 `support_valid`）既拿不到 `stair_ = 1` 保护，也拿不到平面拟合平滑，双重命中上述阻断 1 和阻断 3。
- 另外 `ElevationStairLayer::observe()`（[elevation_stair_layer.cuh:L62-L90](file:///home/roy/go_planner/src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh#L62-L90)）本身工作正常，不会将正常踏面误标为 `terrain_blocked_`。

---

## 四、 左侧未观测区“跨崖上二楼”路径机制核查

核查 [global_2p5d_map.hpp:L420-L505](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L420-L505)（`Global2p5dMap::plan()`）：

```cpp
const auto isHardClear = [&](int x, int y) -> bool {
  const auto id = index(x, y);
  return !occupied_[id] && !terrain_blocked_[id] && static_cast<int>(clearance_2d_cm_[id]) >= hard_cm; // L422
};
...
double dz = 0.0;
if (support_valid_[top.id] && support_valid_[nid]) {                                                   // L496
  dz = std::fabs(static_cast<double>(support_z_[nid]) - static_cast<double>(support_z_[top.id]));     // L497
  if (dz > cfg_.max_step_m || std::atan2(dz, step_dist) > cfg_.max_slope_rad) continue;                // L498
}
const bool known = (observed_[nid] != 0 || support_valid_[nid] != 0);                                  // L500
double edge_cost = step_dist * (known ? 1.0 : cfg_.unknown_cost_multiplier) + 0.5 * dz;               // L501
```

为什么 A* 可以无视 `+0.48 m` 一/二楼高度差直接从左侧未观测区跨上二楼平台：
1. **直上楼梯被“伪墙 + 格间坡度”彻底断路**：正常楼梯路径代价变为 `+∞`（不可达），此时**无论 `unknown_cost_multiplier` 是 `3.0` 还是 `6.5`（甚至 `65.0`），只要左侧未知区存在有限代价路径，A* 必然选择退下楼梯绕左侧未知区**！
2. **未观测区默认无限净空（`255 cm`）**：`clearance_2d_cm_` 初始化为 `255`（[L62](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L62)），未观测格 `occupied_ = 0, terrain_blocked_ = 0, clearance = 255 >= 30`，`isHardClear` 全部放行且无任何居中惩罚。
3. **跨未知区边界彻底丢失高差守恒约束**：L496 的 `if (support_valid_[top.id] && support_valid_[nid])` 仅在相邻两格**同时**具备有效支撑高程时才校验 `dz <= 0.18 m`。当路径从一楼已观测区（`z ≈ -0.39 m, support_valid = 1`）跨入护栏外未知区（`support_valid = 0`），再从未知区跨入二楼平台目标（实测 `support_valid = 0`，或即便二楼边缘有 `support_valid = 1, z ≈ +0.09 m`），**入未知边与出未知边均不满足双端 `support_valid == 1`，`dz` 被置 0，0.48 m 物理悬崖在全局 A* 中被完全“隐身”**；这也在本次实时抓包的 48 点橙色路径中得到了直接印证（第 15–47 点全程 `z = -0.252 m` 横穿二楼悬崖直抵 `(11.55, 5.05)`）。
