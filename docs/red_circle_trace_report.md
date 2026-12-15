# 红圈区域（低梁出口 → 开阔区 → 上楼前）轨迹折返 / 缠绕只读溯源报告

- **检查时间**：2026-12-13（严格只读日志溯源与源码审计，未修改任何源码/配置/launch，未重启或终止当前 `task-1298` 后台进程，未触碰 `/home/roy/go_local_ws`）
- **目标运行实例**：`ROS_MASTER_URI=http://127.0.0.1:11419`（`task-1298.log`，日志目录 `/home/roy/.ros/log/6ab83792-f647-11f1-9f1c-59164b2ecfee/`）
- **核心区分说明**：当前机器人已停在全图最远端的下楼楼梯目标处（`world=(15.184, 5.281, 0.201)`，`reason=goal_reached`）；本报告专门回溯其在到达终点之前**穿过低梁 `beam_10` 至进入 L 走廊/上楼前**这一段（红圈折返段）的真实时间线与代码触发机制。

---

## 1. 日志与历史事件回溯（红圈区域对应的时刻、空间区间与异常耗时）

### 1.1 场景精确几何坐标（红圈对应区域）

基于 `src/go_planner_sim_assets/worlds/task15_normal.world` 与 FAST-LIO2 `world` 锚点（`world = sim + [9.0, 3.0, -0.392]`）：

| 场景构件 | `sim` 坐标范围 `(x, y, z)` (m) | `world` 坐标范围 `(x, y)` (m) | 空间特征 |
|---|---|---|---|
| `early_corridor_north` / `_south` | `x∈[-9.20,-3.40]`, `y∈[-4.50,-4.20] / [-1.90,-1.60]` | `x∈[-0.20,5.60]`, `y∈[-1.50,-1.20] / [1.10,1.40]` | 宽 `2.30 m` 入口走廊，在 `world_x = 5.60` 处开口 |
| `beam_10`（低梁） | `x∈[-5.56,-5.04]`, `y∈[-4.15,-1.85]`, **`z∈[1.14,1.44]`** | `x∈[3.44,3.96]`, `y∈[-1.15,1.15]` | 梁底离地仅 **`1.14 m`**（低于 6 轴竖杆 `1.82 m`） |
| `l_corridor_wall_west` | `x∈[-3.34,-3.04]`, `y∈[-2.40,-0.40]` | `x∈[5.66,5.96]`, `y∈[0.60,2.60]` | 走廊出口正前方**向南探出 `0.50 m`**（至 `y=0.60`），构成 90° 急弯墙角 |
| `l_column_1` / `l_column_2` | `[-3.14,-2.96]×[-2.29,-2.11]` / `[-1.84,-1.66]×[-1.34,-1.16]` | `[5.86,6.04]×[0.71,0.89]` / `[7.16,7.34]×[1.66,1.84]` | 紧邻 L 走廊入口与中段，将 L 走廊有效净宽收窄至 **`1.12 m`** |
| `l_corridor_wall_east` | `x∈[-1.76,-1.46]`, `y∈[-2.40,-0.40]` | `x∈[7.24,7.54]`, `y∈[0.60,2.60]` | L 走廊东墙，其南侧与东侧为大开阔区 |
| `ascent_tread_0`（上楼起点） | `x∈[-1.80,-1.45]`, `y∈[-0.66,0.66]` | `x∈[7.20,7.55]`, `y∈[2.34,3.66]` | L 走廊北端向东 90° 转入 8 级上楼台阶 |

### 1.2 本次运行（`task-1298.log`）全程时间线与红圈段异常驻留铁证

本次从下发目标（`L159`, `t0 = 1797092240.65`, `goal = (15.166, 5.257, 0.000)`）到抵达终点（`L561`, `dt = 403.5 s`）共耗时 **`~403 s`**（`~12,089` 个 30 Hz 候选周期）。按 `max_speed = 0.15 m/s` 计算，约 `22 m` 全程理论通行仅需 `~147 s`，**多出的 `~255 s` 中有 `~222 s` 集中消耗在穿过低梁后至上楼前的红圈区（`dt = 40.3 ~ 262.3 s`）**：

| 相对时刻 `dt` (s) | 绝对时间戳 | 日志行号 | `rays` 与 `clearance` / `compute_ms` 特征 | 对应实际空间阶段与事件 |
|---|---|---|---|---|
| `0.0 ~ 30.3` | `1797092240.7 ~ 2270.9` | `L161–L191` | `rays: 6699→7159→6615`, `clr=0.115~0.140` | 起步穿过 `gate_8/9` 并接近低梁 `beam_10` |
| `32.3 ~ 38.3` | `1797092272.9 ~ 2278.9` | `L192–L198` | `clr` 降至 `0.115`, `rays: 6453→5525` | 低姿穿过 `beam_10`（`world_x = 3.44..3.96`） |
| **`40.3 ~ 262.3`** | **`1797092281.0 ~ 2502.9`** | **`L200–L420`** | **出现 8 轮清晰周期性往返振荡（每轮 `18 ~ 40 s`）**：`rays` 周期性在 `5281 ~ 6512` 之间来回摆动（出走廊口面向开阔区降至 `~5300`，退回走廊内升至 `~6300–6500`）；波峰处 `compute_ms` 反复由 `1.8 ms` 跳至 `4.4 ~ 8.4 ms`（触发 MPPI Pass-2 `unknown_fraction >= 0.10` 重积分）；`dt=173.5–181.6 s` 出现持续 `8 s` 的 `clr=0.040 m` 近障碍挤压；**期间 `no_candidate_passed = 0` 次** | **红圈折返/缠绕段（`world_x ≈ 4.0 ~ 6.2 m`, `beam_10` 东出口至 `l_corridor_wall_west` 拐角及开阔区交界）** |
| `264.3 ~ 284.5` | `1797092504.9 ~ 2525.1` | `L422–L442` | `clr: 0.090 → 0.040 (268.3–278.4 s, 10 s) → 0.140`, `ms` 峰值 `9.6 ms` | 最终突破 L 走廊入口与 `l_column_1` 拐角 |
| `286.5 ~ 359.1` | `1797092527.1 ~ 2599.8` | `L444–L516` | `clr` 稳定在 `0.090 m`, `rays` 稳步降至 `3526` | 顺畅通过 L 走廊、8 级上楼台阶与二楼平台 |
| `361.2 ~ 403.5` | `1797092601.8 ~ 2644.2` | `L518–L561` | `dt=372.9 s (L529, astar_guide_cells=32)` 与 `dt=383.2 s (L540, astar_guide_cells=23)` 仅发生 2 次单帧 `no_candidate_passed`（均在 `<0.4 s` 内自愈）；`dt=403.5 s` 起 `rays=4991, clr=0.080` 稳定不动 | 穿过二楼垂梁/转角柱并沿下楼台阶抵达 `goal_reached` |

> **日志可观测性边界客观说明**：
> - 当前 `unverified_candidate_node.cpp` 未在 `escape_state` 切换、`in_place_turn_active_` 切换或 `addTabu` 写入时打印 `ROS_INFO/WARN`（仅实时发布到 `/planning/state`，未落盘到 `rosout.log`）；`rviz_scene_visualizer.py:L65, L98-L107` 对 `/vis/executed_path` 未设 `latch=True` 且仅在位移 `>= 0.04 m` 时发布，因此当前驻停态无法被动回读完整历史 `Path`。
> - 结合 `task-1298.log` 的 8 轮 `18–40 s` 周期 `rays`（`5281 ↔ 6512`）与 `compute_ms` 波形，再对照同位置前序实测抓包 `post_shortcut_issue_report.md`（`world_x ∈ [4.36, 5.31]`, `rays ∈ [5955, 6229]`），可明确还原：红圈段在 `dt = 40.3 ~ 262.3 s` **并非 `no_candidate_passed`（全程 0 次）**，而是反复发生 **`IDLE → 原地转向/看门狗 → FIND_BACKTRACK(Tabu) → BACKTRACK → COMPACT_TURN → IDLE`** 周期循环（单轮耗时恰好为 `20 ~ 35 s`）。

---

## 2. 红圈交界处的前瞻截取、转向门控、脱困与换姿代码核查（5 处真实触发原因）

逐行核查最新 `src/go_planner_runtime/src/unverified_candidate_node.cpp` 与 `src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp`，定位出导致低梁出口至 L 走廊/开阔区交界发生 8 轮折返缠绕的 **5 个耦合缺陷**：

### 2.1 关键时间窗错配：Tabu 防自封 `15 s` 窗口短于单轮脱困周期（`20–38 s`），导致防自封完全失效！
- **精确位置**：`src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp:L207-L225` 与 `src/go_planner_runtime/src/unverified_candidate_node.cpp:L1028-L1031`
  ```cpp
  // global_2p5d_map.hpp:L211-L224
  tabu_history_.erase(
      std::remove_if(tabu_history_.begin(), tabu_history_.end(),
                     [now_s](const TabuTrigger& h) {
                       return (now_s - h.stamp_s) > 15.0 || now_s < h.stamp_s;
                     }),
      tabu_history_.end());
  ...
  if (nearby_recent + 1 >= 3) { radius_m = std::min(radius_m, 0.5); ttl_s = std::min(ttl_s, 20.0); }
  ```
- **真实后果**：单次完整脱困循环（`IDLE` 尝试前进 `7–10 s` + 看门狗 `2.5–3.0 s` + `BACKTRACK` 最多 `12 s` + `COMPACT_TURN` `2–10 s`）耗时 **`20 ~ 38 s`**，远大于 `15.0 s` 的历史统计窗口，却小于 Tabu 本身的 **`45.0 s` TTL**（`unverified_candidate_node.cpp:L1030`）。因此每轮再次触发时，**上一个 `0.8 m` Tabu 圈仍活跃在地图中，而它在 `tabu_history_` 中的计数已过期归零**，导致第 3 次缩圈保护在红圈循环中几乎永不触发，每次仍落下满尺寸 `0.8 m / 45 s` Tabu 圈迫使全局 A* 反复绕道/翻跳。

### 2.2 `pose_history_` 在 `BACKTRACK` 完成后未裁切，二次脱困仍沿旧历史点重复折返
- **精确位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L898-L905`（写入）、`L1037-L1051`（倒序提取）、`L1075-L1081`（`BACKTRACK` 结束）
- **真实后果**：虽然已限制仅在 `IDLE` 写入 `pose_history_`（步距 `>= 0.12 m`），但 `BACKTRACK` 退回 `0.75 ~ 2.2 m` 并结束切入 `COMPACT_TURN`（`L1079`）时，**没有将已退回消费掉的末尾旧轨迹点从 `pose_history_` 截断**。当机器人在低梁出口前进几步后再次触发脱困时，`L1037` 倒序回溯仍会把之前留在走廊前段的历史点一并拉回，叠加 `isOpenTurnZone`（`L1006`，要求直径 `1.50 m` 全无占据）在 `early_corridor` 出口/柱子旁经常不满足而退满 `2.2 m`（`L1047`），直接把机器人反复拉回 `beam_10` 附近，在 RViz 中形成来回折返的绿线团。

### 2.3 低梁出口 `BACKTRACK` 强制竖杆 `kVertPosArm (1.82 m)` 与低梁 `beam_10 (1.14 m)` 产生高度冲突
- **精确位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L1016, L1065, L1086, L1116-L1118`
  ```cpp
  constexpr std::array<double, 6> kVertPosArm{{-0.0870, 1.4143, -1.7817, 0.3970, 0.4873, 1.2160}};
  const std::array<double, 6> compact_turn_arm = kVertPosArm;
  // L1086: BACKTRACK 强制 solver_goal.arm = compact_turn_arm; (arm_goal_weight = 0.6f, L1200)
  // L1116: IDLE && in_narrow_corridor (< 0.45 m) 同样引导至 kVertPosArm (z_top = 1.82 m)
  ```
- **真实后果**：当机器人在 `beam_10`（`world_x = 3.44..3.96`, 梁底 `1.14 m`）东侧 `0.5 ~ 2.0 m` 触发 `BACKTRACK` 并沿 `pose_history_` 向西倒车 `0.75 ~ 2.2 m` 时，`BACKTRACK` 以高权重 `arm_goal_weight = 0.6f` 把长杆拉向 **`1.82 m` 高的竖杆态**，同时机身倒向 `1.14 m` 矮梁！MPPI 的 3D 硬净空（`>= 0.03 m`）虽保住了零碰撞，但被迫在梁前压低净空（日志中 `dt = 173.5–181.6 s`、`dt = 268.3–278.4 s` 连续出现 `clr = 0.040 m`）、大幅减速甚至被 `12 s` 超时切入 `COMPACT_TURN`。

### 2.4 原地转向 `1.5 s / 2.5 s` 看门狗快于 6 轴“低梁横姿 → 竖杆态”换姿耗时（`2.3 ~ 3.0 s`）
- **精确位置**：`src/go_planner_runtime/src/unverified_candidate_node.cpp:L980-L995` 与 `L1111-L1115, L1195-L1199`
- **真实后果**：刚钻出低梁 `beam_10` 时机械臂处于低矮纵/横姿（如 `kLowRight/kLowLeft`：`q2=0.08, q3=-0.08, q4=±1.54, q5=-0.99`），在走廊出口面对 `l_corridor_wall_west` 90° 急弯触发 `in_place_turn_active_`（`yaw_err > 1.05 rad`）后，需要把臂姿转为 `kVertPosArm`（`q2=+1.41, q3=-1.78, q4=+0.40, q5=+0.49`）。在 `max_arm_velocity = 0.75 rad/s`（`L132`）下，完成 `Δq3=1.70 rad, Δq4=1.94 rad` 换姿至少需要 **`2.3 ~ 3.0 s`**。在此前 `1.5 ~ 2.5 s` 内，长杆尚未竖起、底盘因两侧 `0.22 m` 软排斥难以快速旋转 `>= 0.15 rad`，于是看门狗（`L989` `1.5 s` 提前触发或 `L990` `2.5 s` 超时）**在换姿完成前抢先中断 `in_place_turn_active_` 并触发 `FIND_BACKTRACK`**！

### 2.5 出口处“未知开阔区 3.0× 代价 + 90° 急弯截断”引发全局 A* 在南北双路径间翻跳
- **精确位置**：`src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp:L458-L467, L579-L580, L649-L661`；`src/go_planner_runtime/src/unverified_candidate_node.cpp:L911-L934`
- **真实后果**：在 `early_corridor` 出口（`world_x ≈ 5.5`），L 走廊（北向绕 `l_corridor_wall_west`）与南东开阔区（绕 `l_corridor_wall_east`）代价接近，且未观测开阔区乘以 `unknown_cost_multiplier = 3.0`（`L459`）；叠加每轮脱困落下的 `0.8 m` Tabu 圈，全局 A* 在北拐与南拐之间反复切换（对应 `task-1298.log` 波峰处 `compute_ms` 跳升至 `4.4 ~ 8.4 ms`，表明车头转向未知方向触发 MPPI Pass-2）。而 `extractSafeLookahead` 在 90° 拐角处将前瞻上限缩至 `0.80 m` 并于 `accum >= 0.55 m` 触发 `sharp_turn_cutoff`（`L649`），使 `fov_target_yaw`（`L916-L918`）随全局分支翻跳越过 `60° (1.05 rad)` 阈值并重新触发 `in_place_turn_active_`。

---

## 3. 近期关键日志摘要（红圈经过时段 + 末段到达）

来自 `task-1298.log`（`whole_body_planner_node`）与 `rosout.log`（`go_planner_safety_shield` 仅在启动 `L123` 打印 1 条 `WARN`，运行期无 `WARN/ERROR` 刷屏）：

- **出发与过低梁（`L159–L198`）**：
  - `L159 [1797092240.65]` `Setting goal: Frame:world, Position(15.166, 5.257, 0.000), Angle: -0.064`
  - `L192–L198 [1797092272.93 ~ 2278.99]` `clr=0.115 m`, `rays: 6453 → 5525`（通过 `beam_10`）
- **红圈 8 轮折返段代表性波峰/低净空时刻（`L200–L442`, `dt = 40.3 ~ 284.5 s`）**：
  - `L218–L230 [dt=58.4~70.5s]`：`ms=6.2~8.4 ms`, `rays=5568→6430`, `clr=0.140 m`（第 1–2 轮转向未知区 + 折返）
  - `L264–L276 [dt=104.9~116.9s]`：`ms=5.1~6.2 ms`, `rays=5397↔6333`, `clr=0.140 m`（第 3–4 轮）
  - `L309–L313 [dt=151.3~155.3s]`：`ms=6.0~6.9 ms`, `rays=6310→5686`（第 5 轮）
  - `L331–L339 [dt=173.5~181.6s]`：**连续 8 s `clr=0.040 m`**，`rays=6031→5739`，随后 `L343–L351 [dt=185.7~193.7s]` `ms=5.2~6.4 ms`, `rays=6318→5409`（第 6 轮，倒车贴近低梁/墙角挤压）
  - `L385–L403 [dt=228.0~244.1s]`：`ms=5.2~5.9 ms`, `rays=5405→6115`（第 7–8 轮）
  - `L426–L440 [dt=268.3~282.5s]`：**连续 10 s `clr=0.040 m`**，随后 `L440 ms=9.6 ms, clr=0.140` 突破拐角进入 L 走廊与上楼段
- **后段通行与末段到达（`L529–L568`, `dt = 372.9 ~ 411.6 s`）**：
  - `L529 [1797092613.54]`：`WARN no_candidate_passed... astar_guide_cells=32, start_below_3cm=0/0/0, best_rejected=358/2/0/3`（`0.39 s` 后 `L530` 自愈）
  - `L540 [1797092623.87]`：`WARN no_candidate_passed... astar_guide_cells=23, start_below_3cm=0/0/0, best_rejected=491/0/1/3`（`0.13 s` 后 `L541` 自愈）
  - `L561–L1908 [1797092644.16 ~ 3934.00]`：`Unverified candidate 12089..50583: 1.8~1.9 ms, clearance 0.080 m, 4991 rays`；护盾稳定维持 `reason=goal_reached, raw_preview_clearance=0.122 m, speed=0`。
