# 1F 暖通低梁后方 / 错位立柱群前原地折返卡死现场只读诊断报告

> **诊断性质**：严格只读现场诊断（未修改任何源码/配置/launch 文件，未关闭或重启当前 `11419` 端口运行中的 MuJoCo / RViz 进程，未触碰 `/home/roy/go_local_ws` 与 `11314` 端口）。  
> **诊断目标**：`ROS_MASTER_URI=http://127.0.0.1:11419` 上实时运行的 `task1_mujoco_rviz.launch`。

---

## 1. 实时状态抓包（4 s 常规采样 + 16 s 慢动作循环追踪）

### 1.1 位姿、速度与机械臂/木杆几何

| 监测项 | 实时采样结果 | 备注 |
|---|---|---|
| FAST-LIO2 `/lio/odom`（4 s, `n=400`） | `x ∈ [7.553, 7.805] m`, `y ∈ [0.366, 0.431] m`, `z ∈ [-0.051, -0.045] m`, `yaw ∈ [-0.229, -0.127] rad` | 在 `LIO x ≈ 6.50 ~ 7.84 m` 间周期性折返 |
| MuJoCo 物理位置（4 s, `n=40`） | `sim_x ∈ [8.508, 8.794] m`, `sim_y ∈ [0.377, 0.444] m`, `z = 0.4344 m` | 位于暖通低梁后方、`f1_column_1` `(8.56, 1.11)` 与 `0.03 m` 减速带前沿 `x = 9.02 m` 之间 |
| `/cmd_vel`（4 s, `n=200`） | `vx ∈ [-0.209, +0.140] m/s`（负向 89 帧、正向 110 帧），`wz ∈ [-0.033, +0.195] rad/s` | 前进短暂停滞 → 倒车回退 → 原地转弯循环 |
| 机械臂 6 轴 `/joint_states` | `piper_joint1..6 = [-1.8314, 0.3133, -0.7984, -0.1522, 0.9807, 0.0092] rad` | 贴近低姿纵置 `kLowLongArm`（最大关节差 `0.164 rad < 0.25 rad`，`arm_scale = 1.00`） |
| 1.5 m 木杆世界坐标（MuJoCo） | `rod_end_neg = [7.959, 0.666, 0.938]`, `rod_end_pos = [9.295, -0.003, 0.802]` | **木杆高度 `z ∈ [0.802, 0.938] m`**，`rod_contacts_total = 0`（零物理接触） |
| 机身姿态与实时率 | `roll = -0.0180 rad`, `pitch = -0.0238 rad`, `RTF = 1.000×` | 动力学完全平稳 |

### 1.2 规划器 `/planning/state` 与 50 Hz 护盾 `/planning/control/shield_state`

- **`/planning/state`（4 s, `n=121`）**：
  - `terrain_mode = 0 (FLAT)`（121/121 帧）
  - `escape_state`：`0 (IDLE)` 58 帧、`1 (BACKTRACK)` 63 帧（周期性切换至 `2 (COMPACT_TURN)`）
  - `astar_status = success`（100% 成功，`astar_guide_cells = 118 ~ 128`，`astar_ms = 3.60 ~ 3.72 ms`）
  - `clearance_m = 0.125 ~ 0.190 m`（远大于 3 cm 红线）
  - `nominal_valid = 1`，`rejected_no_support = 0`，`rejected_clearance = 3 ~ 72`（512 采样中 >85% 合法），`rejected_self_collision = 39 ~ 82`
  - `compute_ms = 1.96 ~ 7.33 ms`，`warm_start = 1`
- **`/planning/control/shield_state`（4 s, `n=202`）**：
  - `reason = tracking_discrete_candidate`：**202 / 202（100%）**，**零拦截、零 `stale`、零 `< 3 cm` 告警**
  - `raw_preview_clearance ∈ [0.1797, 0.2479] m`（18–25 cm 安全净空），`speed ∈ [0.0017, 0.2093] m/s`

### 1.3 16 s 慢动作循环关键片段（直接锁定卡死瞬间）

```text
t= 7.5 LIO=( 7.24,+0.20) yaw=+0.70 esc=0 cmd=(+0.13,+0.13) tr_x= 7.25-> 7.49 tr_vx=+0.13..+0.01 clr=0.140 nosup=0 rclr=52 sh=tracking_discr(0.266) g=[(7.25, 0.15), (7.25, 0.25), (7.35, 0.35), (7.45, 0.45)]
t= 8.0 LIO=( 7.28,+0.23) yaw=+0.75 esc=0 cmd=(+0.05,+0.01) tr_x= 7.27-> 7.29 tr_vx=+0.01..+0.01 clr=0.140 nosup=0 rclr=62 sh=tracking_discr(0.245) g=[(7.25, 0.25), (7.35, 0.35), (7.45, 0.45), (7.55, 0.55)]
t= 8.5 LIO=( 7.29,+0.24) yaw=+0.75 esc=0 cmd=(+0.01,+0.01) tr_x= 7.30-> 7.32 tr_vx=+0.01..+0.01 clr=0.140 nosup=0 rclr=66 sh=tracking_discr(0.233) g=[(7.25, 0.25), (7.35, 0.35), (7.45, 0.45), (7.55, 0.55)]
t= 9.0 LIO=( 7.29,+0.24) yaw=+0.75 esc=0 cmd=(+0.01,+0.01) tr_x= 7.29-> 7.32 tr_vx=+0.01..+0.01 clr=0.140 nosup=0 rclr=72 sh=tracking_discr(0.236) g=[(7.25, 0.25), (7.35, 0.35), (7.45, 0.45), (7.55, 0.55)]
t=10.5 LIO=( 7.29,+0.24) yaw=+0.75 esc=0 cmd=(+0.01,+0.01) tr_x= 7.29-> 7.32 tr_vx=+0.01..+0.01 clr=0.140 nosup=0 rclr=66 sh=tracking_discr(0.236) g=[(7.25, 0.25), (7.35, 0.35), (7.45, 0.45), (7.55, 0.55)]
t=11.0 LIO=( 7.29,+0.24) yaw=+0.75 esc=1 cmd=(-0.02,-0.07) tr_x= 7.29-> 6.97 tr_vx=-0.02..+0.03 clr=0.140 nosup=0 rclr=106 sh=tracking_discr(0.239) ...（3.0 s 看门狗超时切 BACKTRACK）
```

> **核心异常现象**：`t = 8.0 ~ 10.5 s` 期间机器人已精准对准全局引导线方向（`yaw = +0.75 rad ≈ +43°`，引导线方向 `+45°`），**MPPI 合法净空 `0.140 m`、`nosup = 0`、护盾净空 `0.236 m` 全程 `tracking_discrete_candidate`**，但 MPPI 整条 3.20 s 候选轨迹却缩成 `tr_x = 7.29 → 7.32`（仅 3 cm，`tr_vx = +0.01 m/s`），在空旷处平稳停满 3.0 s 触发看门狗回退。

---

## 2. 规划器日志核查与四类嫌疑逐项排除

检索当前会话日志 `task-2228.log`（总 652 行，命中 108 条状态/告警行）：
- **最近 100 行内 `no_candidate_passed` 次数：`0` 次**（整次会话仅在启动初期过红门时出现过 2 次短暂 `no_candidate_passed`，卡死区间内 **0 次**）。
- 卡死区间日志全部呈现规律的 **Tabu → BACKTRACK (`0→2`) → COMPACT_TURN (`2→3`) → IDLE (`3→0`)** 周期循环，反复在 **`(7.80..7.84, 0.09..0.37)`** 与 **`(7.09..7.13, 0.54..0.55)`** 写入半径 `0.60 m`、TTL `45 s` 的 Tabu 圈：
  ```text
  [1797165036.667]: [PlannerTabu] enqueue tabu at (7.83, 0.16) r=0.60 p=4.0 ttl=45.0 pose_hist=62   # 首次停滞（此前无任何 Tabu）
  [1797165121.400]: [PlannerTabu] enqueue tabu at (7.83, 0.29) r=0.60 p=4.0 ttl=45.0 pose_hist=61
  [1797165175.467]: [PlannerTabu] enqueue tabu at (7.84, 0.14) r=0.60 p=4.0 ttl=45.0 pose_hist=62
  [1797165202.367]: [PlannerTabu] enqueue tabu at (7.13, 0.54) r=0.60 p=4.0 ttl=45.0 pose_hist=56
  [1797165285.434]: [PlannerTabu] enqueue tabu at (7.82, 0.37) r=0.60 p=4.0 ttl=45.0 pose_hist=61
  [1797165315.267]: [PlannerTabu] enqueue tabu at (7.82, 0.37) r=0.60 p=4.0 ttl=45.0 pose_hist=64
  [1797165347.267]: [PlannerTabu] enqueue tabu at (7.80, 0.37) r=0.60 p=4.0 ttl=45.0 pose_hist=63
  ```

### 四项候选原因逐一排查结论

| 排查项 | 实测证据 | 判定 |
|---|---|---|
| 1. MPPI 采样全拒（`below_clearance / no_support / self_collision`） | 卡死区间 `no_candidate_passed = 0`，`nominal_valid = 1`，`nosup = 0`，`clearance_m = 0.125 ~ 0.190 m` | **排除** |
| 2. 50 Hz 安全护盾拦截（`raw_cloud_below_clearance / stale`） | `tracking_discrete_candidate = 202/202 (100%)`，`raw_preview_clearance = 0.180 ~ 0.248 m` | **排除** |
| 3. 局部地形支撑层缺失（减速带边缘 `support_valid == 0`） | 实时 `/cloud_registered` 证实减速带后沿 **`LIO_x = 8.40`（`sim x = 9.40`）为 0 点云激光阴影带**，相邻高差 `0.0306 m > 0.0300 m` 导致插值失败、形成 `observed==1 && support_valid==0` 伪断崖 | **确认（首发诱因）** |
| 4. `prefer_low_longitudinal_narrow` 锁臂导致立柱间无法过弯 | 实测 `rod_z = [0.802, 0.938] m`，`arm_scale = 1.00`，立柱间距 `> 2.1 m`，净空 `14–24 cm` | **排除** |

---

## 3. 精确双环节卡死根因（代码行级定位）

### 根因 A（首发诱因）：`0.03 m` 减速带后沿 5 cm 激光阴影与 `0.030 m` 硬阈值制造伪断崖

实时 `/cloud_registered` 沿车道（`y ∈ [-0.2, 0.8]`）5 cm 分箱高程剖面实测：
```text
LIO_x=7.95 (sim~8.95): n= 11  z_med=-0.4817 m  (平地)
LIO_x=8.00 (sim~9.00): n= 24  z_min=-0.4830  z_med=-0.4617  z_max=-0.4518 m  (减速带前沿)
LIO_x=8.05..8.35     : n=7..14 z_med=-0.4527..-0.4563 m  (减速带顶面)
LIO_x=8.40 (sim~9.40): n=  0  *** 激光俯角被 0.03 m 减速带后沿遮挡，整列 0 点云 ***
LIO_x=8.45 (sim~9.45): n=  8  z_med=-0.4869 m  (减速带后平地)
```
- [elevation_stair_layer.cuh:L138](file:///home/roy/go_planner/src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh#L138)：单格插值条件 `maximum - minimum <= 0.03f`；而 `LIO_x = 8.35`（`-0.4563 m`）与 `8.45`（`-0.4869 m`）实测高差为 **`0.0306 m > 0.0300 m`**（叠加 FAST-LIO2 毫米级噪声后刚过 3.0 cm），导致 `LIO_x = 8.40` 拒绝插值，变成 **`observed == 1 && support_valid == 0`** 伪断崖；同时 [unverified_candidate_node.cpp:L1525-L1528](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1525-L1528) 的局部梯度邻格过滤也硬卡在 `0.03f`。
- 当机器人首次推进至减速带前沿 `LIO = (7.83, 0.16)` 时，[global_2p5d_map.hpp:L361](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L361) 的 `isSegmentClear()` 命中 `check_cliff`（`observed_[id] && !support_valid_[id] && !stair_[id]`）返回 `false`，阻断前瞻点推进并触发首次停滞与 Tabu 写入。

### 根因 B（无限循环放大器）：`extractSafeLookahead` 的 `0.04 m` 过早 `break` 与 Tabu 自封死锁

定位在 [global_2p5d_map.hpp:L364-L371](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L364-L371) 与 [L728-L770](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L728-L770)：
1. 首次停滞后，系统在 `LIO = (7.83, 0.16)` 写入 `r = 0.60 m` Tabu 圈（西边界延展至 `x = 7.23 m`），但全局 A* 中 Tabu 仅是软代价 `+4.0`，仍继续规划穿过该走廊。
2. 机器人退后重新切入 `IDLE` 逼近 Tabu 边界 `LIO = (7.29, +0.24)` 时，`extractSafeLookahead()` 循环从 `i = best_idx`（`path[best_idx] = (7.25, 0.25)`，距机器人仅 **`0.04 m`**）开始检查：
   - `i = best_idx` 通过 `isSegmentClear()` → 立即置位 **`found_safe = true; safe_idx = best_idx`**；
   - `i = best_idx + 1`（`(7.35, 0.35)`）进入 Tabu 圈命中 `L364`（`tabu_penalty_[id] > 0.5f`）返回 `false` → 立即触发 **`L741: if (found_safe) break;`**！
3. 结果：`L770` 的 `[0.55, 0.90] m` 安全兜底**永远不会被执行**，`extractSafeLookahead()` 直接输出距机器人仅 **`0.03 ~ 0.04 m`** 的退化前瞻点作为 `solver_goal`。MPPI 认为“已到达子目标”，以 `vx = +0.01 m/s`、`tr_x = 7.29 → 7.32` 原地驻停 3.0 s → 看门狗再次超时 → 再次写入新 Tabu → **形成永不终止的“Tabu 自封原地折返循环”**。

---

## 4. 最小修复建议（仅建议，本轮未改代码）

1. **修复 `extractSafeLookahead` 零距离过早截断与 Tabu 自封（[global_2p5d_map.hpp:L728-L770](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp#L728-L770)）**：
   - 循环中仅当累计弧长 `accum >= 0.35 m`（或到达路径终点）时才允许置位 `found_safe = true`，防止 `i = best_idx`（`0.04 m`）过早 `break` 绕过 `L770` 的 `[0.55, 0.90] m` 回退逻辑；
   - 当全局 A* 已经选择穿过软代价 Tabu 区域时，`isSegmentClear` 的 `check_tabu` 不应将前瞻点截断至 `< 0.55 m` 以内（可对全局路径本身的前向点放行或改由 `L770` 跨过薄 Tabu 边沿），彻底消除“停在自己 Tabu 圈边缘 → 再次写 Tabu”的自封循环。
2. **对齐 `0.03 m` 减速带插值与邻格高差容差（[elevation_stair_layer.cuh:L138](file:///home/roy/go_planner/src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh#L138) & [unverified_candidate_node.cpp:L1525-L1528](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1525-L1528)）**：
   - 将单 5 cm 格地面插值与局部邻格高差门槛从 `0.03f` 放宽至 **`0.04f`**（与 `spline_dial_mppi.cu` 的 `0.035 m` 减速带豁免匹配，保留 `> 0.04 m` 陡坎拦截），使 `0.03 m` 减速带后沿 `0.0306 m` 高差的 5 cm 激光阴影格能够正常插值补全 `support_valid = 1`，不再生成伪断崖。
