# 1F 异形柱群 / 悬空横梁 / S 弯入口轨迹拉锯、长距离倒车与卡死只读诊断报告

- **检查时间**：2026-12-13 22:34 (+08:00)
- **被检环境**：`ROS_MASTER_URI=http://127.0.0.1:11419`（主进程 `roslaunch PID=636720`，`task1_mujoco_rviz.launch rviz:=true viewer:=true`，全程未重启、未改动任何源码/参数/launch 文件，未触碰 `/home/roy/go_local_ws` 与 `11314` 端口）
- **核心结论（一句话）**：**所有倒车 100% 由 `DeadendEscapeFsm::BACKTRACK` 状态机触发（`IDLE` 下 MPPI 严格 `0%` 倒车）**；根因链条为 **① S 弯入口低姿锁死且缺原地抬杆恢复 → ② 首次触发 `BACKTRACK` 并进入 `COMPACT_TURN` 将木杆半抬且横摆至 `z = 1.05 ~ 1.10 m, Δy = 1.43 m` → ③ 连续 3 轮无累计距离上限的 `BACKTRACK`（每轮回退 1.3–1.5 m，总倒车 4.05 m）且 `BACKTRACK` 中 `arm_goal_weight = 0.15` 过弱未能放低木杆，将半抬横杆一路拖回 `0.95 ~ 1.15 m` 悬空横梁下 → ④ 木杆被横梁/柱群夹死在 `clearance = 0.030 ~ 0.045 m`，触发 `IDLE(3 s) → BACKTRACK(12 s) → COMPACT_TURN(10 s)` 的 25 秒无限死循环**。

---

## 一、现场实时遥测抓包（14.52 s，10 Hz 同步采样 + 全量 50 Hz 控制/护盾记录）

### 1.1 聚合指标统计

| 维度 | 实测数据（窗口 `14.52 s`） | 说明 |
|---|---|---|
| 采样总量 | `145` 帧（10 Hz 同步）；`/cmd_vel` `726` 帧（50 Hz）；`/planning/state` `442` 帧（30.4 Hz）；`/planning/control/shield_state` `726` 帧（50 Hz） | 所有节点与传感器在线，无断流 |
| 起止位姿（LIO / Sim） | LIO `(6.354, +0.559, -0.022)` → `(6.083, +0.495, -0.021)`；Sim `(7.341, +0.567, 0.431)` → `(7.068, +0.503, 0.434)` | 正位于 1F 悬空横梁 `f1_crossbeam_bar`（`x ∈ [6.85, 7.15], z ∈ [0.95, 1.15]`）东侧边缘 |
| **倒车帧占比（`vx < -0.02 m/s`）** | **`339 / 726`（`46.69%`）** | 按状态拆解：**`IDLE (escape_state=0)`: `0 / 148`（`0.00%`）**；**`BACKTRACK (escape_state=1)`: `339 / 578`（`58.65%`）** |
| 单次连续倒车时长与距离（本次 14.52 s 窗内） | 最长连续倒车段 `t = 3.07 ~ 5.45 s`（持续 **`2.38 s`**，积分倒车距离 **`0.260 m`**，峰值 `vx = -0.175 m/s`）；随后被后方 `0.95 m` 横梁卡住，出现 `23` 段碎片化微退（`0.02 ~ 0.74 s`） | 本窗前历史 3 轮级联 `BACKTRACK` 累计连续倒退 **`4.05 m`**（`LIO x: 10.13 → 6.08 m`） |
| 6 轴机械臂关节范围（rad） | 起始 `[-0.2369, 0.4741, -0.9174, 1.3749, -0.2017, 1.6159]`；终止 `[-0.2011, 0.4703, -0.6402, 1.4146, -0.2176, 1.6997]`；全窗摆幅 `[0.036, 0.052, 0.277, 0.055, 0.035, 0.084]` | 姿态**未高频切换**，而是卡死在“半抬+横摆”中间态（远高于 `kLowLongArm` 的 `0.807 m`，也远未到 `kVertPosArm`），14.5 s 内 `q3` 仅缓慢移动 `0.277 rad` |
| **1.5 m 木杆两端点世界坐标与 `rod_z`** | 起始端点 `neg=(7.866, +1.284, 1.051)`, `pos=(7.417, -0.146, 1.103)`；终止端点 `neg=(7.516, +1.265, 1.016)`, `pos=(7.319, -0.220, 0.936)`；**`rod_z` 全程 `min ∈ [0.936, 1.067] m`, `max ∈ [1.015, 1.103] m`** | 木杆呈**近似横向水平（`Δy = 1.43 m`, `Δx = 0.45 m`）且悬停在 `z = 1.01 ~ 1.10 m`**，恰好与 `0.95 ~ 1.15 m` 悬空横梁同高并被其挡在后方 |
| 规划器状态（`/planning/state`） | `escape_state`（ROS 枚举）：`0(NONE)=89`, `1(BACKTRACK)=353`（内部 `EscapeState`: `0(IDLE)=89`, `2(BACKTRACK)=348`, `? (transition/no_cand)=5`）；`astar_status=success (437/437)`；`clearance_m`: `min=0.020, p50=0.035, max=0.060 m`；`nominal_valid=1`: `376/437 (86.0%)`；`rejected_clearance`: **`min=188, p50=351, max=472 / 512`**；`rejected_no_support=0`；`rejected_self_collision`: `0 ~ 98` | 68.6% 以上 MPPI 采样被 3 cm 静态净空硬拒，无支撑缺失（`no_support=0`） |
| 50 Hz 安全护盾（`/planning/control/shield_state`） | `raw_cloud_slowdown`: **`712 / 726 (98.07%)`**、`raw_cloud_below_clearance_force_replan`: `6`、`hold_cloud_stale`: `7`、`raw_cloud_scaling_unsettled_force_replan`: `1`；`raw_preview_clearance`: **`min=0.0233, p10=0.0369, p50=0.0462, max=0.0921 m`**；`speed`: `0.000 ~ 0.234 m/s` | 98.1% 时间被原始点云减速区（`[0.03, 0.10] m`）限速压制 |

### 1.2 同步时间序列摘要（1 s 抽样）

| `t (s)` | LIO `(x, y)` | Sim `(x, y)` | `yaw (rad)` | `cmd_vel (vx, wz)` | `rod_z [min, max] (m)` | `esc (msg / 内部)` | `clearance_m` | `nom_valid` | `rej_clr` | 护盾 `reason` / `raw_clr` |
|---:|---|---|---:|---|---|---|---:|---:|---:|---|
| `0.00` | `(6.35, +0.56)` | `(7.34, +0.57)` | `+0.18` | `(+0.009, -0.042)` | `[1.05, 1.10]` | `0 / 0(IDLE)` | `0.030` | `1` | `246` | `raw_cloud_slowdown / 0.0413` |
| `1.00` | `(6.35, +0.56)` | `(7.34, +0.57)` | `+0.18` | `(+0.012, -0.049)` | `[1.05, 1.08]` | `0 / 0(IDLE)` | `0.030` | `1` | `261` | `raw_cloud_slowdown / 0.0450` |
| `2.00` | `(6.35, +0.56)` | `(7.34, +0.57)` | `+0.18` | `(+0.013, -0.068)` | `[1.07, 1.07]` | `0 / 0(IDLE)` | `0.030` | `0` | `253` | `raw_cloud_slowdown / 0.0460` |
| `3.00` | `(6.35, +0.56)` | `(7.34, +0.57)` | `+0.18` | `(-0.004, -0.060)` | `[1.06, 1.07]` | `1 / 2(BACKTRACK)` | `0.045` | `1` | `398` | `raw_cloud_slowdown / 0.0463` |
| `4.01` | `(6.32, +0.56)` | `(7.29, +0.57)` | `+0.19` | `(-0.117, +0.027)` | `[1.05, 1.07]` | `1 / 2(BACKTRACK)` | `0.045` | `1` | `321` | `raw_cloud_slowdown / 0.0698` |
| `5.01` | `(6.19, +0.53)` | `(7.15, +0.53)` | `+0.24` | `(-0.094, -0.006)` | `[1.05, 1.06]` | `1 / 2(BACKTRACK)` | `0.035` | `1` | `441` | `raw_cloud_slowdown / 0.0709` |
| `6.01` | `(6.12, +0.51)` | `(7.11, +0.52)` | `+0.26` | `(-0.026, -0.002)` | `[1.03, 1.06]` | `1 / 2(BACKTRACK)` | `0.035` | `1` | `365` | `raw_cloud_slowdown / 0.0426` |
| `8.01` | `(6.12, +0.51)` | `(7.10, +0.52)` | `+0.26` | `(-0.012, +0.053)` | `[1.01, 1.04]` | `1 / 2(BACKTRACK)` | `0.035` | `0` | `405` | `raw_cloud_slowdown / 0.0401` |
| `10.01` | `(6.10, +0.50)` | `(7.09, +0.51)` | `+0.28` | `(-0.020, -0.015)` | `[0.98, 1.04]` | `1 / 2(BACKTRACK)` | `0.045` | `1` | `290` | `raw_cloud_slowdown / 0.0499` |
| `12.02` | `(6.10, +0.50)` | `(7.08, +0.51)` | `+0.28` | `(-0.019, -0.005)` | `[0.96, 1.03]` | `1 / 2(BACKTRACK)` | `0.035` | `1` | `385` | `raw_cloud_slowdown / 0.0456` |
| `14.02` | `(6.09, +0.50)` | `(7.07, +0.51)` | `+0.29` | `(-0.051, -0.064)` | `[0.94, 1.02]` | `1 / 2(BACKTRACK)` | `0.045` | `1` | `376` | `raw_cloud_slowdown / 0.0530` |

---

## 二、运行日志回溯：完整“首次受阻 → 连续后退 4 米 → 低梁卡死”链条

来源：当前运行会话日志 `task-2513.log`（共 653 行，提取全部 290 行 `[PlannerFSM]` / `[PlannerTurn]` / `[PlannerTabu]` / `no_candidate_passed` / `Unverified candidate` 关键事件）。

### 2.1 完整事件时间线

1. **正常直通前半程（`1797172077 ~ 1797172151`）**：
   - 机器人顺利穿过非对称红门、悬挂电视、悬空横梁、柱群与 `0.03 m` 减速带 + `1.12 m` 窄框，推进至 `LIO (10.13, 0.18)`（即 **`Sim (11.13, 0.18)`**，正位于 `1.08 m` 90° S 弯入口 `x ∈ [11.02, 12.10]` 内）。
2. **首次受阻（`1797172152.82 ~ 1797172154.11`）**：
   - `[1797172152.82] WARN no_candidate_passed`: `start_below_3cm(base/arm/payload)=0/0/19`, `rejected_samples(below_clearance)=511/512`, `best_rejected(sample/step/geometry/reason)=411/4/15/3`（长杆末端球 `geometry=15` 在 `step=4` 撞向 S 弯转角墙）。
   - `[1797172154.11] [PlannerTabu] enqueue tabu at (10.13, 0.18) r=0.60 p=4.0 ttl=45.0 pose_hist=84`
   - `[1797172154.11] [PlannerFSM] escape_state 0 -> 2 at (10.13, 0.18) yaw=0.21 overhead_clear=1 w_ahead=0.41 pose_hist=84`
3. **第 1 轮长退 + `COMPACT_TURN` 把臂半抬横摆（`1797172154.11 ~ 1797172185.28`）**：
   - `BACKTRACK #1` 持续 12.0 s 满超时，从 `LIO x=10.13` 倒退 **1.51 m** 至 `LIO (8.62, 0.14)`（`Sim x=9.62`，退到 `1.12 m` 门槛框东侧）。
   - `[1797172166.11] escape_state 2 -> 3 (COMPACT_TURN)`：由于 `overhead_clear=1` 且 `in_narrow_corridor=1`，`COMPACT_TURN` 将目标臂姿设为 `kVertPosArm (arm_goal_weight=2.0)` 并强制旋转底盘，10.0 s 满超时后于 `[1797172176.15]` 切回 `IDLE` 时底盘已拧歪至 `yaw=+0.73 rad`，木杆停在半抬状态。
   - `[1797172176.18 ~ 1797172183.11]`：`[PlannerTurn]` 触发 `want_vert=1, arm_scale=0.51`，在门槛框外滞留 9.1 s 后于 `[1797172185.28]` 再次写入 Tabu 并触发 `BACKTRACK #2`。
4. **第 2、3 轮级联长退，退回 `0.95 m` 悬空横梁下（`1797172185.28 ~ 1797172226.41`）**：
   - `BACKTRACK #2`（`1797172185.28 -> 1797172196.48`）：从 `LIO (8.93, 0.33)` 再退 **1.39 m** 至 `LIO (7.54, 0.27)`（倒车穿过 `1.12 m` 门槛框与减速带退回柱群区）。
   - `BACKTRACK #3`（`1797172214.38 -> 1797172226.41`）：从 `LIO (7.63, 0.30)` 再退 **1.31 m** 至 `LIO (6.32, 0.40)`（`Sim (7.32, 0.40)`，**直接退抵 `x ∈ [6.85, 7.15], z ∈ [0.95, 1.15]` 悬空横梁边缘**），期间出现 3 次 `no_candidate_passed`（`rejected_samples(below_clearance)=512/512`, `best_rejected=427/1/13/3`, `62/1/91/3`, `388/1/91/3` — 木杆碰撞球被横梁与立柱硬拒）。
   - **三轮级联总回退距离：`LIO x = 10.13 → 6.08 m`（实测净倒退 `4.05 m`）**。
5. **25 秒无限死循环卡死（`1797172239 ~ 1797172484+`，已连续循环 ≥ 12 轮）**：
   - 在 `LIO (6.08 ~ 6.35, 0.40 ~ 0.56)` 处反复执行固定周期循环：
     - `IDLE` 停留 `~3.0 s`（被横梁/立柱卡在 `clearance=0.030 m`、护盾 `raw_cloud_slowdown` 限速至 `0.01 m/s`）→ 触发 `WholeBodyProgressWatchdog` → 写 Tabu + `0 -> 2 (BACKTRACK)`；
     - `BACKTRACK` 持续 `12.0 s` 满超时（因 `arm_goal_weight = 0.15` 拉不动半抬木杆，木杆停在 `z = 1.01 ~ 1.10 m` 顶住后方 `0.95 ~ 1.15 m` 悬空横梁，无法继续后退）→ `2 -> 3 (COMPACT_TURN)`；
     - `COMPACT_TURN` 持续 `10.0 s` 满超时（因 `isOverheadClear(r=0.35 m)` 仅查底盘正上方 `0.35 m`，漏检底盘后方 `0.20 m` 与木杆外端上方的横梁，上报 `overhead_clear = 1`，反而继续拉向 `kVertPosArm` 把木杆抬高！）→ `3 -> 0 (IDLE)`。

---

### 2.2 四大核心问题逐项作答

1. **倒车是谁发出的？**
   - **100% 由 `DeadendEscapeFsm::BACKTRACK`（ROS `escape_state = 1` / 内部 `EscapeState::BACKTRACK = 2`）发出，而非 `IDLE` 下 MPPI 主动采样负速度**。
   - 实测与代码双重印证：本次 14.52 s 抓包中 `IDLE` 全部 148 帧 `vx < -0.02` 为 **`0` 帧（`0.00%`）**，全部 339 帧倒车均发生在 `BACKTRACK` 状态。源码 `unverified_candidate_node.cpp:L1340-L1341` 在 `IDLE` 且无动态障碍时将 `max_reverse_vx = 0.0f`、`enable_reverse_prior = false`，`spline_dial_mppi.cu:L258` 硬限幅 `vx ∈ [0, max_vx]`，不可能在 `IDLE` 输出倒车。

2. **为什么没有在原地调整姿态？**
   - **进入 S 弯时被低姿门控锁死**：在 `1797172154.11` 首次受阻点 `LIO (10.13, 0.18)`，实际 `overhead_clear = 1`、`w_ahead = 0.41 m`，环境完全允许抬杆。但 `unverified_candidate_node.cpp:L1011-L1022` 要求进入 `allow_vert_in_low_long` 必须同时满足 `yaw_err_abs > 0.90 rad`（`51.6°`）且持续 `>= 0.35 s`。机器人顺着 S 弯入口直段（`yaw = 0.21 rad`）驶入时，前瞻角误差未达到 `0.90 rad`，导致规划器仍以 `arm_goal_weight = 6.0f` 将木杆死锁在水平 `kLowLongArm`，直到长杆前端距弯道墙壁 `< 3 cm` 触发 `511/512` 全拒。
   - **受阻后缺少“原地换姿恢复”阶段**：`DeadendEscapeFsm` 在 `IDLE` 受阻后只有唯一出口 `IDLE → FIND_BACKTRACK → BACKTRACK`，不会先尝试在原地抬杆/收拢（`overhead_clear == 1` 时原地切 `kVertPosArm`），而是直接一刀切进入倒车。

3. **为什么会一路倒退 3 米多并退回低梁下？**
   - **单次锚点策略几乎必然拉满 2.2 m**：`FIND_BACKTRACK`（`unverified_candidate_node.cpp:L1156-L1178`）沿 `pose_history_` 向后累加，优先找 `accumulated >= 0.75 m && isOpenTurnZone()`（要求半径 `0.75 m` 即直径 `1.50 m` 全无占据），在 `1.08 ~ 1.40 m` 窄廊/门槛区该条件永不成立，因此每次都退满上限 **`2.2 m`**（配合 `12.0 s` 超时与 `max_reverse_vx = 0.20 m/s`，单轮实退 `1.3 ~ 1.5 m`）。
   - **无全局/跨轮累计回退上限**：`BACKTRACK` 结束时 `trimConsumedPoseHistory()`（`L1212`）裁掉已退尾部，当下一轮 `IDLE` 几秒后再次受阻时，状态机直接从更早的历史位姿继续再退 `1.3 ~ 1.5 m`，3 轮级联便倒退了 **`4.05 m`**。
   - **倒车全程无后方 FOV / 未知区 / 头顶低梁预检，且 `BACKTRACK` 臂权重过弱**：`FIND_BACKTRACK` 不检查历史路径是否穿过低梁或后方 Mid-360S 盲区；同时 `BACKTRACK` 阶段虽把目标臂设为 `kLowLongArm`（`L1184`），却把 `solve_params.arm_goal_weight` 压低到 **`0.15f`**（`L1415`，仅为 `IDLE` 阶段 `6.0 ~ 16.0f` 的 1/40），导致半抬木杆根本放不下来，直接横着倒退塞进 `0.95 ~ 1.15 m` 悬空横梁下。

4. **为什么在横梁与柱群间轨迹画龙 / 拉锯？**
   - **本现场的拉锯并非由当前 `w_soft_clearance = 48.0 / soft_clearance_m = 0.17` 过强反弹引起**（前序平杆直穿验收已证实 `soft_clearance_m=0.17, w_soft_clearance=48.0` 在木杆平放 `z=0.78~0.81 m` 时可 `0` 脱困、`0` 接触顺滑直过横梁与柱群）。
   - **真正诱因是“半抬横杆卡在横梁高度 + 护盾 98.1% 减速 + 25 s 状态机反复折返 + 同点反复写 Tabu”**：
     - 木杆停在 `z = 1.01 ~ 1.10 m`、横跨 `Δy = 1.43 m`，使 `clearance_m` 被压死在 **`0.030 ~ 0.045 m`**，`raw_preview_clearance` 落在 **`0.037 ~ 0.056 m`**（护盾 `98.07%` 帧处于 `raw_cloud_slowdown`），MPPI 每帧有 `351 / 512` 采样因 3 cm 净空被拒，`nominal_valid` 掉至 `86%`，引起 `wz` 在 `-0.068 ~ +0.110 rad/s` 间小幅震荡；
     - 每 25 秒在 `LIO (6.08 ~ 6.35, 0.39 ~ 0.56)` 重复触发 `Tabu` + `BACKTRACK` + `COMPACT_TURN`（且 `COMPACT_TURN` 因 `r=0.35 m` 漏检横梁再次把臂拉高），造成视觉上的持续原地拉锯与前后反复进退。

---

## 三、相关源码与参数只读审计（精确文件与行号）

### 3.1 `unverified_candidate_node.cpp` 与 `deadend_escape_fsm.hpp` 状态机与臂姿切换审计

#### （1）`DeadendEscapeFsm` 完整状态转换表

| 当前状态（内部枚举 / ROS 枚举） | 触发条件与精确行号 | 下一状态 | 超时 / 退出条件与副作用 |
|---|---|---|---|
| `IDLE (0)` / `ESCAPE_NONE (0)` | **通道 A（静态堵死）**：[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1063-L1085)，`!in_goal_startup_grace (2.5 s)` 且 `!dynamic_freeze` 且 `(astar_blocked \|\| consecutive_mppi_failures_ >= 6)`（楼梯需 `>= 8`），位移 `< 0.06 m` 持续 **`1.2 s`**（楼梯 `2.5 s`）。<br>**通道 B（全身净进展看门狗）**：[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1091-L1117) 调用 [deadend_escape_fsm.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L128-L209)：平地无位移 `>= 0.05 m` 且无转向 `>= 0.15 rad` 且无有效收臂进展 `>= 0.15 rad` 持续 **`3.0 ~ 4.5 s`**（按 `speed_scale` 缩放）；或平地累计平移 `< 0.08 m` 持续 **`8.0 s`**（即使一直在原地转向）。 | `FIND_BACKTRACK (1)`（同帧立即处理） | 两条通道均无“先原地抬杆/换姿尝试”分支，触发即直接进回退 |
| `FIND_BACKTRACK (1)` / `ESCAPE_BACKTRACK (1)` | [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1148-L1193)：① 向全局图写入 Tabu（`r=0.60 m, penalty=4.0, ttl=45.0 s`）；② 倒序遍历 `pose_history_`，若 `accum >= 0.75 m && isOpenTurnZone(r=0.75 m)` 或 **`accum >= 2.2 m`** 则设回退锚点；③ `escape_backtrack_arm_ = use_low_long_mode ? kLowLongArm : start.arm`；④ `escape_turn_yaw_ = chooseCompactTurnYaw()`。 | `BACKTRACK (2)`（若 `found_anchor`）或 `FAILED -> IDLE` | 锚点选取**不检查后方低梁与未知体素**；单轮即高达 `2.2 m` |
| `BACKTRACK (2)` / `ESCAPE_BACKTRACK (1)` | [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1195-L1225) & [L1409-L1415](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1409-L1415)：开放 `max_reverse_vx = 0.20f`、`prefer_reverse = backtrack_target_behind`、`enable_reverse_prior = backtrack_target_behind`、`w_wz = 0.5f`、`goal_yaw_weight = 1.0f`、**`arm_goal_weight = 0.15f`**。 | `COMPACT_TURN (3)` | 到达最末锚点 `<= 0.22 m` **或超时 `12.0 s`**（`L1206`）；退出时调用 `trimConsumedPoseHistory()` 裁切已退历史点 |
| `COMPACT_TURN (3)` / `ESCAPE_COMPACT_TURN (2)` | [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1226-L1252) & [L1416-L1423](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1416-L1423)：保持 `max_reverse_vx = 0.20f`、`prefer_reverse = true`、`goal_yaw_weight = 6.0f`；当 `overhead_clear && (!use_low_long_mode \|\| in_narrow_corridor)` 时目标臂切换为 **`kVertPosArm`（`arm_goal_weight = 2.0f`）**，否则回 `kLowLongArm`。 | `REPLAN (4) -> IDLE (0)` | 航向误差 `<= 0.35 rad`（持续 `>= 0.10 s`）**或超时 `10.0 s`**（`L1230`）；重置看门狗与 `warm_start` |

#### （2）`prefer_low_longitudinal_narrow_` 下的臂姿切换条件审计

- 源码位置：[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L996-L1039) & [L1369-L1397](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1369-L1397)。
- **进入竖杆（`allow_vert_in_low_long`）**：要求 `use_low_long_mode` && `overhead_clear` 持续 `>= 0.40 s` && `dist_to_user_goal > 0.35` && `escape == IDLE` && `guide_local_clearance_2d_m < 0.60 m` && **`yaw_err_abs > 0.90 rad` 持续 `>= 0.35 s`**。
  - **关键盲区**：直行进入 `1.08 m` S 弯前 `yaw_err_abs < 0.90 rad`，因此无法提前抬杆；一旦前伸的 1.5 m 水平木杆顶到 S 弯墙体，就直接由看门狗/全拒切走 `BACKTRACK`，永远等不到 `yaw_err_abs > 0.90 rad`。
- **退出竖杆**：`!overhead_clear` 或 `yaw_err_abs < 0.45 rad` 或离开 `IDLE`。
- **头顶净空门控缺陷**：[deadend_escape_fsm.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L43-L57) `isOverheadClear()` 仅检测距底盘中心 `radius_xy = 0.35 m`、`z ∈ [z_base + 0.80, z_base + 1.95]`，当底盘停在悬空横梁边 `0.20 m` 外（但 1.5 m 木杆仍伸在横梁附近或下方）时误判 `overhead_clear = true`，导致 `COMPACT_TURN` 在横梁边反而抬杆撞梁。

---

### 3.2 `spline_dial_mppi.cu` 负速度采样范围、惩罚与软排斥公式审计

1. **IDLE 下负速度 `vx < 0` 采样范围与先验门控**：
   - 采样边界：[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L258) `if(d==0){lo=-weights.max_reverse_vx; hi=weights.max_vx;}`。
   - 冷启动种子：[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L832-L834) `IDLE` 下 `prefer_reverse=false` 且 `max_reverse_vx=0.0f`，故 `initial_vx >= 0`。
   - Pool C 倒车先验（10% 样本）：[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L322-L344) 仅在 `weights.enable_reverse_prior && weights.max_reverse_vx > 1e-4f` 时激活（`L863`：`enable_reverse_prior = p.enable_reverse_prior || p.prefer_reverse || !obstacles.empty()`）；否则该 10% 预算回收给正常前向 nominal 采样。
   - 速度正则惩罚：[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L480) `path_total += weights.w_vx * u[0]*u[0] + weights.w_vy * u[1]*u[1] + weights.w_wz * u[2]*u[2]`（无额外非对称 `vx < 0` 惩罚项，靠 `max_reverse_vx = 0` 硬禁止 `IDLE` 倒车）。
2. **连续软净空排斥公式**：
   - 逐球体累计：[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L503-L506)
     - 当 `min_clearance (0.03 m) <= clearance < soft_clearance_m (0.17 m)`：`margin = soft_clearance_m - clearance`，`local_soft += margin * margin`。
   - 轨迹级汇总：[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L560-L561)
     - `worst_margin = max(0, soft_clearance_m - max(min_clr, min_clearance))`
     - `total += w_soft_clearance * (soft / total_checks + 0.5 * worst_margin^2)`
   - 在当前生效值 `soft_clearance_m = 0.17 m`、`w_soft_clearance = 48.0` 下：当净空为 `0.14 m`（平杆过 `0.95 m` 横梁）时软排斥仅 `~0.02`；当净空被半抬横杆压至 `0.035 m` 时软排斥升至 `~0.45 ~ 0.90`，主要瓶颈是 **`3 cm` 硬净空拒绝（351/512 采样被拒）与 50 Hz 护盾减速（98.1% 帧 `raw_cloud_slowdown`）**。

---

### 3.3 `task1_mujoco_rviz.launch` 当前生效参数清单

来源：[task1_mujoco_rviz.launch](file:///home/roy/go_planner/src/go_planner_bringup/launch/task1_mujoco_rviz.launch#L17-L98)（含未覆盖项的 C++ 默认值）：

| 参数名 | 当前生效值 | 定义位置 | 作用说明 |
|---|---|---|---|
| `max_speed` / `max_vx` | `0.14 m/s` | `launch:L18, L79, L93` | 规划器与护盾最大前向速度 |
| `max_vy` | `0.0 m/s` | `launch:L80` | 禁用横向蟹行 |
| `max_reverse_speed_m_s`（护盾） | `0.30 m/s` | `launch:L94` | 护盾允许最大倒车速度（受规划器 `max_reverse_vx` 约束） |
| `max_reverse_vx`（规划器） | `IDLE=0.0`, `BACKTRACK/COMPACT_TURN=0.20`, `动态=0.30 m/s` | `unverified_candidate_node.cpp:L1340, L1355, L1412, L1419` | `IDLE` 禁止倒车，仅脱困或动态避让放开 |
| `candidate_clearance_m` | `0.03 m`（C++ 默认硬红线） | `unverified_candidate_node.cpp:L117-L119` | 3 cm 硬净空门槛（未放松） |
| `soft_clearance_m` | `0.17 m` | `launch:L83` | 连续软排斥触发半径 |
| `w_soft_clearance` | `48.0` | `launch:L84` | 连续软排斥权重 |
| `smoothness_weight` | `0.60` | `launch:L85` | 控制平滑权重 |
| `w_wz` | `0.22` | `launch:L86` | 角速度阻尼权重 |
| `arm_goal_weight` | `launch=0.05`（运行态覆盖：`初始折臂=60.0`, `低姿巡航=4.5~16.0`, `S弯竖杆=2.0`, **`BACKTRACK=0.15`**, `COMPACT_TURN=2.0~6.0`） | `launch:L87` & `unverified_candidate_node.cpp:L1373-L1422` | **`BACKTRACK=0.15` 过弱是半抬木杆倒车放不下来的直接参数根因** |
| `w_arm_vel` | `0.22` | `launch:L88` | 机械臂关节速度阻尼 |
| `prefer_low_longitudinal_narrow` | `true` | `launch:L82` | 启用 1F 低梁纵置优先模式 |
| 脱困回退参数（C++ 硬编码） | 单轮上限 `2.2 m` / 超时 `12.0 s`；`COMPACT_TURN` 超时 `10.0 s`；Tabu `r=0.60 m, p=4.0, ttl=45.0 s`；`isOverheadClear` 半径 `0.35 m` | `unverified_candidate_node.cpp:L1154-L1250`, `deadend_escape_fsm.hpp:L45` | 缺“原地换姿恢复”、缺跨轮累计倒车上限、缺低梁下倒车保护 |
