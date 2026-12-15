# 0.03 m 矮门槛 + 1.12 m 窄门框处木杆横卡与卡死只读现场诊断报告

- **检查时间**：2026-12-14 00:41 (+08:00)
- **被检环境**：`ROS_MASTER_URI=http://127.0.0.1:11419`（主进程 `roslaunch PID=874437`，`task1_mujoco_rviz.launch rviz:=true viewer:=true`，全程严格只读，未修改任何代码/参数/launch 文件，未停止或重启 `11419` 进程，未触碰 `/home/roy/go_local_ws` 与 `11314` 端口）
- **核心结论（一句话）**：木杆在窄门框与 S 弯入口处被拧横的直接几何根因是 **`kLowLongArm → kVertPosArm` 关节空间直插过渡路径并非 XZ 平面纯俯仰，而是在过渡中段（`u = 0.4 ~ 0.5`）把 1.5 m 木杆横向外甩达 `Δy = 0.736 m`（叠底盘偏航 `0.17~0.35 rad` 后超 `0.90~1.05 m`）**；在 `1.12 m` 窄框（`y = ±0.56 m`）入口直行时因 3 s 停滞误触发 `IN_PLACE_ADJUST` 强拉 `kVertPosArm`（`arm_goal_weight = 25.0`），与随后 `BACKTRACK` 切回 `kLowLongArm`（`arm_goal_weight = 5.0`）形成长达 **89 s 的“抬杆外甩 ↔ 倒车压低”拉锯**；进入 `1.08 m` S 弯入口后又因同样的横向外甩顶死 3 cm 净空壁 + `0.00 m` 倒车不扣减 `BacktrackBudget` 导致 **160 s（14 轮）原地循环**。

---

## 一、实时遥测抓包（9.51 s，10 Hz 同步 + 50 Hz 全量控制/护盾）

> **说明**：本次抓包启动时（`t_ros ≈ 1797180085`），机器人已刚刚耗尽前期脱困循环并最终脱离 `1.12 m` 窄门框及 S 弯（在 `1797179821` 脱离窄框、在 `1797180000` 脱离 S 弯），当前位于 1F 出口前空旷区 `Sim (14.64 → 14.46, +0.96 → +0.23)` 恢复匀速前行；因此现场抓包确认了**当前物理零接触与恢复后状态**，而完整的窄门框（89 s）与 S 弯（160 s）卡死全过程则由同一运行会话的 `task-2649.log` 精确回溯还原（见第二节）。

| 维度 | 9.51 s 实时抓包数据（`95` 帧 10 Hz / `476` 帧 50 Hz / `285` 帧规划） |
|---|---|
| 底盘位姿（Sim / LIO） | Sim `(14.642, +0.958, 0.433) → (14.463, +0.231, 0.433)`，`yaw: -1.889 → -1.635 rad`；LIO `(13.679, +0.944, +0.019) → (13.498, +0.223, +0.020)` |
| 速度指令 `/cmd_vel` | `vx = +0.128 ~ +0.140 m/s`、`wz = +0.010 ~ +0.184 rad/s`（已脱离卡死，正常巡航） |
| 6 轴关节角 `/joint_states` | 起始 `[-0.6152, 0.1144, -0.0939, 1.4918, -0.9628, 1.4811]` → 终止 `[-0.5791, 0.1790, -0.0866, 1.5003, -0.9479, 1.4721]`（已收回平放低姿 `kLowLongArm`） |
| 1.5 m 木杆两端点世界坐标 | 起始 `neg=(14.189, 0.171, 0.803)`, `pos=(14.685, 1.587, 0.803)`（`Δx=0.497, Δy=1.415, rod_z=[0.802, 0.803]`）；终止 `neg=(14.249, -0.662, 0.741)`, `pos=(14.286, 0.835, 0.837)`（`Δx=0.037, Δy=1.497, rod_z=[0.741, 0.837]`，因底盘朝向 `-Y` 行驶，木杆沿机身纵轴指向 `-Y`） |
| MuJoCo 物理接触 `rod_contacts` | **`total: 0 → 0`、`step_max: 0`、`geoms: []`**（全程无物理硬撞抵死，卡死完全由 3 cm 软件净空墙/状态机拉锯导致） |
| 规划器状态 `/planning/state` | `escape_state = 0 (IDLE): 285/285`；`clearance_m: 0.140 ~ 0.190 m`；`nominal_valid = 284/285`；`rejected_clearance = 0 ~ 31`、`rejected_self_collision = 16 ~ 68`、`rejected_no_support = 0` |
| 50 Hz 护盾 `/planning/control/shield_state` | `tracking_discrete_candidate: 476/476 (100%)`；`raw_preview_clearance: 0.3920 ~ 0.4676 m` |

---

## 二、日志回溯与正向运动学验证：“木杆是如何被拧横的”

来源：当前运行会话 `task-2649.log`（`820` 行，提取全量 `337` 行规划/状态机/Tabu/拒样日志）+ 基于 `robot_kinematics.cuh` 精确 DH/URDF 外参计算的 `kLowLongArm → kVertPosArm` 正向运动学轨迹。

### 2.1 `kLowLongArm → kVertPosArm` 关节过渡横向外甩实算（根因铁证）

在 `unverified_candidate_node.cpp:L969-L970` 定义的两组姿态：
- `kLowLongArm = [-0.5784, +0.0800, -0.0800, +1.5355, -0.9888, +1.5168]`
- `kVertPosArm = [-0.0870, +1.4143, -1.7817, +0.3970, +0.4873, +1.2160]`

按等比例插值 `q(u) = (1-u)·kLowLongArm + u·kVertPosArm` 与按独立限速 `0.45 rad/s`（MPPI/护盾实际行为）在机体系（`yaw = 0`）下的 1.5 m 木杆包络如下：

| 过渡进度 `u`（或独立限速时刻 `t`） | 木杆 `Δx (m)` | **木杆横向跨度 `Δy (m)`** | 木杆 `Δz (m)` | 机体系 `y` 范围 `(m)`（不含杆半径 `0.0225 m`） | 高度 `rod_z (m)` |
|---|---:|---:|---:|---|---|
| `u = 0.0` (`kLowLongArm`) | `1.500` | **`0.000`** | `0.001` | `[-0.174, -0.174]` | `[0.784, 0.785]` |
| `u = 0.2` | `1.390` | `0.473` | `0.305` | `[-0.402, +0.071]` | `[0.762, 1.066]` |
| **`u = 0.4`（`t ≈ 1.2 s`）** | `1.107` | **`0.718`** | `0.714` | **`[-0.491, +0.226]`**（含半径达 `-0.514 m`） | `[0.656, 1.371]` |
| **`u = 0.5`** | `0.926` | **`0.736`** | `0.923` | **`[-0.478, +0.257]`**（含半径宽 **`0.781 m`**） | `[0.587, 1.510]` |
| `u = 0.7` | `0.538` | `0.574` | `1.277` | `[-0.350, +0.225]` | `[0.450, 1.727]` |
| `u = 1.0` (`kVertPosArm`) | `0.000` | **`0.000`** | `1.500` | `[ 0.000,  0.000]` | `[0.330, 1.830]` |

- **几何结论**：虽然起点 `kLowLongArm` 和终点 `kVertPosArm` 的横向跨度均为 `0.000 m`，但由于 `q1 (-0.578 → -0.087)`、`q4 (+1.536 → +0.397)`、`q5 (-0.989 → +0.487)` 在 `q2/q3` 尚未竖直时同步大幅旋转，**过渡中段木杆必然向机身右侧/横向甩出 `Δy = 0.736 m`（端点触及 `y = -0.514 m`）**；叠加机器人进框时的 `yaw = +0.15 ~ +0.35 rad`（`9° ~ 20°`）后，木杆在世界系 `Y` 方向横跨达 **`0.90 ~ 1.05 m`**，直接横跨在 `1.12 m` 门框（`y = ±0.56 m`）或 `1.08 m` S 弯（`y = ±0.54 m`）左右墙体之间！

---

### 2.2 完整日志时间线回溯（`x_sim ∈ [8.67, 11.17] m`）

#### 阶段 A：0.03 m 矮门槛 + 1.12 m 窄门框前卡死 **89.4 s**（`1797179732.17 ~ 1797179821.54`）

1. **误入 `IN_PLACE_ADJUST` 把平放木杆拧横（`1797179732.17`）**：
   - 机器人平杆直抵 `LIO (7.97, 0.02)`（即 **`Sim (8.97, 0.02)`**，距 `1.12 m` 门框 `x=9.04` 仅 `7 cm`），此时 `yaw = +0.06 rad`（几乎正对门框）、`clearance = 0.140 m`、无 `no_candidate_passed`。
   - 因驶上 `0.03 m` 门槛坡短暂减速触发 3 s 停滞看门狗 → `[1797179732.17] [PlannerFSM] escape_state 0 -> 6 (IN_PLACE_ADJUST) at (7.97, 0.02) yaw=0.06 overhead_clear=1 w_ahead=0.50`。
   - 由于 `unverified_candidate_node.cpp:L1195` 在 `IN_PLACE_ADJUST` 中**不判断航向是否已正对直门框，只要 `overhead_clear == 1` 就无条件强拉 `kVertPosArm`（`arm_goal_weight = 25.0f`）**，木杆立即开始沿上述横向外甩路径扫出，**0.6 秒内 `clearance` 从 `0.140 m` 骤降至 `0.065 m`**（`1797179732.77`），被门框挡住无法前进 `0.12 m`！
2. **4 轮“抬杆外甩 ↔ 倒车压低”拉锯耗尽倒车预算（`1797179736 ~ 1797179797`）**：
   - 每次 `IN_PLACE_ADJUST` 满 4.5 s 超时 → 切 `BACKTRACK (6 -> 2)` 倒退 `0.15 ~ 0.30 m`（`LIO 7.97 → 7.67`）→ 退入 `0.85 m` 侧向斜柱范围导致 `overhead_clear` 翻为 `0` → `BACKTRACK` 以 `arm_goal_weight = 5.0` 将半抬的木杆重新压回 `kLowLongArm`；随后切 `COMPACT_TURN (2 -> 3) -> IDLE (3 -> 0)` 再次开回门框前，再次进 `IN_PLACE_ADJUST` 重新把木杆抬横！
   - 该循环重复 4 轮（`1797179732`, `1797179748`, `1797179764`, `1797179781`），直到 `[1797179797.44] backtrack budget exhausted (0.81/0.80 m)` 禁止继续 `BACKTRACK` 后，才不再反复打断抬杆，于 `1797179821.20` 缓慢挤过门框（`LIO 8.06 → 8.20`，期间仅 1 帧 `no_candidate_passed`，`best_rejected = 113/0/0/3` 底盘球 0 净空不足）。

#### 阶段 B：1.08 m S 弯入口原地循环 **160.8 s / 14 轮**（`1797179839.04 ~ 1797179999.84`）

1. **横向外甩卡在 `1.08 m` 墙内 + `0.00 m` 倒车不扣预算**：
   - 机器人抵达 `LIO (10.12, 0.10)`（**`Sim (11.12, 0.10)`**，`1.08 m` S 弯 `y = ±0.54 m` 内），`yaw = 0.34 rad`，`clearance` 被压缩到 **`0.015 m`**（全部候选均 `< 0.03 m`，靠 `start_static_min` 恢复路径维持，护盾连续限速）。
   - `IN_PLACE_ADJUST`（`overhead_clear = 1`）尝试从 `kLowLongArm` 直拉 `kVertPosArm`，在 `u = 0.4 ~ 0.5` 处横向外甩撞向 `y = ±0.54 m` 墙壁的 3 cm 净空边界，4.5 s 内既抬不过中段奇异外甩、又无法前进 `0.12 m`。
   - 超时进入 `BACKTRACK (6 -> 2)` 后，因被壁面夹住实际位移 **`retreated_m ≈ 0.00 m`**（`LIO 10.13 → 10.13`, `10.14 → 10.14`, `10.15 → 10.15`）；由于 `unverified_candidate_node.cpp:L1281` 调用 `backtrack_budget_.recordBacktrackDistance(retreated_m)` 传入 **`0.00 m`**，`cumulative_used_m` 几乎不增长，`canBacktrack()` 永远为 `true`！
   - 结果系统以 `IDLE(3 s) → IN_PLACE_ADJUST(4.5 s) → Tabu + BACKTRACK(4.0 s, 移动 0.00 m) → COMPACT_TURN(0.1 s) → IDLE` 的 **11.6 秒周期连续空转了 14 轮（`1797179839 ~ 1797179999`）**，同时在 `(10.12~10.17, 0.10~0.16)` 同一点重复写入 14 次 Tabu。

---

## 三、精确根因定位（代码行与关节切换路径）

1. **根因 1（木杆被拧横的几何主因）**：[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L969-L970)、[L1195](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1195) & [L1456](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1456)
   - `kLowLongArm` 与 `kVertPosArm` 之间直接关节插值（且 `IN_PLACE_ADJUST` 施加了 `arm_goal_weight = 25.0` 强拉）会在 `u = 0.3 ~ 0.6` 经过横向外甩区（`Δy = 0.736 m`，叠偏航后 `0.90 ~ 1.05 m`）；
   - 同时 `IN_PLACE_ADJUST` 未区分“正对直门框（`|yaw_err| < 0.45 rad`，平放 `kLowLongArm` 宽度仅 `4.5 cm` 本就能直接穿）”与“急弯必须抬杆”，导致在 `1.12 m` 门框口强行起抬被门框夹住。
2. **根因 2（无法快速脱困的状态机双缺陷）**：[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1254-L1290) & [deadend_escape_fsm.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L246-L249)
   - **状态间臂目标冲突（拉锯）**：`IN_PLACE_ADJUST` 抬杆超时切 `BACKTRACK` 后，只要退入 `overhead_clear = 0`（或 `in_narrow_corridor` 边界抖动），`L1254` 就把目标臂拉回 `kLowLongArm`，反复撤销刚抬起一半的进度；
   - **零位移 `BACKTRACK` 预算泄漏**：`L1281` 按实际位移 `retreated_m` 扣减 `BacktrackBudget`，当被夹住倒退 `0.00 m` 时预算永远扣不完，导致 14 轮无意义循环。

---

## 四、最小修复建议（1–2 条，供后续实施）

1. **消除 `kLowLongArm ↔ kVertPosArm` 过渡横向外甩 + 直门框禁误抬杆**：
   - 在 [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1195) 的 `IN_PLACE_ADJUST` 中：仅当 `overhead_clear && (yaw_err_abs > 0.55 || consecutive_mppi_failures_ >= 3)` 时才切 `kVertPosArm`；若正对直门框（`|yaw_err| <= 0.55`），保持平放 `kLowLongArm`（横向宽度仅 `4.5 cm`）微调对中直穿，杜绝在 `1.12 m` 窄框口盲目抬杆；
   - 同时为 `kLowLongArm ↔ kVertPosArm` 增加一个**纯 XZ 矢状面无外甩过渡姿态（或重新标定与 `kVertPosArm` 同侧 `q1/q4/q6` 家族的 `kLowLongArm`）**，确保抬/放杆全程木杆横向包络 `max |y| <= 0.22 m`（在 `1.08 m` 墙内也可自由原地竖杆而不扫墙）。
2. **封堵零位移 `BACKTRACK` 预算泄漏**：
   - 在 [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1281) 记录 `BACKTRACK` 预算消耗时，对超时退出的轮次按 `std::max(retreated_m, 0.25)` 计费，避免 `0.00 m` 夹死倒车导致 14 轮原地空转。
