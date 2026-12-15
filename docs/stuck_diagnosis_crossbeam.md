# 1F 0.95–1.15 m 悬空横梁前卡死现场只读诊断报告

- **诊断时间**：2026-12-14 02:31 (+08:00)
- **诊断环境**：`ROS_MASTER_URI=http://127.0.0.1:11419`（`task1_mujoco_rviz.launch rviz:=true viewer:=true`，主进程 PID `1474711`，未中断/未改动）
- **只读声明**：严禁修改任何源码/配置/launch 文件，未触碰 `/home/roy/go_local_ws` 与 `11314` 端口。

---

## 一、 核心结论（一句话定位）

**不是 MPPI 全拒，也不是木杆撞上左侧立柱或前瞻退化**；真正根因是 **“高基准 `kHomotopicLowLongArm` (`0.840 m`) 叠加实机 `-5.34°` 抬头俯仰 → 木杆上表面包络顶入 `0.95 m` 悬空横梁底面 `3.5 cm` 净空区 → 50 Hz 护盾 `protectionScale()` 持续将全量速度按 `~0.08×` 压入 `go2w_mujoco_sim.py` 的 `0.015 m/s` 执行死区”** 的三层耦合锁死。

---

## 二、 实时状态抓包（9.0 s，10 Hz，共 90 帧）

### 1. 位姿、速度与机械臂/木杆几何

| 监测项 | 9 s 实测值 | 说明 |
|---|---|---|
| MuJoCo 机身位姿 `sim_xyz` / `sim_rpy` | `[6.539, 0.480, 0.424] m` / `[+0.060, -0.093, +0.291] rad` | **`pitch = -0.093 rad (-5.34°)` 持续抬头**，`yaw = +16.7°` 偏左 |
| FAST-LIO 位姿 `lio_xyz` | `[5.554, 0.479, -0.037] m` | 9 s 内净位移仅 **`0.42 mm`**、净偏航 **`0.0007 rad`** |
| 6 轴关节角 `/joint_states` | `[0.772, 0.103, -0.057, -0.979, -0.795, -1.902] rad` | 紧锁在 `kHomotopicLowLongArm` 附近（`arm_err = 0.0001 rad`） |
| 木杆两端点世界坐标（MuJoCo） | `rod_neg = [5.917, 0.464, 0.842] m`<br>`rod_pos = [7.372, 0.829, 0.871] m` | **`rod_z ∈ [0.842, 0.871] m`**，木杆已探入横梁 `x ∈ [6.85, 7.15]` 下方 |
| MuJoCo 物理接触 | `rod_contacts_step = 0`（`rod_geoms = []`），历史累计 `rod_contacts_total = 915` | **当前零物理抵死** |
| `/cmd_vel.linear.x`（1 Hz 抽样） | min `0.0052` / median **`0.0095`** / max `0.0171 m/s` | **8/9 帧低于 `go2w_mujoco_sim.py:L327` 的 `0.015 m/s` 死区** |
| `/cmd_vel.angular.z`（1 Hz 抽样） | min `-0.0645` / median **`-0.0166`** / max `-0.0092 rad/s` | **6/9 帧低于 `go2w_mujoco_sim.py:L334` 的 `0.020 rad/s` 死区** |

### 2. 规划器与 50 Hz 安全护盾状态（90 帧统计）

| 模块 | 关键字段实测 | 结论 |
|---|---|---|
| `/planning/state`（MPPI） | `health = 1`, `nominal_valid = 1` (**90/90 帧**), `clearance_m = 0.035000 m`, `rejected_no_support = 0`, `rejected_clearance = 126~205 / 512`, `rejected_self_collision = 2~19 / 512`, `warm_start = 1`, `astar_status = success`, `astar_guide_cells = 127`, `compute_ms ≈ 1.9 ms` | **MPPI 全程正常出解**，过去 11 分钟无任何 `no_candidate_passed` |
| `/planning/state`（FSM） | `escape = 0 (IDLE)` 占 `39/90` 帧；`escape = 6 (IN_PLACE_ADJUST)`（msg 枚举映射为 `2`）占 `51/90` 帧 | 每 `7.5 s` 在 `IDLE (3.0 s) ↔ IN_PLACE_ADJUST (4.5 s)` 间循环 |
| `/planning/control/shield_state` | **`raw_cloud_slowdown` 占 `90/90` 帧（100%）**；`raw_preview_clearance = 0.0332 ~ 0.0404 m`（中位 **`0.0362 m`**）；`speed = 0.0052 ~ 0.0171 m/s`；**0 次 `raw_cloud_below_clearance` / 0 次 `hold_cloud_stale`** | **直接限速锁死源** |

---

## 三、 碰撞几何与点云精确核验

利用 `/cloud_registered`（3902 点）与 `robot_kinematics.cuh` 精确正运动学计算各碰撞球到可见障碍点云的距离：

- **最近障碍点（LIO 系）**：`(5.868, 0.751, +0.4867) m`，换算至 MuJoCo 世界系为 **`(6.853, 0.752, 0.948) m`**——精确命中 `f1_crossbeam_bar`（[build_task1_scene.py:L324](file:///home/roy/go_planner/src/go_planner_sim_assets/mujoco/scenes/build_task1_scene.py#L324)：`x ∈ [6.85, 7.15], y ∈ [-1.05, +1.05], z ∈ [0.95, 1.15] m`）的**西侧底棱**。
- **最近木杆中心线点（`s = +0.25 m`）**：LIO `(5.903, 0.707, +0.398) m` → MuJoCo `(6.888, 0.708, 0.859) m`，木杆前端点 `rod_pos = (7.372, 0.829, 0.871) m`。
- **与左侧立柱（`f1_crossbeam_pier_n`，`y ∈ [1.05, 1.25]`）的水平净空**：`1.05 - 0.829 = +0.221 m`（水平方向充裕，**并非立柱卡住**）。
- **底盘 3 球最小净空**：`+0.2558 m`（底盘充裕）。
- **垂向净空精确账本（毫米级吻合实测）**：
  - `kHomotopicLowLongArm` 在平机身（`pitch = 0`）下标定高度为 `rod_z = 0.840 m`（距 `0.95 m` 横梁底仅 `0.110 m`）；
  - MuJoCo 实机携带 5 kg 机械臂 + 1.2 kg 木杆稳态抬头 **`pitch = -0.093 rad (-5.34°)`**，将前探 `x_front = +0.916 m` 的木杆前半段额外抬升至 **`rod_z = 0.859 ~ 0.871 m`**；
  - 加上 `sample_payload_surface(geometry, 96, 0.035)` 的木杆表面半厚 `0.0225 m` 与球半径 `0.035 m`：
    $$z_{\text{envelope,top}} = 0.859 + 0.0225 + 0.035 = 0.9165\text{ m}\quad(\text{前端 } 0.9285\text{ m})$$
    距 `0.950 m` 横梁底面的垂向球面净空被压缩至 **`0.0332 ~ 0.0404 m`**，与 MPPI 上报 `clearance_m = 0.035 m` 及护盾上报 `raw_preview_clearance = 0.0362 m` 严丝合缝。

---

## 四、 规划器日志回溯与三大疑问精确解答

### 1. 关键事件时间线（来源：[task-2959.log](file:///home/roy/.gemini/antigravity/brain/80f4cd4b-9dcf-40a7-acc3-b2f2742b30ad/.system_generated/tasks/task-2959.log)）

```text
[1797185949.29] Setting goal: Frame:world, Position(17.764, 3.279, 0.000)
[1797186036.79] Unverified candidate 2600: clearance 0.035 m  (木杆前端进入 0.95 m 横梁下方)
[1797186041.59] [PlannerFSM] escape_state 0 -> 6 at (5.46, 0.46) yaw=-0.12 overhead_clear=0 w_ahead=0.60
[1797186046.09] [PlannerFSM] escape_state 6 -> 2 at (5.46, 0.46)  (BACKTRACK 第1次: 4s 内位移 0.00 m)
[1797186050.12] [PlannerFSM] escape_state 2 -> 3 -> 0 at (5.46, 0.46)
[1797186057.82] [PlannerFSM] escape_state 6 -> 2 at (5.46, 0.46)  (BACKTRACK 第2次: 4s 内位移 0.00 m)
[1797186069.52] [PlannerFSM] escape_state 6 -> 2 at (5.46, 0.46)  (BACKTRACK 第3次: 4s 内位移 0.01 m)
[1797186081.19] [PlannerTabu] backtrack budget exhausted (0.75/0.80 m, attempts=3/3); soft tabu at (5.47, 0.46)
[1797186081.19 ~ 1797186700.49] 每 7.5 s 重复 IDLE(0) -> IN_PLACE_ADJUST(6) -> budget exhausted -> IDLE(0)，位置停留在 (5.47~5.55, 0.46~0.48)
```

### 2. 逐项根因回答

1. **直接阻断源**：不是 MPPI 全拒，也不是护盾硬停，而是 **`rod_z` 在实机抬头下偏高（`0.859 ~ 0.871 m`）靠近 `0.95 m` 横梁底面，导致 `raw_preview_clearance ≈ 0.036 m` 持续触发 50 Hz 护盾 `raw_cloud_slowdown`**。
   - [safety_core.hpp:L139](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/safety_core.hpp#L139)：`protectionScale(clearance) = std::clamp((clearance - 0.03) / 0.07, 0.0, 1.0)` → 在 `0.036 m` 时 `scale ≈ 0.086`；
   - [safety_shield_node.cpp:L203, L214–L221](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L203-L221)：该 `0.086×` 缩放同时作用在 `command.linear.x`、`command.angular.z` 和 `target_dq[0..5]` 上，把 MPPI 的合法输出压成 `cmd_vx ≈ 0.0095 m/s`、`cmd_wz ≈ -0.0166 rad/s`；
   - [go2w_mujoco_sim.py:L327–L334](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_mujoco_sim.py#L327-L334)：执行死区要求 `abs(cmd_vx) > 0.015` 和 `abs(cmd_wz) > 0.02`，导致有效指令直接归零 `eff_vx = 0.0, eff_wz = 0.0`（且因 `cmd_vx < 0.06`，反失速积分补偿也不会激活）。
2. **为何无法脱困**：
   - 此前 3 次 `BACKTRACK`（`max_reverse_vx = 0.10 m/s`）同样被护盾按 `~0.08×` 压成 `-0.008 m/s < 0.015 m/s` 死区，造成 3 次零位移超时；新加固的 `BacktrackBudget` 按每次超时扣 `0.25 m` 正确触发熔断（`0.75/0.80 m, attempts=3/3`），阻止了无限倒车；
   - 当前处于 `IDLE (0) ↔ IN_PLACE_ADJUST (6)` 循环，且在 `IN_PLACE_ADJUST` 中因为 `overhead_clear = 0`，参考臂姿仍指向 `kHomotopicLowLongArm`（`rod_z = 0.840 m`，平机身标定值，未主动压低），而 `wz` 和 `dq` 又都被 `scale ≈ 0.086` 压进了死区，所以既转不向右、也压不低杆。
3. **前瞻点与全局路径核查（完全正常）**：
   - `/planning/markers` 中 `support_astar_advisory_unverified`（127 点）完全正常，从机器人正前方 `(5.55, 0.45) -> (5.65, 0.35) -> (5.95, 0.25) -> (6.25, 0.25) -> ... -> (17.75, 3.25)` 顺畅向右居中穿过横梁下方，无退化、无 Tabu 封路；
   - `unverified_candidate`（25 点）同样合法地从 `(5.561, 0.481)` 向前向右延伸至 `(5.842, 0.492)`（`+0.28 m`），证明规划链路健康，瓶颈纯在“垂向余量不足 → 护盾线性减速把指令压入底层执行死区”。

---

## 五、 1–2 条非打补丁的架构级根治建议

1. **下移同伦低姿 `kHomotopicLowLongArm` 高度至 `rod_z ∈ [0.76, 0.79] m`（纳入实机抬头余量）**：
   - 将 [robot_kinematics.cuh](file:///home/roy/go_planner/src/go_planner_common/include/go_planner_common/robot_kinematics.cuh#L96-L99) 中的 `kHomotopicLowLongArm` 在同一 XZ 矢状面同伦分支内重新标定至平机身 **`rod_z ≈ 0.77 ~ 0.78 m`**（比 `0.840 m` 下移 `~6 cm`，仍高于 `0.70 m` 矮墩且满足全过渡 `max |y_rod_surface| ≤ 0.22 m` 与自碰撞安全）。
   - 这样即使叠加 MuJoCo 实机 `-5.3°` 抬头俯仰与 `0.0225 + 0.035 m` 包络，木杆顶部最高仅 `~0.855 m`，距 `0.95 m` 横梁底面始终保有 **`≥ 0.095 m` 净空**，直接越过 `0.10 m` 减速带，从几何根源彻底消除 `raw_cloud_slowdown` 锁死。
2. **解耦 50 Hz 护盾的“安全净空慢行下限”与“零碰撞停机”（避免 `[0.03, 0.10] m` 线性衰减压死底盘与机械臂）**：
   - 在 [safety_core.hpp:L139](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/safety_core.hpp#L139) 与 [safety_shield_node.cpp:L203-L221](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L203-L221) 中：严格保持 `< 0.03 m` 硬净空 `scale = 0.0`（零放松红线）不变；但当 `clearance ≥ 0.03 m`（确认安全、且未来 0.20 s 预览全程 `≥ 0.03 m`）时，给 `protectionScale` 设置合理的非零缓行下限（如 `0.25 ~ 1.0` 映射 `[0.03, 0.10] m`），或对不缩减净空的机械臂/转向自由度保持可执行最低速度，确保安全窄缝内 `cmd_vx / cmd_wz` 永远高于底层执行器死区（`0.015 m/s` / `0.02 rad/s`），避免合法轨迹被护盾慢行成“假死锁”。
