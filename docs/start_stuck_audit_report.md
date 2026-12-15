# 起步窄门前卡住 + 橙色全局路径向左侧穿墙 现场只读诊断报告

- **诊断时间**：2026-12-13 02:18 CST
- **目标系统**：`ROS_MASTER_URI=http://127.0.0.1:11419`（`roslaunch` PID `507798`，RViz PID `507891`，全程只读、未重启/终止任何进程、未改动任何源码/配置及 `/home/roy/go_local_ws`）
- **核心结论预览**：本轮实测中出现了 **4 个相互放大的确定性根因**，共同导致“起步 1.5 s 误打 Tabu → 窄门 `gate_9` 前未提前竖杆而卡住 → `r = 0.80 m` Tabu 封死 `1.05 m` 门洞 → 橙色全局 A* 经北墙稀疏/开口处切入未探索区（视觉表现为向左侧穿墙）→ `BACKTRACK → COMPACT_TURN` 循环”：
  1. **窄门前瞻阈值倒挂（`0.45 m` < 门半宽 `0.525 m`）**：`gate_9` 净宽 `1.05 m`（半宽 `0.525 m`，全局图量化 `w_ahead = 0.50–0.54 m`），而 `unverified_candidate_node.cpp:L831-L832` 的 `narrow_ahead` 门槛为 **`< 0.45 m`**，导致到达门前 `(1.35, 0.04)` 时 **`want_vertical_idle` 从未触发**，1.5 m 长杆未提前收拢即顶到门前。
  2. **点云延迟 `105–202 ms` 频繁撞穿 `0.20 s` 新鲜度门槛**：实测 `26.7%`（`35/131`）的 `/planning/state` 报 `stale_state_or_map_snapshot`，`9.0%`（`18/201`）的护盾周期报 `hold_cloud_stale`，每次触发 `halt()` 强行清零速度并置位 `FORCE_REPLAN = true` 洗掉热启动；叠加 **`1.5 s` 平地看门狗过短**，起步仅 **1.500 s**（`(0.05, 0.00)`）和门前 `(1.35, 0.04)` 连续触发 Tabu。
  3. **Tabu 封死窄门 + 未知区 `clearance_2d = 2.55 m` + 北墙稀疏/尾部开口 → 橙色路径向左穿墙**：`r = 0.80 m`、`peak_penalty = 8.0` 的 Tabu 直接堵死 `1.05 m` 宽的 `gate_9`（单格代价 `~11.5×`），而全局 A* 对未知空间仅收 `3.0×` 代价且 `clearance_2d_cm_ = 255`（零居中惩罚）、且不禁止穿过未知区；北墙在 `x < -0.20 m` 处开放且在 `x ∈ [-0.3, +0.1]` 仅 2–3 点稀疏、在 `x ∈ [1.1, 1.7]` 被门框遮挡为 0 点，A* 遂直接向左侧 `+Y` 拐出进入未探索区，并被新增 `0.88×` 滞回折扣锁定（`2.64×`）。
  4. **当前抓包时刻状态**：用户在 `1797099423.13` 改点了近目标 `(1.871, -0.279)`，机器人在门前 Tabu 过期后已穿过 `gate_9` 停在 `(1.845, -0.196)`（距目标 `0.087 m`，纯横向偏 `0.083 m`、`max_vy = 0` 且超出护盾 `0.05 m` 到点阈值，表现为 `tracking_discrete_candidate` 零速驻停）。

---

## 一、 后台节点、实时位姿与控制状态抓包（4.002 s 窗口）

### 1.1 节点存活与关键话题帧率

`11419` 端口全部 **12 个 ROS 节点存活**，无异常退出或重复残留进程：
`/fastlio_mapping`, `/fastlio_world_bridge`, `/go2w_kinematic_sim`, `/go2w_move_bridge`, `/go2w_piper_state_publisher`, `/go_planner_dynamic_tracker`, `/go_planner_interactive_rviz`, `/go_planner_safety_shield`, `/mid360_style_sensor`, `/rosout`, `/rviz_scene_visualizer`, `/whole_body_planner_node`。

| 话题 | 4.002 s 样本数 | 实测帧率 | 备注 |
|---|---:|---:|---|
| `/lio/odom` | 401 | **100.00 Hz** | 正常（高频 IMU/速度前向传播） |
| `/joint_states` | 401 | **100.06 Hz** | 正常 |
| `/cloud_registered` | 40 | **10.00 Hz** | 正常（Mid-360 10 Hz 成帧） |
| `/planning/dynamic_obstacles` | 40 | **10.01 Hz** | 正常（当前为空 `[]`） |
| `/planning/control/shield_state` | 201 | **50.03 Hz** | 周期 `20.01 ms`，其中 **`hold_cloud_stale` 占 9.0%（18/201）** |
| `/cmd_vel` | 200 | **50.02 Hz** | 全程 `vx ∈ [-0.0001, 0]`, `vy = 0`, `wz = 0` |
| `/planning/state` | 131 | **32.72 Hz** | 其中 **`stale_state_or_map_snapshot` 占 26.7%（35/131）** |
| `/planning/candidates/clearance_checked` | 96 | **24.16 Hz** | 因 26.7% 帧命中 `stale_state_or_map_snapshot` 被跳过，有效频率由 30 Hz 降至 24.2 Hz |
| `/planning/markers` | 96 | **24.15 Hz** | 同步随有效候选发布 |

### 1.2 当前实时位姿、关节、控制与规划状态

- **`/lio/odom`**（抓包时段 `1797099496.79 ~ 1797099500.79`）：
  - `x = 1.8445 m, y = -0.1962 m, z = 0.0435 m`（`z_ground_est = -0.3486 m`）
  - `roll = +0.0007 rad, pitch = -0.0002 rad, yaw = -0.2875 rad (-16.5°)`
  - 4 s 位移 `0.00006 m`，偏航变化 `0.00002 rad`，当前已完全静止。
- **当前生效目标（`/planning/markers` `goal_3d` 与日志 L245）**：
  - 最近一次点击的目标为 `(1.871, -0.279, 0.000)`（距当前底盘仅 **`0.087 m`**，其中横向偏移 `dy = -0.083 m`、纵向 `dx = +0.026 m`）；
  - 此前引发“窄门前卡住 + 左侧穿墙”的是第一次点击的远目标 `(8.757, 3.067, 0.000)`（日志 L151，`1797099341.36`）。
- **`/joint_states` (`piper_joint1..6`)**：
  - `[-0.0132, +0.7824, -1.9986, +0.4705, +0.2268, +1.3523] rad`，4 s 内 6 轴变化全为 `0.0000 rad`。
  - 距 6 轴竖杆态 `kVertPosArm = [-0.0870, 1.4143, -1.7817, 0.3970, 0.4873, 1.2160]` 最大关节误差 `max_arm_err = 0.6319 rad`。
- **`/planning/state` 与 `/planning/control/shield_state` 判定**：
  - 有效候选帧（96/131，73.3%）：`terrain=FLAT`, `escape=0`, `astar_status=success`, `astar_guide_cells=2`, `astar_ms=0.005 ms`, `clearance_m=0.120 m`, `unknown_fraction=0.0`, `warm_start=1`（仅在 `stale` 恢复首帧为 `0`）, `compute_ms=3.4–3.7 ms`，**无 `no_candidate_passed`**；
  - 异常停顿帧（35/131，26.7%）：`health_state=2`, `reason="stale_state_or_map_snapshot"`（原因见下文 3.1 节）；
  - 50 Hz 护盾：`tracking_discrete_candidate = 183/201 (91.0%)`, **`hold_cloud_stale = 18/201 (9.0%)`**, `raw_preview_clearance = 0.2141–0.2161 m`, `speed = 0.00001 m/s`。
  - **当前驻停原因明确**：非 `no_candidate_passed`、非当前脱困循环，而是已到达第二目标 `(1.871, -0.279)` 旁 `0.087 m` 处（仅剩 `8.3 cm` 纯横向误差，`max_vy = 0` 无法横移微调，且 `0.087 m > 0.05 m` 未触发 `safety_shield_node.cpp:L148` 的 `goal_reached`）；而**历史卡门与左侧穿墙则完整发生在 `1797099341–1797099444` 时段**（日志完整还原见第三、四节）。

### 1.3 当前 1.5 m 长杆世界坐标与可见点云净空

基于 `piper_fk_from_base` 与 `long_rod_1500` 外参（`mount_xyz = (0, 0, 0.10)`, 半长 `0.75 m`, 采样半径 `0.035 m`）结合实测 `/cloud_registered`（6,689 总点，去地后 4,930 障碍点）：

| 几何量 | 世界坐标 `(x, y, z)` (m) | 到可见障碍点云最小表面距离 |
|---|---|---:|
| 长杆质心 COM | `(1.9954, -0.2206, 0.9139)` | — |
| 端头 `-0.75 m`（前低端） | `(2.6605, -0.2397, 0.5679)` | **`0.9197 m`** |
| 端头 `+0.75 m`（后高端） | `(1.3302, -0.2014, 1.2600)` | **`0.3548 m`** |
| 长杆全段 31 点最小表面净空 | 最近障碍点 `(1.658, -0.521, 1.075)`（`gate_9` 门框） | **`0.2754 m`** |
| 长杆轴线单位方向 | `(-0.8868, +0.0255, +0.4614)` | 几乎沿走廊 X 轴纵置、仰角 `27.5°` |
| 头顶净空盒 `[z_base+0.80, z_base+1.95], r≤0.35 m` | 0 个点云命中 | `overhead_clear = 1` |

---

## 二、 橙色全局 A* 路径向左侧穿墙原因核查

### 2.1 当前 Marker 与历史路径对比

当前时刻因为第二目标 `(1.871, -0.279)` 距机器人仅 `0.087 m`，`/planning/markers` 中 `support_astar_advisory_unverified` 仅 2 点：`[(1.850, -0.150, -0.322), (1.850, -0.250, -0.322)]`（距最近障碍点 `0.398 m / 0.307 m`，无穿墙）。

但在第一目标 `(8.757, 3.067)` 期间（`1797099366 ~ 1797099423`），日志显示机器人在 `gate_9` 前被连续打上 Tabu 后，航向被全局引导线持续拉向左侧北墙方向（`yaw: -0.06 → +0.63 → +0.71 → +1.14 rad`，甚至移动至 `(0.62, +0.41)` 逼近北墙）。

### 2.2 实测北墙点云稀疏/断口分布

在 Task15（`task15_normal.world`）中，起步走廊对齐 LIO 世界系后的精确位置：
- 起点 `(0.0, 0.0)`；
- **北墙 `early_corridor_north`**：`x ∈ [-0.20, +5.60]`, `y ∈ [+1.10, +1.40]`（**在 `x < -0.20 m` 处自然终止，走廊左侧后方无封口墙**）；
- **窄门 `gate_8` / `gate_9`**：位于 `x = +1.60 m`，门洞开在 `y ∈ [-0.475, +0.575]`（**宽 `1.05 m`**），门墙向外封死。

实测 `/cloud_registered` 在北墙带（`y ∈ [0.95, 1.55]`）按 `0.2 m` 分箱的障碍点数如下：

| `x` 区间 (m) | 北墙障碍点数 | 物理/遮挡解释 |
|---|---:|---|
| `-0.5 .. -0.3` | **0** | 超出 `early_corridor_north` 西端（`-0.20 m`），物理上无墙 |
| `-0.3 .. -0.1` | **2** | 墙端边缘，近乎盲区 |
| `-0.1 .. +0.1` | **3** | 极稀疏（不足以稳定填满连续 10 cm 栅格） |
| `+0.1 .. +1.1` | `8, 11, 14, 20, 27` | 稀疏但逐步可见 |
| `+1.1 .. +1.7` | **0, 0, 0** | 被 `gate_9` 门框遮挡，且 `x < 1.6` 一侧掠射角极大 |
| `+1.7 .. +3.1` | `112 ~ 169` | 过门后正视，点云稠密 |

### 2.3 代码级 4 层穿墙链条（精确文件与行号）

1. **`Global2p5dMap` 将所有未观测栅格初始化为“无限净空（`255 cm`）”且允许 A* 自由穿行**：
   - `src/go_planner_topology/include/go_planner_topology/global_2p5d_map.hpp:L62`：`clearance_2d_cm_(n_, 255)`，未观测区域默认离墙距离 `2.55 m`；
   - `global_2p5d_map.hpp:L420-L423`：`isHardClear(x, y)` 仅判断 `!occupied_[id] && !terrain_blocked_[id] && clearance_2d_cm_[id] >= hard_cm (30)`，**未观测栅格完全通过硬净空检查**；
   - `global_2p5d_map.hpp:L1023`：`updateLocalEdt()` 仅把 `occupied_ || terrain_blocked_` 设为距离场种子，未观测区继续保持 `255 cm`，因此**未知区不受任何居中惩罚**（`clr_m < 0.65 m` 不触发）。
2. **窄门被 `r = 0.80 m`、`peak_penalty = 8.0` 的 Tabu 封死后，未知区绕行代价（`3.0×`）远低于穿过门洞（`~11.5×`）**：
   - `src/go_planner_runtime/src/unverified_candidate_node.cpp:L1076`：在 `(1.35, 0.04)` 触发脱困时写入 `radius = 0.80 m, ttl = 45.0 s, peak_penalty = 8.0`；
   - `gate_9` 净宽 `1.05 m`，扣除左右各 `0.30 m` 硬净空后可行通道仅剩 `0.45 m`（4–5 格），被 `r = 0.80 m` 的 Tabu 圈**整段封死**；
   - `global_2p5d_map.hpp:L498-L512`：走门洞的每米代价为 `1.0 (known) + ~2.5 (centering) + 4.0~8.0 (tabu) ≈ 7.5~11.5`，而向左侧 `+Y` 经 `x ≤ 0.1` 的北墙稀疏缺口/开放端绕入未知区再直奔 `(8.757, 3.067)`，每米代价仅 `unknown_cost_multiplier = 3.0`（`L46, L499`）且零居中惩罚！
3. **新增 `0.88×` 路径滞回折扣进一步固化左侧未知区穿墙路径**：
   - `global_2p5d_map.hpp:L507-L509, L543-L566`：一旦未知区穿墙路径胜出，`prev_path_stamp_` 会对整条穿墙路径周边 `0.30 m` 施加 `0.88×` 折扣（把未知区代价从 `3.0×` 压到 **`2.64×`**），导致后续周期即使局部地图更新也不易切回正门。
4. **2D 投影高度窗 + `fuseLocalGrid` 覆写 + `isSegmentClear` 不拦未知区**：
   - `src/go_planner_perception/src/gpu_circular_map.cu:L244-L245`（`project_2d_layer_kernel`）：仅投影 `[ground + 0.05, ground + 0.80]` 高度带，掠射角下北墙若仅在较高处或稀疏单点命中，该格 `local_occupied = 0`；
   - `global_2p5d_map.hpp:L173-L176`（`fuseLocalGrid`）：只要 `any_obs == true` 且 `any_occ == false`，即直接覆写 `occupied_[gid] = 0`，易在稀疏掠射墙面上冲出 1–2 格缺口；
   - `global_2p5d_map.hpp:L359`（`isSegmentClear`）：断崖/空洞检查条件为 `observed_[id] && !support_valid_[id]`，对**未观测区（`observed_ == 0`）直接放行**；同时 `plan()` 第 489–491 行虽有 8 邻域斜向护角检查，但一旦出现连续 1–2 格缺口或墙西端开放（`x < -0.20`），直线即可合法穿过。

> **结论**：橙色路径向左侧“穿墙”并非 8 邻域斜向穿角 Bug，而是 **（A）`r = 0.80 m / penalty = 8.0` 的 Tabu 封死 `1.05 m` 窄门 + （B）北墙西端 `-0.20 m` 开放且 `x ∈ [-0.3, +0.1]` 点云仅 2–3 点形成漏栅 + （C）未知空间 `clearance = 2.55 m`、代价仅 `3.0×`（滞回后 `2.64×`）且 `isSegmentClear` 放行未知区** 四者叠加所致。

---

## 三、 新上线模块实测核查（连续过弯 / 换姿降速 / 看门狗 / 头顶门控 / 质心代价）

### 3.1 致命隐蔽瓶颈：`scan age = 105–202 ms` 撞穿 `0.20 s` 新鲜度硬门槛

- 日志中 `unverified_candidate_node.cpp:L647` 持续上报 `scan age = 105.3 ~ 202.5 ms`（常态 `120–170 ms`，峰值 `202.5 ms`）。
- 原因：`/cloud_registered` 为 10 Hz（周期 `100 ms`），加上 FAST-LIO2 配准与 `cloudCallback` 建图耗时后，消息到达规划与护盾节点时 `now - cloud_stamp` 就在 `110–195 ms` 波动，到下一帧点云到来前的 `100 ms` 间隔末端，**几乎每个雷达周期都会越过 `0.20 s`**：
  - `unverified_candidate_node.cpp:L854`：`(now - cloud_stamp).toSec() > 0.20` → 直接返回 `HEALTH_STOP ("stale_state_or_map_snapshot")`（实测 **26.7% 帧**命中！）；
  - `safety_shield_node.cpp:L139`：`!freshStamp(now, cloud_stamp_.toSec(), 0.20)` → 调用 `halt("hold_cloud_stale")`（实测 **9.0% 帧**命中！），**直接将 `/cmd_vel` 清零、`previous_dq_` 清零并发布 `FORCE_REPLAN = true` 清空 MPPI 热启动**！
- **直接后果**：机器人在平地直行时每隔几百毫秒就被“点云假超时”急刹清零一次，起步加速极慢，极大提高了触发 `1.5 s` 看门狗的概率。

### 3.2 新模块逐项核查表

| 模块 / 机制 | 代码位置 | 实测表现 | 是否导致窄门卡住 |
|---|---|---|---|
| **前瞻提前换姿（`w_ahead`）** | `unverified_candidate_node.cpp:L831-L832, L985-L986`；`global_2p5d_map.hpp:L664-L673` | 在门前 `(1.35, 0.04)` 实测 `w_ahead = 0.54 m`（`gate_9` 宽 `1.05 m`，半宽 `0.525 m`），**不满足 `< 0.45 m`**，导致 `want_vertical_idle = 0`！ | **是（主因之一）**：未在进门前提前抬起 6 轴竖杆，带着宽横杆顶到 `gate_9` 前才被迫减速/卡死。 |
| **全身净进展看门狗** | `deadend_escape_fsm.hpp:L103-L162`；`unverified_candidate_node.cpp:L1024-L1039` | 平地窗口 `1.5 s`（位移 `< 0.05 m` 且偏航 `< 0.15 rad` 且未在 `stowing_arm` 时触发）。**L151 设置目标后仅 1.500 s（L155）就在 `(0.05, 0.00)` 误触发首枚 Tabu**；随后在 `(1.35, 0.04)` 仅因进门调整缓慢再次 1.5 s 触发脱困。 | **是（主因之一）**：`1.5 s` 叠加 `hold_cloud_stale` 急刹过于敏感，起步和过窄门前反复误打 Tabu 封路。 |
| **连续航向调速 `cos(Δψ)^1.5` 与换姿降速 `α`** | `deadend_escape_fsm.hpp:L43-L61`；`unverified_candidate_node.cpp:L1276-L1287` | 在 L205（`yaw_err = 1.01 rad`）压至 `vx_scale = 0.39, arm_scale = 0.65`（有效 `max_vx = 0.038 m/s`）；在 L247（`yaw_err = 1.60 rad`）压至 `vx_scale = 0.00`。 | **次级放大器**：`vx_scale * arm_scale` 叠加后速度压到 `0.038 m/s`（1.5 s 最多走 `0.057 m`），再叠一次 `hold_cloud_stale` 必然 `< 0.05 m` 触发看门狗（L205→L209 仅隔 `1.50 s`！）。 |
| **头顶净空门控** | `deadend_escape_fsm.hpp:L30-L41`；`unverified_candidate_node.cpp:L945-L952` | 全程 `overhead_clear = 1`（实测头顶盒 `0` 点）。 | **否**：工作正常，未误阻挡竖杆。 |
| **WBC 质心代价** | `spline_dial_mppi.cu:L462-L475` | 平地 `w_com_hinge = 0.4, w_com_inertia = 0.3`，MPPI 求解耗时 `1.9–3.8 ms`，最终通过 `gate_9` 后杆姿稳定。 | **否**：未造成 `no_candidate_passed` 或卡门。 |
| **`COMPACT_TURN` 选向与 Tabu 联动** | `unverified_candidate_node.cpp:L1058-L1069` | Tabu 封死 `gate_9` 后，`chooseCompactTurnYaw()` 采纳了指向左墙的 `safe_la`，把机器人转向 `+0.63 → +1.14 rad` 面向北墙。 | **是（级联恶化）**：把机器人推向北墙并导致二、三轮反复脱困。 |

---

## 四、 近期日志摘要与完整事件时间线

摘自 `task-1504.log`（`whole_body_planner_node` 与 `go_planner_safety_shield`），按时间还原完整因果链：

```text
[1797099341.361] Setting goal: (8.757, 3.067, 0.000) yaw=-0.032             <-- ① 点击远目标
[1797099342.861] [PlannerTabu] enqueue tabu at (0.05, 0.00) r=0.80 pose=1   <-- ② 仅 1.500 s 后起步误打 Tabu！（pose_hist=1 回退 IDLE）
[1797099343~365] 缓慢向 gate_9 推进（24 s 走 1.30 m，均值 0.054 m/s，受 scan age 110–158 ms 频繁 stale 影响）
[1797099366.794] [PlannerTabu] enqueue tabu at (1.35, 0.04) r=0.80 pose=11  <-- ③ 门前 0.25 m，w_ahead=0.54 (>=0.45 未提前竖杆!)，
[1797099366.794] [PlannerFSM] escape_state 0 -> 2 at (1.35, 0.04) yaw=-0.06     1.5 s 看门狗触发 BACKTRACK 并用 r=0.80 m Tabu 封死 gate_9！
[1797099378.828] [PlannerFSM] escape_state 2 -> 3 at (0.66, 0.04) yaw=+0.09 <-- ④ 倒车 12 s 超时切入 COMPACT_TURN；全局 A* 已绕左侧北墙未知区
[1797099388.861] [PlannerFSM] escape_state 3 -> 0 at (0.58, 0.02) yaw=+0.63 <-- ⑤ COMPACT_TURN 10 s 超时，车头已转向左侧北墙 (+36°)
[1797099388.994] [PlannerTurn] large_turn=1 yaw_err=1.01 vx_scale=0.39 arm_scale=0.65 want_vert=1
[1797099390.494] [PlannerTabu] enqueue tabu at (0.62, 0.05) r=0.80 pose=5   <-- ⑥ 仅 1.63 s 后（降速叠加 stale），再次触发 BACKTRACK！
[1797099390.494] [PlannerFSM] escape_state 0 -> 2 at (0.62, 0.05) yaw=+0.71
[1797099402.528] [PlannerFSM] escape_state 2 -> 3 at (0.19, -0.14) yaw=+0.14
[1797099412.566] [PlannerFSM] escape_state 3 -> 0 at (0.05, -0.23) yaw=+1.14 <-- ⑦ 退回原点且朝向正北 (+65° 面向北墙)
[1797099423.131] Setting goal: (1.871, -0.279, 0.000) yaw=-0.011            <-- ⑧ 改点门后近目标
[1797099423.228] [PlannerTurn] large_turn=1 yaw_err=1.60 vx_scale=0.00 arm_scale=0.94 want_vert=1
[1797099425.728] [PlannerTabu] enqueue tabu at (0.62, 0.41) r=0.80 pose=8   <-- ⑨ 2.5 s 后在北墙侧再次触发 BACKTRACK
[1797099432.500] [PlannerFSM] escape_state 2 -> 3 at (0.19, 0.09) yaw=+0.88
[1797099442.528] [PlannerFSM] escape_state 3 -> 0 at (0.14, 0.05) yaw=+0.32
[1797099444.128] [PlannerTabu] enqueue tabu at (0.19, 0.07) r=0.80 pose=2   <-- ⑩ 门前 Tabu 已过期 (366+45=411)，此后不再封门
[1797099445~465] clearance 0.140 -> 0.080 -> 0.120 m，顺利穿过 gate_9 抵达 (1.845, -0.196) 驻停至今
[1797099465~499] scan age 持续在 107.6 ~ 162.5 ms 波动，无 WARN/ERROR，持续稳定产出 25 步候选 (clearance=0.120 m)
```

---

## 五、 诊断汇总（供后续修复参考，本次未改代码）

1. **为什么起步窄门前卡住**：`scan age = 110–202 ms` 频繁撞穿 `0.20 s` 点云新鲜度门槛（26.7% 规划帧 `stale_state_or_map_snapshot`、9.0% 护盾帧 `hold_cloud_stale` 清零速度与热启动）+ `narrow_ahead < 0.45 m` 小于 `1.05 m` 窄门半宽 `0.525 m`（导致门前未提前竖杆）+ 平地看门狗 `1.5 s` 过敏（起步 `1.50 s` 与进门前均误打 `r = 0.80 m` Tabu）。
2. **为什么橙色全局路径向左穿墙**：门前 `(1.35, 0.04)` 被 `r = 0.80 m, penalty = 8.0` Tabu 封死后，北墙在 `x < -0.20 m` 开放且 `x ∈ [-0.3, +0.1]` 仅 2–3 个点云点，`Global2p5dMap` 允许 A* 以 `3.0×` 代价（`clearance_2d = 2.55 m`、零居中惩罚）穿越未观测区，`0.88×` 滞回将其进一步压低至 `2.64×`，且 `isSegmentClear` 不拦截未知区。
3. **当前后台静止原因**：已于改点第二目标 `(1.871, -0.279)` 后顺利穿过 `gate_9` 并停在 `(1.845, -0.196)`（距目标 `0.087 m`，纯横向偏差 `0.083 m` 无法在 `max_vy = 0` 下微调，无碰撞，长杆表面净空 `0.275 m`）。
