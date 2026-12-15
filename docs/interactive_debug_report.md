# Interactive RViz 专项只读诊断报告

- **工作空间**：`/home/roy/go_planner`（严格只读诊断，未修改任何源码/配置；原仓 `/home/roy/go_local_ws` 严格未触碰）
- **在线诊断目标**：`ROS_MASTER_URI=http://127.0.0.1:11419`（`task15_interactive_rviz.launch`，进程保持运行）
- **世界系锚点**（来自实时日志 `task-752.log`）：
  `RViz visual scene aligned to FAST-LIO2 world anchor (t=[9.000, 3.000, -0.392], dyaw=0.000 rad)`，即 $p_{\text{world}} = p_{\text{sim}} + [9.000, 3.000, -0.392]$。
- **配套源码快照**：[interactive_debug_code.md](file:///home/roy/go_planner/docs/interactive_debug_code.md)

---

## 一、RViz `/planning/markers` 红色报错（`Status: Error`）

### 1.1 实时抓取数据（连续抓取 10 帧 `/planning/markers`）

每帧均包含 3 个 Marker（当前无动态障碍物追踪），所有 Marker 均满足 `header.frame_id = "world"`、四元数模长 `qnorm = 1.0`、无 `NaN/Inf`。典型连续 5 帧字段汇总如下：

| 抓取时刻 (s) | `ns` | `id` | `type` | `action` | `frame_id` | `points.size()` | `scale (x, y, z)` | `pose.position` | `pose.orientation` (`qnorm`) | `NaN/Inf` |
|---:|---|---:|---|---|---|---:|---|---|---|---|
| `0.010` | `unverified_candidate` | `0` | `4 (LINE_STRIP)` | `0 (ADD)` | `world` | **25** | `(0.025, 0.0, 0.0)` | `(0, 0, 0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.010` | `goal_3d` | `1` | `2 (SPHERE)` | `0 (ADD)` | `world` | `0` | `(0.15, 0.15, 0.15)` | `(11.7067, 0.9834, 0.0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.010` | `support_astar_advisory_unverified` | `2` | `4 (LINE_STRIP)` | `0 (ADD)` | `world` | **0 (< 2!)** | `(0.035, 0.0, 0.0)` | `(0, 0, 0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.036` | `unverified_candidate` | `0` | `4 (LINE_STRIP)` | `0 (ADD)` | `world` | **0 (< 2!)** | `(0.025, 0.0, 0.0)` | `(0, 0, 0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.036` | `goal_3d` | `1` | `2 (SPHERE)` | `0 (ADD)` | `world` | `0` | `(0.15, 0.15, 0.15)` | `(11.7067, 0.9834, 0.0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.036` | `support_astar_advisory_unverified` | `2` | `4 (LINE_STRIP)` | `0 (ADD)` | `world` | **0 (< 2!)** | `(0.035, 0.0, 0.0)` | `(0, 0, 0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.044` | `unverified_candidate` | `0` | `4 (LINE_STRIP)` | `0 (ADD)` | `world` | **25** | `(0.025, 0.0, 0.0)` | `(0, 0, 0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.077` | `unverified_candidate` | `0` | `4 (LINE_STRIP)` | `0 (ADD)` | `world` | **0 (< 2!)** | `(0.025, 0.0, 0.0)` | `(0, 0, 0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |
| `0.110` | `unverified_candidate` | `0` | `4 (LINE_STRIP)` | `0 (ADD)` | `world` | **25** | `(0.025, 0.0, 0.0)` | `(0, 0, 0)` | `(0, 0, 0, 1)` (`1.0`) | `false` |

### 1.2 报错根因确认（100% 实锤）

- **直接触发点**：[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1264-L1286) 的 `publishMarkers()` 无条件以 `action = Marker::ADD` 发布两个 `LINE_STRIP` Marker：
  1. `support_astar_advisory_unverified`（`id=2`）：当后台 A* 未规划出路径（`guide_world_path.empty()`，包括目标距机器人 `> 3.0 m` 或 `NO_PATH`）时，`points.size() == 0` 仍以 `ADD` 发布——在抓取的全部 10/10 帧中均触发错误；
  2. `unverified_candidate`（`id=0`）：当 MPPI 无合法解（line 1035，本轮 5 秒采样中占 70/194 = 36.1% 帧）时，`candidate.states` 为空，`points.size() == 0` 仍以 `ADD` 发布。
- **RViz 行为**：RViz `LineStripMarker::onNewMessage` 明确要求 `LINE_STRIP` 且 `action == ADD` 时 `points.size() >= 2`（否则将对应 MarkerArray 置红报 `Status: Error: Points should not be empty / fewer than 2 points`）。当点数 `< 2` 时应改为发送 `action = Marker::DELETE`（或跳过 `ADD`）。
- **其他字段核查**：`header.frame_id = "world"` 合法；`pose.orientation = (0,0,0,1)` 已归一化；无 `NaN/Inf`；`LINE_STRIP` 仅使用 `scale.x`（`scale.y = scale.z = 0` 不触发报错）。

---

## 二、机械狗姿态奇怪、平地轨迹扭曲与门后打结折返

### 2.1 Go2W 腿部关节与 URDF 核对

核对 `/joint_states` 与 `src/third_party/go_local_description/models/go2w_piper.urdf` 的全部 22 个可动关节（16 个腿/轮关节 + 6 个机械臂关节）：
- **缺失关节**：`[]`（无）
- **多余关节**：`[]`（无）
- **关节角与限位比对**（当前实测）：

| 关节组 | 实测角度 (rad / deg) | URDF `axis` | URDF `limit [lower, upper]` | 是否越限/反向 |
|---|---:|---|---|---|
| `FL/FR/RL/RR_hip_joint` | `0.0000` (`0.0°`) | `(1, 0, 0)` | `[-1.0472, +1.0472]` | 正常 |
| `FL/FR_thigh_joint` | `+0.8000` (`+45.8°`) | `(0, 1, 0)` | `[-1.5708, +3.4907]` | 正常（膝后弯） |
| `RL/RR_thigh_joint` | `+0.8000` (`+45.8°`) | `(0, 1, 0)` | `[-0.5236, +4.5379]` | 正常（膝后弯） |
| `FL/FR/RL/RR_calf_joint` | `-1.6000` (`-91.7°`) | `(0, 1, 0)` | `[-2.7227, -0.8378]` | 正常 |
| `FL/FR/RL/RR_foot_joint` | `0.0000` (`0.0°`) | `(0, 1, 0)` | `continuous` | 正常（但始终固定为 0，不转） |

实测 TF 树（`11419` 在线查询）：
- `world -> base`: `xyz = (+10.8390, +1.8927, +0.0528)`, `q = (-0.0003, -0.0010, -0.0076, +1.0000)`
- `base -> FL_foot / FR_foot`: `xyz = (+0.2030, ±0.1420, -0.3061)`, `q = (0, -0.3894, 0, +0.9211)`
- `base -> RL_foot / RR_foot`: `xyz = (-0.1838, ±0.1420, -0.3061)`, `q = (0, -0.3894, 0, +0.9211)`
- `world -> FL_foot`: `z = -0.2530 m`（扣除轮半径 `0.086 m` 后轮底位于 `world_z = -0.339 m`）
- `base -> piper_link6`: `xyz = (+0.1892, -0.0301, +0.7387)`

**造成 RViz 中“机械狗姿态奇怪”的 4 个实际原因**：
1. **RViz `Grid` 平面横切狗体 + FAST-LIO2 `world` 零点在机身而非地面**：FAST-LIO2 初始化时将 `world` 坐标系的 `z = 0` 锚定在初始机身高度（距真实地面 `+0.392 m`，因此场景地板位于 `world_z = -0.392 m`），而 RViz 默认 `Grid` 位于 `z = 0.0`，直接横穿狗肚子；同时当前 `world -> base` 存在 `+0.0528 m` 的 Z 轴正向漂移，导致轮底（`-0.339 m`）比场景视觉地板（`-0.392 m`）悬空约 `5.3 cm`。
2. **刚体固定蹲姿 + 轮子零转动**：运动学仿真使用 `Robot.mobile_values()`（`go_local_core/robot.py:168-174, 216-223`），四条腿锁死在全膝后折 `thigh=+0.80, calf=-1.60` 的静态姿势且 `foot_joint` 恒为 `0`，移动时像刚体模型整体平移/横滑而无腿部或轮子动作。
3. **机械臂高位侧扭姿态**：当前 `piper_joint1..6 = [1.5433, 0.6932, -1.5985, -0.4465, -0.0858, 0.0875]`，机械臂绕基座侧转 `~88°` 并将 1.5 m 长杆举在 `base` 上方 `0.74 m` 处，整机轮廓重心极高且不对称。
4. **URDF 根连杆与后髋视觉翻转**：`task-752.log` 亦提示 `The root link base has an inertia specified in the URDF, but KDL does not support a root link with an inertia`；后腿 `RL_hip`/`RR_hip` 复用前腿 `hip.dae` 并施加 `rpy=(0, π, 0)/(π, π, 0)` 翻转。

### 2.2 连续 5 秒实时采样统计（`http://127.0.0.1:11419`）

> **采样工况说明**：发起只读抓取时，机器人已驶至楼梯/二楼平台侧墙处并被 50 Hz 护盾持续硬停，因此该 5 秒窗口反映的是**贴墙硬停锁死态**；下文同时结合同二进制在运动期（窄门穿行 `/tmp/rviz_t3.json`、`s45_t3_01.json`）的指标与代码逻辑分析运动期的轨迹扭曲与门后打结。

| 话题 / 指标 | 5 秒采样统计值 |
|---|---:|
| `/lio/odom` 样本数 | `520` (~100 Hz) |
| `/lio/odom` 位置 `(x, y, z)` 范围 | `x: [10.8388, 10.8391]`, `y: [1.8927, 1.8927]`, `z: [0.0528, 0.0529]` |
| `/lio/odom` 姿态 `(roll, pitch, yaw)` | `roll = -0.0005`, `pitch = -0.0021`, `yaw = -0.0153 rad` |
| `/cmd_vel` 样本数 | `260` (~50 Hz) |
| `/cmd_vel` `vx / vy / wz` 范围 | `[0.0, 0.0] / [0.0, 0.0] / [0.0, 0.0]`（非零占比 `0.0%`） |
| `/cmd_vel` 帧间符号翻转次数 (`vx / vy / wz`) | `0 / 0 / 0`（横移 `vy` 占比 `0.0%`，倒车 `vx` 占比 `0.0%`） |
| `/planning/control/shield_state` 样本数 | `261` (~50 Hz) |
| 护盾状态占比：`tracking / slowdown / hard_stop / hold` | **`0.0% / 0.0% / 100.0% / 0.0%`** |
| 护盾 `reason` 明细 | `raw_cloud_below_clearance_force_replan`: `259`；`raw_cloud_actual_command_below_clearance_force_replan`: `2` |
| 护盾 `raw_preview_clearance` 范围 | **`[-0.0166, -0.0115] m`**（`< 0.03 m` 硬停门槛） |
| `/planning/state` 样本数 | `194` (~37 Hz，含 30 Hz 定时器 + `FORCE_REPLAN` 事件触发) |
| 规划器产出状态分布 | `discrete_clearance_candidate_experimental_control`: `124 (63.9%)`；`no_candidate_passed`: `70 (36.1%)` |
| 规划器 `warm_start` 统计（124 合法帧） | **`warm_start=0`: `114 (91.9%)`**，`warm_start=1`: `10 (8.1%)` |
| 规划器 `escape_state` / `terrain_mode` | `ESCAPE_BACKTRACK (1)`: `194/194 (100%)`；`TERRAIN_FLAT (0)`: `194/194 (100%)` |

### 2.3 平地轨迹扭曲与门后打结折返的机理结论

结合代码逐行审阅，平地扭曲与门后打结由 **MPPI 软排斥 + 护盾重置热启动 + 脱困 FSM 误触发** 三者耦合造成：
1. **软排斥权重远高于目标牵引，且平地无横移抑制（扭曲主因）**：
   - [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L116-L119) 中 `soft_clearance_m = 0.22 m`、`w_soft_clearance = 80.0`，而 `goal_position_weight = 12.0`、`goal_yaw_weight = 1.5`；
   - 平地模式下 [spline_dial_mppi.cuh](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L89) 的 `w_vx = w_vy = w_wz = 0.02` 极小且 `w_vy` 未显著大于 `w_vx`，叠加较大噪声 `control_noise[0..2] = [0.18, 0.12, 0.35]`，机器人在平地或靠近墙体/门框（`< 0.22 m`）时极易通过大幅 `vy` 蟹行横移、甩头及局部倒车弹回来换取软净空降代，轨迹呈扭曲蛇形。
2. **护盾一减速就发 `FORCE_REPLAN` 销毁 Warm-start（抖动与弹回放大器）**：
   - [safety_shield_node.cpp](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L232) 只要 `scale < 1.0`（即近场原始点云净空 `< 0.10 m` 触发减速）就发布 `FORCE_REPLAN = true`；
   - [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L78-L91) 收到 `FORCE_REPLAN = true` 立即置位 `force_replan_reset_warm_start_ = true` 并额外触发一次 `solveCallback`，直接清空上一帧连续最优控制序列（在近墙窗口实测冷启动率高达 **91.9%**）。冷启动后 MPPI 在 70% 冷启动高斯采样与 30% 多模态先验（含 `Pool B` 急停、`Pool C` 倒车）间频繁跳转，产生剧烈来回弹跳。
3. **门后停滞 `1.2 s` 触发 `DeadendEscapeFsm` 倒车 + `180°` 掉头（“门后打结折返”主因）**：
   - 参见 [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L842-L945)：当距离用户终点 `> 0.35 m` 且无 A* 路径（例如用户点选远距离终点 `> 3.0 m` 或 `NO_PATH`），只要机器人在过门后因侧偏/软排斥/护盾减速导致 `1.2 s` 内位移 `< 0.06 m`，就会触发 `DeadendEscapeFsm`：
     - `FIND_BACKTRACK -> BACKTRACK`：沿 `pose_history_` 强行原路倒车 `0.75~2.2 m`；
     - 到达历史开阔点后进入 `COMPACT_TURN`：将 `escape_turn_yaw_ = start.yaw + π`（强制原地掉头 `180°`），掉头完成后 `reset()` 回 `IDLE` 再重新朝门/目标驶去——在 RViz 中直接呈现为“**穿门后倒退回门边、原地转圈打结、再折返**”。
   - 对比证据：同二进制在有短程航点（无脱困触发）的 `/tmp/rviz_t3.json` 中，`escape_state = 0` 占 `970/970 (100%)`、`tracking_discrete_candidate` 占 `1456/1576 (92.4%)`；而在用户点选远距目标的当前交互场景中，`escape_state = 1 (BACKTRACK)` 持续占 `194/194 (100%)`。

---

## 三、机械臂高频乱晃

### 3.1 连续 5 秒实时采样与运动期数据

- **5 秒实时采样（`/piper_trajectory_controller/command` 261 帧，`/joint_states` 521 帧，当前硬停态）**：

| 关节 | 当前角度 (rad) | 5 s 摆幅 (rad) | 指令最大角速度 (rad/s) | 指令速度符号翻转 | 实测微分最大角速度 (rad/s) |
|---|---:|---:|---:|---:|---:|
| `piper_joint1` | `+1.5433` | `0.0000` | `0.0000` | `0` | `0.0000` |
| `piper_joint2` | `+0.6932` | `0.0000` | `0.0000` | `0` | `0.0000` |
| `piper_joint3` | `-1.5985` | `0.0000` | `0.0000` | `0` | `0.0000` |
| `piper_joint4` | `-0.4465` | `0.0000` | `0.0000` | `0` | `0.0000` |
| `piper_joint5` | `-0.0858` | `0.0000` | `0.0000` | `0` | `0.0000` |
| `piper_joint6` | `+0.0875` | `0.0000` | `0.0000` | `0` | `0.0000` |

> 注：因抓取时护盾处于 `100% hard_stop`（执行 `halt()` 发送当前关节角与零速度），故该 5 秒内指令摆幅为 0。作为运动期对照，同二进制在本会话刚跑过的窄门穿行 `/tmp/rviz_t3.json` 中 `arm_j1_span_rad = 1.8714 rad`（`107.2°`），`s45_t3_01.json` 中高达 `2.3536 rad`（`134.9°`），甚至开阔走廊动态测试 `s45_t1_01.json` 也达到 `1.069 rad`（`61.2°`）。

### 3.2 实际生效的 MPPI 与护盾参数核查（乱晃根因全链路）

已核查在线 rosparams 与源码生效默认值：

| 参数 | 生效值 | 来源 | 影响机制 |
|---|---:|---|---|
| `candidate_hz` | **`30.0 Hz`** | launch / rosparam | 每 33.3 ms 重规划并递增随机种子 `base_seed + (++solve_seq)` |
| `samples / iterations` | `512 / 3` | launch / rosparam | 单轮样本数较少，随机方差大 |
| **`arm_goal_weight`** | **`0.05`** | `unverified_candidate_node.cpp:120`（覆盖头文件 `0.8`） | **极度偏小**：6 个臂关节几乎失去回中/稳态约束，偏离 1 rad 仅增加 0.05 代价 |
| **`smoothness_weight`** | **`0.15`**（楼梯 `0.05`） | `spline_dial_mppi.cuh:87` | 仅在单条轨迹内部生效，且 `step=0` 的 `previous[d]` 硬编码为 `0.f`（`spline_dial_mppi.cu:351`），**无跨帧速度连续性惩罚** |
| **`control_noise[3..8]`** | **`[0.20, 0.20, 0.20, 0.18, 0.18, 0.18] rad/s`** | `spline_dial_mppi.cuh:70` | 30 Hz 下持续向 6 个臂关节注入较强高频扰动；Pool B/C 更放大 `1.2x ~ 1.5x` |
| `enable_mixed_priors` | `true`（30% 先验池） | `spline_dial_mppi.cu:255-305` | Pool A/B/C 同时注入对称多模态臂目标：**`q1 = +1.50` / `-1.50` / `+2.00` / `-2.00`** 与收臂 `(q2=0.50, q3=-1.80)` |
| `record_best_kernel` | **Winner-Take-All（取最低代价单样本）** | `spline_dial_mppi.cu:519-543` | 未输出加权均值，而是直接选单条随机样本，相邻 33 ms 帧极易在左右对称模态（`+q1` vs `-q1`）及不同随机臂速间跳变 |
| `warm_start` 重置频率 | 近墙实测 **91.9% 冷启动** | `unverified_candidate_node.cpp:84, 947` | `FORCE_REPLAN` 每次触发都销毁 `warm_start_valid_`，加剧跨帧多模态横跳 |
| **护盾机械臂跟踪律** | **`dq = scale * clamp(desired.dq + 2.0*(desired.q - arm), -0.8, 0.8)`** | `safety_shield_node.cpp:202` | **底盘有加速度限幅（lines 199-201），但机械臂完全无加速度限幅！** 30 Hz 的多模态指令跳变经 50 Hz 比例增益 `2.0` 直接以高达 `±0.8 rad/s` 瞬时反向输出，肉眼即为高频剧烈乱晃 |

---

## 四、“点二楼红球终点找不到路、直接撞楼梯侧墙”

### 4.1 实时抓取的目标坐标、里程计与 A* 诊断字段

- **当前活跃目标**（来自 `/planning/markers` `ns="goal_3d"`，与 `CandidateNode::goal_` 一致；因 RViz `2D Nav Goal` 为非 latched 话题，5 s 窗口内无新点击）：
  - FAST-LIO `world` 坐标：**`(x = 11.7067, y = 0.9834, z = 0.0000)`**
  - 换算至 `sim_world`（`p_sim = p_world - [9.000, 3.000, -0.392]`）：`(+2.7067, -2.0166, +0.3920)`
- **当前机器人位姿 `/lio/odom`**：
  - FAST-LIO `world` 坐标：**`(x = 10.8389, y = 1.8927, z = 0.0528)`**
  - 换算至 `sim_world`：**`(+1.8389, -1.1073, +0.4448)`**
  - 对照 `task15_multi_level_long_rod_transport/scene.yaml` 几何：
    - `upper_platform_inner` 墙体位于 `sim_x ∈ [0.85, 3.45], sim_y ∈ [-1.12, -0.88], sim_z ∈ [0.80, 3.00]`；
    - `upper_platform` 二楼平台位于 `sim_x ∈ [1.0, 4.4], sim_y ∈ [-0.8, 3.1], height = 0.48 m`；
    - 上楼楼梯入口位于 **`sim = (-1.8, 0.0)`**（`world = (7.2, 3.0)`），而非直线方向。
  - **结论**：机器人此时已直接顶在 `upper_platform_inner` 侧墙南面（`sim_y = -1.107` 紧贴墙面 `y = -1.12`），长杆实测原始点云净空为 `-0.012 m`。
- **当前水平距离**：$\sqrt{(11.7067 - 10.8389)^2 + (0.9834 - 1.8927)^2} = \mathbf{1.257\text{ m}}$（而用户最初在一楼走廊/门区点选该终点时，直线距离高达 **5~9 m**）。
- **实时 `/planning/state` 中的 A* 与 FSM 字段（194 帧）**：

| 字段 | 实测值（当前 5 s 窗口） | 会话早期日志证据（`task-752.log` 驶近墙体前） |
|---|---|---|
| `astar_status` | **`no_path`** (`194/194`) | `t=1797068942 ~ 1797069453`：**`invalid_input`** |
| `astar_guide_cells` | **`0`** (`194/194`) | **`0`** |
| `astar_ms` | `0.57 ~ 1.15 ms` | **`0.000000 ms`**（根本未调用 A*！） |
| `astar_expanded` | **`0`** (`194/194`) | **`0`** |
| `terrain_mode` | `0 (TERRAIN_FLAT)` (`194/194`) | `TERRAIN_FLAT` |
| `escape_state` | `1 (ESCAPE_BACKTRACK)` (`194/194`) | 停滞 1.2 s 后切入 `BACKTRACK` |

### 4.2 代码级 4 重根因核对（完整解释“找不到路 + 撞楼梯侧墙”）

1. **后台 A* 存在 3.0 m 直线距离硬截断（核心罪魁）**：
   - [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L677-L679)：
     ```cpp
     if (grid.valid() && std::hypot(goal.x - start_x, goal.y - start_y) <= 3.0 &&
         sx >= 0 && sy >= 0 && gx >= 0 && gy >= 0 &&
         sx < grid.nx && gx < grid.nx && sy < grid.ny && gy < grid.ny)
     ```
   - 当用户在一楼点击二楼远处目标（水平距离 `> 3.0 m`，或超出 `10 m × 10 m` 局部地图 `±5.0 m` 边界）时，**后台 A* 直接跳过不执行**，`out.result` 保持默认 `status = invalid_input, compute_ms = 0.0, expanded = 0`，`guide_world_path` 为空。
   - **无全局拓扑/边界投影回退**：当 `guide_world_path` 为空时，[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L763-L798) 将 `solver_goal` 直接设为原始 `goal`，导致局部 MPPI（视野仅 2.0 s / 0.3 m）只能沿**欧氏直线**拉向目标，把机器人笔直拖向二楼平台/楼梯侧墙（`upper_platform_inner`），而非绕行至 `sim=(-1.8, 0.0)` 的楼梯口。
   - 日志铁证：`task-752.log` 清晰记录了 `1797069453` 之前全程为 `astar_status=invalid_input, astar_ms=0.000000`；直到 MPPI 将机器人拖进距离终点 `≤ 3.0 m` 的侧墙死角后，在 `1797069455` 才第一次真正调用 A*，并立刻因起点/终点足迹被侧墙阻挡返回 `astar_status=no_path, astar_expanded=0`（[projected_astar.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/projected_astar.hpp#L121-L128) 在展开任何节点前即提前返回）。
2. **目标超出局部地图边界时无边界子目标投影**：
   - 同一判断式 `gx >= 0 && gx < grid.nx && gy >= 0 && gy < grid.ny` 对超出 `10 m × 10 m` 局部滑动窗的远距目标同样直接放弃 A*，没有任何“将远距目标投影到局部地图可行边界”或全局引导层机制。
3. **A* 预算与 `NO_PATH` / `TIMEOUT` 行为核对**：
   - 在线预算为 `astar_budget_ms_ = 20.0 ms`（`unverified_candidate_node.cpp:132, 684`）。本次案例中未触发 `TIMEOUT`（实际 `0.57~1.15 ms` 即在起点/终点足迹检查处 `expanded=0` 秒退返回 `NO_PATH`）；但即使距离进入 3.0 m 内，由于 2.5D 栅格 `200 × 200 × 16 yaw = 640,000` 状态空间中楼梯/平台跨层高度差未观测完整区域均为 `unknown`（代价 `8x`）且未见楼梯面无连续 `support_valid`，`projected_astar` 也极易耗尽 `20 ms` 或无法跨墙绕回楼梯入口。
4. **RViz `2D Nav Goal` 默认 `z = 0.0` 的双重影响**：
   - **视觉射线投影错位**：RViz 的 `rviz/SetGoal` 工具始终将鼠标点击射线与 `world` 坐标系的 `z = 0.0` 平面求交，因此用户从斜上方视口瞄准位于 `world_z = +0.088 m`（二楼平台）或其上方的红球点击时，落点会沿视线偏移且固定发布 **`goal.z = 0.0000`**（本次实测即为 `(11.7067, 0.9834, 0.0)`，对应 `sim_y = -2.02`，偏出平台南侧！）。
   - **高度语义失配与无高程投影**：[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L351) 直接存储 `goal_.z = p.z = 0.0`，既不等于一楼支撑面（`world_z ≈ -0.392 m`），也不等于二楼平台支撑面（`world_z ≈ +0.088 m`）。当 A* 无引导时，[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L471-L476) 仍计算 `dz = goal.z - state.z` 计入终端代价，且 2.5D 地图无法基于 `z = 0.0` 区分上下楼层，进一步阻碍跨层楼梯引导。

---

## 五、诊断结论速查表

| 编号 | 现象 | 实测关键指标 | 核心根因文件与行号 |
|---|---|---|---|
| **1** | `/planning/markers` RViz 报红 `Status: Error` | `support_astar_advisory_unverified` 10/10 帧 `points.size()=0`；`unverified_candidate` 36.1% 帧 `points.size()=0` | `unverified_candidate_node.cpp:1264-1286`（空 `LINE_STRIP` 仍发 `ADD`） |
| **2** | 机械狗姿态奇怪 + 轨迹扭曲 + 门后打结折返 | 腿关节无缺失/越限（固定 `thigh=0.8, calf=-1.6, foot=0`）；`world` `z=0` 切腹且漂移 `+5.3 cm`；近墙 `warm_start=0` 达 `91.9%`、`ESCAPE_BACKTRACK` `100%` | `robot.py:168-174`; `unverified_candidate_node.cpp:84, 117, 842-945`; `spline_dial_mppi.cuh:89`; `safety_shield_node.cpp:232` |
| **3** | 机械臂高频乱晃 | 运动期 `arm_j1_span_rad` 达 `1.87~2.35 rad`；`arm_goal_weight=0.05`；`smoothness=0.15`；`noise[3..8]=0.18~0.20`；30% 对称多模态先验（`q1=±1.5/±2.0`） | `unverified_candidate_node.cpp:120`; `spline_dial_mppi.cu:255-305, 351, 519-543`; `safety_shield_node.cpp:202`（臂无加速度限幅） |
| **4** | 点二楼终点无路径、直撞楼梯侧墙 | `goal=(11.7067, 0.9834, 0.0)`；撞墙前 `astar_status=invalid_input (0 ms)`，撞墙后 `no_path (expanded=0)`，机器人卡在 `upper_platform_inner` 墙边 `raw_clearance=-0.012 m` | `unverified_candidate_node.cpp:351, 677-679, 763-798`; `projected_astar.hpp:121-128` |
