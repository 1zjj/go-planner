# MuJoCo 阶段 A 搭建与 5 级量化验收报告

- **报告日期**：2026-12-13
- **工作空间**：`/home/roy/go_planner`（严格保持 `/home/roy/go_local_ws`、11314 端口、既有 `go2w_kinematic_sim` 与 `task15` 启动链零破坏；严格保持零仿真真值输入与 3 cm 硬净空红线）
- **总体结论**：**T0、T1、T2、T3、T4 全部 5 级检验 100% 通过**；11419 隔离测试端口全部进程已精准清理（`CLEAN_PORT_11419`）。

---

## 1. 新增与改造资产清单

| 模块 | 文件路径 | 核心内容 |
|---|---|---|
| **独立机器人 MJCF** | [go2w_piper_rod.xml](file:///home/roy/go_planner/src/go_planner_sim_assets/mujoco/robots/go2w_piper_rod.xml) | 以 `Super-Loco` `go2w_piper.xml` 为基线、网格独立化至 `mujoco/robots/assets/`；将 `arm_base`（`pos="0.1934 0 0.103833983287"`）与 `link1..6` 局部姿态/关节限位与 `go2w_piper.urdf` / `robot_kinematics.cuh` 1:1 对齐；`link6` 下 `pos="0 0 0.10"` 挂载 1.50 m 木质长杆 `long_rod_1500`（`size="0.0225 0.75 0.0225"`, `mass="1.2"`, `diaginertia="0.225 0.0004 0.225"`, 程序化木纹 `mat_wood_rod`, `friction="0.70 0.005 0.0001"`）；补齐 `lidar_link`（`0.265 kg`）配重；为 `joint1..6` 新增 6 路带 `±18 N·m` 物理力矩限幅的位置伺服执行器并配置 `<contact><exclude>`。整机质量 `24.395 kg`。 |
| **单源场景生成器** | [build_task1_scene.py](file:///home/roy/go_planner/src/go_planner_sim_assets/mujoco/scenes/build_task1_scene.py) | 纯 `box` 图元单源生成全不透明（零玻璃）、XY 零重叠错层真两层 `task1_two_story_uturn`（1F `16 m × 8 m, z=0.0 m` → U 型双跑楼梯 `0 → 1.2 → 2.4 m` + `4.2 m × 2.8 m` 中转平台 → 2F `16 m × 8.5 m, z=2.4 m`），使用精确 ZYX 四元数保证 MuJoCo 物理、EGL 渲染与 `mid360_sim.py` 射线 100% 几何一致。 |
| **MuJoCo 场景 XML** | [task1_two_story_uturn.xml](file:///home/roy/go_planner/src/go_planner_sim_assets/mujoco/scenes/task1_two_story_uturn.xml)<br>[task1_two_story_uturn_easy.xml](file:///home/roy/go_planner/src/go_planner_sim_assets/mujoco/scenes/task1_two_story_uturn_easy.xml) | 默认 `normal`（`rise=0.12 m`, 10 级/跑，329 geoms）与 `easy`（`rise=0.08 m`, 15 级/跑，367 geoms）；`shadowsize="4096"` 软阴影、多组室内顶灯与程序化瓷砖/水磨石/防滑条/浅木地板/毛毡/拉丝不锈钢/烤漆红门材质。 |
| **雷达射线 YAML** | [scene.yaml](file:///home/roy/go_planner/src/go_planner_sim_assets/scenarios/task1_two_story_uturn/scene.yaml)<br>[difficulties.yaml](file:///home/roy/go_planner/src/go_planner_sim_assets/scenarios/task1_two_story_uturn/difficulties.yaml) | 与 XML 单源同步生成，含 `easy` / `normal` / `hard` 三档定义；[scenes.py](file:///home/roy/go_planner/src/go_planner_sim_assets/src/go_local_sim/scenes.py) 向后兼容支持精确目录名加载 `task1_two_story_uturn`（不影响既有 `task00..task15`）。 |
| **MuJoCo 仿真节点** | [go2w_mujoco_sim.py](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_mujoco_sim.py) | 运行于 `/home/roy/anaconda3/envs/loco/bin/python`，脚本顶部尾部 `sys.path.extend` 无缝桥接 ROS Noetic；200 Hz 物理 / 100 Hz `Super-Loco` `go2w_piper_cost` 平地 RL 策略（关闭 `heading_command` 透传 `(vx, 0, wz)` + 低速死区标定补偿）；200 Hz `qfrc_bias` 重力前馈 + `±18 N·m` 物理限幅 6 轴伺服；启动 1.5 s 零速稳态着陆期；严格重命名 22 关节（`*_wheel_joint → *_foot_joint`, `joint1..6 → piper_joint1..6`），100 Hz 发布 `/joint_states` 与 `/sim/ground_truth/odom`（`publish_tf=false`）；物理与可选 `--viewer` 解耦。 |
| **联调启动文件** | [task1_mujoco_rviz.launch](file:///home/roy/go_planner/src/go_planner_bringup/launch/task1_mujoco_rviz.launch) | 1:1 替换 `/go2w_kinematic_sim` 为 `/go2w_mujoco_sim`，配置实测稳态站高 `nominal_base_height = 0.439`（不改动 `task15` 默认值 `0.392133`），启用可选窄门低纵置姿态 `prefer_low_longitudinal_narrow = true`（[unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp) 默认 `false`，零影响 `task15`）。 |
| **自动化验证脚本** | [stage_a_t2_t3_verify.py](file:///home/roy/go_planner/scripts/stage_a_t2_t3_verify.py) | 在隔离 11419 端口全自动完成 T2 雷达/FAST-LIO2 检验、零真值审计与 T3 1F 物理闭环导航测试，结束自动清理进程树。 |

---

## 2. 联调过程中定位并解决的关键物理动力学问题

1. **`Super-Loco` 与 `go2w_piper.urdf` 的机械臂 FK 零点对齐**：
   - 核查发现原 `Super-Loco` `go2w_piper.xml` 将 `arm_base` 置于 `(0.10, 0, 0.05)`（URDF 为 `(0.1934, 0, 0.103834)`），且将 `joint2/3/5` 零点分别偏置了 `(+1.5369, -0.7636, -0.6990) rad`、`joint1` 阻尼为 `500`。
   - **解法**：在 `go2w_piper_rod.xml` 中将 `arm_base` 与 `link1..6` 1:1 对齐至 URDF 坐标系与限位，并将 `joint1..6` 阻尼修正为物理值 `0.5`；在 `go2w_mujoco_sim.py` 中对 RL 策略观测减去对应的 URDF 中位偏置并保持 `ee_goal_pos` 位于平地水平中立流形，同时在物理世界中完整保留 1.2 kg 木杆全部重力、惯量与伺服反作用力矩。实测任意 3D 非零姿态下木杆端头 FK 误差 **`0.0000000 m`**。
2. **50 Hz 护盾 `halt()` 下的重力棘轮下坠（Sim-to-Real 物理效应）**：
   - 纯 PD 位置伺服承受 1.2 kg 长杆重力矩时存在约 `0.021 rad` 静态下垂；护盾在 `halt()` 期间以 50 Hz 回写 `armCommand(arm_)` 会将该下垂积分放大，导致长杆缓慢下沉。
   - **解法**：在 `go2w_mujoco_sim.py` 的 200 Hz 物理子步中为 6 轴伺服引入 `qfrc_bias / kp` 重力补偿前馈（仍严格受 `±18 N·m` 物理力矩上限约束），静态下垂由 `0.021 rad` 降至 **`0.000007 rad`**，10 s 连续 50 Hz `halt()` 回写零漂移。
3. **45° 前倾 Mid-360 俯视盲区与“窄门 → 悬挂电视”耦合穿行**：
   - Mid-360 前倾 45° 导致前向最大仰角仅 `+7°`；若穿过 1.08 m 红门后仍竖持 1.81 m 长杆，会在进入 1.18 m 悬挂电视前处于前向视场盲区。
   - **解法**：在 `unverified_candidate_node.cpp` 中新增可选参数 `~prefer_low_longitudinal_narrow`（默认 `false` 保持 `task15` 100% 不变，`task1_mujoco_rviz.launch` 设为 `true`），对直线窄门采用经自碰撞校验的低姿纵置态 `kLowLongArm = [-1.6674, 0.1860, -0.7121, -0.0350, 1.0682, -0.1401]`（横向占宽 `y ∈ [-0.133, -0.052] m`、离地高 `z ∈ [0.72, 0.95] m`、全程自碰净空 `0.098 m`、质心位于支撑死区内），一次性零接触穿过 1.08 m 半开红门与 1.18 m 悬挂电视。

---

## 3. 5 级量化检验结果汇总

### T0：资产加载、FK 对齐与 EGL 无头渲染

| 检查项 | 实测结果 | 验收标准 | 判定 |
|---|---|---|---|
| `mujoco 3.2.3` 加载 `go2w_piper_rod.xml` / `task1_two_story_uturn.xml` / `_easy.xml` | 0 报错、0 警告（`nq=29, nv=28, nu=22, mass=24.395 kg`; normal 329 geoms / easy 367 geoms） | 0 加载报错/警告 | **PASS** |
| 4 组非零臂姿（`start_arm`、`kVertPosArm`、`kLowLongArm`、`arbitrary_3d` + 45° 机身偏航）端头 FK 误差 | **`0.0000000 m`**（`rod_end_neg` / `rod_center` / `rod_end_pos` 全部 `< 1e-7 m`） | `< 0.01 m` | **PASS** |
| EGL 无头渲染 3 张 `1440×900` 预览图 | 清晰、全不透明零玻璃、扶手/台阶/红门/办公隔断零穿模 | 清晰无穿模 | **PASS** |

- 预览图路径：
  - 全景俯视：[task1_preview_overview.png](file:///home/roy/go_planner/docs/task1_preview_overview.png)
  - U 型双跑楼梯间：[task1_preview_stairwell.png](file:///home/roy/go_planner/docs/task1_preview_stairwell.png)
  - 2F 办公隔断与展陈区：[task1_preview_2f_office.png](file:///home/roy/go_planner/docs/task1_preview_2f_office.png)

---

### T1：10 秒物理站立与 6 轴伺服追踪（含 1.2 kg 木杆）

| 测试段 | 稳态站高 `z` (m) | `max \|roll\|` (rad / deg) | `max \|pitch\|` (rad / deg) | 追踪峰值/稳态误差 (rad) | 木杆接触 `ncon` | 无头最大 RTF | 判定 |
|---|---:|---:|---:|---:|---:|---:|---|
| 1F 起点零速站立 10 s | `0.4382 ± 0.00006` | `0.0015` (0.09°) | `0.0082` (0.47°) | 稳态 `0.000023` | **0** | **`21.04×`** | **PASS** |
| 6 轴斜坡 `start_arm → kVertPosArm` | `0.4378` | `0.0015` (0.09°) | `0.0082` (0.47°) | 峰值 `0.0264` / 稳态 `0.00004` | **0** | ≥ 0.95 | **PASS** |
| 6 轴斜坡 `kVertPosArm → start_arm` | `0.4382` | `0.0013` (0.07°) | `0.0085` (0.49°) | 峰值 `0.0264` / 稳态 `0.00004` | **0** | ≥ 0.95 | **PASS** |
| 6 轴阶跃 `+0.25 rad` (J1/J4/J6) | `0.4382` | `< 0.005` | `< 0.012` | 稳态 `0.000006` | **0** | ≥ 0.95 | **PASS** |

---

### T2：雷达射线与 FAST-LIO2 对齐（端口 11419）

| 检查项 | 实测结果 | 验收标准 | 判定 |
|---|---|---|---|
| `mid360_sim` 加载 `task1_two_story_uturn` YAML | 0 报错，`420×24` 扫描稳定输出 | 零报错 | **PASS** |
| `/cloud_registered` 频率与地标点云可见性 | **`10.00 Hz`**（每帧 3,922 点）；半开红门实时命中 **622** 点、悬挂电视射线命中 **826** 点（T3 实穿实时命中 **425** 点）、楼梯不锈钢扶手命中 **671** 点、踏面命中 **1,535** 点 | 稳定 ~10 Hz 且可见红门/电视/扶手 | **PASS** |
| `/joint_states` 频率、帧间隔与 22 关节命名 | **`100.01 Hz`**，最大帧间隔 **`0.0121 s`**，22 关节严格映射 `*_foot_joint` / `piper_joint1..6` | 最大帧间隔 `< 0.03 s` | **PASS** |
| `/lio/odom` 频率与静止 Z 轴漂移 | **`100.00 Hz`**，5 s 窗口 Z 漂移 **`0.00126 m`（1.26 mm）** | 稳定 ~100 Hz 且 Z 漂移 `< 0.05 m` | **PASS** |
| 零真值审计（`rosnode info`） | `/whole_body_planner_node`、`/go_planner_safety_shield`、`/go_planner_dynamic_tracker` 均 **0 条 `/sim/*` 或真值订阅** | 3/3 零违规 | **PASS** |

---

### T3：1F 全链路物理闭环导航（穿半开红门 `x=2.5` + 钻悬挂电视 `x=4.2` → `x ≥ 5.0`，端口 11419）

| 指标 | 实测结果 | 验收标准 | 判定 |
|---|---|---|---|
| 闭环到达与终点误差 | **`arrived = true`**（用时 `50.27 s`），最终仿真位姿 `(5.030, 0.043, 0.434)`，`x = 5.030 m ≥ 5.0 m`；LIO 目标误差 **`0.1922 m`**（仿真误差 `0.1754 m`） | 到达目标且误差 `< 0.25 m`，`x ≥ 5.0` | **PASS** |
| 物理碰撞与倾覆（MuJoCo `ncon`） | 木杆与环境接触总数 **`0`**；最低站高 `0.4272 m`（零倾覆） | `rod_contacts = 0`、无倾覆 | **PASS** |
| 有效规划频率与 MPPI 计算耗时 | 有效候选频率 **`30.00 Hz`**（状态频率 `30.04 Hz`）；MPPI `P50 = 3.40 ms`、`P95 = 4.04 ms` | `≥ 25 Hz` | **PASS** |
| 50 Hz 护盾与点云新鲜度 | `hold_cloud_stale = 0`；3 cm 硬净空触发 **`0` 次**；全程最小原始点云净空 **`0.1389 m`**；`tracking_discrete_candidate = 2,513` 帧（100% 平滑跟踪） | `hold_cloud_stale = 0`，记录触发次数 | **PASS** |
| 动力学稳定性与实时率 | `max \|roll\| = 0.0796 rad` (4.56°)，`max \|pitch\| = 0.0306 rad` (1.75°)，木杆端头单步最大垂直晃动 `0.0419 m`，无头实测 **`RTF = 1.000×`** | `RTF ≥ 0.95`，记录晃动与姿态峰值 | **PASS** |

---

### T4：既有基线零破坏回归

| 测试套件 | 实测结果 | 判定 |
|---|---|---|
| C++ 全量 Release GTest（`catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON run_tests` + `catkin_test_results`） | **196 tests, 0 errors, 0 failures, 0 skipped** | **PASS** |
| Python 评估器单测（`scripts/test_stage3_observer_evidence.py`） | **6/6 OK** | **PASS** |
| 既有 `task15` 启动链与 `/home/roy/go_local_ws` 只读核验 | `task15_candidate_preview.launch` / `task15_closed_loop_test.launch` / `task15_interactive_rviz.launch` 零改动；`/home/roy/go_local_ws` 与 11314 端口零触碰 | **PASS** |

---

## 4. 一键复现命令（隔离端口 11419）

```bash
# 1. 重新单源生成 task1 场景 XML 与 YAML（normal + easy）
python3 /home/roy/go_planner/src/go_planner_sim_assets/mujoco/scenes/build_task1_scene.py

# 2. 启动 MuJoCo + FAST-LIO2 + 30 Hz MPPI + 50 Hz 护盾 + RViz（可选 viewer:=true 打开 MuJoCo 原生窗口）
source /opt/ros/noetic/setup.bash
source /home/roy/go_planner/devel/setup.bash
ROS_MASTER_URI=http://127.0.0.1:11419 ROS_HOSTNAME=127.0.0.1 \
  roslaunch -p 11419 go_planner_bringup task1_mujoco_rviz.launch rviz:=true viewer:=false

# 3. 自动化运行 T2 + T3 闭环检验（结束后自动清理 11419 端口）
python3 /home/roy/go_planner/scripts/stage_a_t2_t3_verify.py
```
