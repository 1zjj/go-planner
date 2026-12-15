# `/home/roy/go_planner` 接入 MuJoCo 物理动力学与上下楼测试 只读调研审计报告

- **审计时间**：2026-12-13 02:47 CST
- **审计范围**：`/home/roy/go_planner` 现行稳定代码基线、`ROS_MASTER_URI=http://127.0.0.1:11419` 实时话题/TF 契约、本机 Python/C++/MuJoCo 环境及非 `go_local_ws` 关联工作空间（严格只读，未修改任何代码/配置，未重启后台进程，严禁且未触碰 `/home/roy/go_local_ws`）。

---

## 一、 当前稳定代码基线与仿真接口契约

### 1.1 仓库版本状态
- `/home/roy/go_planner` 当前**不是 Git 仓库**（`git status` / `git log` 返回 `fatal: 不是 git 仓库`），代码基线以本轮验证通过的 Release 编译产物为准（192/192 C++ GTest + 6/6 Python 单测通过，Stage 4/4.5/起步窄门修复回归全绿）。

### 1.2 核心节点 ROS 话题、消息类型与实测频率契约（基于 `11419` 端口实时 `rosnode info`）

| 节点名 | 订阅话题（类型） | 发布话题（类型） | 运行频率 |
|---|---|---|---:|
| `/go2w_kinematic_sim` | `/go2w/move_command` (`Twist`)<br>`/piper_trajectory_controller/command` (`JointTrajectory`) | `/sim/ground_truth/odom` (`Odometry`)<br>`/joint_states` (`JointState`)<br>`/tf`（`publish_tf=false` 时关闭） | **100 Hz**（`dt=0.01 s`） |
| `/go2w_move_bridge` | `/cmd_vel` (`Twist`) | `/go2w/move_command` (`Twist`) | **50 Hz**（含 `0.30 s` 看门狗与限幅） |
| `/mid360_style_sensor` | `/sim/ground_truth/odom` (`Odometry`)<br>`/sim/test_obstacle` (`Marker`) | `/livox/lidar` (`livox_ros_driver/CustomMsg`)<br>`/livox/imu` (`sensor_msgs/Imu`)<br>`/planning/dynamic_event_active` (`Bool`) | LiDAR **10 Hz**<br>IMU **100 Hz**（随真值 odom 合成） |
| `/fastlio_mapping` | `/livox/lidar` (`CustomMsg`)<br>`/livox/imu` (`Imu`) | `/fastlio/odometry` (`Odometry`)<br>`/fastlio/cloud_registered` (`PointCloud2`)<br>`/tf` | **10 Hz** |
| `/fastlio_world_bridge` | `/fastlio/odometry` (`Odometry`)<br>`/fastlio/cloud_registered` (`PointCloud2`)<br>`/livox/imu` (`Imu`) | `/lio/odom` (`Odometry`)<br>`/lio/lidar_pose` (`PoseStamped`)<br>`/cloud_registered` (`PointCloud2`)<br>`/planning/fastlio_ready` (`Bool`)<br>`/tf`（`world -> base`） | `/lio/odom` **100 Hz**<br>`/cloud_registered` **10 Hz** |
| `/go2w_piper_state_publisher` | `/joint_states` (`JointState`) | `/tf`, `/tf_static` | 随 `/joint_states` **100 Hz** |
| `/go_planner_dynamic_tracker` | `/cloud_registered`, `/lio/odom` | `/planning/dynamic_obstacles` (`DynamicObstacleArray`) | **10 Hz** |
| `/whole_body_planner_node` | `/cloud_registered`, `/lio/lidar_pose`, `/lio/odom`, `/joint_states`, `/planning/goal_3d`, `/planning/dynamic_obstacles`, `/planning/FORCE_REPLAN` | `/planning/candidates/clearance_checked` (`WholeBodyTraj`)<br>`/planning/candidates/unverified` (`WholeBodyTraj`)<br>`/planning/state` (`PlannerState`)<br>`/planning/markers` (`MarkerArray`) | MPPI **30 Hz**<br>全局 A* **7 Hz** |
| `/go_planner_safety_shield` | `/cloud_registered`, `/lio/odom`, `/joint_states`, `/planning/candidates/clearance_checked`, `/planning/goal_3d` | `/cmd_vel` (`Twist`)<br>`/piper_trajectory_controller/command` (`JointTrajectory`)<br>`/planning/FORCE_REPLAN` (`Bool`)<br>`/planning/control/shield_state` (`String`) | **50 Hz**（周期 `20.0 ms`） |

### 1.3 TF 树结构
- 动态 TF（`/tf`）：`world -> base`（由 `/fastlio_world_bridge` 发布），以及 `base -> {FL,FR,RL,RR}_{hip,thigh,calf,foot}`、`piper_base_link -> piper_link1..6`（由 `robot_state_publisher` 消费 `/joint_states` 发布）。
- 静态 TF（`/tf_static`）：`base -> imu / radar / Head_upper / livox_support_link -> livox_head_adapter_link -> lidar_link`、`base -> piper_bracket_link -> piper_base_link`、以及 4 条腿 `calflower / foot_motor`。

### 1.4 运动学仿真替换边界（MuJoCo 接入切口）
- 现行运动学执行链：[go2w_move_bridge.py:L16-L46](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_move_bridge.py#L16-L46) 订阅 `/cmd_vel` → 限幅与 `0.30 s` 看门狗后发 `/go2w/move_command`；[go2w_kinematic_sim.py:L56-L120](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_kinematic_sim.py#L56-L120) 订阅 `/go2w/move_command`（加速度积分推进 `x, y, yaw`，按地形表查询平滑拟合 `z, roll, pitch` 并做仅展示用腿部解析 IK）与 `/piper_trajectory_controller/command`（直接将 `msg.points[-1].positions` 写入 `self.arm`，无臂动力学），以 **100 Hz** 输出 `/sim/ground_truth/odom`（供 `mid360_sim.py` 合成 `/livox/imu` 和射线扫描 `/livox/lidar`）与 `/joint_states`（16 个腿轮关节 + 6 个 `piper_joint1..6`）。
- **精确替换边界**：只需用 `go2w_mujoco_sim` 节点**一对一替换 `/go2w_kinematic_sim`**（保持上游规划/护盾/FAST-LIO2 零改动、零真值红线不变）：
  - **输入**：订阅 `/go2w/move_command`（或直接 `/cmd_vel`）与 `/piper_trajectory_controller/command`（目标关节角/速度）；
  - **输出**：100 Hz 发布物理仿真状态到 `/joint_states`（全 22 关节实测值）与 `/sim/ground_truth/odom`（若继续复用 `mid360_sim.py` 的 Task15 射线 LiDAR）或直接由 MuJoCo IMU 传感器发布 `/livox/imu` + 射线/深度转换发布 `/livox/lidar`。
- 仓库内已预留的 C++ 接口桩（当前未接入运行）：
  - [mujoco_bridge_interface.hpp:L5-L10](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/mujoco_bridge_interface.hpp#L5-L10)（`MujocoBridgeInterface` 抽象基类）；
  - [rl_wbc_backend_stub.hpp:L6-L14](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/rl_wbc_backend_stub.hpp#L6-L14)（`RlWbcBackendStub`，向 `/wbc/cmd` 发布 `go_planner_msgs/WbcCommand`）。

---

## 二、 本机 MuJoCo 环境与机器人/场景资产核查

### 2.1 本机 Python / C++ MuJoCo 环境
- **系统 `/usr/bin/python3`（3.8.10，ROS Noetic 默认）**：**未安装 `mujoco`**。
- **Conda `loco` 环境（`/home/roy/anaconda3/envs/loco/bin/python`，Python 3.8.20）**：
  - **`mujoco 3.2.3`**（`/home/roy/anaconda3/envs/loco/lib/python3.8/site-packages/mujoco/__init__.py`）
  - **`glfw 2.11.0`**、**`torch 2.0.1`**、**`numpy 1.22.0`**、**`yaml 6.0.3`**
  - **全部 3 种渲染后端实测通过**：`MUJOCO_GL=egl`（OK）、`glfw`（OK）、`osmesa`（OK），系统存在 `libEGL_nvidia.so.0`（驱动 535.230.02）。
  - **缺口**：`loco` 环境中未装 `rospy` 与 `onnxruntime`；由于 `loco` 同为 **Python 3.8**，启动时将 `/opt/ros/noetic/lib/python3/dist-packages` 与 `/home/roy/go_planner/devel/lib/python3/dist-packages` 加入 `PYTHONPATH`（或用轻量子进程/UDP 桥接）即可直接与 ROS Noetic 通信。
- **C++ MuJoCo**：系统 `/usr/local`、`/opt`、ldconfig 中**未安装 C++ `libmujoco.so`**，建议直接使用 Python 3.8 (`loco`) 封装 MuJoCo 物理仿真节点。

### 2.2 机器人模型、质量/惯量与载荷资产盘点

| 资产 | 路径 | 结构与质量/惯量现状 |
|---|---|---|
| **Go2W + Piper URDF（`go_planner` 内）** | [go2w_piper.urdf](file:///home/roy/go_planner/src/third_party/go_local_description/models/go2w_piper.urdf) / [go2w_piper_gazebo.urdf](file:///home/roy/go_planner/src/third_party/go_local_description/models/go2w_piper_gazebo.urdf) | 44 links / 43 joints（18 revolute + 4 continuous 轮 + 21 fixed），**全链路具备完整质量与惯量**，总质量 **`24.1116 kg`**（底盘 `base = 6.921 kg`、单腿含轮 `3.150 kg × 4 = 12.600 kg`、Piper 臂+底座 `4.170 kg`、支架 `0.1536 kg`、LiDAR `0.265 kg`）。所有 Go2W `.dae/.stl`、支架 `.stl` 与 Piper `base_link/link1..6.STL` 均齐全。 |
| **1.5 m 长杆外参（`long_rod_1500`）** | [payloads.yaml:L6-L10](file:///home/roy/go_planner/src/third_party/go_local_description/config/payloads.yaml#L6-L10) | `mount_xyz: [0, 0, 0.10]`（相对 `piper_link6`），`size: [0.045, 1.5, 0.045] m`，**已配置 `mass_kg: 1.2`**；接入 MuJoCo 时需在 `piper_link6` 下新增刚体/几何与均匀长杆惯量（`Ixx = Izz ≈ 0.225 kg·m²`）。 |
| **已有 Go2W + Piper MJCF（本机 `Super-Loco`）** | `/home/roy/Super-Loco/deploy/deploy_mujoco/robots/go2w_piper/go2w_piper.xml` & `scene.xml` | 27 joints（16 腿轮 + 6 臂 `joint1..6` + freejoint）、16 腿轮 `motor` 执行器、50 传感器、`timestep = 0.005 s`（200 Hz）、总质量 **`22.7764 kg`**。**缺失项**：不含 `long_rod_1500` 物理刚体与 `lidar_link`，且臂关节名为 `joint1..6`（需映射到 `piper_joint1..6`），轮关节名为 `*_wheel_joint`（URDF 为 `*_foot_joint`）。 |
| **已有纯 Go2W MJCF（本机 `supermimic_ws`）** | `/home/roy/supermimic_ws/unitree_mujoco/unitree_robots/go2w/go2w.xml` | 21 joints，总质量 `19.1264 kg`（无 Piper 臂与长杆）。 |
| **Task15 场景与楼梯几何定义** | [scene.yaml](file:///home/roy/go_planner/src/go_planner_sim_assets/scenarios/task15_multi_level_long_rod_transport/scene.yaml)、[difficulties.yaml](file:///home/roy/go_planner/src/go_planner_sim_assets/scenarios/task15_multi_level_long_rod_transport/difficulties.yaml)、[scenes.py](file:///home/roy/go_planner/src/go_planner_sim_assets/src/go_local_sim/scenes.py)、[task15_normal.world](file:///home/roy/go_planner/src/go_planner_sim_assets/worlds/task15_normal.world) | 全部墙体、门、低梁、护栏、二楼平台（`region: [1.0,4.4]×[-0.8,3.1], height=0.48 m`）及上下楼梯（`width=1.45 m, 8 steps, tread=0.35 m, rise=0.06 m`）均由结构化 YAML 定义为标准长方体 `box(center, size, rpy)`，可**零失真自动导出为 MuJoCo `<geom type="box"/>` 场景 XML**。 |

---

## 三、 上下楼动力学控制与接入缺口评估

### 3.1 底层步态 / RL / WBC 控制器现状（关键缺口！）
- **`/home/roy/go_planner` 仓内**：**目前仅有运动学推进**（`go2w_kinematic_sim.py`），尚无 MuJoCo 物理步态/RL/WBC 控制器。
- **本机关联工作空间发现的既有 RL 策略**：
  1. **`/home/roy/Super-Loco`**（最接近需求！）：已有完整的 Go2W + Piper MuJoCo 部署脚本（`deploy_mujoco.py`）与预训练 TorchScript 策略（`traced_actor.pt` + `traced_hist_encoder.pt`，输入 `vx, vy, wz` + 末端目标，16 腿轮 PD 力矩控制 `Kp=40, Kd=1, wheel Kd=0.5`，100 Hz 策略 / 200 Hz 物理）。**但存在 3 处关键缺口**：
     - **仅在平地训练**：`Super-Loco/legged_gym/envs/go2w_piper/go2w_piper_config.py:L55` 明确配置 `mesh_type = 'plane'`，**未经过 6 cm 台阶/楼梯与 1.2 kg 长杆偏心载荷训练**；
     - **机械臂为运动学直写**：`deploy_mujoco.py:L220` 直接覆写 `data.qpos[-6:] = arm_target_angles`（未用位置伺服/力矩执行器），在挂载 1.2 kg、1.5 m 长杆（`I ≈ 0.225 kg·m²`）时会丢失机械臂反作用力矩与真实关节饱和动力学；
     - **控制指令接口**：原策略自带 `DLSIKController` 和随机末端采样器，接入 `go_planner` 时需改为直接跟踪 `/cmd_vel` 与 `/piper_trajectory_controller/command` 的 6 轴关节目标。
  2. **`/home/roy/supermimic_ws`**：有 `go2w_forward_backward` checkpoint（仅支持纯 Go2W 前后直行 `[-0.6, 0.6] m/s`，`vy=0, wz=0`，无转向、无 Piper、无楼梯）。

### 3.2 规划器/护盾对物理晃动容忍度与 MuJoCo 接入 5 大风险点

核查 [safety_shield_node.cpp](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp)、[spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu)、[terrain_fsm.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/terrain_fsm.hpp) 与 [elevation_stair_layer.cuh](file:///home/roy/go_planner/src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh)，接入 MuJoCo 物理仿真后最可能出现的 **5 个接口/动力学风险点**：

1. **【高风险】平地 RL 策略缺乏楼梯越障与 1.2 kg 偏心长杆抗扰能力**：`Super-Loco` 现有策略在 `mesh_type='plane'` 下训练，面对 Task15 的 `6 cm` 连续台阶（含 `1.2 kg`、质心前伸 `0.35–0.59 m` 的长杆倾覆力矩）极易打滑、绊梯或低头倾覆；需要补充楼梯/高程地形与载荷质量/质心随机化的 RL 策略微调（或引入轮足抬腿爬梯控制器）。
2. **【高风险】护盾固定 `nominal_base_height = 0.3921 m` 与物理蹲起/踏步高度波动冲突**：
   - `safety_shield_node.cpp:L30, L190` 用固定标称高度 `nominal_base_height = 0.392133 m` 将轨迹支撑高程 `next.hz` 还原为底盘中心 `z`；`unverified_candidate_node.cpp:L546` 也以 `odom.z - base_height_m` 估算脚底地面。
   - MuJoCo 中轮足爬梯或受 1.2 kg 载荷压缩时，底盘实测离地高度常有 `±3~6 cm` 波动，会直接导致 `rawPreviewClearance` 误判底盘/长杆擦地（触发 3 cm 硬停）及 `ElevationStairLayer` 地面高度噪声（`±0.03 m` 阈值，`elevation_stair_layer.cuh:L71`）。
3. **【高风险】底盘 `roll / pitch` 瞬态晃动经 1.5 m 长杆放大触发 3 cm 硬净空误刹**：
   - 1.5 m 长杆端头距底盘中心可达 `1.0–1.3 m`，物理爬梯/启停中仅 `0.03 rad (1.7°)` 的瞬态 `roll/pitch` 晃动就会在杆端放大为 **`3–4 cm` 端头位移**；
   - `safety_shield_node.cpp:L144-L145, L243-L253` 直接使用当前实测 `roll, pitch` 外推未来 `0.20 s` 碰撞球，`spline_dial_mppi.cu:L445-L447` 对地形边坡有 `0.45 rad` 与 `0.18 m` 硬拒绝，在楼梯踏步冲击瞬间易触发频繁 `raw_cloud_below_clearance_force_replan` 或护盾 `hold_trajectory_tracking_error`（位置 `> 0.20 m`、航向 `> 0.35 rad`、臂角 `> 0.25 rad`，`safety_shield_node.cpp:L165-L168`）。
4. **【中风险】真实 IMU 冲击噪声对 FAST-LIO2 与 `TerrainFsm` 的影响**：
   - 运动学仿真中 `mid360_sim.py` 用平滑速度差分合成无冲击 IMU；MuJoCo 轮/足触碰台阶立面瞬间会产生高幅值加速度尖峰，若直接喂给 FAST-LIO2 易引起 Z 轴漂移（此前 `go2w_kinematic_sim.py:L74-L76` 注释即记录了 IMU 尖峰拉偏 FAST-LIO Z 的问题），建议对 MuJoCo IMU 加合理低通滤波并校核外参坐标系一致性。
5. **【中风险】Python 环境与关节/时钟同步适配**：
   - `mujoco 3.2.3` 位于 `conda env loco`（缺 `rospy`），而 ROS Noetic 在系统 Python 3.8；同时 `Super-Loco` MJCF 的关节命名（`*_wheel_joint`, `joint1..6`）与 `go_planner` URDF（`*_foot_joint`, `piper_joint1..6`）不一致，且机械臂须由 `qpos` 直写改为物理 `position` 伺服执行器（带力矩上限）才能真实反映 1.2 kg 长杆动力学耦合。
