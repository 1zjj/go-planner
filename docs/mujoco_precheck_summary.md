# `/home/roy/go_planner` MuJoCo 物理动力学与上下楼适配前期检查总结

- **文档版本**：2026-12-13（基于 [mujoco_integration_audit.md](file:///home/roy/go_planner/docs/mujoco_integration_audit.md) 与补充实测验证；全程严格只读，未修改任何代码/配置，未触碰 `/home/roy/go_local_ws`）
- **核心目标**：为将 `/home/roy/go_planner` 从运动学仿真（`/go2w_kinematic_sim`）平滑切换至 MuJoCo 物理仿真（`go2w_mujoco_sim`）开展平地/窄门/上下楼全身动力学验证，提供可直接落地的接口契约、环境桥接方案、资产映射与动力学风险清单。

---

## 1. 替换接口契约清单（`go2w_mujoco_sim` ↔ `/go2w_kinematic_sim`）

### 1.1 精确替换边界（保持上游感知、规划与 50 Hz 护盾零改动）

`go2w_mujoco_sim` 只需一对一替换 [go2w_kinematic_sim.py](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_kinematic_sim.py)，不破坏零真值红线：

| 方向 | 话题名 | 消息类型 | 频率 | 坐标系 / 字段契约 |
|---|---|---|---:|---|
| **订阅（底盘指令）** | `/go2w/move_command`（由 `go2w_move_bridge` 从 `/cmd_vel` 经限幅与 `0.30 s` 看门狗转发） | `geometry_msgs/Twist` | 50 Hz | 机体系速度：`linear.x` (`[-0.30, +0.15~0.30] m/s`)、`linear.y`（规划已置 `0.0`）、`angular.z` (`[-0.40, +0.40] rad/s`)；超时 `0.30 s` 归零 |
| **订阅（机械臂指令）** | `/piper_trajectory_controller/command` | `trajectory_msgs/JointTrajectory` | 50 Hz | `joint_names = [piper_joint1..6]`，取 `points[-1].positions`（及可选 `velocities`，`time_from_start = 0.02 s`）作为 6 轴伺服目标 |
| **发布（全身关节实测）** | `/joint_states` | `sensor_msgs/JointState` | **100 Hz** | 完整 22 活动关节（16 腿轮 + 6 `piper_joint1..6`）实时 `position` / `velocity`，时间戳与物理步严格同步（规划端 `kJointFreshnessS = 0.05 s`，护盾 `0.08 s`） |
| **发布（方案 A：复用射线 LiDAR）** | `/sim/ground_truth/odom` | `nav_msgs/Odometry` | **100 Hz** | `frame_id = "world"`, `child_frame_id = "base"`，含 MuJoCo 物理真实 6D 位姿与世界系线速度 `twist.linear`、机体系角速度 `twist.angular`（仅喂给 `/mid360_style_sensor` 合成 `/livox/lidar` 与 `/livox/imu`） |
| **发布（方案 B：原生物理 IMU）** | `/livox/imu`（替代 `mid360_sim.py` 差分合成 IMU） | `sensor_msgs/Imu` | **100–200 Hz** | `frame_id = "base"`，由 MuJoCo `accelerometer` + `gyro` 传感器直接输出比力与角速度（需经低通滤波消除触梯脉冲后再喂给 FAST-LIO2） |
| **TF 边界** | 不发布 `/tf`（`publish_tf = false`） | — | — | `world → base` 继续严格由 `/fastlio_world_bridge` 发布；整机连杆 TF 由 `/go2w_piper_state_publisher` 消费 `/joint_states` 自动发布 |

> **仓内既有 C++ 预留桩（当前未接线）**：[mujoco_bridge_interface.hpp](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/mujoco_bridge_interface.hpp)（`MujocoBridgeInterface::step(Twist, dt)`）与 [rl_wbc_backend_stub.hpp](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/rl_wbc_backend_stub.hpp)（`/wbc/cmd`, `go_planner_msgs/WbcCommand`）。

### 1.2 22 活动关节精确命名与限位映射表（`Super-Loco MJCF` ↔ `go_planner URDF`）

核对 `/home/roy/Super-Loco/deploy/deploy_mujoco/robots/go2w_piper/go2w_piper.xml` 与 [go2w_piper.urdf](file:///home/roy/go_planner/src/third_party/go_local_description/models/go2w_piper.urdf)：

| 组别 | `Super-Loco` MJCF 关节名 | `go_planner` URDF / `/joint_states` 关节名 | 类型 | URDF 限位（rad） | 力矩上限（N·m） | 备注 |
|---|---|---|---|---|---:|---|
| 前左腿 | `FL_hip_joint` / `FL_thigh_joint` / `FL_calf_joint` | 同名 | revolute | `[-1.047, 1.047]` / `[-1.571, 3.491]` / `[-2.723, -0.838]` | `23.7 / 23.7 / 35.55` | 名称一致 |
| 前左轮 | **`FL_wheel_joint`** | **`FL_foot_joint`** | continuous | 无位置限位 | `23.7` | **必须重命名映射** |
| 前右腿+轮 | `FR_{hip,thigh,calf}_joint`, **`FR_wheel_joint`** | `FR_{hip,thigh,calf}_joint`, **`FR_foot_joint`** | rev / cont | 同 FL | `23.7 / 23.7 / 35.55 / 23.7` | **轮关节需重命名** |
| 后左腿+轮 | `RL_{hip,thigh,calf}_joint`, **`RL_wheel_joint`** | `RL_{hip,thigh,calf}_joint`, **`RL_foot_joint`** | rev / cont | thigh `[-0.524, 4.538]`，其余同 FL | `23.7 / 23.7 / 35.55 / 23.7` | **轮关节需重命名** |
| 后右腿+轮 | `RR_{hip,thigh,calf}_joint`, **`RR_wheel_joint`** | `RR_{hip,thigh,calf}_joint`, **`RR_foot_joint`** | rev / cont | thigh `[-0.524, 4.538]`，其余同 FL | `23.7 / 23.7 / 35.55 / 23.7` | **轮关节需重命名** |
| 机械臂 J1 | **`joint1`** | **`piper_joint1`** | revolute | `[-2.618, 2.168]` | `18.0` | **必须重命名映射** |
| 机械臂 J2 | **`joint2`** | **`piper_joint2`** | revolute | `[0.000, 3.140]` | `18.0` | **必须重命名映射** |
| 机械臂 J3 | **`joint3`** | **`piper_joint3`** | revolute | `[-2.967, 0.000]` | `18.0` | **必须重命名映射** |
| 机械臂 J4 | **`joint4`** | **`piper_joint4`** | revolute | `[-1.745, 1.745]` | `18.0` | **必须重命名映射** |
| 机械臂 J5 | **`joint5`** | **`piper_joint5`** | revolute | `[-1.220, 1.220]` | `18.0` | **必须重命名映射** |
| 机械臂 J6 | **`joint6`** | **`piper_joint6`** | revolute | `[-2.0944, 2.0944]` | `18.0` | **必须重命名映射** |

---

## 2. 本机环境、Python 桥接实测与模型/场景资产现状

### 2.1 `conda env loco` 与 ROS Noetic 桥接可行性（已实测验证！）

- **环境版本**：`/home/roy/anaconda3/envs/loco/bin/python`（**Python 3.8.20**），已装 **`mujoco 3.2.3`**、**`glfw 2.11.0`**、**`torch 2.0.1`**、**`numpy 1.22.0`**、**`yaml 6.0.3`**；`egl` / `glfw` / `osmesa` 全部 3 种渲染后端实测通过（驱动 NVIDIA 535.230.02）。系统 `/usr/bin/python3`（3.8.10）未装 `mujoco`，系统亦无 C++ `libmujoco.so`。
- **关键实测陷阱与已验证解法**：
  - ❌ **直接 `export PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages:/usr/lib/python3/dist-packages` 会失败**：因将系统 `dist-packages` 置于 conda `site-packages` 之前，触发系统 `_cffi_backend.so` 与 conda `libffi` 的 ABI 冲突（`undefined symbol: ffi_type_uint32, version LIBFFI_BASE_7.0`），导致 `import mujoco` 报错。
  - ✅ **脚本内尾部追加 `sys.path.extend(...)` 实测 100% 通过**：在 `loco` Python 入口脚本顶部执行：
    ```python
    import sys
    sys.path.extend([
        "/opt/ros/noetic/lib/python3/dist-packages",
        "/home/roy/go_planner/devel/lib/python3/dist-packages",
        "/usr/lib/python3/dist-packages",
    ])
    import mujoco, torch, rospy
    ```
    实测同进程无缝导入 `mujoco 3.2.3` + `torch 2.0.1` + `rospy` 及全部 ROS 消息，**无需修改系统 Python 或安装额外包**。

### 2.2 机器人 MJCF、`long_rod_1500` 载荷与机械臂伺服改造需求

1. **质量/惯量基线**：
   - `go_planner` URDF 总质量 `24.1116 kg`（含支架与 `0.265 kg` LiDAR，44 links 全具完整惯量）；
   - `Super-Loco` MJCF（`go2w_piper.xml`）总质量 `22.7764 kg`（`timestep = 0.005 s`, `cone="elliptic"`, `impratio="100"`, 16 腿轮 `motor` 执行器 + 50 传感器）。
2. **必须补充的 2 项 MJCF 改造**：
   - **挂载 `long_rod_1500` 物理刚体**：依据 [payloads.yaml:L6-L10](file:///home/roy/go_planner/src/third_party/go_local_description/config/payloads.yaml#L6-L10)，在末端 `link6` 下 `pos="0 0 0.10"` 处新增 `mass="1.2"`、`size="0.0225 0.75 0.0225"`（全尺寸 `0.045 × 1.50 × 0.045 m`）的刚体与碰撞盒（长杆主转动惯量 $I_{xx} = I_{zz} \approx \frac{1}{12} m L^2 = 0.225\text{ kg}\cdot\text{m}^2$），并按需补挂 `lidar_link`（`0.265 kg`）以对齐总质量与质心；
   - **机械臂由 `qpos` 直写改为物理伺服执行器**：`Super-Loco/deploy/deploy_mujoco/deploy_mujoco.py:L220` 当前直接覆写 `data.qpos[-6:] = arm_target_angles`（绕过物理反作用力矩）。必须在 MJCF `<actuator>` 中为 `joint1..6` 新增 6 路带力矩限幅（`±18 N·m`，匹配 URDF `effort="18.0"`）的 PD/位置伺服执行器（参考 `go2w_piper_config.py:L94-L95`：`Kp=400, Kd=20` 并按 `1.2 kg` 长杆惯量微调），使长杆摆动的惯性反作用力矩真实耦合到底盘动力学。

### 2.3 Task15 场景自动导出 MuJoCo XML 方案

Task15 所有几何由 [scene.yaml](file:///home/roy/go_planner/src/go_planner_sim_assets/scenarios/task15_multi_level_long_rod_transport/scene.yaml)、[difficulties.yaml](file:///home/roy/go_planner/src/go_planner_sim_assets/scenarios/task15_multi_level_long_rod_transport/difficulties.yaml) 与 [scenes.py](file:///home/roy/go_planner/src/go_planner_sim_assets/src/go_local_sim/scenes.py) 以统一长方体列表 `box(name, center, size, rpy)` 声明：
- **静态障碍**：`scene.obstacles`（含四周边墙、走廊墙、窄门 `gate_8/9`、低梁 `beam_10`、立柱、二楼悬吊物、楼梯两侧护栏 `ascent/descent_rail_*`）逐项转换为 `<geom name="..." type="box" pos="cx cy cz" size="sx/2 sy/2 sz/2" euler="r p y"/>`（MuJoCo `box` 尺寸为半边长！）；
- **多层地形与楼梯**：
  - 一楼地面 `<geom type="plane"/>`（`z = 0`）；
  - 二楼平台 `region: [1.0, 4.4] × [-0.8, 3.1], height = 0.48 m` → 单块实心 `<geom type="box" pos="2.7 1.15 0.24" size="1.7 1.95 0.24"/>`；
  - 上/下楼梯（`width = 1.45 m, 8 steps, tread = 0.35 m, rise = 0.06 m`）→ 8 级实心阶梯 `<geom type="box"/>`（每级 `z` 从 `0` 到 `(i+1)*0.06 m`，防腿轮卡入阶下悬空缝隙），设置合理接触摩擦（如 `friction="1.0 0.005 0.0001"`）。

---

## 3. 底层控制器边界与动力学接入风险清单

### 3.1 `Super-Loco` 现有 RL 策略适用边界
- **已有能力**：`/home/roy/Super-Loco/deploy/pre_train/go2w_piper_cost/`（`traced_actor.pt` + `traced_hist_encoder.pt`）在 MuJoCo `200 Hz` 物理 / `100 Hz` 策略下可驱动 16 腿轮 PD 力矩（`Kp=40, Kd=1, wheel Kd=0.5`）实现平地行走与末端协同跟踪。
- **关键局限（明确边界）**：
  1. **仅在平地训练**：`Super-Loco/legged_gym/envs/go2w_piper/go2w_piper_config.py:L55` 为 `mesh_type = 'plane'`，**未经过 `6 cm` 连续台阶/上下楼训练**，直接上梯极易轮缘绊阶、打滑或低头倾覆；
  2. **无 `1.2 kg` 偏心长杆训练分布**：长杆在竖杆/前伸态质心位于 `x_base = +0.35 ~ +0.59 m`，附加俯仰力矩达 `4.1 ~ 7.0 N·m` 及转向惯量 `0.225 kg·m²`，需在平地先验证站立/行进稳定性，再针对楼梯地形 + 载荷质量/质心随机化重新训练或微调策略；
  3. **观测与接口裁剪**：原策略观测向量包含 `ee_goal_pos`（`deploy_mujoco.py:L161`），接入 `go_planner` 时需固定为当前机械臂正运动学末端位置（避免与 MPPI 下发的 6 轴关节目标打架），并关闭 `heading_command` 直接透传 `/cmd_vel` 的 `(vx, 0, wz)`。

### 3.2 接入 MuJoCo 后的 4 大核心代码适配与动力学风险点

| 风险点 | 涉及代码位置与当前假设 | 物理仿真诱因与后果 | 建议适配方向 |
|---|---|---|---|
| **1. 固定 `nominal_base_height` 与物理蹲起波动冲突** | [safety_shield_node.cpp:L30, L190](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L30)；[unverified_candidate_node.cpp:L546, L796](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L546)；[elevation_stair_layer.cuh:L71](file:///home/roy/go_planner/src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh#L71) | 当前硬编码 `base_height = 0.392133 m` 反推地面高度与未来底盘 `z`。MuJoCo 受 `1.2 kg` 载荷压缩或爬梯抬腿时实测机身离地高常波动 `±3~6 cm`，会污染地面观测（超过 `±0.03 m` 融合窗）并诱发护盾误判底盘/杆端擦地。 | 在 MuJoCo 联调初期实测稳态站高并标定 `nominal_base_height` 参数；进阶可用腿部 FK 触地估算实时脚底高度替换固定常数。 |
| **2. `roll / pitch` 瞬态晃动经 1.5 m 长杆放大触发 3 cm 护盾误刹** | [safety_shield_node.cpp:L144-L145, L165-L168, L243-L253](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L144-L145)；[spline_dial_mppi.cu:L445-L448](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L445-L448) | 长杆端头距底盘中心 `1.0–1.3 m`，仅 `0.03 rad (1.7°)` 的物理爬梯/启停俯仰晃动即放大为 `3–4 cm` 端头位移，极易撞穿 3 cm 硬净空或触发护盾跟踪误差急停（`xy > 0.20 m`, `yaw > 0.35 rad`, `arm > 0.25 rad`）。 | 保持 `3 cm` 护盾红线不放松，同时降低 MuJoCo 联调阶段 `max_vx` / 提高 `soft_clearance_m` 软排斥安全垫，并对 `roll/pitch` 晃动幅度开展实测评估（充分发挥已合入的 `w_com_hinge` 与 `w_com_inertia` 稳重心作用）。 |
| **3. 轮足触梯冲击导致 IMU 尖峰与 FAST-LIO2 Z 轴漂移** | [mid360_sim.py:L110-L126](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/mid360_sim.py#L110-L126)；[go2w_kinematic_sim.py:L73-L77](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_kinematic_sim.py#L73-L77) | 轮子撞击 `6 cm` 台阶立面瞬间产生高幅值线加速度尖峰；若直接送入 FAST-LIO2 易引起 Z 轴跳变及 `TerrainFsm` 抖动。 | 分两阶段接入：**Phase 1** 先复用 `/sim/ground_truth/odom → mid360_sim.py` 验证底盘/臂/载荷动力学闭环；**Phase 2** 切换 MuJoCo 原生 IMU 时加二阶低通滤波（如 `30–50 Hz` 截止）并核对重力方向与外参。 |
| **4. 物理步长、ROS 实时时钟与关节跟踪延迟** | [safety_shield_node.cpp:L139-L141, L167-L168](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L139-L141)；[unverified_candidate_node.cpp:L164-L166](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L164-L166) | MuJoCo 若渲染或 RL 推理耗时导致仿真慢于 wall-clock，会拉大 `/joint_states`（`0.05/0.08 s`）与 `/cloud_registered`（`0.35 s`）时钟差；且真实 `18 N·m` 机械臂带 `1.2 kg` 长杆存在相位滞后，易触发 `hold_arm_tracking_error`（`0.25 rad`）。 | 优先采用无头或独立线程渲染保证 `1.0×` 实时率（或全链路开启 `/use_sim_time`）；依据实测长杆跟踪响应微调机械臂伺服增益与护盾 `0.80 rad/s` / `2.0 rad/s²` 限幅。 |
