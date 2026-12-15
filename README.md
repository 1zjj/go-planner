# Go2W + Piper Local Planner

隔离开发工作空间，按 `Go2W_Piper_Local_Planner_Codex_Execution_Plan.docx` 的阶段门槛推进。源工作区 `/home/roy/go_local_ws` 仅作为只读资产来源；本仓既存未提交内容未清理或覆盖。

## 状态

- 当前阶段：Stage 2 组件测试通过但 CUDA 性能目标未通过；Stage 3 已接通采集时刻自体 mask、稀疏支撑投影与 A* 引导尝试，但仿真传感器驱动的 0.5 m / 1.0 m 目标均未生成候选，Stage 3 仍未验收。
- 硬件：RTX 4090 Laptop GPU（SM 8.9，16 GiB），Intel Core i9-14900HX，Ubuntu 20.04 / ROS Noetic。
- 当前限制：CUDA 11.8 已安装在 `/usr/local/cuda-11.8`，最小 SM 8.9 kernel 已成功编译运行；但未安装 `catkin_tools`，因此使用 `catkin_make`。GPU 是 Laptop SKU，不能将其性能当作桌面 4090 指标。
- 检查及门槛记录见 [`docs/verification_report.md`](docs/verification_report.md)。

## 工作空间布局

```text
src/
├── third_party/                 # 从 go_local_ws 只读复制，带原许可证
│   ├── FAST_LIO/
│   ├── livox_ros_driver/
│   └── go_local_description/
├── go_planner_msgs/
├── go_planner_common/
├── go_planner_sim_assets/        # isolated MID-360-style + FAST-LIO kinematic sim
├── go_planner_perception/        # CUDA circular occupancy + ESDF
├── go_planner_topology/          # 2.5D projected A* / terrain FSM
├── go_planner_mppi/              # GPU spline-sampled MPPI candidate generator
└── go_planner_runtime/           # sensor-to-unverified-candidate ROS integration
```

传感器目标为实机 Livox Mid-360S。仿真沿用源工作区 MID-360 风格解析射线模型与 mount 配置；这不是硬件级 Mid-360S 仿真。官方规格/下载链接及安装外参复核边界在验证报告中记录。

## 构建与测试

```bash
cd /home/roy/go_planner
source /opt/ros/noetic/setup.bash
export PATH=/usr/local/cuda-11.8/bin:$PATH
export CUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-11.8
catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON
catkin_make run_tests
catkin_test_results build/test_results
```

最近完整回归为 36 tests、0 errors/failures。合成全 observed map 上 0.5 m / 1.0 m 目标测试通过；传感器驱动的 ROS 预览中二者均仍未产生候选。自体采集时刻对齐后，起始探测从 35 个 unknown 改为 35 个 self-masked 点；前向未知仍拒绝。单帧约 199–203 / 40,000 个 5 cm XY 支撑 cell 有直接地面回波，A* 引导为空。MPPI full-call 最近 5 样本 median 5.53 ms、max 14.20 ms；ESDF full rebuild 5.80–8.16 ms，性能目标尚未通过。`task15_candidate_preview.launch` 只发布 `/planning/candidates/unverified`，绝不驱动 `/cmd_vel`；`go_planner_control`、动态追踪生产端和连续轨迹认证器仍缺失，未做闭环运动。详见 [`docs/verification_report.md`](docs/verification_report.md)。
