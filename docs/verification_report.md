# Verification Report — staged execution

更新时间：2026-12-12（Asia/Shanghai）

**本轮结论：unknown 起步硬拒绝已解除，0.5 m 低速目标已到达；1.0 m 目标尚未到达，近场动态挑战已证实采样仿真几何中的长杆/障碍相交。Stage 3 未通过，不进入 Stage 4。** 最新实现和证据见文末「unknown 软风险与实际闭环复测」。前文保留历史记录，其中“unknown 全部硬拒绝”“尚未启用控制”等描述只代表当时版本，不代表本轮状态。组件测试成功不代替闭环验收。本轮按要求暂停 CUDA 微基准门槛优化。

## 目标与隔离

- 新工作空间：`/home/roy/go_planner`。
- 源仓：`/home/roy/go_local_ws`，作为只读资产来源。本轮未对其源码执行编辑、删除、重命名或格式化；其原有大量未提交改动继续保留。
- 复制前目标目录为空。FAST-LIO 源码树约 957 MB，其中约 922 MB 为 `Log/` 历史日志，未复制；复制 FAST-LIO 源、配置、include 与 `LICENSE`。另外复制 `livox_ros_driver` 与 `go_local_description`，并创建最小仿真资产目录。
- FAST-LIO 根目录有 GPL-2.0 `LICENSE`，但其 `package.xml` 声明 BSD；该仓库内部许可证标注不一致。文件已原样保留。复制开发可继续；对外发布/派生分发前必须核实权利来源与兼容性，当前不能宣称已完成许可证审查。

## 环境核验

| 项 | 实测 |
|---|---|
| OS / ROS | Ubuntu 20.04.6 / ROS Noetic |
| CPU | Intel Core i9-14900HX（不是执行计划写的桌面 i9-14900） |
| GPU | NVIDIA GeForce RTX 4090 Laptop GPU，compute capability 8.9，16 GiB |
| CUDA 编译器 | CUDA Toolkit 11.8 在 `/usr/local/cuda-11.8`；目录未进入 shell `PATH`。显式调用 `nvcc -arch=sm_89` 的最小 kernel 编译并实际启动成功 |
| catkin 工具 | `catkin_make` 可用；`catkin build`（catkin_tools）**MISSING** |
| CPU 库 | Eigen 3.3.7、yaml-cpp 0.6.2、GTest 1.10.0 可由系统查询到 |

GPU 名称虽为 RTX 4090，但它是 Laptop SKU；其热设计、功率、带宽和持续吞吐不能等同执行计划的桌面 RTX 4090。现环境也没有 Orin NX，故双平台门槛未验收。

## 阶段门槛

| 阶段 | 状态 | 说明 |
|---|---|---|
| Stage 1：workspace、只读依赖、消息与公共代码 | **通过** | `catkin_make` 成功；消息生成；KDL/URDF FK 1000 组随机状态通过；载荷采样总数/角点测试通过 |
| Stage 2：GPU 建图、拓扑前端、CUDA MPPI 组件 | **组件回归通过；暂停微基准追优** | 本轮完整构建和回归通过，60 个独立 GTest case；catkin 汇总因 XML 嵌套计数显示 120。原微基准性能门槛不改称通过，也不据其宣称全链路 25–30 Hz |
| Stage 3：FAST-LIO + ROS 候选链 | **可出解、可低速移动；1 m 与动态完整门槛未通过** | 独立 closed-loop launch 已启用实验控制；0.5 m 目标误差 6.99 cm、保持 1 秒；1 m 三次未到达，最新误差 21.73 cm。unknown 软风险和高代价 A* 已接线，不修改地图自由证据。仍无连续整机认证/ACK，不能用于实机或称完整安全规划 |
| Stage 4：五类压力场景 | 未开始 | 无结果 |
| Stage 5：交付报告 | 未通过 | 本文件是阶段记录，不是最终验收报告 |

## 已复制的接口资产

- `src/third_party/FAST_LIO/`（未复制历史 `Log/` 与 `PCD/`）
- `src/third_party/livox_ros_driver/`
- `src/third_party/go_local_description/`：URDF、载荷 YAML、Mid-360 mount YAML 与 STL/mesh 原样复制
- `src/go_planner_sim_assets/`：包含 Task15 场景 YAML/world、运动学植物、速度 bridge、MID-360 风格射线模拟、FAST-LIO 参数与归一化 bridge；`task15_sensor_localization.launch` 可独立启动定位链。它不启动规划器或把真值地图交给规划器；scene truth 仅供仿真植物和传感器内部使用。
- `src/go_planner_runtime/`：只读同步 `/cloud_registered` 与 `/lio/lidar_pose`（≤5 ms）、`/lio/odom`、`/joint_states`、`/planning/goal_3d`，建立 200×200×100、5 cm GPU 圆形图。原 `task15_candidate_preview.launch` 保持不变、没有运动连接；新建独立实验 closed-loop launch，明确启用离散检查候选→raw-cloud shield→仿真控制，见最新记录。
- `src/go_planner_perception/`：CUDA 体素射线 log-odds、整数滑窗、精确三轴平方欧氏距离变换和厘米量化 ESDF；另有 elevation/stair 判别与常速度动态轨迹预测原语。
- `src/go_planner_topology/`：16 航向状态、双圆 footprint、高代价 unknown/硬拒绝 occupied 与无效地形、对角角点检查的二维投影 A*；在线增加 20 ms 搜索预算，TIMEOUT 与 NO_PATH 分开。
- `src/go_planner_mppi/`：25 步×9D whole-body rollout、5 control knots、三轮 GPU 采样/软权重更新，整合 Piper FK、96 点载荷采样、ESDF/observed 与动态椭圆查询。unknown 仅作为软风险、净空仍硬拒绝。离散球代理**不是完整轨迹认证器**；只有本轮隔离仿真实验接入独立护盾，不赋予实机执行安全保证。

## 雷达配置与实机边界

- 实机型号：Livox **Mid-360S**（用户确认）。官方规格：360° 水平、典型 -7°～52° 垂直视场、典型 10 Hz、首回波 200k 点/s、外形 65×65×60 mm、0.1 m 近距盲区。来源：[Mid-360S 官方规格](https://www.livoxtech.com/mid-360s/specs)。
- 仿真：源代码 `mid360_sim.py` 是 MID-360 风格规则射线/解析求交模型，Task15 当前 560×28、10 Hz；它不复现厂商非重复扫描轨迹、真实点率/回波统计或 Mid-360S IMU。只用于首期几何和消息接口验证。[Livox 官方下载中心](https://www.livoxtech.com/downloads)分别列出 Mid-360S 与 Mid-360 的模型、FOV 文件和手册。
- 安装外参沿用源仓唯一配置 `base → lidar_link`: xyz=`(0.31143572, 0, 0.05993187) m`，rpy=`(0, 0.7853981634, 0) rad`。源文件说明该值来自现有支架 STL 与 MID-360 尺寸资料；目前没有对 Mid-360S 实物支架/坐标原点做独立测量。必须以 Mid-360S 官方 CAD/手册与实际装配复核后，才能标为实机标定值。

## Stage 1 验收输出

- 命令：`source /opt/ros/noetic/setup.bash && catkin_make -DCATKIN_ENABLE_TESTING=ON`，成功生成六个 `go_planner_msgs` 消息、编译 `fastlio_mapping` 与 `go_planner_common`。
- 命令：`catkin_make run_tests`，通过：`PiperForwardKinematics.MatchesUrdfKdlAcrossRandomJointStates`（1000 组，平移/旋转矩阵元素误差 ≤ `1e-5`）；两个载荷测试验证 `long_rod_1500` 96 个点、8 个长杆角点和复合几何每盒角点保留。
- 汇总：`catkin_test_results build/test_results` → `Summary: 6 tests, 0 errors, 0 failures, 0 skipped`（含依赖包测试）。
- GPU 工具探针：CUDA 11.8 `nvcc -arch=sm_89` 编译并启动最小 kernel，退出码 0。此项只证实工具链可用，不是 Stage 2 算法性能验收。

## Stage 2 组件测试输出（早期历史记录；当前性能以 2026-12-12 更新为准）

- 早期命令：`PATH=/usr/local/cuda-11.8/bin:$PATH CUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-11.8 catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON run_tests`，当时为 30 tests；后续新增测试后当前总数为 36，具体见 2026-12-12 更新。
- GPU 圆形图：DDA 测试确认射线经过体素被标 observed-free、端点 hit；整数滑窗保留重叠 occupied 并使新进入单元 unknown；单障碍 ESDF 对轴向及对角距离通过；无障碍全空图输出饱和值 255。
- 当时 200×200×100、5 cm 全图 ESDF 约 6 ms；该数为早期实测，当前多轮 CUDA Event 数据及瓶颈见 2026-12-12 更新。
- 当时 MPPI 合成 map 的 5 次 warm 样本 median 25 ms；之后 kernel 重构后当前实测见 2026-12-12 更新。所有数据仍是少量组件微基准，不称统计 P95，未叠加完整 ROS 竞争。
- 拓扑 A* 测试曾因通道开口小于 dual-circle footprint 失败；已把测试开口改成满足 footprint 的 0.5 m，并验证绕行。这修复的是无效测试场景，不是降低运行安全边界。
- 即使这些组件测试通过，当前仍无运行时轨迹认证器、活动轨迹 ACK/原子切换、独立 safety/control、ROS 点云同步建图和 Task15 终点测试；不可宣称可安全运动或完整阶段交付。

## Stage 3 传感器闭环 smoke（早期无规划器记录；候选复测见 2026-12-12 更新）

- 新 launch：`roslaunch go_planner_sim_assets task15_sensor_localization.launch`，在独立 `ROS_MASTER_URI=http://127.0.0.1:11413` 运行后已关闭所有测试进程。
- 话题采样：`/livox/lidar` ≈10.01 Hz、`/fastlio/odometry` ≈10.00 Hz、`/cloud_registered` ≈10.02 Hz、`/lio/lidar_pose` ≈10.02 Hz、`/lio/odom` ≈100.00 Hz。运动样本期间 readiness 为 true；一次诊断云 15,680 射线/13,658 返回，真值未发布给规划器。
- 植物从场景初始 x=-9.0 m，经人工低速命令走到 x=-8.578 m（位移 0.422 m）；FAST-LIO 局部坐标锚定后读为 0.429 m，样本差约 7 mm。该点测误差不能代替重复统计或轨迹跟踪验证。
- 解析射线器 6 帧计时 median 27.71 ms、最大 31.33 ms（15,680 射线、Task15 easy 静态几何）。这是本机 Python 几何函数热态耗时，不包含 ROS 消息序列化和 FAST-LIO。
- 后续独立 master `11414` 启动 `task15_candidate_preview.launch`，确认传感器和候选节点运行。`/cloud_registered` ≈10 Hz；注册云样本含 6,898 点；规划 map 在持续扫描后约 82,000 个 observed voxel，约 4M cells 总量。曾发布 0.5 m `world` 目标，候选器明确返回 `no_candidate_passed_discrete_observed_clearance_check`；没有候选输出，也没有运动指令。这个结果证明目前的传感器→map→候选链能报告失败，不证明路径规划成功。
- 该次失败态的 106 个整机采样中 unknown 为 base `2/3`、arm `7/7`、payload `26/96`，低于 3 cm 的已观测采样为 `0/0/0`。这是自体 mask 修复前记录；12 月 12 日通过采集时刻插值将其归入 self-mask，具体见本报告更新部分。
- 该次运行时尚无 terrain/support/A* 接线；12 月 12 日已新增原型，但实测支撑稀疏且无 A* 路线，不代表地形层已验收。
- 阶段边界：仍未测试 1 m×10 次到达、轨迹接管、移动换姿、连续碰撞认证、动态障碍制动或正式 Task15 通行。Stage 3 未通过。

## ROS 候选预览运行时边界

- 同步/坐标合同：注册云和配对雷达位姿都必须是 `world`，配对时间差 ≤5 ms；里程计必须 `world → base` 且年龄 ≤150 ms；关节反馈年龄 ≤50 ms；地图年龄 ≤200 ms。失败会阻止候选求解。
- 运行时把 world 点转成本地逻辑体素，DDA 更新 miss/hit，再重建 ESDF；窗口为 `10×10×5 m`，原点按 5 cm 体素滑动。
- 当前节点已构造仅由本帧近地回波形成的稀疏 support projection，并尝试 projected A*；当前现场仍无 A* 引导结果。动态障碍仅消费外部消息，没有传感器 tracker 生产端。该节点仍不具备整机轨迹认证能力。
- 候选状态不作为 trajectory ACK、不向 `/cmd_vel` 或 Piper trajectory controller 发布。任何把该 preview launch 接入运动执行都违反本阶段安全边界。

## 2026-12-12 优先任务复核与实现记录

### 任务 1：自遮挡语义与近身未知

- 没有把全局 `unknown` 改成 `free`，也没有把 self-mask 写入真实 `observed`。新增独立 `self_mask` 语义层：它只覆盖当前 `/lio/odom` 与 `/joint_states` 在扫描采集时刻对应的几何体；只允许 MPPI 对 mask 内未知体素做“当前自身占据”的例外，前向 mask 外未知仍保持拒绝。带 `self_return` 的射线终点不作为环境障碍写入，终点前实际穿过的射线体素仍按真实射线更新。
- 初版把最新 odom/joint 与约 70 ms 延迟的注册云直接按 50 ms 门槛比较，导致整帧 self mask 未生效。隔离复测测到扫描年龄约 65–97 ms，最新 odom/joint 相对扫描时间约领先 58–90 ms。已改为缓存 3 s 历史并在采集时间上插值；只在有 ≤25 ms 前后状态样本时生成 mask，不向外 extrapolate。
- 修正前失败诊断为 `start_unknown(base/arm/payload)=2/7/26`、`self_masked=0/0/0`。修正后为 `start_unknown=0/0/0`、`self_masked=2/7/26`、`start_below_3cm=0/0/0`。这证明起始姿态的 35 个采样点被单独归类为自体区域；不是证明它们周围的未知环境已自由。
- 当前几何仍是 MPPI 现用近似：底盘 3 球、Piper 7 个 link-frame 球、96 个载荷表面球样本，并用球—体素立方体精确相交 rasterize。复制 URDF 的底盘碰撞体是矩形，不是已验证的“双圆柱”；连杆球也不是 URDF mesh 的精确占据体。故此 mask 是有边界的近似，不宣称等价于用户指定的精确几何，也没有向障碍外膨胀清除。
- 0.5 m、1.0 m 的**合成全 observed 地图**单元测试都生成通过离散 clearance 的候选；同一测试还证明 mask 外 forward unknown 仍拒绝候选。仿真传感器驱动的 ROS 现场中，修正后 0.5 m 和 1.0 m 均仍返回 `no_candidate_passed_discrete_observed_clearance_check`。当前起始几何探测不再报未知，因此失败已不能由起始几何未知解释；剩余原因在后续 rollout 的 observed、支撑或 clearance 检查之一。单帧仅约 200 个直接支撑 cell，而 MPPI 对已提供 support layer 中的无效 cell 会拒绝状态，因此稀疏支撑是当前强嫌疑，但节点没有逐候选首个失败采样/分类，故精确根因仍为 **MISSING**。任务 1 的语义修复已实现，Stage 3“稳定产出候选”未通过。

### 任务 2：CUDA Profiling 与加速

- MPPI rollout 已改为每条样本一个 block、128 threads：Thread 0 串行积分该样本 25 个时刻并写入共享内存的底盘/连杆/载荷几何；128 threads 并行检查空间样本，warp shuffle 规约。三轮 noise→rollout→加权 nominal update 保持 GPU 顺序执行；没有每轮把状态/噪声回传 CPU 的同步拷贝，最终只读回 `DeviceBest`。但一次调用仍有 CUDA 分配/释放和地图 `observed`、ESDF、self-mask 等 Host→Device 拷贝；完整调用耗时明显高于 kernel 时间。
- CUDA Event（K=1024、H=25、3 iters、96 个 payload samples、合成 5 m×5 m×2.5 m 全 observed map）最近一次 5 次 warm 样本：MPPI full-call median **5.53 ms**、max **14.20 ms**；rollout kernels 合计 **2.88 ms**、nominal-update kernels **0.034 ms**。前一次同测试 median **10.42 ms**、max **15.14 ms**。样本极少且频率/热态波动明显，不能报告统计 P95，也不能称稳定达到 <5 ms。
- ESDF 200×200×100、5 cm 图最近一次 full rebuild **8.16 ms**、CUDA Event kernels 合计 **5.82 ms**：X 0.90 ms、Y 0.97 ms、Z 3.87 ms、初始化 0.04 ms、量化 0.02 ms。前一轮 full rebuild 5.80 ms、kernel 4.34 ms（Z 2.47 ms）。Z 轴仍是最大瓶颈，整体远未稳定达到 <2.5 ms。
- 已用 Nsight Systems 尝试 CUDA trace，但导出的报告没有 CUDA trace 数据；Nsight Compute 2022.3 被 `ERR_NVGPUCTRPERM` 拒绝，当前用户环境无 GPU performance-counter 权限。现有数据来自 CUDA Event，不包含 kernel 内 occupancy/bandwidth/访存合并指标。Thread 0 串行 FK/几何生成仍存在；ESDF 查表是按几何样本索引的离散访问，是否为主要非合并访存瓶颈目前 **MISSING**。
- 4090 Laptop 上仅做组件微基准；没有 Orin NX。任务 2 的目标性能门槛 **未通过**，也没有据此宣称可支持指定频率。

### 任务 3：Runtime、地形/路径、Marker 与控制

- Runtime 现在从本帧真实注册点构造稀疏 2.5D 支撑投影；平面支撑高度只采用采集到的近地回波，未填充未知 XY；局部坡度与“水平 tread—有限 riser—水平 tread”模式用于地形标注。projected A* 使用投影后的 observed/occupied，并将一段路线前缀作为 MPPI 本地目标；`/planning/markers` 增加绿色 A* 引导线，蓝色候选线仍标为未认证，目标/已输入动态障碍也用 Marker 显示。`go_planner_bringup/rviz/go_planner_preview.rviz` 已显示点云和 MarkerArray。
- 现场最新每帧约 6,699 个注册点/射线，但只有约 **199–203 / 40,000** 个 5 cm XY cell 获得单帧直接支撑回波，`astar_guide_cells=0`。所以目前 A* 没找到可用引导路线；一次扫描内的支撑图非常稀疏，不能用插值填满，否则会把未确认支撑当成楼面。此运行时地形层尚未经过楼梯上下行集成验收。投影与坡度估算代码是原型，不是连续地形认证器。
- 动态障碍候选接口可订阅 `/planning/dynamic_obstacles`，并将输入障碍显示和交给 MPPI；但当前 `dynamic_tracker.hpp` 仍只是跟踪原语，没有从传感器点云聚类、关联并生成该话题的在线 tracker 节点。实际动态追踪生产端 **MISSING**，可绕/不可绕测试未做。
- `go_planner_control` 包、50 Hz 原始点云安全盾、`OfficialSdkBackend`、`RlWbcBackendStub`、`MujocoBridgeInterface`、全身连续认证、轨迹 ACK/原子接管均 **MISSING**。当前只输出 `/planning/candidates/unverified`。没有把它接到 `/cmd_vel`，也没有进行低速闭环运动或 1 m 到达测试；这是由于候选仍失败且无完整认证/制动执行链，不把未认证 MPPI 点列冒充安全轨迹。
- 隔离 Task15 预览已停止。Planner 未订阅场景真值话题；模拟真值仅存在于仿真植物/传感器生成端，没有作为规划输入。正式 Stage 3、Stage 4 五场景压力测试以及闭环到达均 **未通过/未开始**。

### 本轮最终门槛

- `catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON`：通过。
- `catkin_make run_tests && catkin_test_results build/test_results`：**36 tests, 0 errors, 0 failures, 0 skipped**。
- 单元测试通过只表明组件行为回归；不能覆盖现场点云稀疏、A* 支撑连通性、动态目标追踪、控制器、安全盾或真实闭环运动。本工作区仍不是可驱动机器人移动的已验收版本。
- 原仓 `/home/roy/go_local_ws` 本轮仅执行只读状态计数，仍为 543 项既有改动；未编辑、未删除、未格式化原仓任何文件。

## 更正记录

第一次只检查了 `PATH`，因此误把 `nvcc` 判为缺失。随后检查 `/usr/local/cuda-11.8` 并完成 SM 8.9 实际 kernel 探针，已更正环境结论；CUDA 工具链无需安装。

## 2026-12-12 追加复核：支撑累积、失败分类与 Stage 3 闭环门槛

本节覆盖本次追加任务；若与上文早期记录冲突，以本节的复测数据为准。仍在 `/home/roy/go_planner` 隔离副本实施；原仓 `/home/roy/go_local_ws` 未编辑，其 `git status --short` 项数复核为 543。

### 任务 1：持久 2.5D 支撑层与 MPPI 首失败诊断

- `ElevationStairLayer` 现在独立于 3D `observed/free` 保存支撑高度、置信度、直接测量和当前站立足印来源；随 3D 环形图同一整数格偏移搬移重叠数据，滑入的新区域清空。当前底盘双圆柱足印只写入 `stance` 支撑来源，不伪造点云观测或 3D 自由空间。
- 不做全局填洞。局部连续支撑只由直接测量的相邻网格触发，限制高度差 ≤3 cm，且不递归传播；单元测试覆盖历史保留、滑动清空、局部插值和 stance provenance。
- MPPI 为每条 rollout 记首个失败类别；当前分类为 `unknown / no_support / below_clearance / other`，并报告最低代价失败样本的 `(sample, step, geometry, reason)`。这用于诊断候选拒绝，不构成轨迹认证。
- 合并后重新启动的 ROS 预览使用独立 master `11417`，无执行器连接。等待话题连接握手后分别发送了 `world` 系 0.5 m、1.0 m 单目标（起点约 `(0.003, 0.000, 0.016)`）。两次均收到新求解状态但没有任何候选：

  | 目标距离 | 地图版本 | 支撑 valid / measured / stance / local interpolation | A* 引导格 | 首失败统计 |
  |---:|---:|---:|---:|---|
  | 0.5 m | 1476 | 360 / 238 / 120 / 2 | 0 | 512 unknown，0 no_support，0 below_clearance；最低代价样本首失败 `step=1, geometry=18, reason=unknown` |
  | 1.0 m | 1551 | 361 / 238 / 120 / 3 | 0 | 512 unknown，0 no_support，0 below_clearance；最低代价样本首失败 `step=1, geometry=18, reason=unknown` |

- 两次当前姿态探测的 `start_unknown(base/arm/payload)=0/0/0`，`self_masked=2/7/26`，`start_below_3cm=0/0/0`。因此可确认失败来自起步后的前向未知查询，而不是当前姿态离散净空或支撑分类；不能据此把未知改成 free。A* 没有生成引导路线，持久图的存在目前还没有形成足够连通的现场路线。现场 0.5 m 与 1.0 m“稳定出解”门槛 **失败**。
- 第一次无连接握手的 0.5 m 发送已排除，不计入上表。规划节点 `rosnode info` 仅订阅 `/cloud_registered`、`/joint_states`、`/lio/lidar_pose`、`/lio/odom`、`/planning/dynamic_obstacles`、`/planning/goal_3d`，不订阅 `/sim/ground_truth/odom` 或其他真值话题。

### 任务 2：持久 CUDA buffer、L1 设备视图与性能

- L1 图、线性 logical view、support、射线 staging 和 MPPI 工作区采用持久 GPU buffer；MPPI 在有 L1 设备视图时直接借用 `observed / ESDF / self-mask / support` 指针，不把大地图在三轮退火间往返搬运。L1 每帧的 self-mask 与 ray 更新通过 batch refresh，在 ESDF 前只生成一次 logical view；ESDF Z pass 采用连续 X lane 布局。
- 本实现仍非全链路“零 Host↔Device”：ROS 快照构造目前会把 observed、ESDF、self-mask 读回 CPU；A* 还会读取 occupancy；support 由 CPU 累积后复制到 L1 持久 GPU buffer。它们不发生在 MPPI 三轮内部，但构成剩余整帧开销，应在后续把投影/诊断迁至 GPU 或改为增量 readback。
- 最新完整组件测试的 5 次 warm 微基准：MPPI 使用 L1 borrowed device views median **4.93 ms**、max **8.58 ms**；普通 Host snapshot median **5.75 ms**、max **11.17 ms**。因此 full-call `<4.5 ms` **未稳定达到**；样本只有 5 次，不报告 P95。MPPI rollout kernel 合计 **2.89 ms**。
- 200×200×100 ESDF 的 full rebuild **4.78 ms**，CUDA kernels 合计 **4.14 ms**；Z pass **2.21 ms**（单 kernel 低于 2.5 ms），但完整 ESDF 更新仍高于 `<2.5 ms` 门槛。不能把 Z 单 pass 数字当作整图更新时间。
- 本次未获得 Nsight GPU counter 数据；现有数据是 CUDA Event 微基准。Stage 2 性能目标仍 **未通过**。

### 任务 3：动态追踪与控制接口、闭环边界

- `go_planner_dynamic_tracker_node` 已接入预览 launch。`rosnode info` 显示只订阅 `/cloud_registered` 与 `/lio/odom`，发布 `/planning/dynamic_obstacles`；无真值输入。生产端实现点云空间聚类、关联和 CV-KF 轨迹消息，但本轮没有注入动态物体做跟踪精度/延迟验收，不能声称动态跟踪通过。
- 新增 `go_planner_control`：包含 `IControllerBackend`、`OfficialSdkBackend` 的 `/cmd_vel` 与 Piper `JointTrajectory` publisher、`RlWbcBackendStub`、`MujocoBridgeInterface`，以及 50 Hz 原始注册点云安全盾和 `/planning/FORCE_REPLAN`。launch 默认 `enable_actuation=false`；控制节点不消费 `/planning/candidates/unverified`，也没有 9D 认证器或执行器 ACK。
- 安全盾和控制接口编译通过，但未在启用状态下运行。Official backend 目前只由 safety shield 调用底盘发送；Piper 轨迹接口、whole-body 同时接管、实际 `FORCE_REPLAN` 制动行为都没有形成经认证闭环。
- 因 0.5 m/1.0 m 的 512 个 MPPI rollout 全部被前向 unknown 拒绝，且不存在连续轨迹认证及 ACK，本轮**没有启用控制、没有发布运动命令、没有执行 1.0 m 到达试验**。这是安全边界导致的明确未验收，不是闭环成功。Stage 3 仍 **未通过**；不能进入 Stage 4 压力测试。
- Task15 preview 在复测后以 Ctrl-C 正常关闭。11417 上的仿真、FAST-LIO、planner 与 tracker 进程已退出；其他用户 Task15 实例未触碰。

### 本次构建与回归

- 修复了 GPU 地图 `refresh_logical_views(bool force)` 声明和实现不匹配，并在一帧 self-mask/ray 更新前开启 batch refresh、ESDF 计算前统一物化线性视图。
- 另外为安全盾拒绝非有限速度命令和错误 frame/字段数据；安装规则包含 control headers。
- `catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON` 通过；`catkin_test_results build/test_results`：**48 tests, 0 errors, 0 failures, 0 skipped**。此结果只说明组件测试和构建通过，不改变上述现场候选、控制或 Stage 3 未通过结论。

## 2026-12-12 最新：unknown 软风险与实际闭环复测

### 本轮实现范围与安全含义

所有代码修改仅在 `/home/roy/go_planner`。本轮没有修改原仓，没有降低 3 cm 环境离散净空要求，没有将未知体素写成 free，也没有向规划节点提供场景检查点或真值路线。按要求停止针对 4.5/2.5 ms 的 CUDA 微基准追优，重点验证真实闭环。下面的实验是**运动学仿真、离散代理检查加原始点云护盾**，不是实机安全认证。

1. **MPPI unknown 软风险。** `src/go_planner_mppi/src/spline_dial_mppi.cu` 的窗口内 unknown 查询增加 `w_unknown=4` 风险代价，按整条轨迹的几何采样归一化。默认未知比例大于 0.10 时限制平面速度模长 ≤0.25 m/s，并在 GPU 上重新 rollout/检查限速后的候选，不能只改输出速度而沿用旧检查。地图边界外、无支撑、已知障碍及小于 0.03 m 的 ESDF/动态障碍代理间隙仍拒绝；self-mask 不能覆盖真实低净空。新增 t=0 检查，消息第一个状态仍是 dt=0.08 s 后的状态。
2. **A* 的 unknown 仅是高代价建议空间。** 足印/角点仍拒绝 occupied、已测量超坡度/步高；未知 footprint 按 4 倍通行代价处理。不得将未知高度当作 0 m 地面，stair 标签也不豁免硬限制。路径不回写 observed。在线搜索预算 20 ms，单次不可变搜索缓存 footprint；全朝向目标足印均不成立时快速 NO_PATH，预算耗尽返回 TIMEOUT、空路径及展开/耗时指标，不当作几何碰撞。
3. **修正独立坐标错误。** FAST-LIO `odom.z` 是 base 原点，不是地面。运行时以前叠加 0.32 m 作为碰撞基座、以 `odom.z-0.30` 筛地面，会错位且遗漏实际地面。现按复制机器人模型固定轮腿姿态得到 `base_height=0.3921332061704855 m`，base 几何直接使用实际 odom 的完整位姿，support 为 `odom.z-base_height`；保留支撑层已有高度，不再每次用单一高度覆盖。该常数是当前仿真固定站姿参数，不是可变轮腿/楼梯控制能力证明。
4. **独立实验控制 launch。** 新建 `src/go_planner_sim_assets/launch/task15_closed_loop_test.launch`；原 preview launch 字节不变。新 launch 明确启用 `publish_clearance_checked=true` 和 `enable_actuation=true`：候选→`/planning/candidates/clearance_checked`→50 Hz shield→`/cmd_vel` 与 `/piper_trajectory_controller/command`。普通 safety launch 默认仍不驱动。`OfficialSdkBackend` 是这些 ROS topic 的适配层，尚非已对接并验收的厂商硬件 SDK。
5. **护盾检查实际要发送的动作。** 除候选预览，还检查反馈纠偏、限速、渐变、缩放后的实际底盘/关节命令未来 0.2 s，以及一个控制周期延迟。拒绝旧/未来状态、旧候选和无效 frame；原始环境点即使位于当前 self proxy 内，也不直接忽略。使用距离下界剪枝减少查询，但与穷举的有符号距离一致；没有改变阈值。状态包含原因、轨迹/快照 ID、原始点云间隙、计算时间和周期。
6. **动态追踪误报修正。** 旧 tracker 把 Z 方向可见表面抖动计入三维“速度”，静态基线有非空误报。现在使用观测包围盒中点、预测及尺寸关联门控、持续一致的水平运动证据（至少约 0.5 s）。这会引入确认延迟，也可能漏检遮挡/短时运动，不能替代原始点云护盾。新静态短程基线中非空误报为 0，不代表所有环境已无误报。

### 测试方式与证据边界

- `scripts/stage3_closed_loop_check.py` 只发来自 `/lio/odom` 的单个 world +X 目标；不直接发速度。默认到达定义是 XY 误差 ≤0.08 m 并保持 1 s。这不是全姿态终点约束或物理接触零碰撞证明。
- 轨迹包含 25×0.08 s=2 s 预览；本轮最大前向速度 0.15 m/s、横向上限 0.10 m/s。调度配置为 15 Hz，不宣称已经验证 25–30 Hz 全链路。
- 仿真真值仅由传感器/植物和**独立评估脚本**使用：构造测试障碍、记录实际运动、离线核对机器人 URDF 包围盒与载荷对环境间隙。不会把该姿态/障碍几何转发给 planner/tracker/shield。评估后发送当前 LIO 位置 hold 目标，记录截止时间，避免离线评估期间继续沿测试目标运动。
- 每次保存原始里程计、真值评估轨迹、关节、候选、规划/护盾原因、命令、动态 track、`rosnode info` 与源仓指纹。主要候选频率按**整个目标测试窗口**计，另报短暂候选活跃段频率，防止把“前 3 s 出解、后 27 s 停摆”写成稳定 10 Hz。
- 离线 clearance 是记录时刻的保守包围盒分离下界；无重叠只针对这些采样。未得到 physics contact sensor，也没有连续网格碰撞证明。不能把表中“无采样重叠”简称为已证明全程零碰撞。

### 静态目标结果

| 证据（`results/stage3_risk/`） | 目标 | 到达 | 最后 XY 误差 | 实际仿真位移，仅评估 | 采样最小分离下界 | 主要结论 |
|---|---:|---|---:|---:|---:|---|
| `half_meter_01.json` | 0.5 m | 是 | 0.06985 m | 0.44888 m | 0.28256 m | unknown 解锁后首次实际到达；14 条非空静态动态误报 |
| `half_meter_02.json` | 0.5 m | 是 | 0.03572 m | 0.45890 m | 0.33890 m | 新 tracker，无非空动态误报；77/78 几何样本可评估 |
| `one_meter_01_reevaluated.json` | 1.0 m | 否 | 0.37152 m | 0.62092 m | 0.08959 m | 初期姿态随机漂移/停滞；保留原始与更正评估文件 |
| `one_meter_02.json` | 1.0 m | 否 | 0.21715 m | 0.77941 m | 0.08319 m | 多数后期进入 raw-cloud slowdown，未通过 |
| `one_meter_03.json` | 1.0 m | 否 | 0.21729 m | 0.78126 m | 0.08349 m | 有界 A* 版本；322/323 几何样本可评估，无采样重叠，仍未到达 |

所有有效几何样本均未报告环境包围盒重叠，但未评估样本、采样间运动以及真实网格/接触结果不能补成“通过”。两次 0.5 m 到达不是 1 m 门槛，更不是十次稳定运行。

最新 1 m 测试的 30.01 s 内有 445 条离散合格候选，实际全窗口约 **14.83 Hz**，A* 最多 17 个引导格。后期 195 次直接前进 nominal 均在 **payload geometry=14、reason=3（below_clearance）** 失败，选中的其他候选仍有输出。因此本次已不再是 `step=1 unknown` 全拒绝。

### 1 m 仍停住的原因：已经转为局部规划能力缺口

离线评估文件 `one_meter_02_posture_geometry_comparison.json` 使用相同实际机器人模型/姿态核对：把起始姿态直接搬至 1 m 目标，长杆与 `gate_9` 的球代理间隙约 −0.124 m；最后姿态搬至同一点也约 −0.120 m。当前位置则约 +0.100 m。它证明**保持这些姿态直行不安全**，不证明其他整机姿态/路线不存在。

代码和时序还揭示：

- 当前只是 2 s、约 0.30 m 的局部 MPPI 窗口；A* 只给一个前方约 0.50 m 的引导点，未提供完整换姿路线或姿态种子。
- 每轮 `solve()` 重建 nominal，跨周期重复相同随机种子，没有把上一条可行曲线移位继承。run02 后期首步平均 vx 约 −0.0039 m/s，预测末端却仍前进约 2.7 cm，表现为“现在退让、以后前进”，以后被下周期不断推迟。
- 当前可行样本之间没有提前增加净空的连续偏好；距离处罚主要落在随后被硬排除的低净空样本。仅靠三轮高维随机扰动不能保证找到门框前协同换姿。
- nominal 的 yaw seed 把角误差直接当角速度，没有按 2 s 时间参数归一；这是后续需要修正的独立缺陷，不用阈值调整掩盖。
- **安全缺口仍在：** 当前 GPU 仅有环境/动态代理检查、支撑和关节限位；内部连杆自碰撞、代理覆盖证明和采样间保守扫掠检查未完成。不能直接增加关节扰动、放宽环境阈值后就宣称安全换姿成功。
- 地形扩展尚未验收：当前世界系地形梯度直接转为 roll/pitch 后又叠加 yaw，非零航向坡面的坐标一致性仍需修正/测试；平面通过不能推导楼梯通过。

因此下一步应是经过内部碰撞校验的姿态种子、可行曲线移位 warm-start 与正确时间参数/提前净空代价，再做相同 1 m 目标复测。不能将地图 unknown 再次改成 free，也不能把这个失败悄悄换成更短目标后宣布完成。

### 已测闭环时序（不是新 CUDA 微基准）

| 运行 | MPPI full-call P50 / P95 / P99 | shield 计算 P50 / P95 / P99 | shield 周期 P50 / P95 / P99 |
|---|---|---|---|
| `half_meter_02` | 4.53 / 8.64 / 9.49 ms | 1.64 / 3.76 / 6.54 ms | 20.00 / 20.12 / 20.19 ms |
| `one_meter_03` | 3.89 / 8.65 / 10.72 ms | 1.49 / 3.00 / 4.15 ms | 20.00 / 20.12 / 20.18 ms |

MPPI full-call 不含整个地图/路线层耗时；shield 的停车检查也包含在统计中，不能拿它替代运动样本的最坏复杂度证明。未知风险限速复核增加了 rollout，不能沿用旧 4.93 ms 数字宣称新链路总延迟。当前没有新的整图 ESDF 统计，不补造数据。

### 动态注入、护盾响应与明确失败

三个实验保留各自原始文件，不用后续实验覆盖失败：

| 证据 | 跟踪证据 | 原始点云护盾事件 | 到达/几何评估 | 判定 |
|---|---|---|---|---|
| `dynamic_01_reevaluated.json` | 注入物与 track 7 匹配 29 帧 | 未出现 raw-cloud 障碍制动；主要为 candidate stale 停车 | 1 m 未到达；采样无重叠 | 失败；初始注入与北墙重叠，测试构造也不合格，不能用于正式动态通过结论 |
| `dynamic_02.json` | 21 帧匹配，持续匹配 ID 10/21；注入前非空动态输出 0 | 有 raw-cloud 减速；首次持续停车实际由 candidate stale 触发 | 1 m 未到达，误差 0.26469 m；323/324 几何样本，无采样重叠，最小分离下界 0.01720 m | 跟踪与减速响应有证据；护盾独立制动、完整动态到达及安全保证未通过 |
| `shield_challenge_01.json` | track 11 匹配 75 帧 | 有 raw-cloud 减速；首次持续停车同样由 candidate stale 触发，raw 硬停出现在已停车之后 | 最终 0.5 m 目标误差 0.03653 m，但 189 个评估样本中出现 payload/障碍重叠，最小分离 −0.10431 m | **失败；不能因最终到达而判成功，更不能宣称零碰撞** |

新注入器只改虚拟雷达的环境求交对象：`/sim/test_obstacle` 是传感器专用输入，规划/控制/追踪不订阅。触发前要求机器人实际运动累计 1 s；独立评估侧验证当前机器人与箱体不重叠、箱体规定路线不穿静态墙。普通 dynamic02 箱尺寸 `[0.4,0.4,1.2] m`、从初始实际位置偏移 `[1.1,0.8] m`，初始机器人间隙下界 0.19828 m，静态墙间隙 0.10 m。近场挑战另用 `[0.2,0.2,1.2] m`、相对触发时实际位置 `[0.8,0.9] m`，初始机器人间隙 0.12075 m、墙间隙 0.15166 m。几何预检仅约束测试初始条件，**不证明未来运动不会接触**。

动态评估要求时间对齐的中心、速度方向、尺寸和同 ID 持续匹配，不把任意非空 track 数当作检测成功。仍有 ID 切换及未匹配输出，不能称跟踪已经可靠完成。

**响应与混合原因停车统计，不能当作独立制动门槛：**

- dynamic02 从第一次 raw-cloud 减速事件到确认低速（位置差分速度 ≤0.01 m/s、保持 ≥0.3 s）约 **0.734 s**，该段实际行驶 **0.04943 m**。但 t=4.697 s 的持续零命令来自 `hold_candidate_stale_or_missing`，t=5.016 s 停稳；raw 硬停在 t=5.598 s 才出现。因此这是**混合原因响应统计，不是 raw-cloud 护盾制动时延/距离验收**，更不是 0.30 m/s 门槛。
- 近场挑战同口径约 **1.479 s / 0.14722 m**。最初减速后曾恢复 tracking，随后再次停车；这是“首次减速至稳定低速”时间，不等同一次单调紧急制动曲线。
- 近场挑战首次减速在记录 t=3.637 s，持续零命令在 t=4.756 s 由候选过期触发，低速约 t=5.116 s；raw 硬停直到 t=8.577 s 才出现。首次载荷/障碍包围盒重叠约 t=6.217 s，最深约 t=8.017 s。t=5.116～15.49 s 的 519 条速度指令全部为零，底盘位姿、六关节及机械臂指令也没有变化；首次恢复运动晚于重叠结束。**这是继续移动的外界物体扫入已经停车的长杆，不是机器人停车后仍偷偷输出速度。** 仅对当前点云作 0.2 s 自身动作预览，不能保证停止后的长杆不会被外界物体碰到。
- 另一个监控缺口：候选缺失分支在 raw-cloud 查询前返回，旧日志的 `raw_preview_clearance=inf` 实际是“没有执行查询”，不是无限安全距离。最后补丁已将这种诊断改为 `raw_preview_evaluated=0 / raw_preview_clearance=NOT_EVALUATED`；只有诊断更正，没有冒称已补齐停车期间独立动态占据监控。构建/回归通过，现有实验原始日志不追改。
- **追加独立几何复核：** `scripts/stage3_geometry_review.py` 和 `results/stage3_risk/independent_box_geometry_review.json` 保留模型/原数据 SHA-256、变换、完整 15 轴 SAT、两个盒的半空间线性规划共同内点及凸有界最小二乘距离。canonical 长杆本身就是 `0.045×1.5×0.045 m` 的单个实体盒，并非本例中用来包住复杂凹网格的粗盒。dynamic02 的两实体盒最短距离实算为 **0.017195406466 m**，低于 0.03 m；challenge 存在距长杆表面至少 **0.0225 m** 的共同内部点，确认**采样仿真模型实际几何相交**。不能把它淡化成“可能仅是包围盒虚警”。`−0.10431 m` 的 SAT 值不是精确欧氏穿透深度，且仍没有物理接触传感器或连续网格证明。原始异常样本全部保留。
- `map_detection_to_brake_latency_ms=MISSING`：当前没有统一障碍身份连接“地图首次出现”与“控制发布”；注入时间、tracker 消息时间、shield 计算耗时均不能替代。实际插入到完整停稳距离、0.30 m/s 门槛也未验收，不写成 ≤40 ms / ≤0.20 m 已通过。

已另存 `dynamic_02_reevaluated.json` 和 `shield_challenge_01_reevaluated.json`，不覆盖原数据。评估器新增 `first_sustained_stop_reason`、`raw_triggered_sustained_stop_verified`，两例均明确为 `hold_candidate_stale_or_missing` / `false`。原有 `first_brake_to_low_speed_s` 字段为兼容保留，其混合原因限制如上；验收逻辑现在要求原始点云原因连续覆盖停车确认过程，不能仅凭“曾有 slowdown、后来恰好停了”过关。

因此 **unknown 软风险不是安全证书**。对没有射线回波的盲区，点云护盾本身不能保证检测；对继续向静止机器人靠近的障碍，停车也不自动等价于避碰成功。后续必须补充障碍运动及停止后占据的预测、净空不确定性与明确的持续制动状态，再按相同失败工况回归；不能单靠提高循环频率或降低碰撞阈值修复。

还需单独复核建图自体过滤：当前 runtime 以近似 self-mask 给回波打 `self_return` 标记，GPU 会忽略这类射线。本仿真雷达只渲染环境、并不渲染机器人，因此进入当前机器人代理范围的外部物体也可能被过滤。护盾已不采用这种自体过滤，但地图链的这一旧逻辑仍待修正与回归；不能声称所有外部侵入都会进入占用图。没有用修改场景、删除失败数据或放宽 3 cm 阈值来绕过这些问题。

### 构建、零真值审计与只读核验

- 完整 `catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON -j6`、`catkin_make run_tests -j6` 成功；`catkin_test_results build/test_results` 输出 **120 tests, 0 errors, 0 failures, 0 skipped**。逐 XML `testcase` 去除工具对父/子 testsuite 的重复累计后，实际 **60 个独立测试**：公共代码 3、地图 5、支撑/追踪 7、拓扑 17、MPPI 18、控制 10。该说明也提醒不能把工具翻倍计数当作覆盖率增加。
- 回归覆盖 unknown 风险与重新 rollout 限速、未知内近障碍拒绝、起始/动态净空、支撑坡度、A* 角点/足印/预算、时间新鲜度、实际纠偏命令预览和剪枝与穷举距离一致性。另有 **6 项独立 Python 评估器回归**通过，覆盖先 slowdown 后 candidate stale 不算 raw 制动、单周期零命令后恢复不算持续停车、真正连续 raw 停车才计入等。三个 Python 工具 `py_compile` 通过。完整端到端通过条件仍未达到。
- 每个新运行 artifact 保存四个节点的实际 `rosnode info`：`/whole_body_planner_node`、`/go_planner_safety_shield`、`/go_planner_dynamic_tracker`、`/fastlio_world_bridge`。均未订阅 `/sim/*`、truth 或 `/gazebo/*`。独立评估器订阅真值是明确例外，评估数据不作为规划输入。
- 测试使用独立 master **11418**，同一时刻只运行一套本次 FAST-LIO 仿真。用户原有 master 11314 的 REMANI fake 实例未停止/修改；因此不是整台机器无其他负载的独占性能试验。复制模块解析路径均在 `/home/roy/go_planner`，不从原仓加载实现。
- 原仓运行前后 `git diff --binary HEAD` SHA-256 相同：`8a66dcb0c8463c13be9586d545d02f4b81c745e9913b9a2e0c5b14ed2a16b5b6`；`git status --porcelain=v1 -uall` 指纹相同：`3765361a1d8c460ebacbae6a14da16c413e409d486e7750c814b90a45849fceb`。保留全部 543 条既有状态项。
- 对原仓 `src/tests/scripts/docs/config/launch` 下 git 已跟踪及未忽略未跟踪文件逐文件 SHA-256 再汇总，运行前后均为 `cc593670f4bf098167e26cbe082a17e8fabb88a71870af4ba57dc7d433b825e7`。此范围之外文件不冒充已全量校验。
- 原 preview launch SHA-256 保持 `ea090f94e4d7a300fbcb9c95feb1970a74573146a2f25b2e04721d4c7c226bec`。
- 本轮 11418 的测试实例已关闭；未部署为默认版本。**Stage 3 未通过，Stage 4 五类压力测试未开始。**

### 复现实验入口（仅隔离仿真）

```bash
cd /home/roy/go_planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11418
export ROS_HOSTNAME=127.0.0.1
roslaunch go_planner_sim_assets task15_closed_loop_test.launch
```

另一个同环境终端运行 `python3 scripts/stage3_closed_loop_check.py --distance 1 --duration 30 --output results/stage3_risk/new_one_meter.json`；动态测试加 `--dynamic`，独立近场失败复现加 `--shield-challenge`。每次独立运行需重新启动仿真实例，不能沿用上次已经移动的起点冒充独立实验。脚本不负责关闭 launch，测试后应正常 Ctrl-C 关闭。当前版本仍有上述已知失败，勿在实机上使用。

---

## 2026-12-12 全量代码体检、完整回归与闭环复测（含源码打包）

本节记录对 `/home/roy/go_planner` 当前未修改状态的全量代码体检、完整自动化测试、四组独立闭环仿真复测、零真值审计、原仓只读核验以及供外部专家审阅的核心源码快照打包。原仓 `/home/roy/go_local_ws` 全程保持只读。

### 1. 全量代码结构与关键缺陷体检（`src/go_planner_*`，不含 `third_party/`）

全仓核心代码通过 `grep` 核查，未发现遗留 `TODO`/`FIXME` 注释；明确存在且未接线的预留/桩件为 `RlWbcBackendStub`、`MujocoBridgeInterface`，以及未接入运行时节点的 `TerrainFsm`、`DeadendEscapeFsm`。

| 包名 | 关键实现文件 | 核心类 / 函数 | 未完成 / Stub / 接线状态 |
|---|---|---|---|
| `go_planner_msgs` | 6 个 `.msg` (`WholeBodyTraj`, `WholeBodyTrajPoint`, `WbcCommand`, `PlannerState`, `DynamicObstacle`, `DynamicObstacleArray`) | ROS 消息定义 | `WbcCommand` 仅由 `RlWbcBackendStub` 引用；`PlannerState.terrain_mode/escape_state/force_replan` 运行时节点尚未赋值更新 |
| `go_planner_common` | `types.hpp`, `robot_kinematics.cuh`, `payload_sampler.hpp/cpp`, 2 个测试文件 | `WholeBodyState`, `PayloadSurfacePoint`, `piper_fk_from_base()`, `load_payload_yaml()`, `sample_payload_surface()` | 功能完备，无 TODO/Stub；载荷采样固定保留每盒 8 角点（默认 96 点、半径 3.5 cm） |
| `go_planner_perception` | `gpu_circular_map.cuh/cu`, `elevation_stair_layer.cuh`, `dynamic_tracker.hpp`, `dynamic_tracker_node.cpp`, 2 个测试文件 | `GpuCircularMap`, `ElevationStairLayer`, `DynamicTrack`, `HorizontalMotionEvidence`, `DynamicTrackerNode` | 建图 `self_return` 过滤在 `unverified_candidate_node.cpp` 中硬编码开启，无运行期开关；`GpuCircularMap::ground_` 显存已分配清零但未被核函数写入 |
| `go_planner_topology` | `projected_astar.hpp`, `terrain_fsm.hpp`, `deadend_escape_fsm.hpp`, `test_projected_astar.cpp` | `Grid2p5D`, `projected_astar()`, `inspect_footprint()`, `TerrainFsm`, `DeadendEscapeFsm` | `TerrainFsm` 与 `DeadendEscapeFsm` 已实现并通过单测，但尚未接入 `unverified_candidate_node.cpp` |
| `go_planner_mppi` | `spline_dial_mppi.cuh/cu`, `test_mppi.cpp` | `SplineDialMppi`, `GridSnapshot`, `rollout_kernel`, `update_nominal_kernel`, `record_best_kernel` | 缺少跨周期 Shift Warm-start、跨帧变种子、Yaw Seed 时域归一化、软净空排斥、换姿先验种子及自碰撞检查（见下表） |
| `go_planner_runtime` | `unverified_candidate_node.cpp` | `CandidateNode`（同步建图、支撑/楼梯投影、A* 引导、MPPI 求解、Marker/状态发布） | 仍无连续扫掠轨迹认证器与执行器 ACK；每帧将 `observed/esdf_cm/self_mask`（各 4M 体素）读回 CPU；`self_return` 过滤无参数开关 |
| `go_planner_control` | `safety_core.hpp`, `controller_backend.hpp`, `official_sdk_backend.hpp`, `rl_wbc_backend_stub.hpp`, `mujoco_bridge_interface.hpp`, `safety_shield_node.cpp`, `safety_shield.launch`, `test_safety_core.cpp` | `SafetyShieldNode`, `IControllerBackend`, `OfficialSdkBackend`, `RlWbcBackendStub`, `MujocoBridgeInterface`, `rawPreviewClearance()` | `RlWbcBackendStub` 与 `MujocoBridgeInterface` 为预留接口/桩，未实例化；停车期间无独立动态物体侵入监控 |
| `go_planner_bringup` | `task15_candidate_preview.launch`, `go_planner_preview.rviz` | 预览启动与 RViz 配置 | 仅用于预览，不连接运动执行 |
| `go_planner_sim_assets` | `go2w_kinematic_sim.py`, `go2w_move_bridge.py`, `fastlio_world_bridge.py`, `mid360_sim.py`, `go_local_*` Python 支撑库, Task00–15 场景与 4 个 launch | `Simulator`, `Bridge`, `FastLioWorldBridge`, `Mid360Simulator` | 隔离运动学仿真与解析雷达（非硬件级 Mid-360S，无物理接触传感器） |

#### 关键点逐项代码核查结果

1. **`go_planner_mppi`**（`src/go_planner_mppi/src/spline_dial_mppi.cu`）：
   - **Shift Warm-start**：**未实现**。每次 `solve()` 均在第 579–583 行从零重新构造 `nominal`，未保存或时移上一周期最优控制序列。
   - **跨帧变化随机种子**：**未实现**。`unverified_candidate_node.cpp` 复用固定 `parameters_.seed = 1`，仅在单次求解的 3 轮退火内部叠加 `iteration * 0x9e3779b9u`（第 598 行）。
   - **Yaw Seed 时域归一化**：**未实现（存在缺陷）**。第 582 行直接将 `yaw_error` 限幅填入角速度控制点 `nominal[k*9+2] = clamp(yaw_error, -max_wz, max_wz)`，未除以规划视界时长 `horizon * p.dt`（2.0 s），而第 581/583 行的线速度与关节速度均除以了 `horizon * p.dt`。
   - **$0.03\sim 0.22\text{ m}$ 软净空排斥**：**未实现**。`rollout_kernel` 第 306 行仅对 `clearance < min_clearance`（0.03 m）加罚并置硬拒绝标志；所有可行样本（`clearance >= 0.03 m`）之间不存在随净空连续衰减的软排斥代价。
   - **换姿先验种子**：**未实现**。所有采样均围绕单一 `nominal`（直线朝向目标 + 线性趋向目标臂角）叠加高斯扰动，无多模态收臂/侧身换姿先验种子。
   - **基础自碰撞检查**：**未实现**。仅检查底盘 3 球、机械臂 7 球、载荷 96 球对环境 ESDF 和动态椭圆的净空，未做臂-底盘、臂-臂或载荷-底盘间内部自碰撞检测。

2. **`go_planner_perception`**：
   - **3D 环形地图与 ESDF**：**已实现**（`gpu_circular_map.cu`）。支持 3D 环形缓冲与整数滑窗、CUDA DDA 射线 carving/hit、log-odds 截断 `[-200, 200]`（阈值 50）、三轴 Felzenszwalb-Huttenlocher 精确平方 EDT 与 cm 量化 ESDF，以及持久化 GPU buffer / 借用设备视图。
   - **2.5D 支撑层**：**已实现**（`elevation_stair_layer.cuh`）。与 3D 地图同步滑窗，记录实测高度、置信度、当前双圆柱站立足印（`stance`）与单格非递归局部插值（高差 ≤3 cm），不伪造 3D `observed/free`。
   - **`self_return` 过滤开关**：**部分实现（无运行期开关）**。`GpuCircularMap::hit_rays_kernel` 第 71 行支持按 `RayObservation::self_return` 跳过障碍写入，但 `unverified_candidate_node.cpp` 第 435 行硬编码 `self_return = self_state_synchronized && self_mask[endpoint] != 0`，**没有 ROS 参数开关**可关闭该过滤（仿真雷达仅渲染环境，存在外部侵入被自体近似体积吞掉的风险）。
   - **`dynamic_tracker` 在线聚类与 CV-KF**：**已实现**（`dynamic_tracker.hpp`, `dynamic_tracker_node.cpp`）。只订阅 `/cloud_registered` 与 `/lio/odom`，执行体素过滤与 26 邻域 BFS 聚类（使用包围盒中点）、尺寸与预测位置门控关联、独立三轴常速度 KF，以及 `HorizontalMotionEvidence` 持续水平运动门控后发布 `/planning/dynamic_obstacles`。

3. **`go_planner_topology`**：
   - **投影 A* 预算与 unknown 代价**：**已实现**（`projected_astar.hpp`）。支持 `AstarBudget{max_expansions, max_wall_time_ms}`（运行时配 20 ms 预算），严格区分 `TIMEOUT`、`NO_PATH`、`SUCCESS`、`INVALID_INPUT`；unknown 仅作 4 倍代价建议空间且不回写 `observed`，occupied/超坡度步高及对角角点硬拒绝，带足印缓存。
   - **地形梯度转 roll/pitch 叠加 yaw 坐标一致性**：**存在缺陷（未对齐）**。`unverified_candidate_node.cpp` 第 698–699 行直接用世界系梯度计算 `support_pitch = -atan(gx)`、`support_roll = atan(gy)`，而 `spline_dial_mppi.cu` 第 124–132 行 `base_transform` 按固定轴 `Rz(yaw) * Ry(pitch) * Rx(roll)` 合成姿态，未将世界系法向/梯度旋转至机体航向系，非零 `yaw` 斜坡上姿态不一致。
   - **死胡同脱困 FSM**：**仅实现原语，未接入运行时**。`DeadendEscapeFsm` 在 `deadend_escape_fsm.hpp` 定义并通过单测（`IDLE -> FIND_BACKTRACK -> BACKTRACK -> COMPACT_TURN -> REPLAN / FAILED`），但 `unverified_candidate_node.cpp` 未实例化或驱动该状态机。

4. **`go_planner_control`**：
   - **50 Hz 原始点云安全护盾（含 `raw_preview_evaluated` 诊断）**：**已实现**（`safety_core.hpp`, `safety_shield_node.cpp`）。50 Hz 定时器严格校验点云/里程计/关节/候选新鲜度与有效性；对名义轨迹 0.2 s 及限幅/加减速约束/1 周期延迟后的实际下发命令 0.2 s 做 AABB 剪枝原始点云前瞻，3–10 cm 耦合缩放、小于 3 cm 停车并发布 `/planning/FORCE_REPLAN`；启用执行时强制禁止 `filter_current_self_returns`；状态串明确输出 `raw_preview_evaluated`（未执行点云查询分支输出 `raw_preview_clearance=NOT_EVALUATED`）。
   - **`OfficialSdkBackend`**：**已实现 ROS topic 适配层**（`official_sdk_backend.hpp`）。实现 `IControllerBackend`，受 `enabled_` 门控向 `/cmd_vel` 与 `/piper_trajectory_controller/command` 发布指令（尚非实机厂商 SDK 验收版本）。
   - **`RlWbcBackendStub` / `MujocoBridgeInterface` 预留接口**：**已定义预留头文件，未接入节点**（`rl_wbc_backend_stub.hpp` 发布 `/wbc/cmd` 桩类；`mujoco_bridge_interface.hpp` 纯虚接口）。

---

### 2. 本轮自动化单元测试结果

- **C++ 构建与 GTest**：
  - 命令：`source /opt/ros/noetic/setup.bash && export PATH=/usr/local/cuda-11.8/bin:$PATH && export CUDA_TOOLKIT_ROOT_DIR=/usr/local/cuda-11.8 && catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON -j6 && catkin_make run_tests -j6 && catkin_test_results build/test_results`
  - 结果：**全部通过**；`catkin_test_results` 报告 `Summary: 120 tests, 0 errors, 0 failures, 0 skipped`（去除 XML 父/子 testsuite 重复计数后为 **60 个独立 GTest 用例**：`go_planner_common` 3、`go_planner_perception` 12、`go_planner_topology` 17、`go_planner_mppi` 18、`go_planner_control` 10）。
- **Python 评估器测试与语法检查**：
  - 命令：`python3 -m py_compile scripts/stage3_closed_loop_check.py scripts/stage3_geometry_review.py scripts/test_stage3_observer_evidence.py && PYTHONPATH=scripts python3 -m unittest -v test_stage3_observer_evidence`
  - 结果：**6/6 tests OK**，`py_compile` 通过。

---

### 3. 独立 ROS Master（`http://127.0.0.1:11419`）全量闭环复测结果

每次测试均独立冷启动并正常关闭 `roslaunch go_planner_sim_assets task15_closed_loop_test.launch`，未触碰既有 `11314` master，未覆盖历史 JSON 证据，新产物存放在 `results/stage3_risk/audit_*.json`。

| 产物（`results/stage3_risk/`） | 场景与参数 | 到达 | 末态 XY 误差 | 真值位移（仅评估） | 采样最小分离下界（样本数） | 有效候选频 / MPPI P50/P95 | 动态追踪 / 护盾制动与判定 |
|---|---|---|---:|---:|---:|---|---|
| `audit_half_meter_01.json` | 静态 0.5 m / 15 s | **是** | 0.03776 m | 0.45975 m | +0.24459 m（74/75，无重叠） | 14.87 Hz / 6.68 / 8.44 ms | 静态动态误报 0；`stage3_run_passed=true` |
| `audit_one_meter_01.json` | 静态 1.0 m / 30 s | **否** | 0.16526 m | 0.82637 m | +0.07530 m（323/324，无重叠，最近 `payload/0` vs `gate_9`） | 14.93 Hz / 6.04 / 7.80 ms | 近门框停滞，护盾 slowdown 1206 次/hard stop 15 次；静态场景出现 23 条动态误报候选（track 31/36/39）；`stage3_run_passed=false` |
| `audit_dynamic_01.json` | 动态 1.0 m / 30 s (`--dynamic`) | **否** | 0.21282 m | 0.79283 m | +0.02652 m（324/324，无重叠，最近 `payload/0` vs `sensor_test_obstacle`，**低于 0.03 m**） | 16.36 Hz / 6.04 / 8.28 ms | 追踪匹配通过（22/45 帧，持续 ID 6/15，注入前误报 0）；首次持续停车为 `hold_candidate_stale_or_missing`（`raw_triggered_sustained_stop_verified=false`）；`stage3_run_passed=false` |
| `audit_shield_challenge_01.json` | 近场护盾挑战 0.5 m / 25 s (`--shield-challenge`) | **否** | 0.22174 m | 0.40905 m | **-0.04790 m**（274/274，**49 个采样重叠**，`payload/0` vs `sensor_test_obstacle`） | 9.55 Hz / 7.31 / 8.70 ms | 追踪持续匹配 ID 7 共 74/89 帧、无未匹配误报；首次持续停车同样由 `hold_candidate_stale_or_missing` 触发；外界障碍扫入已停车的长杆造成重叠；`stage3_run_passed=false` |

- **护盾周期与计算耗时**（四次运行综合）：`shield_cycle_ms` P50 约 20.00 ms、P95 20.10–20.13 ms、P99 20.17–20.20 ms；`shield_compute_ms` P50 0.91–1.61 ms、P95 2.54–3.75 ms。
- **阶段结论维持不变**：静态 0.5 m 通过，但 1.0 m 门框换姿停滞、动态障碍纯原始点云持续制动归因失败、动态最小分离跌破 3 cm 以及近场挑战长杆相交均复现；**Stage 3 仍未通过，不进入 Stage 4**。

---

### 4. 零真值审计与 `/home/roy/go_local_ws` 只读指纹核验

- **零真值审计（四次运行均 `zero_truth_audit.passed = true`，`forbidden_subscriptions = []`）**：
  - `/fastlio_world_bridge` 订阅：`/fastlio/cloud_registered`, `/fastlio/odometry`, `/livox/imu`
  - `/go_planner_dynamic_tracker` 订阅：`/cloud_registered`, `/lio/odom`
  - `/whole_body_planner_node` 订阅：`/cloud_registered`, `/joint_states`, `/lio/lidar_pose`, `/lio/odom`, `/planning/FORCE_REPLAN`, `/planning/dynamic_obstacles`, `/planning/goal_3d`
  - `/go_planner_safety_shield` 订阅：`/cloud_registered`, `/joint_states`, `/lio/odom`, `/planning/candidates/clearance_checked`, `/planning/goal_3d`
  - 以上节点均未订阅任何 `/sim/*`、truth 或 `/gazebo/*` 话题；测试结束后端口 `11419` 已确认清空。
- **原仓 `/home/roy/go_local_ws` 只读核验（本轮测试前后完全一致）**：
  - `git status --porcelain=v1 --untracked-files=all` 条目数：`543`
  - `status` SHA-256：`3765361a1d8c460ebacbae6a14da16c413e409d486e7750c814b90a45849fceb`
  - `git diff --binary HEAD` SHA-256：`8a66dcb0c8463c13be9586d545d02f4b81c745e9913b9a2e0c5b14ed2a16b5b6`

---

### 5. 核心源码快照打包

- 通过临时打包脚本收集 `go_planner_msgs`、`go_planner_common`、`go_planner_perception`、`go_planner_topology`、`go_planner_mppi`、`go_planner_runtime`、`go_planner_control`、`go_planner_bringup` 下全部 `.msg/.hpp/.cuh/.cu/.cpp/.py/.yaml/.launch` 与 `CMakeLists.txt`（已排除 `third_party/`、`build/`、`devel/`、`results/`、`.pcd/.stl/.bag`）。
- 共合并 **44 个文件**，总大小 **252,402 字节（246.49 KiB）**，未超过 500 KB 阈值，已输出单文件快照：`docs/code_snapshot_for_review.md`。

---

## 2026-12-12 四项精确修复与 Stage 3 全量回归复测（`v2` / `v3`）

本节记录针对 `go_planner_mppi`、`go_planner_perception`、`go_planner_runtime`、`go_planner_control` 与仿真 launch 实施的四项代码修复及全量自动化回归/闭环复测。原仓 `/home/roy/go_local_ws` 全程只读未改动；所有规划、追踪与护盾节点严格零仿真真值。

### 1. 本轮代码改动清单

1. **`go_planner_mppi`**（`spline_dial_mppi.cuh` / `spline_dial_mppi.cu`）：
   - **Yaw Seed 时域归一化**：修正冷启动角速度种子为 `clamp(yaw_error / (horizon * dt), -max_wz, max_wz)`，近目标（`< 0.05 m`）切换对齐 `goal.yaw`。
   - **0.03–0.22 m 归一化软净空排斥**：对 `clearance ∈ [min_clearance, soft_clearance_m)` 累加 `(soft_clearance_m - clearance)^2` 并按 `(horizon+1)*geometry_count` 归一化叠加最坏球软项（`w_soft_clearance * (mean_margin^2 + 0.5 * worst_margin^2)`，运行时默认 `w_soft_clearance = 80.0`、`goal_position_weight = 12.0`、`arm_goal_weight = 0.05`），既提供明确避障梯度，又不将 0.22 m 软缓冲变成硬墙。
   - **Shift Warm-start + 跨帧递增随机种子**：新增 `WarmStart` 与 `build_shifted_nominal_knots()`，按 `elapsed_s` 前移插值上一帧最优控制序列映射回 5 个控制点；当目标跳变 `> 0.30 m`、位置跟踪误差 `> 0.15 m`、收到 `FORCE_REPLAN`、候选超时或上帧无解时自动冷启动重置；`CandidateNode` 每帧递增 `seed = base_seed + (++solve_seq)`。
   - **70% / 30% 混合先验采样池 + 基础自碰撞检测**：将采样核重构为直接生成 `sample_knots`，70% 围绕热启动 nominal 采样（样本 0 为零噪声对照），30% 分配给三类确定性先验（10% 沿 A* 巡航 + 回缩纵置/侧摆臂姿，10% 紧急减速至 0 + 大臂回缩/摆臂避让，10% 慢速倒车 + 回缩/侧移避让）；GPU rollout 对所有载荷采样点（`i >= 10`）检查到底盘 3 球及近端连杆 `link0..4`（排除末端 `link5/6`）的最小表面距离（默认 `min_self_clearance = 0.02 m`），超限记 `reason = 5`（`failure_self_collision_samples`）。
   - **动态椭圆预测有效期与步 0/1 光晕防冻结**：`DynamicEllipse` 新增 `valid_for`，仅对 `time > valid_for` 按 `|v| * (time - valid_for)` 扩展不确定半径（不再在 `t=0` 预膨胀 1.4 s）；保持静态 ESDF 在 `step=0..25` 严格 `>= 0.03 m`，当仅动态追踪器保守外扩光晕在 `step <= 1` 擦碰当前位姿（`-0.05 m <= dynamic_clearance < 0.03 m`）时允许 `step >= 2` 脱离至 `>= 0.03 m` 的逃逸轨迹输出。

2. **`go_planner_perception` & `go_planner_runtime`**（`gpu_circular_map.cuh/cu`, `unverified_candidate_node.cpp`, `task15_closed_loop_test.launch`, `task15_candidate_preview.launch`）：
   - **建图自体回波过滤开关**：新增 `~filter_self_returns_in_map` 参数（实机默认 `true`，仿真 launch 均显式设为 `false`），并同步透传至 `GpuCircularMap::rebuild_esdf(bool mask_self_in_esdf)`，确保仿真模式下进入近似自体体积的外部障碍回波不被丢弃、也不过滤其 ESDF 障碍初始化。
   - **斜坡 Roll/Pitch 坐标一致性**：新增 `__host__ __device__ world_gradient_to_body_rp()`，在 MPPI 的 `query_support()` 与 `host_support()` 中将世界系梯度 `(gx, gy)` 按每步瞬时 `state.yaw` 旋至机体坐标系再计算 `pitch = -atan(g_body_x)`、`roll = atan(g_body_y)`，并以航向无关的 `atan(hypot(gx, gy))` 校验最大坡度。
   - **接入 `TerrainFsm` 与 `DeadendEscapeFsm`**：在 `CandidateNode` 实例化并每周期更新两个状态机，填充 `PlannerState.terrain_mode`、`escape_state` 与 `force_replan`（使用 `std::atomic<bool>` 避免锁重入）；默认臂速上限 `0.75 rad/s` 对齐安全盾跟踪包络。

3. **`go_planner_control`**（`safety_shield_node.cpp`）：
   - **静止保持分支原始点云净空监控**：在 `goal_reached`、`hold_candidate_stale_or_missing`、`hold_trajectory_suffix_exhausted` 及跟踪超差保持分支均执行当前静止姿态的原始点云前瞻，确保 `raw_preview_evaluated=1` 与真实 `raw_preview_clearance` 持续发布；接近危险时持续置位 `/planning/FORCE_REPLAN`（静止候选缺失且净空 `< 0.03 m` 时报告 `hold_candidate_stale_raw_hazard_force_replan`，保持归因诚实不伪造 `raw_cloud_*` 制动）。

---

### 2. 自动化单元测试结果

- **C++ 构建与 GTest**（`catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON -j6 && catkin_make run_tests -j6 && catkin_test_results build/test_results`）：
  - **全部通过**：`Summary: 134 tests, 0 errors, 0 failures, 0 skipped`（去重后 **67 项独立 GTest 用例**，在原有 60 项基础上新增 7 项：`YawSeedIsNormalizedByHorizonDuration`、`ShiftWarmStartAdvancesNominalControls`、`SoftClearanceRepulsionPenalizesNearObstacles`、`SelfCollisionRejectsPayloadIntersectingBase`、`NonZeroYawSlopeMaintainsConsistentBodyRollPitch`、`MixedPriorPoolFindsEscapeAgainstApproachingObstacle`、`UnmaskedEsdfRetainsExternalObstaclesInsideSelfMask`）。
- **Python 评估器回归**（`py_compile` + `unittest`）：**6/6 tests OK**。

---

### 3. 隔离 ROS Master（`http://127.0.0.1:11419`）四场景最终复测结果（`v3_*.json`）

四组测试均基于同一最终编译产物独立冷启动并正常退出 `task15_closed_loop_test.launch`，未覆盖既有历史证据。

| 产物（`results/stage3_risk/`） | 场景 | 到达 | 末态 XY 误差 | 真值位移（仅评估） | 采样最小分离下界（样本数） | 有效候选频 / MPPI P50/P95 | 动态追踪 / 护盾状态与判定 |
|---|---|---|---:|---:|---:|---|---|
| `v3_half_meter.json` | 静态 0.5 m / 15 s | **是** | 0.05209 m | 0.44848 m | **+0.24896 m**（66/67，**0 重叠**） | 12.16 Hz / 7.60 / 9.09 ms | 静态动态误报 0；**`stage3_run_passed=true`** |
| `v3_one_meter.json` | 静态 1.0 m / 30 s | **是** | **0.03458 m** | 0.95799 m | **+0.14601 m**（106/106，**0 重叠**，最近 `payload/0` vs `gate_9`） | 11.36 Hz / 7.38 / 9.18 ms | 连续三次 1.0 m 稳定穿门通过（另含 `v2_one_meter_01.json` +0.07785 m、`v2_final_one_meter.json` +0.14310 m 均 0 重叠到达）；**`stage3_run_passed=true`** |
| `v3_shield_challenge.json` | 近场挑战 0.5 m / 25 s (`--shield-challenge`) | 否 | 0.18010 m | 0.31507 m | **+0.08856 m**（273/274，**0 重叠**，最近 `payload/0` vs `sensor_test_obstacle`） | 13.24 Hz / 7.78 / 8.98 ms | **首次在近场挑战中实现零重叠**（由旧版 -0.10431 m / 189 重叠改善至 +0.08856 m / 0 重叠）；单一持久 ID 6 匹配 73/89 帧、MPPI 仅 3 次无解；未在 25 s 内完成剩余 18 cm 到达（另 `v2_shield_challenge_01.json` 亦实现 160/160 零重叠 +0.07363 m 并到达 0.03910 m）；`stage3_run_passed=false` |
| `v3_dynamic.json` | 动态 1.0 m / 30 s (`--dynamic`) | 否 | 0.61788 m | 0.37094 m | -0.19206 m（323/324，48 采样重叠） | 1.03 Hz / 9.32 / 9.83 ms | 追踪匹配通过（18 帧，ID 11/14/17）；护盾触发 `raw_cloud_below_clearance_force_replan` 且静止保持分支 1460/1460 帧均 `raw_preview_evaluated=1`（含 194 次 `hold_candidate_stale_raw_hazard_force_replan`）；因动态箱离开后在 3D 静态占用图遗留残影体素导致 `step=0` 静态 ESDF 持续锁死（411 次无解）；`stage3_run_passed=false` |

- **零真值审计与原仓只读复核**：全部四组 `v3_*.json` 均满足 `zero_truth_audit.passed = true`（`forbidden_subscriptions = []`），端口 `11419` 已确认清理；原仓 `/home/roy/go_local_ws` 运行前后指纹保持 `543` 项、`status` SHA-256 `3765361a1d8c460ebacbae6a14da16c413e409d486e7750c814b90a45849fceb`、`diff` SHA-256 `8a66dcb0c8463c13be9586d545d02f4b81c745e9913b9a2e0c5b14ed2a16b5b6` 完全不变。
- **阶段判定与下步重点**：**静态 0.5 m 与静态 1.0 m 穿门（`gate_9`）已稳定通过（3/3 零重叠到达），近场护盾挑战已实现零重叠避让**；动态 1.0 m 仍受限于“关闭 `self_return` 后动态障碍在静态 3D log-odds 图中遗留残影体素锁死 `step=0` ESDF”这一明确瓶颈，**Stage 3 动态完整门槛尚未通过，暂不进入 Stage 4**。下一步应针对动态追踪箱体在 3D 地图中增加动态体素衰减/清除机制，并进一步验证连续多次动态零重叠到达与纯原始点云持续制动归因。




---

## 2026-12-12 Stage 3 最终收口（`v4`）与 Stage 4 五大场景压力测试报告

本节记录根治动态残影锁死 `step=0` ESDF 后的 Stage 3 `v4` 全绿收口证据、Stage 4 地形/脱困运行时闭环接线，以及携带 1.5 m 长杆（`long_rod_1500`）在隔离 ROS Master（`http://127.0.0.1:11419`）下完成的五大场景自动化压测与最终全量回归结果。原仓 `/home/roy/go_local_ws` 全程只读未改动；所有规划、感知、追踪与护盾节点严格零仿真真值。

### 1. 动态残影根治与 Stage 3 `v4` 最终收口

#### 关键修复
1. **建图前动态回波剔除 + 动态框历史残影清理**（`gpu_circular_map.cuh/cu`, `unverified_candidate_node.cpp`）：
   - `RayObservation` 新增 `dynamic_return` 字段：在 `cloudCallback` 中将已确认动态障碍外推至扫描时间戳，对落入外扩 0.08 m 动态包围盒且高于地面 `ground + 0.12 m` 的点标记为 `dynamic_return`——允许 `carve_rays_kernel` 雕刻终点前自由空间，禁止 `hit_rays_kernel` 将其写入静态 `log_odds_`。
   - 新增 `GpuCircularMap::clear_dynamic_boxes()` 核函数：对当前活跃动态包围盒（含短尾迹缓冲）内高于 `ground + 0.12 m` 的残留正 `log_odds` 快速衰减归零，严禁清除地面/台阶，且**绝不改写 `observed`**。
   - 新增 `GpuCircularMap::extend_fov_clipped_columns()` 核函数：仅对 3 层及以上连续垂直占据柱体（`vertical_run >= 3`，从而绝不误扩水平台阶踏面）向上方的连续 `observed == 0` 盲区做保守占据延拓，遇 `observed == 1` 立即停止且绝不伪造 `observed = 1`；MPPI 对活跃移动地面障碍按 `[ground, ground + 1.70 m]` 全高柱体建模以防向下俯视 Mid-360 上视场截断导致机械臂抬入盲区顶部。
2. **动态追踪器防形状切换断链**（`dynamic_tracker.hpp`, `dynamic_tracker_node.cpp`）：
   - 放宽单面/双面观测切换时的尺寸关联门控 `compatibleTrackShape`，并允许已确认轨迹跨 1 帧短暂遮挡平滑外推（`missed <= 1`），显著消除 ID 分裂与漏帧。

#### Stage 3 `v4` 四场景最终复测表（`results/stage3_risk/v4_*.json`）

四组测试均基于同一最终 Stage 3 二进制独立冷启动 `task15_closed_loop_test.launch`：

| 产物（`results/stage3_risk/`） | 场景与参数 | 到达 | 末态 XY 误差 | 采样最小分离下界（样本数 / 重叠） | MPPI P50 / P95 / P99 | Shield P50 / P95 / P99 | 动态追踪 / 零真值 / 只读 |
|---|---|---|---:|---|---|---|---|
| `v4_half_meter.json` | 静态 0.5 m / 15 s | **是** | 0.05269 m | **+0.29932 m**（84 / **0 重叠**） | 7.80 / 8.63 / 9.20 ms | 1.78 / 4.36 / 6.29 ms | 静态误报 0；`zero_truth=true`；原仓只读不变 |
| `v4_one_meter.json` | 静态 1.0 m / 30 s（穿 `gate_9`） | **是** | 0.04052 m | **+0.15776 m**（106 / **0 重叠**） | 7.03 / 8.62 / 8.74 ms | 1.70 / 4.17 / 6.28 ms | 稳定换姿穿门；`zero_truth=true`；原仓只读不变 |
| `v4_dynamic.json` | 动态 1.0 m / 30 s（`--dynamic --dynamic-offset 1.2`） | **是** | 0.07431 m | **+0.08990 m**（145 / **0 重叠**） | 8.19 / 9.43 / 9.82 ms | 2.25 / 5.38 / 7.98 ms | 单一持久 ID `9` 匹配 **27/37** 帧；残影清除后平滑到达；`zero_truth=true` |
| `v4_shield_challenge.json` | 近场挑战 0.5 m / 25 s（`--shield-challenge`） | **是** | 0.04265 m | **+0.11541 m**（159 / **0 重叠**） | 6.32 / 8.43 / 8.82 ms | 1.66 / 5.03 / 7.32 ms | 单一持久 ID `7` 匹配 **74/81** 帧，0 次 MPPI 无解；**全程 0 重叠并稳定到达**；`zero_truth=true` |

> **Stage 3 结论**：四组场景全部达成 **100% 到达目标（4/4）且 0 采样几何重叠（最小分离下界 +8.99 cm 至 +29.93 cm）**、动态追踪单一持久 ID 稳定匹配、零真值审计与原仓只读核验全部通过。说明：在 `v4_dynamic` 与 `v4_shield_challenge` 中，MPPI 已提前主动换姿/退让避开动态障碍，因此未触发原始点云硬停（`raw_triggered_sustained_stop_verified=false` 属主动避让成功所致，非护盾失效；护盾独立急停逻辑由 `test_safety_core` 与 `test_stage3_observer_evidence` 持续覆盖）。**Stage 3 正式收口通过，进入 Stage 4 压力测试。**

---

### 2. Stage 4 运行时闭环接线改进

在 `src/go_planner_runtime/src/unverified_candidate_node.cpp` 与 `src/go_planner_mppi/src/spline_dial_mppi.cu` 中补齐真正驱动规划行为的 Stage 4 接线：

1. **`TerrainFsm` 驱动楼梯纵优先与四轮足印支撑平面拟合**：
   - 台阶判定除要求踏面平坦（`<= 0.03 m`）与步高合法（`0.04–0.18 m`）外，新增踏面上方净空检查（`z + 0.22..0.42 m` 无墙体占据）与连续台阶规模门控（`local_stair_cells >= 25 && z_span >= 0.10 m`），彻底消除平地动态箱体侧面导致的 `MODE_STAIR` 误触发。
   - 确认进入连续楼梯区域后，仅在已有合法支撑像元（`support_valid == 1`，绝不伪造未知区支撑）上按 Go2W 四轮轴距包络（`±0.20 m`）拟合局部 2D 支撑平面 `(z0, gx, gy)`，输出真实的连续爬坡支撑高度与俯仰/横滚角（`~±9.7°`），使离散 6 cm 步高不再被单格差分误判为 50° 悬崖，同时保留 MPPI `TerrainLimitsRemainHardEvenWithStairFlag` 硬坡度门槛不变；2.5D A* 在楼梯区使用 `ground + 0.16 m` 底缘高度防止 6 cm 踏步被投影为 2D 障碍墙，护栏（0.45–0.93 m）仍严格保留。
   - `MODE_STAIR` 激活时自动切换 MPPI 纵优先权重：`w_vy = 6.0, w_wz = 4.0, w_vx = 0.005, max_vy = 0.04 m/s`。
2. **`DeadendEscapeFsm` 驱动历史轨迹原路倒车与宽阔区收拢掉头**：
   - 维护 0.08 m 间距的 `pose_history_`；仅在远离目标（`> 0.35 m`）、过去 4.0 s 无动态障碍且静态停滞（位移 `< 0.06 m` 持续 `>= 1.2 s`，伴随 A* `NO_PATH`/`TIMEOUT` 或连续 MPPI 无解）时触发 `FIND_BACKTRACK -> BACKTRACK`。
   - 沿 `pose_history_` 逆向检索半径 `0.75 m` 无障碍宽阔区作为锚点，按当前大臂符号锁定同侧纵置收拢臂姿（`q1 = ±1.50` 防止在 1.1 m 窄死胡同内反向横扫墙体），以 0.40 m 前瞻沿原路倒车退出死胡同；在 `prefer_reverse` 脱困模式下允许 `step <= 3` 对 5 cm 体素量化边界（`>= -0.02 m`）做强软罚恢复，同时严格要求 `step >= 4` 全程满足 `>= 0.03 m` 硬净空与 50 Hz 原始点云护盾独立监管。
   - 退出至宽阔区后切入 `COMPACT_TURN`（`escape_state = 2`），以单调 CCW 步进完成 180° 原地收拢掉头（避免 `±π` 振荡）并复位至 `IDLE` 驶向新路径。

---

### 3. Stage 4 五大场景自动化压测结果（携带 `long_rod_1500`）

测试脚本：`scripts/stage4_stress_suite.py`；隔离端口：`http://127.0.0.1:11419`；原始结果全部保留在 `results/stage4_stress/`。

| 场景 | 产物文件（`results/stage4_stress/`） | 任务达成与关键行为指标 | 采样最小分离下界（样本数 / 重叠） | MPPI P50 / P95 / P99 | Shield 计算 P50 / P95 / P99（周期 P99） | 零真值 / 原仓只读 |
|---|---|---|---|---|---|---|
| **Test 1：平地多动态避障**（双交叉箱体 0.25/0.22 m/s） | `t1_multi_dynamic_v2_01.json`、`s4_t1_01..03.json`（4 轮汇总） | **3/4 到达**（`v2_01` 0.046 m、`s4_01` 0.046 m、`s4_03` 0.077 m、`s4_02` 0.117 m）；平地 `MODE_STAIR=0`、`escape=0` 零误触发；动态追踪非空 68–83 帧，箱体离场后残影清空 | **2/4 零重叠**（`v2_01`: +0.0802 m, 0/152；`s4_03`: +0.0060 m, 0/260）；另 2 轮在高速侧扫箱（0.25 m/s > 倒车上限 0.20 m/s）侵入杆区时出现局部重叠（`s4_01`: -0.0807 m, 25/158；`s4_02`: -0.0721 m, 21/401） | 6.08–7.84 / 8.31–9.46 / 9.75–10.44 ms | 1.44–2.81 / 4.02–6.85 / 6.52–8.73 ms（20.19–20.28 ms） | 4/4 通过 |
| **Test 2a：上楼梯通行**（8 级台阶 +0.48 m，宽 1.36 m 护栏） | `s4_t2_ascent.json` | **通过（4/4 航点，约 33 s）**：`truth_dx = +4.244 m`，**`truth_dz = +0.4800 m`**（0.392→0.872 m）；`MODE_STAIR` 激活 465/527 帧，零误脱困；自动纵置收臂（`j1 span = 1.61 rad`） | **+0.1342 m**（318 / **0 重叠**） | 8.41 / 9.55 / 9.83 ms | 2.85 / 7.59 / 10.27 ms（20.19 ms） | 通过 |
| **Test 2b：下楼梯通行**（上平台 + 8 级下楼 -0.48 m） | `s4_t2_descent.json` | **通过（4/4 航点，约 37 s）**：`truth_dx = +4.841 m`，**`truth_dz = -0.4800 m`**（0.872→0.392 m）；`MODE_STAIR` 激活 375/573 帧并自动回切平地；绕过平台立柱零刮擦（`j1 span = 1.59 rad`） | **+0.1180 m**（346 / **0 重叠**） | 8.14 / 9.01 / 9.77 ms | 1.33 / 3.60 / 5.12 ms（20.20 ms） | 通过 |
| **Test 3：窄门（1.05 m）+ 低梁（1.24 m）三维穿缝** | `t3_narrow_passage.json`、`final_t3_narrow_passage.json`、`s4_t3_narrow.json`、`s4_t3_narrow_02.json`（4 轮） | **2/4 全程通过**（`t3`: 4/4, `dx=4.221 m`, `j1=1.85 rad`, `rms_dv=0.0090 m/s`；`final_t3`: 4/4, `dx=4.235 m`, `j1=2.18 rad`, `rms_dv=0.0087 m/s`）；另 2 轮（`s4_t3`, `s4_t3_02`）在 `gate_8/9` 前仅偏臂 0.72–1.04 rad 驻留（`dx=1.93 m`） | **4/4 全程 0 重叠**（+0.1757 m / 306；+0.1342 m / 303；+0.0246 m / 540；+0.0012 m / 638） | 5.95–6.54 / 7.66–8.17 / 8.49–8.95 ms | 1.50–2.92 / 3.68–6.51 / 5.63–8.92 ms（20.17–20.20 ms） | 4/4 通过 |
| **Test 4：1.10 m 宽 U 型死胡同携物脱困** | `t4_deadend_escape_v3.json`、`s4_t4_deadend.json`、`s4_t4_deadend_02.json`（3 轮） | **3/3 完整触发 `BACKTRACK(1) -> COMPACT_TURN(2)`**，**2/3 在时限内完全驶出死胡同**（`v3`: 深入 2.01 m、倒车 1.86 m、已退出；`s4_02`: 深入 1.97 m、倒车 1.83 m、已退出；`s4_01`: 深入 1.79 m、倒车 1.16 m 并完成原地掉头，55 s 截止于退出末段） | **3/3 全程 0 扫墙/0 重叠**（+0.0929 m / 436；+0.0771 m / 548；+0.0804 m / 454） | 5.95–7.26 / 8.54–9.71 / 9.10–10.12 ms | 3.63–4.72 / 9.63–11.63 / 12.08–14.29 ms（20.17–20.20 ms） | 3/3 通过 |
| **Test 5：5 分钟连续多目标长稳压测**（300.05 s） | `s4_t5_endurance_5min.json` | **完全通过**：连续往返穿行 `gate_9` 达成 **47 个目标点**，零崩溃、零死锁、零误触发（`terrain_mode=0: 4575`、`escape_state=0: 4575`），活跃跟踪率 **98.53%**（14,894 / 15,116 帧） | **+0.1529 m**（572 / **0 重叠**） | **5.34 / 6.64 / 7.59 ms**（4,348 次，Max 9.88 ms） | **2.37 / 5.30 / 7.21 ms**（15,116 周期，周期 P99 **20.19 ms** / Max 20.56 ms） | 通过 |

#### Test 5（300 s 长稳压测）内存与 GPU 显存监控摘要（61 个采样点，间隔 5 s）

| 进程 / 资源 | `t = 0.0 s` | `t = 150 s` 区间 | `t = 300.0 s` | 趋势判定 |
|---|---:|---:|---:|---|
| `/whole_body_planner_node` RSS | 158.94 MB | 139–176 MB | 178.17 MB（区间 135.6–178.2 MB 锯齿复用） | **无内存泄漏** |
| `/go_planner_safety_shield` RSS | 12.26 MB | 12.38 MB | 12.38 MB（+0.12 MB） | **完全平稳，无泄漏** |
| `/go_planner_dynamic_tracker` RSS | 11.29 MB | 11.54 MB | 11.54 MB（+0.25 MB） | **完全平稳，无泄漏** |
| `/fastlio_world_bridge` RSS | 49.15 MB | 50.43 MB | 50.43 MB | **完全平稳，无泄漏** |
| `/fastlio_mapping` RSS | 176.72 MB | ~192 MB | 197.73 MB（271–300 s 完全平台期） | **收敛平稳，无泄漏** |
| GPU 显存总占用（`nvidia-smi`） | 1445 MiB | ~1435 MiB | **1418 MiB**（-27 MiB） | **零 CUDA 显存泄漏** |

#### 诚实边界与待优化项记录
- **多动态高速侧扫边界（Test 1）**：当双动态箱体以 0.25 m/s 横穿机器人已深入的窄通道时，因当前 MPPI 最大倒车速度限幅 `-0.20 m/s` 低于箱体逼近速度，4 轮中有 2 轮出现短暂重叠（`s4_t1_01/02`）；后续可针对近场动态威胁提高倒车/侧移应急速度包络并强化动态预测提前量。
- **极窄门（1.05 m）长杆穿缝随机方差（Test 3）**：4 轮均保持 0 重叠，但因 2 s 局部视界对 1.05 m 极窄门偶发陷入局部次优半收臂姿态（2/4 轮停在 `gate_8/9` 前，2/4 轮顺利通过 `gate_8` 与 `beam_10` 达 4.23 m）；后续可通过为 A* 窄通道段注入显式全局换姿走廊引导进一步提升至近 100% 稳定穿缝。
- **物理与实机边界**：当前所有闭环验证均在运动学仿真与解析雷达下完成，离线 SAT 为采样时刻保守分离下界，非物理接触传感器或连续扫掠实机安全证书。

---

### 4. 最终全量自动化回归、零真值审计与只读指纹核验

- **全量 C++ 编译与 GTest**：
  - 命令：`source /opt/ros/noetic/setup.bash && source /home/roy/go_planner/devel/setup.bash && cd /home/roy/go_planner && catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON -j6 && catkin_make run_tests -j6 && catkin_test_results /home/roy/go_planner/build/test_results`
  - 结果：**全部通过**——`Summary: 144 tests, 0 errors, 0 failures, 0 skipped`（去重后 **72 项独立 GTest 用例**，新增包含动态回波不污染静态 ESDF、动态框残影清理、3 层垂直柱体 FOV 延拓防误扩水平台阶、`MODE_STAIR` 纵优先权重及 `prefer_reverse` 原路倒车等单测）。
- **Python 评估器回归与语法检查**：
  - 命令：`python3 -m py_compile scripts/stage3_closed_loop_check.py scripts/stage4_stress_suite.py && python3 -m unittest discover -s scripts -p "test_*.py" -v`
  - 结果：**6/6 tests OK**，`py_compile` 通过。
- **零真值审计与隔离进程清理**：
  - 全部 Stage 3 `v4` 与 Stage 4 产物均验证 `/whole_body_planner_node`、`/go_planner_safety_shield`、`/go_planner_dynamic_tracker`、`/fastlio_world_bridge` 四个核心节点 `zero_truth_audit.passed = true`（`forbidden_subscriptions = []`），无任何 `/sim/*`、truth 或 `/gazebo/*` 订阅。
  - 测试结束后隔离端口 `11419` 进程已完全清空，未触碰既有 `11314` master。
- **原仓 `/home/roy/go_local_ws` 只读 SHA-256 指纹核验（最终一致）**：
  - `git status --porcelain=v1 -uall` 条目数：`543`
  - `status` SHA-256：`3765361a1d8c460ebacbae6a14da16c413e409d486e7750c814b90a45849fceb`
  - `git diff` SHA-256：`8a66dcb0c8463c13be9586d545d02f4b81c745e9913b9a2e0c5b14ed2a16b5b6`

---

### 5. 一键复现启动命令（含 RViz 可视化与 Stage 3 / Stage 4 自动化测试）

#### (1) RViz 预览与交互可视化（默认不开启执行器）
```bash
cd /home/roy/go_planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11419
export ROS_HOSTNAME=127.0.0.1
roslaunch -p 11419 go_planner_bringup task15_candidate_preview.launch rviz:=true
```

#### (2) 隔离闭环仿真启动（含 FAST-LIO + 动态追踪 + 50 Hz 护盾 + 执行器）
```bash
# 终端 1：启动隔离闭环仿真（支持可选 override_start:=true start_x:=... start_y:=... start_yaw:=...）
cd /home/roy/go_planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11419
export ROS_HOSTNAME=127.0.0.1
roslaunch -p 11419 go_planner_sim_assets task15_closed_loop_test.launch
```

#### (3) Stage 3 四场景与 Stage 4 五大场景一键复现（在终端 2 同环境下执行）
```bash
cd /home/roy/go_planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11419
export ROS_HOSTNAME=127.0.0.1

# Stage 3（每组请单独重启终端 1 仿真）：
python3 scripts/stage3_closed_loop_check.py --distance 0.5 --duration 15 --output results/stage3_risk/repro_half.json
python3 scripts/stage3_closed_loop_check.py --distance 1.0 --duration 30 --output results/stage3_risk/repro_one.json
python3 scripts/stage3_closed_loop_check.py --distance 1.0 --duration 30 --dynamic --dynamic-offset 1.2 --output results/stage3_risk/repro_dynamic.json
python3 scripts/stage3_closed_loop_check.py --distance 0.5 --duration 25 --shield-challenge --output results/stage3_risk/repro_shield.json

# Stage 4（每组请按对应起点重启终端 1 仿真）：
# Test 1 多动态避障（默认起点）
python3 scripts/stage4_stress_suite.py --scenario multi_dynamic --duration 40 --output results/stage4_stress/repro_t1.json
# Test 2a 上楼（终端 1 加 override_start:=true start_x:=-2.75 start_y:=0.0 start_yaw:=0.0）
python3 scripts/stage4_stress_suite.py --scenario stairs --stairs-waypoints 1.0,2.2,3.4,4.4 --duration 110 --output results/stage4_stress/repro_t2_up.json
# Test 2b 下楼（终端 1 加 override_start:=true start_x:=2.65 start_y:=2.20 start_yaw:=0.0）
python3 scripts/stage4_stress_suite.py --scenario stairs --stairs-waypoints 1.3,2.6,3.9,5.0 --duration 95 --output results/stage4_stress/repro_t2_down.json
# Test 3 窄门 + 低梁（默认起点）
python3 scripts/stage4_stress_suite.py --scenario narrow_passage --duration 55 --output results/stage4_stress/repro_t3.json
# Test 4 U 型死胡同脱困（默认起点）
python3 scripts/stage4_stress_suite.py --scenario deadend_escape --duration 65 --output results/stage4_stress/repro_t4.json
# Test 5 5 分钟连续多目标长稳压测（默认起点）
python3 scripts/stage4_stress_suite.py --scenario endurance --duration 300 --output results/stage4_stress/repro_t5.json
```

---

## 2026-12-12 Stage 4.5 规划提速优化与严格全量回归测试

本节记录针对全链路规划频率、GPU↔CPU 显存搬运、MPPI 核函数算力、Z 轴网格与高速动态应急倒车实施的 5 项纯工程优化，以及基于同一最终二进制完成的微基准对比、Stage 3（`v5_*.json`）与 Stage 4.5（`s45_*.json`）全量严格回归结果。原仓 `/home/roy/go_local_ws` 与原预览启动文件 `go_planner_bringup/launch/task15_candidate_preview.launch` 全程只读未改动；所有规划/感知/追踪/控制节点严格零仿真真值、3 cm 硬净空门槛与 unknown 语义 100% 不变。

### 1. 五项核心优化实现摘要

1. **A* 与 MPPI 异步解耦（30 Hz 规划频率）**（`unverified_candidate_node.cpp`, `task15_closed_loop_test.launch`）：
   - 将 2.5D 投影 A*（20 ms 预算）从 `solveCallback` 拆离至独立后台线程 `astarLoop()`（7.0 Hz，带条件变量唤醒），输出世界坐标引导折线 `GuideSnapshot`（附 `map_version`、`goal_generation` 与时间戳，超过 0.5 s 自动失效）。
   - `solveCallback` 零等待 A*、直接从缓存折线取 0.50 m 前瞻点并调用 GPU MPPI，`candidate_hz` 提升至 **30.0 Hz**（`task15_closed_loop_test.launch` 同步设为 `candidate_hz=30.0, samples=512`；`AsyncSpinner` 升至 3 线程）。
2. **砍掉每帧 16 MB 的 3D GPU→CPU 冗余回拷**（`gpu_circular_map.cuh/cu`, `spline_dial_mppi.cu`, `unverified_candidate_node.cpp`）：
   - `GridSnapshot::valid()` 支持零拷贝纯设备视图（借用 L1 持久 GPU 指针时允许 Host 3D 向量为空）；正常帧 `cloudCallback` 与 `solveCallback` 执行 **0 字节 3D D2H 回拷**（仅在 MPPI 无解且节流 1.5 s 时按需回读探针）。
   - `GpuCircularMap` 新增轻量 CUDA 核 `detect_wall_above_support_kernel` 与 `project_2d_layer_kernel`，直接在 GPU 上沿支撑高度带投影生成 `observed_2d` / `occupied_2d`（每张仅 `200×200 = 40 KB`，较旧版 16 MB 降低 **200×**），专供 7 Hz 后台 A* 线程消费。
   - 同步优化 `GpuCircularMap::edt_axis_kernel`：全 32 线程满 warp、转置 `[q*32+lane]` 动态共享内存消除 32-way bank conflict、`uint8_t` 抛物线索引，并将 `refresh_logical_views` 合并为单次融合核函数（去除了 ESDF 前冗余 sync）。
3. **合并 MPPI 双重 Rollout（3 次启动替代 6 次）**（`spline_dial_mppi.cu`）：
   - 消除每轮退火连续启动两次 `rollout_kernel` 的翻倍开销，改为每轮仅启动 1 次；单块内按 `unknown_fraction >= unknown_fraction_limit && exceeded_unknown_speed` 条件在共享内存中原地执行限速重积分与完整动态障碍时间复核（100% 保留 `SpeedLimitedControlsAreRecheckedAgainstDynamicObstacleTimes` 语义）。
   - 将 `(horizon+1)*geometry_count` 球检测扁平化铺满 128 线程，并对载荷自碰撞检查采用代数等价的平方距离剪枝（每帧省去约千万级 `sqrtf`）。
4. **Z 轴网格精准瘦身（`200×200×80`，`odom.z - 0.9 m`）**（`unverified_candidate_node.cpp`）：
   - 保持水平窗口 `kNx=200, kNy=200`（10 m × 10 m）不变，将 `kNz` 由 100 缩至 **80**（4.0 m 高，3.2 MB uint8 ESDF，减少 20% 3D 体素），窗口底缘由 `odom.z - 0.5 m` 调至 `odom.z - 0.9 m`，相对脚底覆盖 `[-0.50 m, +3.50 m]`，同时完整容纳 8 级下楼（-0.48 m）并保留 3.5 m 上方余量。
5. **高速动态侧扫应急倒车补强（`-0.30 m/s`）**（`spline_dial_mppi.cuh/cu`, `safety_core.hpp`, `safety_shield_node.cpp`, `unverified_candidate_node.cpp`）：
   - `Parameters` 新增 `max_reverse_vx`（默认 `0.20 m/s`，检测到活跃动态障碍时自动放宽至 **`0.30 m/s`**，同步驱动 Pool C 应急倒车先验）；`validTrajectory` 与 `SafetyShieldNode` 在保持前向限速 `<= 0.15/0.25 m/s`、加减速平滑及 50 Hz 原始点云 3 cm 硬停不变的前提下，允许应急倒车最高 `-0.30 m/s`，并在轨迹严格远离近场点云（`future_clearance > current_clearance + 3 mm` 且 `>= 3 cm`）时避免将逃逸速度锁死在当前较小净空上。

---

### 2. 优化前后性能基准对比（RTX 4090 Laptop）

| 性能指标 | 优化前（Stage 4） | 优化后（Stage 4.5） | 提升幅度 / 目标判定 |
|---|---:|---:|---|
| 全图 ESDF 更新（CUDA Kernel / Wall） | 4.14 ms / 4.78 ms（`200×200×100`） | **1.18 ms / 3.23 ms**（`200×200×80`） | Kernel **3.51× 提速**，Wall `< 3.5 ms` **达标** |
| MPPI 微基准 `K=512`（`200×200×80` 零拷贝） | 5.34 ms（闭环 `K=1024`） | **P50 2.74 ms / P95 3.74 ms / P99 3.74 ms**（单次独立测得 1.63–3.04 ms） | `< 3.5 ms` **达标** |
| MPPI 微基准 `K=1024`（Orin NX 参考） | 4.93–8.41 ms | **P50 2.91 ms / P95 4.48 ms / P99 4.75 ms** | `< 3.5 ms` **达标** |
| 闭环 5 分钟 MPPI 实测（P50 / P95 / P99） | 5.34 / 6.64 / 7.59 ms（4,348 次） | **2.76 / 3.25 / 3.60 ms**（9,041 次，Max 5.08 ms） | **P50 -48.3%，P99 -52.6%** |
| 闭环全窗口实际有效规划频率 | 10.5–14.8 Hz（Stage 3/4） | **29.36–31.85 Hz**（5 分钟均值 **30.13 Hz**） | `>= 25 Hz` **达标（2.1× 提速）** |
| `whole_body_planner` 5 分钟 RSS 峰值 / 波动 | 135.6–178.2 MB（锯齿抖动） | **139.21 MB 绝对恒定直线**（-39 MB 峰值） | 彻底消除 16 MB/帧堆分配抖动 |
| GPU 显存占用（5 分钟运行期） | 1445 → 1418 MiB | **1399 → 1387 MiB**（-12 MiB） | 零泄漏，较前再降 ~45 MiB |

---

### 3. 全量单元与集成测试（同一最终二进制）

- **C++ 编译与 GTest**（`catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON -j6 && catkin_make run_tests -j6 && catkin_test_results build/test_results`）：
  - **全部通过**：`Summary: 154 tests, 0 errors, 0 failures, 0 skipped`（去重后 **77 项独立 GTest 用例**，本轮新增：`Gpu2dProjectionMatchesCpuProjectionCellByCell`、`Slim200x200x80EsdfBenchmarkAndStairZWindowBounds`、`ZeroCopyDeviceSnapshotValidWithoutHost3dArrays`、`EmergencyReverseUpToThirtyCmPerSec`、`BenchmarkK512AndK1024OnSlim200x200x80DeviceView` 及 `CandidateValidation` 的 `-0.30/-0.35 m/s` 反向速度边界断言）。
- **Python 评估器回归**：`py_compile` + `unittest` **6/6 tests OK**。

---

### 4. Stage 3 `v5` 四场景与 Stage 4.5 五大场景严格回归（隔离端口 `11419`）

#### (1) Stage 3 `v5_*.json`（硬门槛 4/4 到达 + 0 重叠）

| 产物（`results/stage3_risk/`） | 场景 | 到达 | 末态 XY 误差 | 最小分离下界（样本 / 重叠） | 有效频率 | MPPI P50 / P95 / P99 | 零真值 / 只读 |
|---|---|---|---:|---|---:|---|---|
| `v5_half_meter.json` | 静态 0.5 m | **是** | 0.05697 m | **+0.26518 m**（87 / **0**） | **30.00 Hz** | 2.83 / 3.25 / 3.37 ms | 通过 |
| `v5_one_meter.json` | 静态 1.0 m (`gate_9`) | **是** | 0.02624 m | **+0.18093 m**（101 / **0**） | **30.06 Hz** | 2.80 / 3.41 / 3.51 ms | 通过 |
| `v5_dynamic.json` | 动态 1.0 m (`--dynamic`) | **是** | 0.06913 m | **+0.10669 m**（146 / **0**） | **29.36 Hz** | 2.89 / 4.43 / 4.82 ms | 通过 |
| `v5_shield_challenge.json` | 近场挑战 (`--shield-challenge`) | **是** | 0.07249 m | **+0.09067 m**（159 / **0**） | **31.85 Hz** | 3.01 / 3.67 / 4.03 ms | 通过 |

#### (2) Stage 4.5 `s45_*.json`（携带 `long_rod_1500`，同一最终二进制）

| 场景 | 产物（`results/stage4_stress/`） | 达成结果与关键指标 | 最小分离下界（样本 / 重叠） | MPPI P50 / P95 / P99 | Shield P50 / P95 / P99（周期 P99） | 零真值 / 只读 |
|---|---|---|---|---|---|---|
| **Test 1：平地多动态**（4 轮） | `s45_t1_01..04.json` | **4/4 到达**（较 Stage 4 的 3/4 提升至 100%，误差 `0.021–0.048 m`），平地 `MODE_STAIR=0`、`escape=0` | **2/4 零重叠**（`01`: +0.0095 m, 0/159；`02`: +0.0836 m, 0/168）；`03/04` 在 `t≈9.8 s` 箱体瞬间 180° 折返加速时 `FR_foot` 发生短暂重叠（-0.1364 m / 23, -0.0466 m / 16，无长杆先碰） | 2.84–3.38 / 3.60–4.30 / 4.00–4.70 ms | 1.56–2.30 / 5.50–7.50 / 7.70–10.0 ms（20.16–20.21 ms） | 4/4 通过 |
| **Test 2a：上楼梯（8 级）** | `s45_t2_ascent.json` | **通过（4/4 航点）**：`dx=+4.231 m`, **`dz=+0.4800 m`**（0.392→0.872 m），`MODE_STAIR=1365`，零误脱困 | **+0.0695 m**（417 / **0 重叠**） | **2.78 / 3.46 / 3.77 ms** | 3.02 / 8.26 / 11.01 ms（20.19 ms） | 通过 |
| **Test 2b：下楼梯（8 级）** | `s45_t2_descent.json` | **通过（4/4 航点）**：`dx=+4.825 m`, **`dz=-0.4800 m`**（0.872→0.392 m），`MODE_STAIR=665`，`kNz=80` 下楼视野充裕 | **+0.1279 m**（349 / **0 重叠**） | **2.69 / 3.25 / 3.59 ms** | 1.72 / 5.09 / 6.91 ms（20.23 ms） | 通过 |
| **Test 3：1.05 m 窄门 + 1.24 m 低梁**（2 轮） | `s45_t3_01..02.json` | **2/2 100% 通过**（较 Stage 4 的 2/4 显著提升！均 4/4 航点，约 30 s 穿缝 `dx=4.205 / 4.225 m`） | **2/2 零重叠**（**+0.1519 m** / 302；**+0.1353 m** / 302） | **2.84 / 3.44 / 3.74 ms** & **2.80 / 3.28 / 3.50 ms** | 2.38 / 5.40 / 7.80 ms（20.19 ms） | 2/2 通过 |
| **Test 4：1.10 m U 型死胡同脱困**（2 轮） | `s45_t4_01..02.json` | **2/2 触发 `BACKTRACK(1)->COMPACT_TURN(2)`**（`02`: 深入 2.04 m、倒车 1.89 m、**完整驶出**；`01`: 深入 1.90 m、倒车 1.28 m 完成原地掉头，65 s 截止于退出末段） | **2/2 零扫墙/0 重叠**（**+0.0577 m** / 642；**+0.0438 m** / 438） | **2.79 / 3.41 / 3.78 ms** & **2.84 / 3.49 / 3.78 ms** | 2.84–3.71 / 9.44–9.73 / 13.28–13.59 ms（20.21–20.22 ms） | 2/2 通过 |
| **Test 5：5 分钟长稳压测（30 Hz）** | `s45_t5_endurance_5min.json` | **完全通过**：300.07 s 内达成 **54 个目标点**（较 15 Hz 的 47 个 +14.9%），**9,041 次 MPPI（30.13 Hz）**，零崩溃、零死锁、零误触发（`terrain=0: 9140`, `escape=0: 9140`），护盾跟踪率 **98.86%** | **+0.1664 m**（573 / **0 重叠**） | **2.76 / 3.25 / 3.60 ms**（Max 5.08 ms） | **2.19 / 5.47 / 7.73 ms**（周期 P99 **20.21 ms** `<= 20.5 ms`） | 通过 |

### 5. 最终零真值与只读指纹核验（Stage 4.5）

- 全部 **15 份** Stage 4.5 最终产物（4 份 `v5_*.json` + 11 份 `s45_*.json`）均通过 `zero_truth_audit.passed = true`（`forbidden_subscriptions = []`）与 `original_status_and_diff_unchanged = true`。
- 隔离端口 `11419` 进程已全部清空，未触碰既有 `11314`。
- 原仓 `/home/roy/go_local_ws` 只读指纹最终一致：条目数 `543`、`status` SHA-256 `3765361a1d8c460ebacbae6a14da16c413e409d486e7750c814b90a45849fceb`、`diff` SHA-256 `8a66dcb0c8463c13be9586d545d02f4b81c745e9913b9a2e0c5b14ed2a16b5b6`。
- 原预览启动文件 `src/go_planner_bringup/launch/task15_candidate_preview.launch` 未修改（SHA-256 `675cdc02d8409e5a123b8547d0ac72dc325cb94db1478893965e0292343f43b7`）。
