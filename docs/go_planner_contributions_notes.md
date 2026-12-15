# 方法主张与代码核对

**核心主张**　携带长杆时，底盘中心线相同的两次转弯可能有不同的碰撞结果。系统根据上方净空和前方转弯调整持杆偏好，在预测的地形姿态下联合搜索底盘与机械臂动作，再对即将下发的指令做独立点云检查。

## 论文图注建议

**中文**　地形与净空约束下的长杆搬运规划。（a）近窄远宽的两个点云窗口估计上方净空。规划器结合转弯需求设置持杆偏好，并沿候选轨迹更新底盘支撑高度与姿态。（b）混合动作先验使局部规划器能够比较行进变姿、停步调臂与条件性回退。同一底盘路径上，提前倾杆可缩小水平扫掠范围，避开门柱。（c）执行前，安全层根据最新配准点云复核名义轨迹和受加速度限制的指令预览，必要时降速、停驻或请求重规划。图中轨迹为机制示意。

**English**　Terrain- and clearance-aware planning for long-object transport. (a) Two spatial windows estimate overhead clearance. Turn geometry informs posture selection, while local support determines base height, roll and pitch along each rollout. (b) Motion priors let the planner compare moving, folding in place and conditional retreat. For the same base path, tilting the rod reduces its horizontal sweep at a corner. (c) The execution layer checks both nominal motion and acceleration-limited commands against registered points and can slow, hold or request replanning. Trajectories are schematic.

## 代码与表述边界

| 可核实的设计 | 对应实现 |
|---|---|
| 近区纵向 −0.85 至 +0.65 m，半宽 0.32 m，至少 3 点。远区 +0.65 至 +1.55 m，半宽 0.72 m，至少 5 点。高度带分界 1.25 m、1.85 m。Task1 平地模式还结合转角、净宽、受阻状态和持续时间，开放空间不自动触发竖杆。 | [净高估计与姿态门控](../src/go_planner_runtime/src/unverified_candidate_node.cpp#L1024) · [高度带](../src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L60) |
| 512 条候选中，358 条名义探索，51 条巡航与变姿，51 条固定底盘变姿，52 条条件性回退。回退先验关闭时名义类增至 410。分配描述适用于当前启用混合先验和噪声的配置。 | [采样分配](../src/go_planner_mppi/src/spline_dial_mppi.cu#L265) · [倒车门控](../src/go_planner_runtime/src/unverified_candidate_node.cpp#L1640) |
| 每个预测步先查询支撑面，再重算全身几何。杆端随刚性安装关系运动。离散检查包含环境、预测动态障碍和杆对底盘及近端臂段的自碰撞。 | [地形更新与几何重算](../src/go_planner_mppi/src/spline_dial_mppi.cu#L469) · [自碰撞](../src/go_planner_mppi/src/spline_dial_mppi.cu#L549) |
| 规划器有 9 个控制分量。Task1 配置将侧向速度上限设为零，底盘实际可用前后运动与偏航。图中不声称 9 个控制分量都可独立变化。 | [Task1 配置](../src/go_planner_bringup/launch/task1_mujoco_rviz.launch#L77) |
| 护盾在同一个 0.20 s 窗口内做两次预览。正常跟踪附加一条首步沿用上一底盘指令的支路。常规净空规则为低于 3 cm 停驻，3 cm 至不足 10 cm 减速，达到 10 cm 全速比例。数据时效与跟踪检查仍可能否决。 | [受限指令预览](../src/go_planner_control/src/safety_shield_node.cpp#L198) · [速度缩放](../src/go_planner_control/include/go_planner_control/safety_core.hpp#L142) |
| 近接触起步例外要求预览终点净空比当前增加超过 3 mm，过程中最小净空恶化不超过 2 mm，名义与指令预览均须通过。持续退出另有回落限制。 | [起步退出条件](../src/go_planner_control/include/go_planner_control/safety_core.hpp#L150) |
| 原地收臂误差下降可算进展，动态阻挡时冻结计时。恢复可向全局地图添加有时限的 Tabu 惩罚。护盾的布尔重规划请求送回局部求解，不等于写入 Tabu。 | [进展监测](../src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L530) · [Tabu 写入](../src/go_planner_runtime/src/unverified_candidate_node.cpp#L1418) · [重规划回调](../src/go_planner_runtime/src/unverified_candidate_node.cpp#L80) |

## 建议用三组消融检验贡献

| 待检验问题 | 对照与控制变量 | 建议记录 |
|---|---|---|
| 净高和转弯偏好能否减少无效变姿？ | 同一低梁接急弯场景，对比固定持杆偏好和自适应偏好，保持全身验碰不变。 | 杆端最小净空、通过率、姿态切换次数 |
| 混合动作先验能否找到单纯扰动难以产生的动作？ | 相同起点、随机种子和 512 条预算，对比纯名义扰动与混合先验。 | 首条可行轨迹出现时间、连续无解帧数、窄弯通过率 |
| 指令预览能否发现名义检查遗漏的危险？ | 在同一组离线日志上并行重放两种判断，保持实际护盾运行。 | 名义通过但指令被拦截的次数、后续实测净空、停驻时长 |

以上为代码可核实的方法设计和待检验假设。图示不能代替消融实验、连续时间安全证明或文献新颖性比较。
