# `go_planner` 代码与生效参数快照（AI 审阅精简版）

> 严格只读快照（2026-12-14）。硬约束：`/home/roy/go_local_ws` 与 `11314` 端口只读不触碰；3 cm 硬净空红线绝不放松；规划/追踪/护盾零 `/sim/*` 真值订阅；`task15`（`prefer_low_longitudinal_narrow = false`）零退化。

---

## 1. 当前环境与测试基线

- **Git 状态**：`/home/roy/go_planner` 当前目录非 Git 仓库（`git status -s` 返回 `fatal: 不是 git 仓库`）。
- **最近 5 项核心改动摘要**：
  1. `robot_kinematics.cuh` + `spline_dial_mppi.cu`：重构同伦 XZ 矢状面姿态对（`kHomotopicLowLongArm` / `kHomotopicVertArm`）并注入 MPPI 先验池 A/B/C。
  2. `unverified_candidate_node.cpp`：解除脱困状态机 `arm_goal_weight = 25.0f` 暴力强拉，统一温和先验（`2.5–3.5`），`BACKTRACK` 保持进入前安全臂姿（低梁区回落低姿）。
  3. `deadend_escape_fsm.hpp`：加固 `BacktrackBudget`，增加 `recordBacktrackResult(actual, timed_out)`（超时至少扣 `0.25 m`）与 `consecutive_no_progress_attempts <= 3` 熔断上限。
  4. `go2w_mujoco_sim.py`：新增爬坡反静摩擦失速积分补偿 `_vx_trim`（仅 `cmd_vx >= 0.06 && v_act < 0.06` 激活，平地即刻归零）。
  5. `fastlio_world_bridge.py`：对 `dt <= 0.0` 偶发重复/乱序时间戳限频丢弃，不再误锁死 `estimator_healthy = False`。
- **单测基线**：
  - C++ GTest：**`212 / 212` PASS**（`0 errors / 0 failures / 0 skipped`，含同伦 XZ 包络与零位移预算单测）。
  - Python 单测：**`8 / 8` OK**（`test_stage3_observer_evidence.py` 6 项 + `test_fastlio_world_bridge.py` 2 项）。
- **1F 场景主要障碍物精确坐标与高度表**（[build_task1_scene.py](file:///home/roy/go_planner/src/go_planner_sim_assets/mujoco/scenes/build_task1_scene.py#L284-L372)，起点 `(1.0, 0.0, 0.438)` → 1F 楼梯口 `(15.0, 2.3)`）：

| 障碍物 | X 范围 (m) | Y 范围 (m) | Z 范围 (m) | 几何特征 |
|---|---:|---:|---:|---|
| 非对称门低门楣 `f1_asym_door_low_lintel` | `2.40 ~ 2.74` | `-0.10 ~ +0.60` | `1.15 ~ 2.45` | 门宽 `1.20 m` (`y ∈ [-0.60, +0.60]`)，北半低楣 `1.15 m` |
| 非对称门右挡板 `f1_asym_door_low_baffle` | `2.40 ~ 2.74` | `-0.60 ~ -0.32` | `0.00 ~ 0.75` | 右侧低挡板，上方 `z > 0.75 m` 留长杆 3D 扫掠窗 |
| 悬挂电视 `f1_hanging_tv_body` | `4.11 ~ 4.29` | `-0.82 ~ +0.82` | `1.18 ~ 1.90` | 底部净空 `1.18 m` |
| 矮墩 `f1_pillar_short_c` / `short_n` | `6.04~6.46` / `7.74~8.16` | `-0.66~-0.24` / `0.85~1.27` | `0.00 ~ 0.70` | 高度 `0.70 m`，底盘绕行、木杆可从上方掠过 |
| **悬空横梁 `f1_crossbeam_bar`** | **`6.85 ~ 7.15`** | **`-1.05 ~ +1.05`** | **`0.95 ~ 1.15`** | **底面 `0.95 m`（当前阻塞点）**，两侧立柱 `y ∈ ±[1.05, 1.25]` (`z ≤ 1.25 m`) |
| 30° 斜撑柱 `f1_pillar_diag_strut` | 中心 `7.80` (`±0.11`) | `-1.08 → -0.10` | `0.00 → 1.70` | `rpy=(-0.5236, 0, 0)`，下宽上窄斜柱 |
| `0.03 m` 门槛 + `1.12 m` 窄框 | `9.04 ~ 9.36`（坡 `8.84~9.56`） | 净宽 `-0.56 ~ +0.56` | 坡顶 `0.03` / 框高 `2.45` | 两侧满高墙强制穿行，`1:10` (`5.7°`) 橡胶坡道 |
| `1.08 m` 连续 S 弯 | `10.40 ~ 14.10` | 入口 `±0.54` → 转折 `x∈[11.02,12.10]` → 出口 `y∈[1.76,2.84]` | `0.00 ~ 2.20` | 顶部开阔，两次 90° 急弯 |
| 斜靠白板 `f1_whiteboard_panel` | 中心 `15.35` | 中心 `0.82`（宽 `1.12`） | `0.00 ~ 1.66` | 位于楼梯口南侧（避开 `y ∈ [1.50, 3.10]`） |

---

## 2. 同伦姿态与运动学定义

摘自 [robot_kinematics.cuh:L83-L99](file:///home/roy/go_planner/src/go_planner_common/include/go_planner_common/robot_kinematics.cuh#L83-L99) 与 [unverified_candidate_node.cpp:L995-L1003](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L995-L1003)：

```cpp
// go_planner_common::robot_kinematics.cuh (L96-L99)
// 同伦 XZ 矢状面姿态对 (base_z = 0.438 m, pitch = 0 标定)：
//   kHomotopicLowLongArm: rod_z = [0.840, 0.840] m, max|y_surface| = 0.1984 m, min_self = +0.0850 m
//   kHomotopicVertArm:    rod_z = [0.274, 1.607] m, max|y_surface| = 0.2024 m, min_self = +0.0415 m
//   线性过渡 max|y_surface| = 0.2034 m; 独立限速过渡 max|y_surface| = 0.2066 m <= 0.22 m; 全程 min_self >= +0.0415 m
constexpr double kHomotopicLowLongArm[6] = {
    0.8235, 0.0519, -0.0200, -0.9885, -0.8561, -1.9354};
constexpr double kHomotopicVertArm[6] = {
    0.7724, 0.5492, -0.5199, -0.5286, -0.2992, -1.3756};

// unverified_candidate_node.cpp (L995) — task15 兼容竖杆姿 (z_top = 1.82 m, max|y| = 0.095 m)
constexpr std::array<double, 6> kVertPosArm{{-0.0870, 1.4143, -1.7817, 0.3970, 0.4873, 1.2160}};
```

- **木杆与碰撞球常量**（`long_rod_1500` / `spline_dial_mppi.cu:L177-L190`）：
  - 物理尺寸：`0.045 × 1.50 × 0.045 m`（半厚 `0.0225 m`，挂装 `piper_link6` 下 `xyz=(0,0,0.10)`，`mass = 1.2 kg`）。
  - 表面采样：`sample_payload_surface(geometry, 96, 0.035)`（表面球半径 `r = 0.035 m`，叠加半厚后顶部包络 = `rod_z + 0.0575 m`）。
  - 底盘 3 球：`x_base ∈ {-0.22, 0.0, +0.22}`，`r = 0.26 m`；连杆 0..6 球半径 `{0.095, 0.060, 0.060, 0.055, 0.050, 0.045, 0.040} m`；自碰撞下限 `min_self_clearance = 0.02 m`；硬净空红线 `required_clearance = 0.03 m`。

---

## 3. 50 Hz 安全护盾与底层死区

### 3.1 `protectionScale()`（[safety_core.hpp:L139-L148](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/safety_core.hpp#L139-L148)）
```cpp
inline double protectionScale(double clearance){return std::clamp((clearance-.03)/.07,0.,1.);}
inline bool startupEscapeAllowed(bool from_rest,double current_clearance,
    double preview_min_clearance,double preview_end_clearance){
  return from_rest&&current_clearance<.03&&
         preview_end_clearance>current_clearance+.003&&
         preview_min_clearance>=current_clearance-.002;
}
```

### 3.2 速度与 6 轴关节耦合缩放（[safety_shield_node.cpp:L199-L226](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L199-L226)）
```cpp
const bool nominal_escaping=(nominal_future_clearance>current_clearance+.003&&nominal_future_clearance>=.03);
const bool nominal_startup_escape=startupEscapeAllowed(from_rest,current_clearance,
    nominal_future_clearance,nominal_end_clearance);
const double nominal_clearance=nominal_escaping?nominal_future_clearance:std::min(current_clearance,nominal_future_clearance);
double clearance=nominal_clearance,scale=protectionScale(clearance);
if(nominal_startup_escape)scale=std::max(scale,.35);
if(scale==0.){halt("raw_cloud_below_clearance_force_replan",true,clearance);return;}
const geometry_msgs::Twist requested=command;
for(int attempt=0;attempt<3;++attempt){
  command=requested;
  command.linear.x=previous_.linear.x+std::clamp(scale*requested.linear.x-previous_.linear.x,-.5*dt,.5*dt);
  command.linear.y=0.0;
  command.angular.z=previous_.angular.z+std::clamp(scale*requested.angular.z-previous_.angular.z,-.8*dt,.8*dt);
  for(int j=0;j<6;++j){
    target_dq[j]=scale*std::clamp(desired.dq[j]+2.*(desired.q[j]-arm_[j]),-.8,.8);
    dq[j]=previous_dq_[j]+std::clamp(target_dq[j]-previous_dq_[j],-2.*dt,2.*dt);
    q[j]=arm_[j]+dq[j]*dt;
  }
  ... // 8x0.025 s = 0.20 s 预览校验；不通过则按 protectionScale(clearance) 重缩
}
```

### 3.3 MuJoCo 底层速度死区与反失速逻辑（[go2w_mujoco_sim.py:L323-L349](file:///home/roy/go_planner/src/go_planner_sim_assets/scripts/go2w_mujoco_sim.py#L323-L349)）
```python
settled = self.data.time >= self.settle_duration_s
if settled:
    if abs(cmd_vx) > 0.015:
        yaw = float(self.base_euler[2])
        v_act = float(np.cos(yaw) * self.data.qvel[0] + np.sin(yaw) * self.data.qvel[1])
        if cmd_vx >= 0.06 and v_act < 0.06:
            self._vx_trim = float(min(0.16, self._vx_trim + 0.01 * 0.45 * (cmd_vx - v_act)))
        else:
            self._vx_trim = float(max(0.0, self._vx_trim - 0.01 * 0.40))
        if cmd_vx > 0.0:
            eff_vx = 0.115 + 1.05 * (cmd_vx + self._vx_trim)
        else:
            self._vx_trim = 0.0
            eff_vx = -(0.185 + 1.05 * abs(cmd_vx))
    else:
        self._vx_trim = 0.0
        eff_vx = 0.0
    eff_wz = 1.15 * cmd_wz if abs(cmd_wz) > 0.02 else 0.0
```

---

## 4. 规划器脱困状态机与臂姿权重

### 4.1 状态切换条件与臂姿权重（[unverified_candidate_node.cpp:L1034-L1580](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1034-L1580)）

- **IDLE**：
  - `sharp_sbend_enter_cond`：`use_low_long_mode && overhead_clear_sustained(>=0.40s) && dist_to_user_goal>0.35 && guide_local_clearance_2d_m<0.60 && (yaw_err_abs>0.55 || consecutive_mppi_failures_>=3)` 持续 `>= 0.25 s` → 置 `vert_in_low_long_active_ = true`。
  - `initial_low_long_stow`：`want_low_long_idle && max_arm_err_vert > 0.35 && pose_history_.size() <= 1` → `arm_base_scale_idle = 0.05`、`arm_goal_weight = 60.0f`、`w_arm_vel = 0.05f`、`smoothness_weight = 0.10f`、`control_noise[3..8] >= 0.55f`。
  - 常规低姿巡航（`!initial_low_long_stow`）：`arm_base_scale_idle = 1.0`、`arm_goal_weight = (max_arm_err_vert > 0.35) ? 12.0f : (narrow_ahead ? 6.0f : 4.5f)`；竖杆 S 弯（`allow_vert_in_low_long`）：`arm_goal_weight = 2.0f`、`control_noise[3..8] >= 0.35f`。
  - 停滞触发（`IDLE -> IN_PLACE_ADJUST` when `use_low_long_mode`）：`WholeBodyProgressWatchdog` 平地 `3.0~4.5 s` 无净进展（新目标 `2.5 s` 宽限，动态障碍冻结），或 `astar_blocked / consecutive_mppi_failures_ >= 6` 持续 `1.2 s`。
- **IN_PLACE_ADJUST**（[L1206-L1254](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1206-L1254), [L1545-L1557](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1545-L1557)）：
  - `need_vert_in_place = overhead_clear && (in_place_yaw_err > 0.55 || consecutive_mppi_failures_ >= 3)` → `target_arm = need_vert_in_place ? active_vert_arm : kHomotopicLowArm`。
  - 参数：`max_reverse_vx = 0.0f`、`max_vx = 0.65 * parameters_.max_vx`、`max_wz >= 0.50f`、`goal_yaw_weight = 5.0f`、**`arm_goal_weight = 3.0f`**、`control_noise[3..8] >= 0.35f`。
  - 退出：正向位移 `>= 0.12 m` → 回 `IDLE`；超时 `4.5 s` 且 `backtrack_budget_.canBacktrack()` → `FIND_BACKTRACK`，否则写软 Tabu 并回 `IDLE`。
- **FIND_BACKTRACK / BACKTRACK**（[L1295-L1358](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1295-L1358), [L1558-L1566](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1558-L1566)）：
  - 臂目标：`escape_backtrack_arm_ = (use_low_long_mode && !overhead_clear) ? kHomotopicLowArm : start.arm`。
  - 参数：`max_reverse_vx = 0.10f`（低姿模式）、`w_wz = 0.5f`、`goal_yaw_weight = 1.0f`、**`arm_goal_weight = (!overhead_clear && use_low_long_mode) ? 3.5f : 2.5f`**。
  - 退出：超时 `4.0 s`、退距达 `backtrack_round_limit_m_` 或到路径点 → `recordBacktrackResult(retreated_m, backtrack_timeout)`、裁切 `pose_history_` → `COMPACT_TURN`。
- **COMPACT_TURN**（[L1360-L1386](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1360-L1386), [L1567-L1579](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1567-L1579)）：
  - `compact_allow_vert = overhead_clear && (!use_low_long_mode || (in_narrow_corridor && (fabs(rem) > 0.55 || consecutive_mppi_failures_ >= 3)))`。
  - 参数：`max_reverse_vx = 0.0f`（低姿模式）、`goal_yaw_weight = 6.0f`、**`arm_goal_weight = use_low_long_mode ? 3.0f : 1.0f`**、`max_wz >= 0.5f`；`|rem| <= 0.35` 或超时 `10.0 s` 回 `IDLE`。

### 4.2 `isOverheadClear()` 与 `BacktrackBudget`（[deadend_escape_fsm.hpp:L45-L59, L224-L280](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L45-L59)）
```cpp
inline bool isOverheadClear(double robot_x, double robot_y, double z_base,
                            const std::vector<std::array<float, 3>>& obstacle_points,
                            double radius_xy = 0.85) {
  const double r2 = radius_xy * radius_xy, z_lo = z_base + 0.45, z_hi = z_base + 1.95;
  for (const auto& p : obstacle_points) {
    if (p[2] < z_lo || p[2] > z_hi) continue;
    const double dx = p[0] - robot_x, dy = p[1] - robot_y;
    if (dx * dx + dy * dy <= r2) return false;
  }
  return true;
}

struct BacktrackBudget {
  double max_single_m{0.45}, max_cumulative_m{0.80}, forward_reset_m{0.50}, min_timeout_charge_m{0.25};
  int max_no_progress_attempts{3}, consecutive_no_progress_attempts{0};
  double cumulative_used_m{0.0};
  // observeIdleProgress(): 距终点缩短 >= 0.50 m 时清零 cumulative_used_m 与 consecutive_no_progress_attempts
  // canBacktrack(0.08): (consecutive_no_progress_attempts < 3) && (min(0.45, 0.80 - cumulative_used_m) >= 0.08)
  // recordBacktrackResult(actual, timed_out): cumulative_used_m += (timed_out ? max(actual, 0.25) : max(0, actual)); ++attempts;
};
```

---

## 5. 生效 Launch 参数（[task1_mujoco_rviz.launch](file:///home/roy/go_planner/src/go_planner_bringup/launch/task1_mujoco_rviz.launch)）

| 节点 | 参数 | 生效值 |
|---|---|---|
| 全局 args | `candidate_hz` / `max_speed` / `samples` / `nominal_base_height` | `30.0` / `0.14` / `512` / `0.439` |
| `/fastlio_world_bridge` | `maximum_vertical_excursion` | `3.5` |
| `/go2w_move_bridge` | `drive_direction_policy` / `max_vx` / `max_vy` / `max_vyaw` / `watchdog_s` | `bidirectional` / `0.30` / `0.15` / `0.40` / `0.30` |
| `/whole_body_planner_node` | `payload_name` / `publish_clearance_checked` / `filter_self_returns_in_map` | `long_rod_1500` / `true` / `false` |
| `/whole_body_planner_node` | `candidate_hz` / `samples` / `iterations` / `max_vx` / `max_vy` / `base_height_m` | `30.0` / `512` / `3` / `0.14` / `0.0` / `0.439` |
| `/whole_body_planner_node` | `prefer_low_longitudinal_narrow` / `soft_clearance_m` / `w_soft_clearance` | `true` / `0.17` / `48.0` |
| `/whole_body_planner_node` | `smoothness_weight` / `w_wz` / `arm_goal_weight` / `w_arm_vel` | `0.60` / `0.22` / `0.05` / `0.22` |
| `/go_planner_safety_shield` | `enable_actuation` / `max_speed_m_s` / `max_reverse_speed_m_s` / `nominal_base_height` | `true` / `0.14` / `0.30` / `0.439` |

---

## 6. 待解决阻塞点

详见 [stuck_diagnosis_crossbeam.md](file:///home/roy/go_planner/docs/stuck_diagnosis_crossbeam.md)：当前在 1F `0.95 m` 悬空横梁前的卡死由两项耦合根因导致——（1）`kHomotopicLowLongArm` 平机身标定 `rod_z = 0.840 m` 叠加 MuJoCo 实机 `-5.34°` 抬头俯仰后，木杆上表面包络顶入横梁底面 `~0.036 m` 净空区；（2）50 Hz 护盾 `protectionScale()` 在 `[0.03, 0.10] m` 内线性衰减至 `~0.086×`，把 MPPI 合法指令压成 `cmd_vx ≈ 0.0095 m/s`、`cmd_wz ≈ -0.0166 rad/s`，全部落入 `go2w_mujoco_sim.py` 的 `0.015 m/s` / `0.02 rad/s` 执行死区而原地冻结。
