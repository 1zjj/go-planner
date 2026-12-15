# `/home/roy/go_planner` 只读架构体检报告

- **审计模式**：严格只读（未修改任何源码、配置文件或 launch 文件；原仓 `/home/roy/go_local_ws` 严格未触碰）
- **代码基线**：阶段一（非完整轮足运动学 `max_vy = 0`）+ Stage 4.5（30 Hz 异步 A\* + 零 3D D2H 拷贝 + `200×200×80` 网格）

---

## 问题组 1：全局 2.5D 记忆图与 A\* 接口现状

### 1.1 当前每帧同步给 A\* 的 2D 栅格生成与加锁传递链路

在 [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L429-L625) 中，所有 2D/2.5D 地图生成均在 10 Hz `cloudCallback()` 持有 `map_mutex_` 期间完成：

1. **滑动与支撑更新（CPU）**：
   - `map_.slide(dx, dy, dz)` 与 `support_layer_.slide(dx, dy)`（[L438-L439](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L438-L439)）随机器人移动丢弃离开 `10 m × 10 m` 局部窗口的历史数据；
   - `support_layer_.observe()` 与 `seedDualCylinderFootprint()`（[L549-L558](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L549-L558)）累积当前局部窗的 2.5D 支撑高程；
   - `support_layer_.materialize(...)`（[L577-L578](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L577-L578)）输出 CPU 向量 `support_z / support_valid / support_measured / support_stance / support_interpolated`（各 40,000 格）。
2. **GPU 建图与 2D 投影（每帧仅 3 × 40 KB D2H）**：
   - `map_.integrate_rays()` → `clear_dynamic_boxes()` → `extend_fov_clipped_columns()` → `rebuild_esdf()`（[L559-L566](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L559-L566)）；
   - `map_.compute_wall_above_2d(...)`（[L580-L581](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L580-L581)）回拷 `wall_above_2d`（40 KB）；
   - `deriveTerrainSupport(...)`（[L585-L586](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L585-L586)）在 CPU 计算 `support_roll / support_pitch / stair / near_stair` 并通过 `map_.set_support(...)` 回传 GPU；
   - `map_.project_2d_layer(...)`（[L590-L591](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L590-L591)）在 GPU 沿支撑高度带投影生成 `observed_2d` 与 `occupied_2d`（各 40 KB D2H 回拷）。
3. **跨线程加锁交接（独立双锁架构）**：
   - 锁层次：`map_mutex_`（保护 GPU 地图 + `latest_snapshot_`）→ 内部短暂获取 `astar_input_mutex_`（[L609-L624](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L609-L624)）写入 `astar_input_`（`std::move(observed_2d/occupied_2d)`，拷贝 4 份 40 KB~160 KB 的 support/stair 向量），随后 `astar_cv_.notify_one()`；
   - 7 Hz 后台线程 `astarLoop()`（[L631-L785](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L631-L785)）**完全不获取 `map_mutex_`**，仅短锁 `astar_input_mutex_` 拷贝一份 `AstarInput`、短锁 `mutex_` 读 `odom_/goal_`，计算完毕后短锁 `guide_mutex_` 发布 `latest_guide_`；
   - 30 Hz `solveCallback()` 先短锁 `guide_mutex_` 读 `latest_guide_`（[L846-L855](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L846-L855)），再获取 `map_mutex_` 零拷贝借用 GPU 指针执行 MPPI。

### 1.2 新增 CPU 持久化全局 2.5D 地图（`50 m × 50 m @ 0.10 m`）的最佳融合写入点与零锁竞争方案

- **规模核算**：`500 × 500 = 250,000` 格；单字节层（`observed / occupied / stair / clearance_2d_cm`）各 **250 KB**，`float` 层（`support_z / tabu_penalty`）各 **1.0 MB**，全套 6 层合计仅约 **3.0 MB**（可全驻留 L3 缓存）。
- **最佳写入点（零增加 `map_mutex_` 持有时间、对 30 Hz MPPI 零影响）**：
  - **推荐放在 `astarLoop()` 线程内部，直接消费 `astar_input_` 进行增量融合！**
  - 具体理由：
    1. `cloudCallback()` 在 [L609-L624](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L609-L624) 已经将本帧最新的 2D 切片（`origin_x/y`, `observed_2d`, `occupied_2d`, `support_z`, `support_valid`, `support_measured`, `stair`）打包进 `astar_input_`；
    2. 如果把全局 2.5D 记忆图设为 **`astarLoop()` 线程独有对象**（只在 `input.map_version != last_fused_version` 时将 `200×200 @ 0.05 m` 局部切片下采样/覆盖融合到全局 `500×500 @ 0.10 m` 对应 `100×100` 子块，并只对变化子块 + 膨胀边界重算局部 2D EDT `clearance_2d`），那么：
       - **`cloudCallback()` 与 `map_mutex_` 的持有时间增加量为严格 `0.00 ms`**；
       - 30 Hz `solveCallback()` **完全不触碰全局地图锁**；
       - 10 Hz 融合 `100×100`（10,000 格）+ 局部 2D 距离场更新在单核 CPU 上仅需 **~0.2–0.5 ms**；
       - 唯一跨线程写入是脱困模块提交的 `tabu_penalty`（偶发小列表），可通过极轻量的 `tabu_mutex_`（或随 `goal_` 队列）异步投递给 `astarLoop()`。
  - **若放在 `cloudCallback()`**：则必须放在释放 `map_mutex_` 之后（用局部局部变量），否则会直接拉长 `map_mutex_` 占用并阻塞 30 Hz MPPI。因此**归属 `astarLoop()` 线程单写单读是最优解**。

### 1.3 全局 `500 × 500` 搜索：2D `(x, y)` 全局 A\* vs 复用 `projected_astar`（含耗时估算）

- **明确结论**：**应新增轻量 2D `(x, y)` 全局 A\*（带离墙距离场居中代价 + 2.5D 高程跳变/楼梯连通约束 + `tabu_penalty`），再输出 `2.5–3.5 m` 局部子目标喂给局部规划器；严禁直接把现有 `projected_astar.hpp` 扩到 `500 × 500`。**
- **基于 [projected_astar.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/projected_astar.hpp#L108-L160) 的定量内存与耗时估算**：

| 维度 | 直接复用 `projected_astar` (`500×500×16`) | 新增 2D `(x, y)` 全局 A\* (`500×500`) |
|---|---:|---:|
| 状态空间规模 | `500 × 500 × 16 = 4,000,000` 状态 | `500 × 500 = 250,000` 状态（**小 16×**） |
| 每次调用动态分配内存 | `costs(32 MB) + parent(32 MB) + cache(4 MB) = 68 MB`（[L112-L114](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/projected_astar.hpp#L112-L114) 每帧重新 `malloc/memset` 68 MB！） | 预分配复用缓冲 `~4 MB`（**零动态分配**） |
| 单节点碰撞检查代价 | `inspect_footprint`（[L64-L86](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/projected_astar.hpp#L64-L86)）双圆盘嵌套循环 `~150–250` 次格访问 + 邻域坡度检查，且对角移动额外检查 2 个角足迹 | **O(1)** 查表：`clearance_2d[i] >= r_robot`（预计算 2D EDT）+ O(1) 相邻高程差检查 |
| 单次 15 m 绕墙搜索耗时估算 | 现有 `200×200` 仅展开 `8,314` 节点就实测耗 **`32.8 ms`**（每千节点 ~4 ms）；扩至 `500×500` 仅 68 MB 内存清零就要 ~15–25 ms，长距离绕墙展开 `5–20 万` 状态将耗 **`200–800 ms`（必超时）** | 展开 `2,000–15,000` 格，O(1) 查表，耗时仅 **`0.8–4.0 ms`**（7 Hz 后台线程游刃有余） |
| 居中与防贴墙能力 | 无离墙居中项（天然贴墙走最短折线） | 直接叠加 `w_center / (clearance_2d + eps)` 或二次势场，天然走走廊/楼梯中轴线 |

---

## 问题组 2：真实卡死检测、脱困状态机与近墙死锁现状

### 2.1 `DeadendEscapeFsm` 完整触发条件、倒车约束与退出条件清单

状态机本体定义在 [deadend_escape_fsm.hpp](file:///home/roy/go_planner/src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp#L4-L17)，运行时接线在 [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L948-L1120)：

1. **触发条件（`IDLE -> FIND_BACKTRACK`，[L952-L978](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L952-L978)）**：
   - 前置门控：`state == IDLE` **且** `dist_to_user_goal > 0.35 m` **且** `!recent_dynamic`（最近 4.0 s 无动态障碍）；
   - 阻塞判定 `blocked_now`：
     - 楼梯模式（`TERRAIN_STAIR`）：仅 `consecutive_mppi_failures_ >= 8`；
     - 平地模式（`TERRAIN_FLAT`）：`astar_blocked || consecutive_mppi_failures_ >= 6`，其中 `astar_blocked = (status == NO_PATH) || (status == TIMEOUT && dist_to_user_goal <= 3.0)`；
   - 停滞计时：在 `blocked_now` 持续期间，若距锚点位移 `< 0.06 m` 且持续 `>= 1.2 s`（楼梯 `>= 2.5 s`），触发 `escape_fsm_.trigger(...)`。
2. **回溯点选取（`FIND_BACKTRACK -> BACKTRACK / IDLE`，[L992-L1020](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L992-L1020)）**：
   - 从 `pose_history_`（每 0.08 m 记录一帧，最多 160 点）逆序累加距离：
     - 累计 `>= 0.75 m` 且 `isOpenTurnZone`（半径 `0.75 m` 圆内无 `latest_occupied_2d_`）则停止；
     - 或累计 `>= 2.2 m` 强制停止；
     - 兜底：若 `size >= 2 && accumulated >= 0.30 m` 也认为找到；否则进入 `FAILED` 并立即 `reset()` 回 `IDLE`。
   - 锁定掉头目标角：`escape_turn_yaw_ = remainder(start.yaw + π, 2π)`，臂收拢角 `escape_compact_q1_ = ±1.50`。
3. **`BACKTRACK` 期间的倒车航向与代价约束（[L1022-L1039](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1022-L1039), [L1110-L1115](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1110-L1115)）**：
   - `solver_goal.x/y = target_wp`（历史轨迹点，距离 `<= 0.40 m` 时推进索引）；
   - **`solver_goal.yaw = start.yaw`**（每帧锁死为当前瞬时朝向，不朝向后方路径切线！）；
   - `solve_params.prefer_reverse = true`（启用 `step <= 3` 的 `-0.02 m` 静态 ESDF 逃逸宽容）；
   - **`solve_params.w_wz = 3.0f`**（正常平地 `0.02f` 的 **150 倍**！）；
   - **`solve_params.goal_yaw_weight = 4.0f`**（正常 `1.5f` 的 2.67 倍）；
   - `solve_params.arm_goal_weight = 0.6f`。
4. **退出条件**：
   - `BACKTRACK -> COMPACT_TURN`（[L1029-L1032](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1029-L1032)）：**仅当到达最后一个回溯点 `<= 0.22 m` 时退出**（**无任何超时、无停滞中止、无失败退出**）；
   - `COMPACT_TURN -> REPLAN -> IDLE`（[L1040-L1047](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1040-L1047)）：**仅当 `|remainder(escape_turn_yaw_ - start.yaw, 2π)| <= 0.35 rad` 时退出**（同样**无超时退出**）；
   - 其他唯一复位路径：用户发送新目标 `goal_changed`（[L933-L941](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L933-L941)）。

### 2.2 禁用横移（`max_vy = 0`）后，斜顶墙角且 MPPI 输出 `vx=0, wz=0` 时的卡死/死锁逻辑

逐条核实出 **5 处叠加死锁逻辑**：

1. **阻止脱困触发 — `blocked_now` 漏检“静止局部极小值”**：
   - 机器人斜顶墙角时，`vx = 0, wz = 0` 往往是合法且不碰撞的候选（`candidate.valid == true`），导致 `consecutive_mppi_failures_` 每帧被清零（[L1189](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1189)）；
   - 若此时 A\* 状态为 `SUCCESS`（例如局部有路但 MPPI 被软净空 `w_soft_clearance = 80` 或车头角度卡在局部极小值不动）或 `TIMEOUT`（且 `dist_to_user_goal > 3.0 m`，[L957](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L957) 将其判为 `!astar_blocked`），则 `blocked_now == false`，`stall_since_` 被清零（[L974](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L974)），**永远不会触发脱困**。
2. **触发脱困后导致倒车卡死 — `BACKTRACK` 航向死锁 + `max_vy = 0`**：
   - 进入 `BACKTRACK` 后强制 `solver_goal.yaw = start.yaw` + `w_wz = 3.0` + `goal_yaw_weight = 4.0`（[L1036, L1112-L1113](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1112-L1113)）。在 `max_vy = 0` 下，斜插墙角/门边时直线沿当前斜角倒车会撞门柱或后侧墙，转向摆正又被高 `w_wz` 压死，导致 `vx = 0, wz = 0` 成为最优解；
   - 且 `BACKTRACK` 与 `COMPACT_TURN` 均无无进展超时退出，一旦静止即**永久死锁**（上一轮实测 `escape=2` 锁死即由此触发）。
3. **误触发脱困 — 远距边界投影 A\* `NO_PATH` 误判死胡同**：
   - 远距目标经射线截断投影到局部窗口边缘时，若投影点恰好落入未连通墙后，`projected_astar` 报 `NO_PATH`，即使机器人前方明明有宽敞通道，也会被 [L956](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L956) 误判为死胡同并强行倒车。
4. **`recent_dynamic` 4 秒抑制**：
   - 静态阶梯/墙角偶发产生动态追踪误报（如 `t2_ascent` 实测的 59 帧误报）会刷新 `last_dynamic_seen_`，连续 4 秒屏蔽所有脱困检测（[L949-L953](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L949-L953)）。
5. **脱困完成无死角记忆**：
   - 退出 `COMPACT_TURN -> IDLE` 后未记录失败区域，直接重新追踪同一个目标，极易再次驶回同一个墙角。

### 2.3 贴边 `< 3 cm` 时的 MPPI `step=0` 与 50 Hz 护盾逃逸放行死锁核查

核查 [spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L193-L196) 与 [safety_shield_node.cpp](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L188-L228)：

- **确认存在明确的双重死锁条件！定量分析如下**：
  1. **MPPI 侧（`spline_dial_mppi.cu:193`）**：
     ```cpp
     const float static_hard_min = (allow_escape_start && step <= 3) ? -0.02f : required_clearance;
     ```
     - **非脱困模式（`prefer_reverse == false`，即 `allow_escape_start == false`）**：在 `step = 0`（不可改变的当前测量位姿）就强制要求 `clearance >= 0.03 m`。只要由于定位抖动/惯性导致当前静态 ESDF 贴边进入 `[0.00, 0.03) m`（哪怕仅 `0.025 m`），**512 个采样在 `step = 0` 全部被瞬间杀光（`valid = 0`）**，直到连续失败 6 次 + 停滞 1.2 s 触发 `BACKTRACK` 才开启 `prefer_reverse = true`；
     - **即使进入脱困模式（`allow_escape_start == true`）**：`step <= 3` 仅宽容到 `step = 3`（`3 × 0.08 = 0.24 s`）。在 **`max_speed = 0.15 m/s`**（或常规倒车 `0.20 m/s`）下，4 步（`0.32 s` 到达 `step = 4`）最多沿法向脱离 `0.15 × 0.32 = 0.048 m`；若当前处于 `clearance = -0.015 m`（且非完全垂直法向退离，例如斜角 `45°` 撤退仅脱离 `0.034 m`），到达 `step = 4` 时净空仍 `< 0.03 m`，依然会全杀 512 采样（此前 `task-752.log` 实测 `best_rejected(step=4, reason=3)` 正是此现象！）。
  2. **50 Hz 安全护盾侧（`safety_shield_node.cpp:188, 222`）**：
     ```cpp
     const bool nominal_escaping = (nominal_future_clearance > current_clearance + 0.003 && nominal_future_clearance >= 0.03);
     const bool actual_escaping  = (actual_future_clearance  > current_clearance + 0.003 && actual_future_clearance  >= 0.03);
     ```
     - **核心数学死锁点**：护盾对未来 `0.20 s`（`nominal`: `4 × 0.05 s`，`actual`: `8 × 0.025 s`）内的**所有预览步取最小值** `min_{i=1..8} clearance(t_i)`！
     - 看 `i = 1`（`t = 0.025 s`）且包含一拍延迟路径 `delayed`（`i = 1` 时仍执行 `previous_ = 0`，即机器人原地不动！）：
       - **致命 Bug / 死锁**：在 [safety_shield_node.cpp](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L209-L218) 中，从 `halt()` 刚起步时 `previous_ = 0`，因此在 `i = 1` 时 `delayed` 轨迹的位姿**就是当前未动的位姿 `current`**，导致 `actual_future` 里直接混入了 `current` 的球体！
       - 于是 **`actual_future_clearance <= current_clearance` 恒成立！**
       - 因此当 `current_clearance < 0.03 m` 时：
         - `actual_future_clearance > current_clearance + 0.003` **数学上永远为 `false`**！
         - 即使不考虑 `delayed` 路径，在 `i = 1`（`0.025 s`）且受底盘加速度限幅 `0.5 m/s²`（[L199](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L199)）限制，第 1 步速度最大仅 `0.5 × 0.02 = 0.01 m/s`，`0.025 s` 位移仅 **`0.00025 m`（0.25 mm）**！哪怕到 `0.20 s` 末端，受 `0.5 m/s²` 加速限幅，总位移也只有 $\frac{1}{2} a t^2 = 0.5 \times 0.5 \times 0.2^2 = \mathbf{0.010\text{ m}}$（1 cm），绝无可能让 `actual_future_clearance` 既满足最小步 `>= 0.03 m` 又超过 `current_clearance + 0.003`！
       - **结论**：一旦因为任何微小漂移或停顿导致 `current_clearance < 0.03 m` 且护盾进入 `halt()`（`previous_ = 0`），**`actual_escaping` 永远为 `false`，护盾将被数学上永久锁死在 `halt()`（`raw_cloud_below_clearance_force_replan` / `raw_cloud_actual_command_below_clearance_force_replan`）无法自行脱出！**

---

## 问题组 3：倒车权限、先验池与雷达 FOV 转向现状

### 3.1 当前生效的速度限幅核查表

| 参数 | `spline_dial_mppi.cuh` 默认值 | `unverified_candidate_node.cpp` 节点默认 / 覆盖 | `task15_closed_loop_test.launch` 实际生效值 | `safety_shield_node.cpp` 实际生效值 |
|---|---:|---:|---:|---:|
| **`max_vx`** | `0.35f` ([L71](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L71)) | param 默认 `0.30f` ([L110](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L110)) | **`0.15 m/s`** (`max_speed` arg, [L12, L34](file:///home/roy/go_planner/src/go_planner_sim_assets/launch/task15_closed_loop_test.launch#L12)) | `max_speed_m_s = 0.15 m/s`（clamp `[0, 0.25]`, [L28](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L28)） |
| **`max_reverse_vx`** | **`0.20f`** ([L71](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L71)) | 无 rosparam，沿用 `0.20f`；有动态障碍时提至 **`0.30f`**（[L1098-L1100](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1098-L1100)） | 无覆盖 → **平时 `0.20 m/s`**（甚至大于 `max_vx = 0.15`！），动态时 `0.30 m/s` | `max_reverse_speed_m_s = 0.30 m/s`（[L29](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L29), [launch L41](file:///home/roy/go_planner/src/go_planner_sim_assets/launch/task15_closed_loop_test.launch#L41)） |
| **`max_vy`** | `0.0f` ([L71](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L71)) | param 默认 `0.0f` + `control_noise[1] = 0.0f` ([L111, L122, L1086](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L111)) | **`0.0 m/s`** ([L35](file:///home/roy/go_planner/src/go_planner_sim_assets/launch/task15_closed_loop_test.launch#L35)) | 强制 `command.linear.y = 0.0` ([L174, L204](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L174)) |
| **`max_wz`** | `0.8f` ([L71](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L71)) | param 默认 **`0.5f`** ([L112](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L112)) | 无覆盖 → **`0.50 rad/s`** | 硬限幅 `[-0.5, +0.5] rad/s` ([L180](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L180)) |

> **关键发现**：在闭环测试配置中，**平时倒车上限（`0.20 m/s`）竟然比前进上限（`0.15 m/s`）还高 33%**，且安全护盾对任何 `vx < -1e-4` 直接放宽到 `0.30 m/s`（[safety_shield_node.cpp:182](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L182)）。

### 3.2 `Pool C` 倒车先验注入与 `vx < 0` 代价核查

核查 [spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L288-L307) 与 [L398-L406](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L398-L406)：

- **是（确认存在两个不合理之处）**：
  1. **无条件常驻注入 10% 倒车先验**：只要 `enable_mixed_priors == true`（默认开启），即使**无任何动态障碍且处于正常 `IDLE` 巡航模式**，`generate_samples_kernel` 的 **Pool C（10% 样本，~51 条）每帧都在持续注入 `-0.16 ~ -0.18 m/s` 的倒车先验**（`base_u = -fminf(rev, fmaxf(0.14f, 0.90f * rev))`），并且 70% 高斯主池也允许以 `max_reverse_vx = 0.20 m/s` 自由采样负向 `vx`；
  2. **代价函数对 `vx < 0` 零额外惩罚**：[L401](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L401) 仅计算对称二次项 `weights.w_vx * u[0] * u[0]`（`w_vx = 0.02f`），前进 `+0.15` 与倒车 `-0.15` 代价完全等价！当机器人前向靠近障碍物（软净空代价 `w_soft_clearance = 80`）或目标在侧后方时，MPPI 往往倾向于**直接盲目倒车进入雷达后方盲区**，而不是先原地转向把前视 Mid-360 雷达对准运动方向。

### 3.3 大航向角偏差 `|yaw_err|` 先原地转向门控核查

核查 [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L856-L893) 与 [spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L696-L704)：

- **当前不存在任何大角度 `|yaw_err|` 先原地转向门控**：
  - `unverified_candidate_node.cpp` 仅计算了 `solver_goal.yaw = atan2(...)`，未根据 `|yaw_err|` 限制 `solve_params.max_vx` 或把前进目标暂锁为当前位姿；
  - `spline_dial_mppi.cu:702-703` 的冷启动前向速度种子 `initial_vx = min(max_vx, dist_xy / horizon_s)` 甚至**不乘 `cos(yaw_error)`**——哪怕目标在机器人正后方 `180°`（`|yaw_err| = π`），冷启动依然给满 `+0.15 m/s` 往前冲同时叠加 `initial_wz`，画出一个巨大的盲转圆弧（或直接用 Pool C 倒着开向盲区），既容易扫墙又浪费了 Mid-360 前向视野。

---

## 问题组 4：狭口整机耦合与 1.5 m 长杆 6 轴“竖杆 / 纵置”可行姿态核查

### 4.1 进度代价是否仅看底盘 `(state.x, state.y)`？

- **确认：是。** 核查 [spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L399-L400) 与 [L472-L480](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L472-L480)：
  - 过程代价：`remaining = hypotf(goal.x - state.x, goal.y - state.y)` → `goal_pos * remaining^2 * dt`；
  - 终端代价：`goal_pos * (dx^2 + dy^2 + dz^2) + goal_yaw * dyaw^2 + arm_goal * sum((goal.q - state.q)^2)`；
  - **完全不包含载荷质心位置、载荷端头越障进度、或载荷相对底盘横向/后拖偏置的代价项**。

### 4.2 Pool A/B/C 是否完全未操作手腕关节 `q4, q5, q6`？

- **确认：是。** 核查 [spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L264-L306)：
  - **Pool A**（L266-L270）：仅对 `j == 0, 1, 2`（`q1, q2, q3`）设定了 `q1 = ±1.50, q2 = 0.70, q3 = -1.40`，`j == 3, 4, 5`（`q4, q5, q6`）全程沿用 `goal.q[j]`（即固定在初始横杠手腕角 `[-0.601, +0.152, +0.619]`）；
  - **Pool B**（L280-L286）与 **Pool C**（L299-L303）：同样只修改 `j == 0, 1, 2`，`j == 3, 4, 5` 全程锁定为 `start.q[j]`；
  - **后果量化**：当前 Pool A 纵置先验 `[±1.50, 0.70, -1.40, -0.601, 0.152, 0.619]` 因未调整手腕，实算长杆最高点离地高达 **`1.229 m`**（离 `1.24 m` 简单低梁仅剩 `1.1 cm` 余量，根本过不了 `normal 1.14 m` / `hard 1.04 m` 低梁！），且**永远不可能把长杆竖直立起**（因为竖杆必须依赖 `q4, q5, q6` 手腕翻转 `~90°`）。

### 4.3 精确 6 轴运动学与自碰撞核查（`piper_fk_from_base` + `Limits` + `long_rod_1500`）

基于 [robot_kinematics.cuh](file:///home/roy/go_planner/src/go_planner_common/include/go_planner_common/robot_kinematics.cuh#L56-L77)、[spline_dial_mppi.cuh](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L59-L62) 限位（`q1∈[-2.618,2.168], q2∈[0,3.14], q3∈[-2.967,0], q4∈[-1.745,1.745], q5∈[-1.22,1.22], q6∈[-2.0944,2.0944]`）、[payloads.yaml](file:///home/roy/go_planner/src/third_party/go_local_description/config/payloads.yaml#L6-L10)（`mount_xyz=[0,0,0.10]`，长杆沿末端局部 **Y 轴** `1.50 m`，采样球半径 `r = 0.035 m`），按 MPPI 同款自碰撞模型（底盘 3 球 `r=0.26` + 连杆 `0..4` 球 `r=[0.095..0.050]`，要求 `self_clearance >= 0.02 m`）及 `base_height_m = 0.3921 m` 数值求解并验证如下：

> **3D 窗口顶界核对**：`kNz = 80`（`4.0 m` 高），窗口底界 `desired_z = odom.z - 0.90 = ground - 0.508 m`，因此**窗口顶界位于离地 `+3.492 m` 处**。

#### A. 真正竖直立起姿态（长杆轴线严格沿世界 Z 轴，`|axis · Z| = 1.000000`）

| 方案 | 推荐 6 轴关节角 `[q1, q2, q3, q4, q5, q6]` (rad) | 自碰撞最小净空 | 杆心（机体系） | 杆身离地高度范围（含球半径） | 最高点是否在 `+3.492 m` 窗口内 | 整机最大横向半宽 `max\|y\|` | 适用场景 |
|---|---|---:|---|---|---|---|---|
| **竖杆-居中前立（推荐首选）** | `[-0.0870, +1.4143, -1.7817, +0.3970, +0.4873, +1.2160]` | **`+0.078 m`** | `(+0.593, 0.000, +0.642)` | **`[0.249, 1.819] m`**（臂顶 `1.084 m`） | **是**（距顶界仍有 **`+1.67 m`** 余量！） | **`0.095 m`**（完全缩进 `±0.26 m` 底盘内！） | 窄门、U 型死胡同原地掉头、L 型窄拐角（扫掠半径最小！） |
| **竖杆-居中镜像（`q6` 反相）** | `[-0.0967, +1.4120, -1.7795, +0.4377, +0.4950, -1.9614]` | **`+0.076 m`** | `(+0.591, 0.000, +0.642)` | **`[0.249, 1.819] m`** | **是**（余量 `+1.67 m`） | **`0.095 m`** | 同上（方便从负 `q6` 一侧平滑过渡） |
| **竖杆-左侧贴身（更低重心）** | `[+1.9533, +1.1048, -1.1865, -0.9050, +0.2693, -0.6837]` | `+0.050 m` | `(+0.104, +0.328, +0.560)` | `[0.180, 1.737] m` | **是**（余量 `+1.75 m`） | `0.363 m` | 需缩短前后总长时（紧贴机身左侧） |
| **竖杆-右侧贴身（镜像）** | `[-2.0942, +1.5215, -1.5446, -1.3922, +0.5576, -0.2096]` | `+0.050 m` | `(-0.110, -0.327, +0.560)` | `[0.180, 1.737] m` | **是**（余量 `+1.75 m`） | `0.362 m` | 同上（紧贴机身右侧） |

#### B. 水平纵置低姿姿态（长杆轴线严格沿机身 X 轴，`|axis · X| = 1.000000`，专克 1.24 m / 1.14 m / 1.04 m 低梁）

| 方案 | 推荐 6 轴关节角 `[q1, q2, q3, q4, q5, q6]` (rad) | 距限位最小余量 | 自碰撞最小净空 | 杆身 / 臂顶离地总高 `total_top` | 对 `1.24 m` 低梁净空 | 整机横向半宽 `max\|y\|` / `x` 范围 |
|---|---|---:|---:|---:|---:|---|
| **低梁纵置-右侧收贴（推荐首选）** | `[-0.5784, +0.0800, -0.0800, +1.5355, -0.9888, +1.5168]` | `>= 0.08 rad` | **`+0.093 m`** | **`0.774 m`**（杆 `[0.703, 0.774]`，臂顶 `0.774`） | **`+0.466 m`**（甚至可过 `1.04 m` 困难低梁，余 `+0.266 m`！） | **`0.209 m`**（完全在底盘宽度内！） / `[-0.62, +0.95] m` |
| **低梁纵置-左侧收贴（镜像）** | `[+0.7477, +0.0800, -0.0800, -1.5461, -0.8211, -1.5234]` | `>= 0.08 rad` | **`+0.091 m`** | **`0.774 m`** | **`+0.466 m`** | **`0.244 m`**（底盘宽度内） / `[-0.61, +0.96] m` |
| **低梁纵置-正中脊背（极窄门+低梁）** | `[+0.0483, +0.0800, -2.6925, +0.1517, +1.1400, +1.4582]` | `>= 0.08 rad` | **`+0.106 m`** | **`0.992 m`**（杆 `[0.922, 0.992]`，臂顶 `0.898`） | **`+0.248 m`** | **`0.095 m`**（极窄居中！） / `[-1.11, +0.46] m` |
| *对比：现行 Pool A（未动手腕）* | `[±1.5000, +0.7000, -1.4000, -0.6013, +0.1515, +0.6191]` | — | `+0.106 m` | **`1.229 m`**（杆 `[1.052, 1.229]`） | **仅 `+0.011 m`（< 3 cm！）** | `0.247 m` |

> **关键结论**：操作手腕 `q4..q6` 后，无论是“**竖杆居中立起（最高仅 `1.819 m`，横向半宽 `0.095 m`）**”还是“**水平纵置压低（最高仅 `0.774 m`，比现行 Pool A 低 `45.5 cm`！）**”，在 Piper 6 轴限位与自碰撞约束下均完全可行且余量充裕。

---

## 问题组 5：MPPI 非均匀步长（前密后疏，`H = 25` 拉长至 `~3.2 s`）改动影响面全清单

以下逐文件列出代码中所有隐含假设“`dt` 恒定”的位置（建议设计方案为：在消息与参数中引入单调递增累计时间数组 `time_from_start[H]` / 每步步长 `step_dts[H]`，并保留 `dt` 字段向后兼容均匀步长）：

### 5.1 消息定义层（`go_planner_msgs`）
- [WholeBodyTraj.msg](file:///home/roy/go_planner/src/go_planner_msgs/msg/WholeBodyTraj.msg#L1-L7)：目前仅有单个 `duration dt` 字段；
- [WholeBodyTrajPoint.msg](file:///home/roy/go_planner/src/go_planner_msgs/msg/WholeBodyTrajPoint.msg#L1-L13)：**无 `time_from_start` 或 `dt` 字段**。
- **改动需求**：在 `WholeBodyTrajPoint.msg` 新增 `float64 time_from_start`（或 `duration time_from_start`，向后兼容：若全为 `0.0` 则回退按 `WholeBodyTraj.dt * (i + 1)` 解释）。注意改动 `.msg` 会触发所有 C++/Python 依赖包重编译。

### 5.2 MPPI 核心求解器（`go_planner_mppi`）
- [spline_dial_mppi.cuh](file:///home/roy/go_planner/src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh#L67,L124-L126)：
  - `Parameters::dt{0.08f}` 为标量；需新增可选 `std::array<float, kHorizonSteps> step_dts`（或非均匀增长因子/模板）；
  - `build_shifted_nominal_knots(..., float dt, ...)` 签名接收标量 `dt`。
- [spline_dial_mppi.cu](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu) 共 **11 处**固定 `dt` 依赖：
  1. `DeviceWeights::dt`（[L30](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L30)）：需扩展为 `float step_dt[kHorizonSteps], step_t[kHorizonSteps + 1], horizon_s`；
  2. `spline_value()`（[L87-L96](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L87-L96)）：当前按步索引均匀映射 `u = step * (kSplineKnots - 1) / (horizon - 1)`，改为非均匀步长后应按**物理时间占比** `u = step_t[step] / horizon_s * (kSplineKnots - 1)`（或明确约定样条节点也前密后疏并使 `build_shifted_nominal_knots` 与之严格一致）；
  3. `generate_samples_kernel()`（[L253](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L253)）：`horizon_s = horizon * weights.dt` → 改为 `weights.horizon_s`（各步长之和）；
  4. `rollout_kernel()` 运动学积分（[L365, L370-L371](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L365-L371)）：`state.q/x/y/yaw` 积分用的 `weights.dt` → 改为 `const float sdt = weights.step_dt[step]`；
  5. `rollout_kernel()` 代价积分（[L400, L405](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L400-L405)）：`goal_pos * remaining^2 * weights.dt` 与 `w_arm_vel * arm_vel_sq * weights.dt` → 改为 `* sdt`；
  6. `rollout_kernel()` 动态障碍外推时间（[L417](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L417)）：`step * weights.dt` → 改为 `weights.step_t[step]`（极其关键，否则 `SpeedLimitedControlsAreRecheckedAgainstDynamicObstacleTimes` 动态时间对齐会失效！）；
  7. `check_sphere()` 的 `step <= 1 / step <= 3` 窗口（[L193, L216](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L193-L216)）：需确认按时间 `time <= 0.24f` 还是步数（若前 8 步仍保持 `0.06–0.08 s`，影响较小）；
  8. `build_shifted_nominal_knots()`（[L621-L639](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L621-L639)）：`shift_steps = elapsed_s / dt` 与等距 `knot_step` → 改为基于真实时间数组 `step_t` 二分查找 `t_query = knot_t + elapsed_s` 线性插值；
  9. `SplineDialMppi::solve()` 头部（[L695, L702-L704, L797](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L695-L704)）：`horizon_s = horizon * p.dt` → 改为累加 `step_dts`；
  10. `SplineDialMppi::solve()` 宿主前向重积分（[L870](file:///home/roy/go_planner/src/go_planner_mppi/src/spline_dial_mppi.cu#L870)）：`integrate_host(state, control, p.dt)` → 改为传入 `step_dts[t]`；
  11. `record_best_kernel()` 与 `rollout_kernel()` 的 `spline_value` 调用须完全同源一致。

### 5.3 运行时规划节点（`go_planner_runtime`）
- [unverified_candidate_node.cpp](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp)：
  1. **Warm-start 预测位姿误差校验（[L1060-L1080](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1060-L1080)）**：
     - `horizon_s = parameters_.dt * kHorizonSteps`（L1061）；
     - `u = elapsed_s / parameters_.dt` 及 `idx0 = size_t(u) - 1`（L1063-L1074）；
     - 须改为按 `warm_times_`（每步真实累计时间）分段线性插值 `pred_x / pred_y`。
  2. **轨迹消息填充（[L1203-L1212](file:///home/roy/go_planner/src/go_planner_runtime/src/unverified_candidate_node.cpp#L1203-L1212)）**：
     - 除保留 `msg.dt = ros::Duration(step_dts[0])` 外，逐点填入 `p.time_from_start = cum_t`；
     - 注意远端疏步长（如 `dt = 0.16–0.20 s`）的 `msg.dt` 仍需满足 `validTrajectory` 的 `[0.01, 0.20]` 校验范围。

### 5.4 50 Hz 安全护盾（`go_planner_control`）
- [safety_core.hpp](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/safety_core.hpp)：
  1. `validTrajectory()`（[L14-L30](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/safety_core.hpp#L14-L30)）：需校验当 `points[i].time_from_start > 0` 时严格单调递增、步长间隔均在 `[0.01, 0.35] s` 内且有限；
  2. `trajectoryAt(trajectory, elapsed)`（[L32-L44](file:///home/roy/go_planner/src/go_planner_control/include/go_planner_control/safety_core.hpp#L32-L44)）：目前强依赖 `u = elapsed / trajectory.dt.toSec()` 与 `first = size_t(u) - 1`！改为非均匀步长后，须基于 `points[i].time_from_start` 做分段定位（第 0 段 `[0, t_0]` 沿用 `back = t_0 - elapsed` 反推，后续段 `[t_i, t_{i+1}]` 按 `f = (elapsed - t_i) / (t_{i+1} - t_i)` 线性插值）。
- [safety_shield_node.cpp](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp)：
  1. **轨迹尾段耗尽判断（[L162](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L162)）**：
     `if (elapsed + 0.20 >= trajectory_.points.size() * trajectory_.dt.toSec())` → 必须改为 `const double total_duration = (trajectory_.points.back().time_from_start > 0.) ? trajectory_.points.back().time_from_start : trajectory_.points.size() * trajectory_.dt.toSec();`！
  2. 前瞻采样（[L179](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L179) `elapsed + 0.05 * i`）与 `actual_future`（[L210-L214](file:///home/roy/go_planner/src/go_planner_control/src/safety_shield_node.cpp#L210-L214) `0.025 * i`）按绝对时间调用 `trajectoryAt()`，只要 `trajectoryAt()` 支持非均匀时间即自动兼容。

### 5.5 现有 77 项 GTest 中强依赖固定 `dt = 0.08 s` 的用例清单

经全仓扫描 `src/go_planner_*/tests/` 共 **77 个 `TEST(...)` 宏**（对应 `catkin_test_results` 汇总 154 项含测试套件统计），其中**直接强依赖固定 `dt = 0.08 s`（或均匀步长公式）的用例共 8 项**：

| 序号 | 测试文件 | 测试用例名 | 固定 `dt` 依赖点与影响 |
|---:|---|---|---|
| 1 | `go_planner_control/tests/test_safety_core.cpp:14` | `ControlSafety.CandidateValidation` | 构造 `t.dt = 0.08` 均匀轨迹；若 `validTrajectory` 保持向后兼容（`time_from_start == 0` 走旧逻辑），**无需修改即可通过** |
| 2 | `go_planner_control/tests/test_safety_core.cpp:21` | `ControlSafety.AfterStepMessageInterpolatesWithoutInitialJump` | 同上，测试 `elapsed = 0, 0.04, 0.12`；保持向后兼容即可直接通过，同时应**新增非均匀 `time_from_start` 插值单测** |
| 3 | `go_planner_mppi/tests/test_mppi.cpp:148` | `SplineDialMppi.UnknownSpaceIsSoftRiskAndEnforcesReevaluatedSpeedLimit` | **强依赖（[L165-L171](file:///home/roy/go_planner/src/go_planner_mppi/tests/test_mppi.cpp#L165-L171)）**：用标量 `params.dt` 重积分并硬断言 `states.back().x == 0.5`（即 `0.25 m/s × 2.0 s`）；若默认开启非均匀 `~3.2 s` 步长，该断言会变成 `0.25 × 3.2 = 0.8` 导致失败，除非 `Parameters` 默认保持均匀 `0.08` 而由运行时开启非均匀配置，或同步按 `step_dts` 重算 |
| 4 | `go_planner_mppi/tests/test_mppi.cpp:242` | `SplineDialMppi.SpeedLimitedControlsAreRecheckedAgainstDynamicObstacleTimes` | **强依赖动态时间（[L252-L260](file:///home/roy/go_planner/src/go_planner_mppi/tests/test_mppi.cpp#L252-L260)）**：追尾障碍物速度 `0.30 m/s` 相对 `0.25 m/s` 限速在 2.0 s 内的追击几何敏感；拉长时域至 3.2 s 后限速轨迹仍必撞（依然失败，语义保持），但需确认 `observed` 组在 3.2 s 内不越出测试网格边界 `[-5, +5]` |
| 5 | `go_planner_mppi/tests/test_mppi.cpp:415` | `SplineDialMppi.YawSeedIsNormalizedByHorizonDuration` | **强依赖（[L425](file:///home/roy/go_planner/src/go_planner_mppi/tests/test_mppi.cpp#L425)）**：硬算 `expected_wz = (π/4) / (kHorizonSteps * params.dt)`；若默认非均匀，需改用 `horizon_s` |
| 6 | `go_planner_mppi/tests/test_mppi.cpp:430` | `SplineDialMppi.ShiftWarmStartAdvancesNominalControls` | **强依赖（[L440-L459](file:///home/roy/go_planner/src/go_planner_mppi/tests/test_mppi.cpp#L440-L459)）**：硬测 `build_shifted_nominal_knots(..., 6 * params.dt, params.dt, ...)` 精确前移 6 步（`0.06, 0.12, 0.18, 0.24, 0.24`） |
| 7 | `go_planner_mppi/tests/test_mppi.cpp:589` | `SplineDialMppi.PreferReverseFollowsBacktrackWithoutSpinning` | **中等依赖（[L600-L602](file:///home/roy/go_planner/src/go_planner_mppi/tests/test_mppi.cpp#L600-L602)）**：`goal.x = -0.30`，断言 `controls.front()[0] < -0.10`；若 `horizon_s` 拉长到 `3.2 s`，冷启动 `along_xy / horizon_s = -0.30 / 3.2 = -0.09375 > -0.10`，**将直接触发 `EXPECT_LT(..., -0.10f)` 失败！** |
| 8 | `go_planner_mppi/tests/test_mppi.cpp:635` | `SplineDialMppi.EmergencyReverseUpToThirtyCmPerSec` | **中等依赖（[L646-L647](file:///home/roy/go_planner/src/go_planner_mppi/tests/test_mppi.cpp#L646-L647)）**：`goal.x = -0.70`，断言 `controls.front()[0] ≈ -0.30`；若 `horizon_s = 3.2 s`，冷启动 `-0.70 / 3.2 = -0.219 != -0.30`，**将直接触发 `EXPECT_NEAR(..., -0.30f, 1e-3f)` 失败！** |

> **工程规避建议**：将 `Parameters` 默认保持均匀 `dt = 0.08 s`（全部 77 项既有 GTest 零破坏通过），通过可选参数 `use_nonuniform_dt = true`（或在运行时 launch/node 中启用前密后疏 `step_dts`），并补充专门的非均匀步长 GTest 用例验证动态障碍对齐、热启动移位与 `trajectoryAt()` 插值精度。
