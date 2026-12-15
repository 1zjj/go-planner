#pragma once
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

#include "go_planner_topology/projected_astar.hpp"

namespace go_planner_topology {

struct GlobalAstarResult {
  bool success{false};
  bool timed_out{false};
  AstarStatus status{AstarStatus::INVALID_INPUT};
  double cost{0.0};
  double compute_ms{0.0};
  std::size_t expanded_nodes{0};
  std::vector<std::array<double, 3>> world_path;
};

struct GlobalLookahead {
  bool valid{false};
  double x{0.0}, y{0.0}, z{0.0}, tangent_yaw{0.0};
  bool reached_path_end{false};
  bool path_sharp_turn{false};
  double local_clearance_2d_m{2.55};
  double w_ahead_m{2.55};
};

// Persistent CPU 2.5D memory map (default 500 x 500 @ 0.10 m = 50 m x 50 m)
// owned exclusively by the async planning thread (zero map_mutex_ contention).
// Stores observed/occupied/stair/support_z/clearance_2d_cm/tabu_penalty and
// runs zero-dynamic-allocation centered 2D A* with 2.5D step/slope limits.
class Global2p5dMap {
 public:
  struct Config {
    int nx{500};
    int ny{500};
    double resolution{0.10};
    double hard_clearance_m{0.30};
    double soft_clearance_m{0.65};
    double centering_weight{2.5};
    double unknown_cost_multiplier{6.5};
    double max_step_m{0.18};
    double max_slope_rad{0.45};
  };

  Global2p5dMap() : Global2p5dMap(Config{}) {}

  explicit Global2p5dMap(const Config& cfg)
      : cfg_(cfg),
        n_(static_cast<std::size_t>(cfg.nx) * cfg.ny),
        observed_(n_, 0),
        occupied_(n_, 0),
        stair_(n_, 0),
        support_valid_(n_, 0),
        terrain_blocked_(n_, 0),
        support_z_(n_, 0.0f),
        clearance_2d_cm_(n_, 255),
        tabu_penalty_(n_, 0.0f),
        g_score_(n_, std::numeric_limits<double>::infinity()),
        parent_(n_, 0),
        visit_stamp_(n_, 0),
        closed_stamp_(n_, 0),
        prev_path_stamp_(n_, 0) {
    open_.reserve(16384);
    const int max_dim = std::max(cfg_.nx, cfg_.ny);
    edt_v_.assign(static_cast<std::size_t>(max_dim), 0);
    edt_z_.assign(static_cast<std::size_t>(max_dim + 1), 0.0f);
    edt_f_.assign(static_cast<std::size_t>(max_dim), 0.0f);
    edt_d_.assign(static_cast<std::size_t>(max_dim), 0.0f);
  }

  void initializeOrigin(double center_x, double center_y) {
    origin_x_ = std::floor(center_x / cfg_.resolution) * cfg_.resolution - 0.5 * cfg_.nx * cfg_.resolution;
    origin_y_ = std::floor(center_y / cfg_.resolution) * cfg_.resolution - 0.5 * cfg_.ny * cfg_.resolution;
    initialized_ = true;
  }

  bool initialized() const { return initialized_; }
  int nx() const { return cfg_.nx; }
  int ny() const { return cfg_.ny; }
  double resolution() const { return cfg_.resolution; }
  double origin_x() const { return origin_x_; }
  double origin_y() const { return origin_y_; }

  bool worldToGrid(double wx, double wy, int& gx, int& gy) const {
    if (!initialized_) return false;
    gx = static_cast<int>(std::floor((wx - origin_x_) / cfg_.resolution));
    gy = static_cast<int>(std::floor((wy - origin_y_) / cfg_.resolution));
    return gx >= 0 && gy >= 0 && gx < cfg_.nx && gy < cfg_.ny;
  }

  void gridToWorld(int gx, int gy, double& wx, double& wy) const {
    wx = origin_x_ + (gx + 0.5) * cfg_.resolution;
    wy = origin_y_ + (gy + 0.5) * cfg_.resolution;
  }

  std::size_t index(int x, int y) const { return static_cast<std::size_t>(y) * cfg_.nx + x; }

  // Incrementally fuse a local 2D/2.5D slice (e.g. 200x200 @ 0.05 m) into the
  // persistent global grid and refresh clearance_2d_cm in the affected patch.
  void fuseLocalGrid(int local_nx, int local_ny, double local_res,
                     double local_origin_x, double local_origin_y,
                     const std::vector<std::uint8_t>& local_observed,
                     const std::vector<std::uint8_t>& local_occupied,
                     const std::vector<float>& local_support_z,
                     const std::vector<std::uint8_t>& local_support_valid,
                     const std::vector<std::uint8_t>& local_support_measured,
                     const std::vector<std::uint8_t>& local_stair) {
    const auto ln = static_cast<std::size_t>(local_nx) * local_ny;
    if (ln == 0 || local_observed.size() != ln || local_occupied.size() != ln) return;
    if (!initialized_) {
      initializeOrigin(local_origin_x + 0.5 * local_nx * local_res,
                       local_origin_y + 0.5 * local_ny * local_res);
    }
    const int min_gx = std::max(0, static_cast<int>(std::floor((local_origin_x - origin_x_) / cfg_.resolution)));
    const int max_gx = std::min(cfg_.nx - 1,
        static_cast<int>(std::floor((local_origin_x + local_nx * local_res - origin_x_) / cfg_.resolution)));
    const int min_gy = std::max(0, static_cast<int>(std::floor((local_origin_y - origin_y_) / cfg_.resolution)));
    const int max_gy = std::min(cfg_.ny - 1,
        static_cast<int>(std::floor((local_origin_y + local_ny * local_res - origin_y_) / cfg_.resolution)));
    if (min_gx > max_gx || min_gy > max_gy) return;

    const bool has_support = (local_support_z.size() == ln && local_support_valid.size() == ln);
    const bool has_measured = (local_support_measured.size() == ln);
    const bool has_stair = (local_stair.size() == ln);

    for (int gy = min_gy; gy <= max_gy; ++gy) {
      const double wy0 = origin_y_ + gy * cfg_.resolution;
      const double wy1 = wy0 + cfg_.resolution;
      const int ly0 = std::max(0, static_cast<int>(std::floor((wy0 - local_origin_y) / local_res)));
      const int ly1 = std::min(local_ny - 1, static_cast<int>(std::ceil((wy1 - local_origin_y) / local_res)) - 1);
      if (ly0 > ly1) continue;
      for (int gx = min_gx; gx <= max_gx; ++gx) {
        const double wx0 = origin_x_ + gx * cfg_.resolution;
        const double wx1 = wx0 + cfg_.resolution;
        const int lx0 = std::max(0, static_cast<int>(std::floor((wx0 - local_origin_x) / local_res)));
        const int lx1 = std::min(local_nx - 1, static_cast<int>(std::ceil((wx1 - local_origin_x) / local_res)) - 1);
        if (lx0 > lx1) continue;

        bool any_obs = false, any_occ = false, any_stair = false;
        bool any_sup_valid = false, any_sup_blocked = false;
        float z_sum = 0.0f;
        int z_cnt = 0;

        for (int ly = ly0; ly <= ly1; ++ly) {
          const auto row = static_cast<std::size_t>(ly) * local_nx;
          for (int lx = lx0; lx <= lx1; ++lx) {
            const auto lid = row + lx;
            if (local_occupied[lid]) any_occ = true;
            if (local_observed[lid]) any_obs = true;
            if (has_stair && local_stair[lid]) any_stair = true;
            if (has_support) {
              if (local_support_valid[lid] && std::isfinite(local_support_z[lid])) {
                any_sup_valid = true;
                z_sum += local_support_z[lid];
                ++z_cnt;
              } else if (has_measured && local_support_measured[lid]) {
                any_sup_blocked = true;
              }
            }
          }
        }
        const auto gid = index(gx, gy);
        if (any_stair) stair_[gid] = 1;
        if (any_occ && !stair_[gid]) {
          occupied_[gid] = 1;
          observed_[gid] = 1;
        } else if (any_obs || any_stair || stair_[gid] || any_sup_valid) {
          // Clear any historical false-wall occupancy once confirmed as stair or
          // valid obstacle-free support surface.
          occupied_[gid] = 0;
          observed_[gid] = 1;
        }
        if (any_sup_valid && z_cnt > 0) {
          support_z_[gid] = z_sum / static_cast<float>(z_cnt);
          support_valid_[gid] = 1;
          terrain_blocked_[gid] = 0;
        } else if (any_sup_blocked && !support_valid_[gid] && !stair_[gid]) {
          terrain_blocked_[gid] = 1;
        }
      }
    }
    updateLocalEdt(min_gx, min_gy, max_gx, max_gy);
  }

  // Convenience setter for deterministic unit tests.
  void setObstacleCell(int gx, int gy, bool occ = true) {
    if (gx < 0 || gy < 0 || gx >= cfg_.nx || gy >= cfg_.ny) return;
    const auto id = index(gx, gy);
    occupied_[id] = occ ? 1 : 0;
    observed_[id] = 1;
  }

  void setSupportCell(int gx, int gy, float z, bool stair = false) {
    if (gx < 0 || gy < 0 || gx >= cfg_.nx || gy >= cfg_.ny) return;
    const auto id = index(gx, gy);
    support_z_[id] = z;
    support_valid_[id] = 1;
    terrain_blocked_[id] = 0;
    observed_[id] = 1;
    if (stair) stair_[id] = 1;
  }

  void recomputeFullEdt() { updateLocalEdt(0, 0, cfg_.nx - 1, cfg_.ny - 1); }

  void addTabu(double wx, double wy, double radius_m, double ttl_s, double now_s, float peak_penalty = 8.0f) {
    if (!initialized_ || !(radius_m > 0.0) || !(ttl_s > 0.0) || !(peak_penalty > 0.0f)) return;
    // Anti-self-sealing frequency protection aligned with multi-cycle escape duration:
    // within a 1.0 m neighborhood over the last 60.0 s:
    //   - 2nd trigger: shrink to radius <= 0.60 m, TTL <= 30.0 s
    //   - 3rd+ trigger: shrink to radius <= 0.45 m, TTL <= 15.0 s
    tabu_history_.erase(
        std::remove_if(tabu_history_.begin(), tabu_history_.end(),
                       [now_s](const TabuTrigger& h) {
                         return (now_s - h.stamp_s) > 60.0 || now_s < h.stamp_s;
                       }),
        tabu_history_.end());
    int nearby_recent = 0;
    for (const auto& h : tabu_history_) {
      if (std::hypot(wx - h.x, wy - h.y) <= 1.0) ++nearby_recent;
    }
    tabu_history_.push_back({wx, wy, now_s});
    const int trigger_count = nearby_recent + 1;
    if (trigger_count == 2) {
      radius_m = std::min(radius_m, 0.60);
      ttl_s = std::min(ttl_s, 30.0);
    } else if (trigger_count >= 3) {
      radius_m = std::min(radius_m, 0.45);
      ttl_s = std::min(ttl_s, 15.0);
    }
    last_tabu_radius_ = radius_m;
    last_tabu_ttl_ = ttl_s;
    tabu_zones_.push_back({wx, wy, radius_m, now_s, now_s + ttl_s, peak_penalty});
    rebuildTabuLayer(now_s);
  }

  double lastTabuRadius() const { return last_tabu_radius_; }
  double lastTabuTtl() const { return last_tabu_ttl_; }

  double queryClearanceM(double wx, double wy) const {
    int gx = 0, gy = 0;
    if (!worldToGrid(wx, wy, gx, gy)) return 2.55;
    return static_cast<double>(clearance_2d_cm_[index(gx, gy)]) * 0.01;
  }

  void decayTabu(double now_s) {
    if (tabu_zones_.empty()) return;
    rebuildTabuLayer(now_s);
  }

  std::uint8_t clearanceCm(int gx, int gy) const { return clearance_2d_cm_[index(gx, gy)]; }
  float tabuPenalty(int gx, int gy) const { return tabu_penalty_[index(gx, gy)]; }
  std::uint8_t occupied(int gx, int gy) const { return occupied_[index(gx, gy)]; }
  std::uint8_t observed(int gx, int gy) const { return observed_[index(gx, gy)]; }
  std::uint8_t supportValid(int gx, int gy) const { return support_valid_[index(gx, gy)]; }
  float supportZ(int gx, int gy) const { return support_z_[index(gx, gy)]; }
  std::uint8_t stair(int gx, int gy) const { return stair_[index(gx, gy)]; }

  // Query valid support elevation at (wx, wy), falling back to an immediate 3x3 ring
  // if the exact cell is unmeasured on a boundary.
  bool querySupportZ(double wx, double wy, double& out_z) const {
    int gx = 0, gy = 0;
    if (!worldToGrid(wx, wy, gx, gy)) return false;
    const auto id = index(gx, gy);
    if (support_valid_[id] && std::isfinite(support_z_[id])) {
      out_z = static_cast<double>(support_z_[id]);
      return true;
    }
    double z_sum = 0.0;
    int cnt = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) continue;
        const int nx = gx + dx, ny = gy + dy;
        if (nx < 0 || ny < 0 || nx >= cfg_.nx || ny >= cfg_.ny) continue;
        const auto nid = index(nx, ny);
        if (support_valid_[nid] && std::isfinite(support_z_[nid])) {
          z_sum += static_cast<double>(support_z_[nid]);
          ++cnt;
        }
      }
    }
    if (cnt > 0) {
      out_z = z_sum / static_cast<double>(cnt);
      return true;
    }
    return false;
  }

  // Resolve final-goal Z so RViz 2D Nav Goal's default z = 0.0 never contaminates
  // MPPI terminal height cost when approaching within lookahead range (< 1.40 m).
  static double resolveGoalSupportZ(bool has_local_support, double local_support_z,
                                    bool has_global_support, double global_support_z,
                                    double fallback_start_z) {
    if (has_local_support && std::isfinite(local_support_z)) return local_support_z;
    if (has_global_support && std::isfinite(global_support_z)) return global_support_z;
    return fallback_start_z;
  }

  void resetLookaheadState() {
    has_last_lookahead_ = false;
    last_path_idx_ = 0;
    last_goal_generation_ = 0;
  }

  // Line-of-sight & corridor clearance check along (x0, y0) -> (x1, y1) at 0.05 m step.
  // Rejects segments hitting occupied/terrain_blocked cells, clearance < min_clearance_m,
  // known overhanging cliffs (observed && !support_valid && !stair), or active Tabu zones.
  bool isSegmentClear(double x0, double y0, double x1, double y1,
                      float min_clearance_m = 0.28f,
                      bool check_cliff = true,
                      bool check_tabu = true) const {
    if (!initialized_ || !std::isfinite(x0) || !std::isfinite(y0) ||
        !std::isfinite(x1) || !std::isfinite(y1)) {
      return false;
    }
    const int min_cm = static_cast<int>(std::lround(std::max(0.0f, min_clearance_m) * 100.0f));
    int sx = 0, sy = 0;
    int start_clr_cm = 255;
    float start_tabu = 0.0f;
    if (worldToGrid(x0, y0, sx, sy)) {
      const auto sid = index(sx, sy);
      start_clr_cm = static_cast<int>(clearance_2d_cm_[sid]);
      start_tabu = tabu_penalty_[sid];
    }
    const double dist = std::hypot(x1 - x0, y1 - y0);
    const int steps = std::max(1, static_cast<int>(std::ceil(dist / 0.05)));
    bool prev_has_z = false;
    float prev_z = 0.0f;
    bool prev_stair = false;
    if (worldToGrid(x0, y0, sx, sy)) {
      const auto sid = index(sx, sy);
      if (support_valid_[sid] && std::isfinite(support_z_[sid])) {
        prev_has_z = true;
        prev_z = support_z_[sid];
        prev_stair = (stair_[sid] != 0);
      }
    }
    for (int k = 1; k <= steps; ++k) {
      const double frac = static_cast<double>(k) / static_cast<double>(steps);
      const double px = x0 + frac * (x1 - x0);
      const double py = y0 + frac * (y1 - y0);
      const double s_dist = frac * dist;
      int gx = 0, gy = 0;
      if (!worldToGrid(px, py, gx, gy)) return false;
      const auto id = index(gx, gy);
      if (occupied_[id] || terrain_blocked_[id]) return false;
      const int clr_cm = static_cast<int>(clearance_2d_cm_[id]);
      if (clr_cm < min_cm) {
        // If robot starts already grazing a wall (< min_clearance_m), allow the
        // first 0.15 m only if clearance is non-worsening while pulling away.
        if (!(s_dist <= 0.15 && start_clr_cm < min_cm && clr_cm >= start_clr_cm)) {
          return false;
        }
      }
      if (check_cliff && observed_[id] && !support_valid_[id] && !stair_[id]) {
        return false;
      }
      if (check_tabu && tabu_penalty_[id] > 0.5f) {
        // Block entering or crossing an active Tabu zone; allow strictly exiting
        // if start itself is inside a Tabu zone.
        if (start_tabu <= 0.5f || tabu_penalty_[id] > start_tabu + 0.25f ||
            (s_dist > 0.30 && tabu_penalty_[id] >= start_tabu - 0.10f)) {
          return false;
        }
      }
      if (check_cliff && support_valid_[id] && std::isfinite(support_z_[id])) {
        const float cur_z = support_z_[id];
        const bool cur_stair = (stair_[id] != 0);
        if (prev_has_z && !(prev_stair || cur_stair) && std::fabs(cur_z - prev_z) > 0.16f) {
          return false;
        }
        prev_has_z = true;
        prev_z = cur_z;
        prev_stair = cur_stair;
      }
    }
    return true;
  }

  // Zero-dynamic-allocation centered 2D A* with 2.5D step/slope and Tabu cost.
  GlobalAstarResult plan(double start_x, double start_y, double goal_x, double goal_y,
                         double fallback_z, double now_s, double budget_ms = 25.0) {
    const auto t_start = std::chrono::steady_clock::now();
    GlobalAstarResult res;
    const auto elapsed_ms = [&]() {
      return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_start).count();
    };
    const auto finish = [&]() {
      res.compute_ms = elapsed_ms();
      return res;
    };
    if (!initialized_ || !std::isfinite(start_x) || !std::isfinite(start_y) ||
        !std::isfinite(goal_x) || !std::isfinite(goal_y)) {
      return finish();
    }
    decayTabu(now_s);

    int sx = 0, sy = 0, gx = 0, gy = 0;
    if (!worldToGrid(start_x, start_y, sx, sy)) return finish();
    if (!worldToGrid(goal_x, goal_y, gx, gy)) {
      // Clamp distant goal to inner border of the 50 m x 50 m global map.
      const double min_x = origin_x_ + 0.5;
      const double max_x = origin_x_ + cfg_.nx * cfg_.resolution - 0.5;
      const double min_y = origin_y_ + 0.5;
      const double max_y = origin_y_ + cfg_.ny * cfg_.resolution - 0.5;
      const double dx = goal_x - start_x, dy = goal_y - start_y;
      double t = 1.0;
      if (std::fabs(dx) > 1e-9) t = std::min(t, ((dx > 0.0 ? max_x : min_x) - start_x) / dx);
      if (std::fabs(dy) > 1e-9) t = std::min(t, ((dy > 0.0 ? max_y : min_y) - start_y) / dy);
      t = std::clamp(t, 0.0, 1.0);
      worldToGrid(std::clamp(start_x + t * dx, min_x, max_x),
                  std::clamp(start_y + t * dy, min_y, max_y), gx, gy);
    }

    const int hard_cm = static_cast<int>(std::ceil(cfg_.hard_clearance_m * 100.0 - 1e-6));
    const auto isHardClear = [&](int x, int y) -> bool {
      const auto id = index(x, y);
      return !occupied_[id] && !terrain_blocked_[id] && static_cast<int>(clearance_2d_cm_[id]) >= hard_cm;
    };

    // Snap slightly grazing start/goal cells to nearest clear cell so wall-adjacent poses stay searchable.
    if (!isHardClear(sx, sy)) {
      if (!snapToNearestClear(sx, sy, 5, hard_cm, sx, sy)) {
        res.status = AstarStatus::NO_PATH;
        return finish();
      }
    }
    if (!isHardClear(gx, gy)) {
      if (!snapToNearestClear(gx, gy, 8, hard_cm, gx, gy)) {
        res.status = AstarStatus::NO_PATH;
        return finish();
      }
    }

    res.status = AstarStatus::NO_PATH;
    if (++search_stamp_ == 0) {
      std::fill(visit_stamp_.begin(), visit_stamp_.end(), 0);
      std::fill(closed_stamp_.begin(), closed_stamp_.end(), 0);
      search_stamp_ = 1;
    }
    const std::uint32_t stamp = search_stamp_;
    open_.clear();

    const std::size_t sid = index(sx, sy);
    const std::size_t gid = index(gx, gy);
    visit_stamp_[sid] = stamp;
    g_score_[sid] = 0.0;
    parent_[sid] = sid;
    const auto heuristic = [&](int x, int y) {
      return std::hypot(static_cast<double>(gx - x), static_cast<double>(gy - y)) * cfg_.resolution;
    };
    pushHeap({heuristic(sx, sy), 0.0, sid});

    const bool use_prev_path_hysteresis =
        has_prev_path_ &&
        (now_s - prev_path_time_s_) >= 0.0 && (now_s - prev_path_time_s_) <= 5.0 &&
        std::hypot(goal_x - prev_path_goal_x_, goal_y - prev_path_goal_y_) <= 0.50;
    const std::uint32_t prev_epoch = prev_path_epoch_;
    constexpr int dxs[8] = {1, 1, 0, -1, -1, -1, 0, 1};
    constexpr int dys[8] = {0, 1, 1, 1, 0, -1, -1, -1};
    const double soft_span = std::max(0.05, cfg_.soft_clearance_m - cfg_.hard_clearance_m);
    bool found = false;

    while (!open_.empty()) {
      if ((res.expanded_nodes & 255u) == 0 && budget_ms > 0.0 && elapsed_ms() >= budget_ms) {
        res.timed_out = true;
        res.status = AstarStatus::TIMEOUT;
        return finish();
      }
      const HeapNode top = popHeap();
      if (closed_stamp_[top.id] == stamp) continue;
      closed_stamp_[top.id] = stamp;
      if (top.id == gid) {
        found = true;
        break;
      }
      ++res.expanded_nodes;
      const int px = static_cast<int>(top.id % static_cast<std::size_t>(cfg_.nx));
      const int py = static_cast<int>(top.id / static_cast<std::size_t>(cfg_.nx));

      for (int d = 0; d < 8; ++d) {
        const int nx = px + dxs[d], ny = py + dys[d];
        if (nx < 0 || ny < 0 || nx >= cfg_.nx || ny >= cfg_.ny) continue;
        const std::size_t nid = index(nx, ny);
        if (closed_stamp_[nid] == stamp) continue;
        if (!isHardClear(nx, ny)) continue;
        if (d % 2 == 1) {
          if (!isHardClear(px + dxs[d], py) || !isHardClear(px, py + dys[d])) continue;
        }
        const double step_dist = (d % 2 ? 1.41421356237 : 1.0) * cfg_.resolution;
        double dz = 0.0;
        if (support_valid_[top.id] && support_valid_[nid]) {
          dz = std::fabs(static_cast<double>(support_z_[nid]) - static_cast<double>(support_z_[top.id]));
          if (dz > cfg_.max_step_m) continue;
          // On a 0.10 m global grid, an unsmoothed 0.06 m stair riser has cell slope
          // atan2(0.06, 0.10) = 0.54 rad > 0.45 rad. Exempt confirmed stair cells from
          // the cell-to-cell slope gate while preserving the hard max_step_m limit.
          const bool on_stair_edge = (stair_[top.id] != 0 || stair_[nid] != 0);
          if (!on_stair_edge && std::atan2(dz, step_dist) > cfg_.max_slope_rad) continue;
        }
        const bool known = (observed_[nid] != 0 || support_valid_[nid] != 0);
        double edge_cost = step_dist * (known ? 1.0 : cfg_.unknown_cost_multiplier) + 0.5 * dz;
        const double clr_m = static_cast<double>(clearance_2d_cm_[nid]) * 0.01;
        if (clr_m < cfg_.soft_clearance_m) {
          const double margin = (cfg_.soft_clearance_m - clr_m) / soft_span;
          edge_cost += step_dist * cfg_.centering_weight * margin * margin;
        }
        // Path hysteresis: 0.88x discount within 0.30 m of previous valid path ONLY on
        // observed cells (observed_ != 0), suppressing corridor branch flip-flop without
        // locking accidental detours through unobserved space.
        if (use_prev_path_hysteresis && observed_[nid] != 0 && prev_path_stamp_[nid] == prev_epoch) {
          edge_cost *= 0.88;
        }
        if (tabu_penalty_[nid] > 0.0f) {
          edge_cost += step_dist * static_cast<double>(tabu_penalty_[nid]);
        }
        const double tentative_g = top.g + edge_cost;
        if (visit_stamp_[nid] != stamp || tentative_g < g_score_[nid]) {
          visit_stamp_[nid] = stamp;
          g_score_[nid] = tentative_g;
          parent_[nid] = top.id;
          pushHeap({tentative_g + heuristic(nx, ny), tentative_g, nid});
        }
      }
    }

    if (!found) return finish();
    res.success = true;
    res.status = AstarStatus::SUCCESS;
    res.cost = g_score_[gid];
    std::vector<std::size_t> rev;
    rev.reserve(256);
    for (std::size_t cur = gid;; cur = parent_[cur]) {
      rev.push_back(cur);
      if (cur == sid || rev.size() > n_) break;
    }
    res.world_path.reserve(rev.size());
    for (auto it = rev.rbegin(); it != rev.rend(); ++it) {
      const int x = static_cast<int>(*it % static_cast<std::size_t>(cfg_.nx));
      const int y = static_cast<int>(*it / static_cast<std::size_t>(cfg_.nx));
      double wx = 0.0, wy = 0.0;
      gridToWorld(x, y, wx, wy);
      const double wz = support_valid_[*it] ? static_cast<double>(support_z_[*it]) : fallback_z;
      res.world_path.push_back({{wx, wy, wz}});
    }
    // Paint a 0.30 m corridor around this valid path for next-cycle hysteresis discount.
    if (++prev_path_epoch_ == 0) {
      std::fill(prev_path_stamp_.begin(), prev_path_stamp_.end(), 0);
      prev_path_epoch_ = 1;
    }
    const int hrad = std::max(1, static_cast<int>(std::ceil(0.30 / cfg_.resolution)));
    const int hrad2 = hrad * hrad;
    for (std::size_t cid : rev) {
      const int cx = static_cast<int>(cid % static_cast<std::size_t>(cfg_.nx));
      const int cy = static_cast<int>(cid / static_cast<std::size_t>(cfg_.nx));
      for (int dy = -hrad; dy <= hrad; ++dy) {
        const int yy = cy + dy;
        if (yy < 0 || yy >= cfg_.ny) continue;
        for (int dx = -hrad; dx <= hrad; ++dx) {
          if (dx * dx + dy * dy > hrad2) continue;
          const int xx = cx + dx;
          if (xx < 0 || xx >= cfg_.nx) continue;
          prev_path_stamp_[index(xx, yy)] = prev_path_epoch_;
        }
      }
    }
    prev_path_goal_x_ = goal_x;
    prev_path_goal_y_ = goal_y;
    prev_path_time_s_ = now_s;
    has_prev_path_ = true;
    return finish();
  }

  // Map-aware, anti-shortcut lookahead extraction with monotonic indexing,
  // curvature-adaptive distance limit (0.80 ~ 1.40 m), 40 deg corner cutoff,
  // line-of-sight + Tabu + non-stair elevation validation, and 0.12 m spatial hysteresis.
  GlobalLookahead extractSafeLookahead(const std::vector<std::array<double, 3>>& path,
                                       double start_x, double start_y,
                                       std::uint64_t goal_generation = 0,
                                       float min_clearance_m = 0.28f) {
    GlobalLookahead out;
    if (path.empty()) return out;
    if (!initialized_) {
      return extractLookahead(path, start_x, start_y, 1.40);
    }

    // 1. Monotonic index window [last_path_idx_, last_path_idx_ + 25] when tracking
    //    the same goal without large lateral deviation (< 1.0 m).
    std::size_t best_idx = 0;
    double best_d2 = std::numeric_limits<double>::infinity();
    bool used_window = false;
    if (has_last_lookahead_ && goal_generation == last_goal_generation_ &&
        last_path_idx_ < path.size()) {
      const std::size_t win_end = std::min(path.size(), last_path_idx_ + 26);
      std::size_t w_idx = last_path_idx_;
      double w_d2 = std::numeric_limits<double>::infinity();
      for (std::size_t i = last_path_idx_; i < win_end; ++i) {
        const double dx = path[i][0] - start_x;
        const double dy = path[i][1] - start_y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < w_d2) {
          w_d2 = d2;
          w_idx = i;
        }
      }
      const double d0_x = path[0][0] - start_x, d0_y = path[0][1] - start_y;
      const double d0_2 = d0_x * d0_x + d0_y * d0_y;
      // If a freshly replanned path starts right at the robot (d0 << w_d), start from 0.
      if (w_d2 < 1.0 * 1.0 && w_d2 <= d0_2 + 0.25 * 0.25) {
        best_idx = w_idx;
        best_d2 = w_d2;
        used_window = true;
      }
    }
    if (!used_window) {
      for (std::size_t i = 0; i < path.size(); ++i) {
        const double dx = path[i][0] - start_x;
        const double dy = path[i][1] - start_y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < best_d2) {
          best_d2 = d2;
          best_idx = i;
        }
      }
    }

    auto chordYaw = [&](std::size_t from_idx, std::size_t span) -> std::pair<bool, double> {
      const std::size_t to_idx = std::min(path.size() - 1, from_idx + span);
      if (to_idx <= from_idx) return {false, 0.0};
      const double dx = path[to_idx][0] - path[from_idx][0];
      const double dy = path[to_idx][1] - path[from_idx][1];
      if (std::hypot(dx, dy) < 1e-6) return {false, 0.0};
      return {true, std::atan2(dy, dx)};
    };

    // 2. Curvature-adaptive lookahead limit: 1.40 m straight -> 0.80 m sharp turn (>= 0.70 rad).
    constexpr double kSharpTurnRad = 0.70;  // ~40 deg
    constexpr std::size_t kChordSpan = 3;   // ~0.30-0.42 m smooths 8-connected grid zig-zag
    const auto init_chord = chordYaw(best_idx, kChordSpan);
    double max_turn_ahead = 0.0;
    if (init_chord.first) {
      double scan_accum = 0.0;
      for (std::size_t i = best_idx + 1; i < path.size(); ++i) {
        scan_accum += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
        if (scan_accum > 1.50) break;
        const auto cur_chord = chordYaw(i, kChordSpan);
        if (cur_chord.first) {
          const double dtheta = std::fabs(std::remainder(cur_chord.second - init_chord.second, 2.0 * M_PI));
          if (dtheta > max_turn_ahead) max_turn_ahead = dtheta;
        }
      }
    }
    const double turn_ratio = std::clamp(max_turn_ahead / kSharpTurnRad, 0.0, 1.0);
    const double max_lookahead_m = 1.40 - 0.60 * turn_ratio;

    // Inspect start support elevation, stair status, and local 2D corridor clearance.
    const double start_clr_m = queryClearanceM(start_x, start_y);
    const double path0_clr_m = queryClearanceM(path[best_idx][0], path[best_idx][1]);
    const double local_clr_m = std::min(start_clr_m, path0_clr_m);
    const float eff_min_clearance = (local_clr_m < 0.45)
        ? std::min(min_clearance_m, 0.20f)
        : min_clearance_m;
    out.local_clearance_2d_m = local_clr_m;
    // Scan upcoming 0.0 ~ 2.0 m path segment for minimum 2D corridor clearance w_ahead_m
    // so the arm can pre-emptively stow into kVertPos before entering narrow gates/corridors.
    double w_ahead = local_clr_m;
    double w_accum = 0.0;
    for (std::size_t i = best_idx; i < path.size(); ++i) {
      if (i > best_idx) {
        w_accum += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
        if (w_accum > 2.0) break;
      }
      w_ahead = std::min(w_ahead, queryClearanceM(path[i][0], path[i][1]));
    }
    out.w_ahead_m = w_ahead;

    bool start_has_z = false, start_stair = false;
    double start_z = path[best_idx][2];
    int sgx = 0, sgy = 0;
    if (worldToGrid(start_x, start_y, sgx, sgy)) {
      const auto sid = index(sgx, sgy);
      start_stair = (stair_[sid] != 0);
      if (support_valid_[sid] && std::isfinite(support_z_[sid])) {
        start_has_z = true;
        start_z = static_cast<double>(support_z_[sid]);
      }
    }
    if (!start_has_z && worldToGrid(path[best_idx][0], path[best_idx][1], sgx, sgy)) {
      const auto sid = index(sgx, sgy);
      start_stair = start_stair || (stair_[sid] != 0);
      if (support_valid_[sid] && std::isfinite(support_z_[sid])) {
        start_has_z = true;
        start_z = static_cast<double>(support_z_[sid]);
      }
    }

    auto elevationConsistent = [&](double cx, double cy, double cz, bool path_has_stair) -> bool {
      if (!start_has_z) return true;
      int cgx = 0, cgy = 0;
      if (!worldToGrid(cx, cy, cgx, cgy)) return false;
      const auto cid = index(cgx, cgy);
      const bool cand_stair = (stair_[cid] != 0);
      if (start_stair || cand_stair || path_has_stair) return true;
      double eval_z = cz;
      if (support_valid_[cid] && std::isfinite(support_z_[cid])) {
        eval_z = static_cast<double>(support_z_[cid]);
      } else if (observed_[cid]) {
        return false;
      }
      return std::fabs(eval_z - start_z) <= 0.16;
    };

    // 3. March along path with corner cutoff + visibility + elevation checks.
    bool found_safe = false;
    std::size_t safe_idx = best_idx;
    bool sharp_turn_cutoff = false;
    bool path_has_stair = start_stair;
    double accum = 0.0;
    double prev_yaw = init_chord.second;
    bool have_prev_yaw = init_chord.first;

    for (std::size_t i = best_idx; i < path.size(); ++i) {
      if (i > best_idx) {
        accum += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
        if (accum > max_lookahead_m) break;
      }
      int cgx = 0, cgy = 0;
      bool cand_in_tabu = false;
      if (worldToGrid(path[i][0], path[i][1], cgx, cgy)) {
        const auto cid = index(cgx, cgy);
        if (stair_[cid]) path_has_stair = true;
        cand_in_tabu = (tabu_penalty_[cid] > 0.5f);
      }
      // If Global A* itself intentionally routed through a soft-cost Tabu cell (no detour
      // available), do not let check_tabu truncate lookahead into a self-sealing stall; when
      // A* routes around Tabu (cand_in_tabu == false), check_tabu still strictly blocks shortcuts.
      const bool enforce_tabu_check = !cand_in_tabu;
      const bool clear_ok =
          isSegmentClear(start_x, start_y, path[i][0], path[i][1], eff_min_clearance, true,
                         enforce_tabu_check) &&
          elevationConsistent(path[i][0], path[i][1], path[i][2], path_has_stair);
      if (!clear_ok) {
        if (found_safe) break;
        continue;
      }
      // Require >= 0.35 m progress (or path end) before accepting found_safe so i == best_idx
      // (~0.04 m from robot) never prematurely breaks out and bypasses the [0.55, 0.90] m fallback.
      if (accum >= 0.35 || i + 1 == path.size()) {
        found_safe = true;
        safe_idx = i;
      }

      // Check sharp turn (>= 40 deg) only after advancing >= 0.55 m along the path:
      // keeps minimum corner-cutoff lookahead >= 0.55 m to prevent heading jitter.
      if (accum >= 0.55 && i + 2 < path.size()) {
        const auto out_chord = chordYaw(i, kChordSpan);
        if (out_chord.first) {
          const double from_init = init_chord.first
              ? std::fabs(std::remainder(out_chord.second - init_chord.second, 2.0 * M_PI))
              : 0.0;
          const double local_bend = have_prev_yaw
              ? std::fabs(std::remainder(out_chord.second - prev_yaw, 2.0 * M_PI))
              : 0.0;
          if (from_init > kSharpTurnRad || local_bend > kSharpTurnRad) {
            sharp_turn_cutoff = true;
            break;
          }
          prev_yaw = out_chord.second;
          have_prev_yaw = true;
        }
      }
    }

    // 4. Fallback when even the nearest segment is occluded: pick nearest safe-clearance
    //    transition point along the path in [0.55, 0.90] m (keeping floor >= 0.55 m).
    if (!found_safe) {
      const int min_cm = static_cast<int>(std::lround(std::max(0.0f, eff_min_clearance) * 100.0f));
      double fb_best_d2 = std::numeric_limits<double>::infinity();
      bool fb_found = false;
      std::size_t fb_idx = best_idx;
      double fb_accum = 0.0;
      bool fb_stair = start_stair;
      for (std::size_t i = best_idx; i < path.size(); ++i) {
        if (i > best_idx) {
          fb_accum += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
        }
        if (fb_accum > 0.90) break;
        int gx = 0, gy = 0;
        if (!worldToGrid(path[i][0], path[i][1], gx, gy)) continue;
        const auto id = index(gx, gy);
        if (stair_[id]) fb_stair = true;
        if (fb_accum < 0.55 && i + 1 < path.size()) continue;
        if (occupied_[id] || terrain_blocked_[id]) continue;
        if (static_cast<int>(clearance_2d_cm_[id]) < min_cm) continue;
        if (!elevationConsistent(path[i][0], path[i][1], path[i][2], fb_stair)) continue;
        const double dx = path[i][0] - start_x, dy = path[i][1] - start_y;
        const double d2 = dx * dx + dy * dy;
        if (d2 < fb_best_d2) {
          fb_best_d2 = d2;
          fb_idx = i;
          fb_found = true;
        }
      }
      if (fb_found) {
        safe_idx = fb_idx;
      } else {
        // Last resort: advance ~0.55 m along the A* path.
        double a = 0.0;
        safe_idx = best_idx;
        for (std::size_t i = best_idx + 1; i < path.size(); ++i) {
          a += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
          safe_idx = i;
          if (a >= 0.55) break;
        }
      }
    }

    out.valid = true;
    out.x = path[safe_idx][0];
    out.y = path[safe_idx][1];
    out.z = path[safe_idx][2];
    int ozx = 0, ozy = 0;
    if (worldToGrid(out.x, out.y, ozx, ozy)) {
      const auto oid = index(ozx, ozy);
      if (support_valid_[oid] && std::isfinite(support_z_[oid])) {
        out.z = static_cast<double>(support_z_[oid]);
      }
    }
    out.reached_path_end = (safe_idx + 1 >= path.size());
    out.path_sharp_turn = sharp_turn_cutoff;

    // Compute smooth tangent yaw at safe_idx.
    const std::size_t i0 = (safe_idx >= 2) ? (safe_idx - 2) : 0;
    const std::size_t i1 = std::min(path.size() - 1, safe_idx + 2);
    const double tdx = path[i1][0] - path[i0][0];
    const double tdy = path[i1][1] - path[i0][1];
    if (std::hypot(tdx, tdy) > 1e-6) {
      out.tangent_yaw = std::atan2(tdy, tdx);
    } else {
      out.tangent_yaw = std::atan2(out.y - start_y, out.x - start_x);
    }

    // 5. Spatial hysteresis (< 0.12 m): keep previous safe lookahead if still clear
    //    and elevation-consistent, preventing micro-jitter in place.
    if (has_last_lookahead_ && goal_generation == last_goal_generation_ &&
        !out.reached_path_end &&
        std::hypot(out.x - last_lookahead_x_, out.y - last_lookahead_y_) < 0.12 &&
        isSegmentClear(start_x, start_y, last_lookahead_x_, last_lookahead_y_, eff_min_clearance, true, true) &&
        elevationConsistent(last_lookahead_x_, last_lookahead_y_, last_lookahead_z_, path_has_stair)) {
      out.x = last_lookahead_x_;
      out.y = last_lookahead_y_;
      out.z = last_lookahead_z_;
      out.tangent_yaw = last_lookahead_yaw_;
      out.path_sharp_turn = out.path_sharp_turn || last_lookahead_sharp_;
    } else {
      last_lookahead_x_ = out.x;
      last_lookahead_y_ = out.y;
      last_lookahead_z_ = out.z;
      last_lookahead_yaw_ = out.tangent_yaw;
      last_lookahead_sharp_ = out.path_sharp_turn;
      has_last_lookahead_ = true;
    }
    last_path_idx_ = best_idx;
    last_goal_generation_ = goal_generation;
    return out;
  }

  static GlobalLookahead extractLookahead(const std::vector<std::array<double, 3>>& path,
                                          double start_x, double start_y, double lookahead_m = 2.0) {
    GlobalLookahead out;
    if (path.empty()) return out;
    std::size_t best_idx = 0;
    double best_d2 = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < path.size(); ++i) {
      const double dx = path[i][0] - start_x;
      const double dy = path[i][1] - start_y;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_idx = i;
      }
    }
    double accum = 0.0;
    std::size_t idx = best_idx;
    for (std::size_t i = best_idx + 1; i < path.size(); ++i) {
      accum += std::hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1]);
      idx = i;
      if (accum >= lookahead_m) break;
    }
    out.valid = true;
    out.x = path[idx][0];
    out.y = path[idx][1];
    out.z = path[idx][2];
    out.reached_path_end = (idx + 1 >= path.size());
    const std::size_t i0 = (idx >= 2) ? (idx - 2) : 0;
    const std::size_t i1 = std::min(path.size() - 1, idx + 2);
    const double tdx = path[i1][0] - path[i0][0];
    const double tdy = path[i1][1] - path[i0][1];
    if (std::hypot(tdx, tdy) > 1e-6) {
      out.tangent_yaw = std::atan2(tdy, tdx);
    } else {
      out.tangent_yaw = std::atan2(out.y - start_y, out.x - start_x);
    }
    return out;
  }

 private:
  struct HeapNode {
    double f{0.0}, g{0.0};
    std::size_t id{0};
  };
  struct TabuZone {
    double x{0.0}, y{0.0}, radius{0.8}, created_s{0.0}, expire_s{0.0};
    float peak_penalty{8.0f};
  };
  struct TabuTrigger {
    double x{0.0}, y{0.0}, stamp_s{0.0};
  };

  void pushHeap(const HeapNode& node) {
    open_.push_back(node);
    std::size_t i = open_.size() - 1;
    while (i > 0) {
      const std::size_t p = (i - 1) >> 1;
      if (open_[p].f <= open_[i].f) break;
      std::swap(open_[p], open_[i]);
      i = p;
    }
  }

  HeapNode popHeap() {
    const HeapNode top = open_.front();
    open_.front() = open_.back();
    open_.pop_back();
    std::size_t i = 0;
    const std::size_t n = open_.size();
    while (true) {
      const std::size_t l = (i << 1) + 1, r = l + 1;
      std::size_t smallest = i;
      if (l < n && open_[l].f < open_[smallest].f) smallest = l;
      if (r < n && open_[r].f < open_[smallest].f) smallest = r;
      if (smallest == i) break;
      std::swap(open_[i], open_[smallest]);
      i = smallest;
    }
    return top;
  }

  bool snapToNearestClear(int cx, int cy, int max_rad, int hard_cm, int& ox, int& oy) const {
    int best_x = cx, best_y = cy;
    int best_d2 = std::numeric_limits<int>::max();
    for (int r = 1; r <= max_rad; ++r) {
      bool found_ring = false;
      for (int dy = -r; dy <= r; ++dy) {
        for (int dx = -r; dx <= r; ++dx) {
          if (std::max(std::abs(dx), std::abs(dy)) != r) continue;
          const int x = cx + dx, y = cy + dy;
          if (x < 0 || y < 0 || x >= cfg_.nx || y >= cfg_.ny) continue;
          const auto id = index(x, y);
          if (occupied_[id] || terrain_blocked_[id]) continue;
          if (static_cast<int>(clearance_2d_cm_[id]) < hard_cm) continue;
          const int d2 = dx * dx + dy * dy;
          if (d2 < best_d2) {
            best_d2 = d2;
            best_x = x;
            best_y = y;
            found_ring = true;
          }
        }
      }
      if (found_ring) {
        ox = best_x;
        oy = best_y;
        return true;
      }
    }
    return false;
  }

  // Exact 1D Felzenszwalb-Huttenlocher squared distance transform on [0, len).
  void edt1d(int len) {
    constexpr float kInf = 1e20f;
    int k = 0;
    edt_v_[0] = 0;
    edt_z_[0] = -kInf;
    edt_z_[1] = kInf;
    for (int q = 1; q < len; ++q) {
      float s = 0.0f;
      while (true) {
        const int vk = edt_v_[k];
        if (edt_f_[q] >= kInf * 0.5f && edt_f_[vk] >= kInf * 0.5f) {
          s = kInf;
        } else {
          s = ((edt_f_[q] + static_cast<float>(q * q)) - (edt_f_[vk] + static_cast<float>(vk * vk))) /
              static_cast<float>(2 * (q - vk));
        }
        if (s > edt_z_[k]) break;
        if (--k < 0) {
          k = 0;
          edt_v_[0] = q;
          edt_z_[0] = -kInf;
          edt_z_[1] = kInf;
          goto next_q;
        }
      }
      ++k;
      edt_v_[k] = q;
      edt_z_[k] = s;
      edt_z_[k + 1] = kInf;
    next_q:;
    }
    k = 0;
    for (int q = 0; q < len; ++q) {
      while (edt_z_[k + 1] < static_cast<float>(q)) ++k;
      const int dq = q - edt_v_[k];
      edt_d_[q] = static_cast<float>(dq * dq) + edt_f_[edt_v_[k]];
    }
  }

  // Exact 2D EDT over the dirty patch padded by 12 cells (1.20 m >> 0.65 m soft cutoff).
  void updateLocalEdt(int min_gx, int min_gy, int max_gx, int max_gy) {
    constexpr int kPad = 12;
    constexpr float kInf = 1e20f;
    const int x0 = std::max(0, min_gx - kPad);
    const int y0 = std::max(0, min_gy - kPad);
    const int x1 = std::min(cfg_.nx - 1, max_gx + kPad);
    const int y1 = std::min(cfg_.ny - 1, max_gy + kPad);
    const int w = x1 - x0 + 1;
    const int h = y1 - y0 + 1;
    if (w <= 0 || h <= 0) return;

    edt_buf_.assign(static_cast<std::size_t>(w) * h, kInf);
    for (int dy = 0; dy < h; ++dy) {
      const int gy = y0 + dy;
      for (int dx = 0; dx < w; ++dx) {
        const auto gid = index(x0 + dx, gy);
        edt_f_[dx] = (occupied_[gid] || terrain_blocked_[gid]) ? 0.0f : kInf;
      }
      edt1d(w);
      for (int dx = 0; dx < w; ++dx) {
        edt_buf_[static_cast<std::size_t>(dy) * w + dx] = edt_d_[dx];
      }
    }
    const int write_x0 = std::max(0, min_gx - 8);
    const int write_y0 = std::max(0, min_gy - 8);
    const int write_x1 = std::min(cfg_.nx - 1, max_gx + 8);
    const int write_y1 = std::min(cfg_.ny - 1, max_gy + 8);
    const float res_cm = static_cast<float>(cfg_.resolution * 100.0);

    for (int dx = 0; dx < w; ++dx) {
      const int gx = x0 + dx;
      if (gx < write_x0 || gx > write_x1) continue;
      for (int dy = 0; dy < h; ++dy) {
        edt_f_[dy] = edt_buf_[static_cast<std::size_t>(dy) * w + dx];
      }
      edt1d(h);
      for (int dy = 0; dy < h; ++dy) {
        const int gy = y0 + dy;
        if (gy < write_y0 || gy > write_y1) continue;
        const float d2 = edt_d_[dy];
        const int cm = (d2 >= kInf * 0.25f)
            ? 255
            : std::min(255, static_cast<int>(std::lround(std::sqrt(std::max(0.0f, d2)) * res_cm)));
        clearance_2d_cm_[index(gx, gy)] = static_cast<std::uint8_t>(cm);
      }
    }
  }

  void rebuildTabuLayer(double now_s) {
    tabu_zones_.erase(
        std::remove_if(tabu_zones_.begin(), tabu_zones_.end(),
                       [now_s](const TabuZone& z) { return now_s >= z.expire_s; }),
        tabu_zones_.end());
    std::fill(tabu_penalty_.begin(), tabu_penalty_.end(), 0.0f);
    for (const auto& z : tabu_zones_) {
      const double ttl_total = std::max(1e-3, z.expire_s - z.created_s);
      const double ttl_ratio = std::clamp((z.expire_s - now_s) / ttl_total, 0.0, 1.0);
      const int cx = static_cast<int>(std::floor((z.x - origin_x_) / cfg_.resolution));
      const int cy = static_cast<int>(std::floor((z.y - origin_y_) / cfg_.resolution));
      const int rad = static_cast<int>(std::ceil(z.radius / cfg_.resolution));
      for (int dy = -rad; dy <= rad; ++dy) {
        const int gy = cy + dy;
        if (gy < 0 || gy >= cfg_.ny) continue;
        for (int dx = -rad; dx <= rad; ++dx) {
          const int gx = cx + dx;
          if (gx < 0 || gx >= cfg_.nx) continue;
          double wx = 0.0, wy = 0.0;
          gridToWorld(gx, gy, wx, wy);
          const double dist = std::hypot(wx - z.x, wy - z.y);
          if (dist > z.radius) continue;
          const float w = static_cast<float>(z.peak_penalty * ttl_ratio * (1.0 - 0.5 * dist / z.radius));
          auto& cell = tabu_penalty_[index(gx, gy)];
          if (w > cell) cell = w;
        }
      }
    }
  }

  Config cfg_;
  std::size_t n_{0};
  bool initialized_{false};
  double origin_x_{0.0}, origin_y_{0.0};
  std::vector<std::uint8_t> observed_, occupied_, stair_, support_valid_, terrain_blocked_;
  std::vector<float> support_z_;
  std::vector<std::uint8_t> clearance_2d_cm_;
  std::vector<float> tabu_penalty_;
  std::vector<TabuZone> tabu_zones_;
  std::vector<TabuTrigger> tabu_history_;
  double last_tabu_radius_{0.0}, last_tabu_ttl_{0.0};

  // Pre-allocated A* & EDT scratch buffers (zero dynamic allocation per solve).
  std::vector<double> g_score_;
  std::vector<std::size_t> parent_;
  std::vector<std::uint32_t> visit_stamp_, closed_stamp_, prev_path_stamp_;
  std::uint32_t search_stamp_{0}, prev_path_epoch_{0};
  bool has_prev_path_{false};
  double prev_path_goal_x_{0.0}, prev_path_goal_y_{0.0};
  double prev_path_time_s_{-1e9};
  std::vector<HeapNode> open_;
  std::vector<int> edt_v_;
  std::vector<float> edt_z_, edt_f_, edt_d_, edt_buf_;

  // Stateful lookahead tracking for monotonic indexing and spatial hysteresis.
  bool has_last_lookahead_{false};
  double last_lookahead_x_{0.0}, last_lookahead_y_{0.0}, last_lookahead_z_{0.0};
  double last_lookahead_yaw_{0.0};
  bool last_lookahead_sharp_{false};
  std::size_t last_path_idx_{0};
  std::uint64_t last_goal_generation_{0};
};

}  // namespace go_planner_topology
