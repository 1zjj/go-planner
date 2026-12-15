#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <deque>
#include <limits>
#include <string>
#include <utility>
#include <vector>
namespace go_planner_topology {
enum class EscapeState:std::uint8_t{
  IDLE=0,FIND_BACKTRACK=1,BACKTRACK=2,COMPACT_TURN=3,REPLAN=4,FAILED=5,IN_PLACE_ADJUST=6
};

// Record pose history ONLY during normal IDLE travel (never during BACKTRACK/COMPACT_TURN)
// with minimum spacing >= min_step_m (default 0.12 m) to prevent backtrack ping-pong pollution.
inline bool shouldRecordPoseHistory(EscapeState state, bool has_last,
                                    double x, double y, double last_x, double last_y,
                                    double min_step_m = 0.12) {
  if (state != EscapeState::IDLE) return false;
  if (!has_last) return true;
  return std::hypot(x - last_x, y - last_y) >= min_step_m;
}

// Trim tail poses that were already consumed during BACKTRACK so a subsequent escape
// never pulls the robot repeatedly back over the same already-retreated corridor segment.
inline void trimConsumedPoseHistory(std::deque<std::array<double, 3>>& history,
                                    std::size_t consumed_tail_count) {
  if (history.empty() || consumed_tail_count == 0) return;
  const std::size_t drop = std::min(consumed_tail_count, history.size() - 1);
  for (std::size_t i = 0; i < drop; ++i) history.pop_back();
}

// Reset MPPI warm-start on solver_goal jump ONLY outside in-place turning and after
// in_place_turn_active_ has finalized solver_goal (threshold default 0.65 m).
inline bool shouldResetWarmStartForSubgoalJump(bool in_place_turn_active, bool has_prev,
                                               double goal_x, double goal_y,
                                               double prev_x, double prev_y,
                                               double threshold_m = 0.65) {
  if (in_place_turn_active || !has_prev) return false;
  return std::hypot(goal_x - prev_x, goal_y - prev_y) > threshold_m;
}

// Three-tier continuous ceiling clearance regimes derived from z_ceil_m (height above local floor):
//   - OPEN (> 1.85 m):  unconstrained sky; permits full vertical posture (kHomotopicVertArm).
//   - MID  (1.25, 1.85]: moderate overhead ceiling (e.g., 1.55 m canopy/workbench); permits
//                        mid-height over-table postures (rod_z ~ 1.10-1.26 m) instead of low lock.
//   - LOW  (<= 1.25 m): very low beam/lintel (e.g., 0.95-1.05 m); requires low flat posture.
enum class CeilingRegime : std::uint8_t {
  LOW = 0,
  MID = 1,
  OPEN = 2
};

constexpr double kCeilingOpenThresholdM = 1.85;
constexpr double kCeilingLowThresholdM = 1.25;

inline CeilingRegime classifyCeilingRegime(double z_ceil_m) {
  if (!std::isfinite(z_ceil_m) || z_ceil_m > kCeilingOpenThresholdM) {
    return CeilingRegime::OPEN;
  }
  if (z_ceil_m > kCeilingLowThresholdM) {
    return CeilingRegime::MID;
  }
  return CeilingRegime::LOW;
}

// Continuous yaw-aligned XZ sagittal-plane asymmetric forward overhead OBB:
// Transforms obstacle points into the robot body frame (x_local, y_local) using robot_yaw,
// and returns the lowest obstacle height ABOVE LOCAL FLOOR (pz - (z_base - base_height_m))
// inside x_local in [min_x, max_x] (default [-0.85, +1.55] m for early beam lookahead),
// |y_local| <= half_y (default 0.32 m sagittal lift corridor), pz >= z_base + 0.45 m.
// When min_cluster_points > 1 (e.g. 3), requires at least min_cluster_points hits in the OBB
// and returns the k-th lowest height, rejecting isolated 1-2 point stray clutter.
// Returns +INF if fewer than min_cluster_points overhead hits lie inside the OBB.
inline double overheadCeilingHeightM(double robot_x, double robot_y, double z_base,
                                     double base_height_m, double robot_yaw,
                                     const std::vector<std::array<float, 3>>& obstacle_points,
                                     double min_x = -0.85, double max_x = 1.55,
                                     double half_y = 0.32,
                                     std::size_t min_cluster_points = 1) {
  const double c = std::cos(robot_yaw);
  const double s = std::sin(robot_yaw);
  const double z_lo = z_base + 0.45;
  const double z_floor = z_base - base_height_m;
  if (min_cluster_points <= 1) {
    double z_min_above_floor = std::numeric_limits<double>::infinity();
    for (const auto& p : obstacle_points) {
      const double pz = static_cast<double>(p[2]);
      if (!std::isfinite(pz) || pz < z_lo) continue;
      const double dx = static_cast<double>(p[0]) - robot_x;
      const double dy = static_cast<double>(p[1]) - robot_y;
      const double x_local = c * dx + s * dy;
      const double y_local = -s * dx + c * dy;
      if (x_local >= min_x && x_local <= max_x && std::fabs(y_local) <= half_y) {
        const double h_above_floor = pz - z_floor;
        if (h_above_floor < z_min_above_floor) {
          z_min_above_floor = h_above_floor;
        }
      }
    }
    return z_min_above_floor;
  }
  std::vector<double> hits;
  hits.reserve(32);
  for (const auto& p : obstacle_points) {
    const double pz = static_cast<double>(p[2]);
    if (!std::isfinite(pz) || pz < z_lo) continue;
    const double dx = static_cast<double>(p[0]) - robot_x;
    const double dy = static_cast<double>(p[1]) - robot_y;
    const double x_local = c * dx + s * dy;
    const double y_local = -s * dx + c * dy;
    if (x_local >= min_x && x_local <= max_x && std::fabs(y_local) <= half_y) {
      hits.push_back(pz - z_floor);
    }
  }
  if (hits.size() < min_cluster_points) {
    return std::numeric_limits<double>::infinity();
  }
  const std::size_t kth = min_cluster_points - 1;
  std::nth_element(hits.begin(), hits.begin() + kth, hits.end());
  return hits[kth];
}

// Debounce transitions into LOW ceiling regime (z_ceil <= 1.25 m) across >= min_confirm_frames
// (default 2 consecutive frames) so a single-frame stray clutter return never drops the arm
// downward over a workbench under a 1.55 m canopy.
struct LowCeilingDebounce {
  int min_confirm_frames{2};
  int low_streak{0};
  double last_non_low_z{std::numeric_limits<double>::infinity()};

  void reset() {
    low_streak = 0;
    last_non_low_z = std::numeric_limits<double>::infinity();
  }

  double filter(double raw_z_ceil_m) {
    if (std::isfinite(raw_z_ceil_m) && raw_z_ceil_m <= kCeilingLowThresholdM) {
      ++low_streak;
      if (low_streak >= min_confirm_frames) {
        return raw_z_ceil_m;
      }
      return last_non_low_z;
    }
    low_streak = 0;
    last_non_low_z = raw_z_ceil_m;
    return raw_z_ceil_m;
  }
};

// Parse key=value fields from /planning/control/shield_state published by safety_shield_node.
inline bool parseShieldStateSummary(const std::string& data,
                                    std::string& out_reason,
                                    double& out_raw_clearance_m) {
  out_reason.clear();
  out_raw_clearance_m = std::numeric_limits<double>::quiet_NaN();
  bool found_reason = false;
  std::size_t pos = 0;
  while (pos < data.size()) {
    while (pos < data.size() && data[pos] == ' ') ++pos;
    if (pos >= data.size()) break;
    std::size_t end = data.find(' ', pos);
    if (end == std::string::npos) end = data.size();
    const std::size_t eq = data.find('=', pos);
    if (eq != std::string::npos && eq < end) {
      const std::string key = data.substr(pos, eq - pos);
      const std::string val = data.substr(eq + 1, end - (eq + 1));
      if (key == "reason") {
        out_reason = val;
        found_reason = true;
      } else if (key == "raw_preview_clearance") {
        if (val != "NOT_EVALUATED" && !val.empty()) {
          char* parse_end = nullptr;
          const double parsed = std::strtod(val.c_str(), &parse_end);
          if (parse_end != val.c_str() && std::isfinite(parsed)) {
            out_raw_clearance_m = parsed;
          }
        }
      }
    }
    pos = end;
  }
  return found_reason;
}

inline bool isShieldHardStopBelowClearance(const std::string& reason,
                                           double raw_preview_clearance_m) {
  if (reason.find("below_clearance_force_replan") != std::string::npos) {
    return true;
  }
  return std::isfinite(raw_preview_clearance_m) && raw_preview_clearance_m < 0.03;
}

// Rate-limit /planning/FORCE_REPLAN warm-start resets (default 0.50 s cooldown) so 50 Hz
// shield hard-stop bursts do not destroy MPPI warm-start continuity on every single cycle.
inline bool shouldResetWarmStartForForceReplan(double now_s, double last_reset_s,
                                               bool has_last_reset,
                                               double cooldown_s = 0.50) {
  if (!has_last_reset) return true;
  if (!std::isfinite(now_s) || !std::isfinite(last_reset_s)) return true;
  return (now_s - last_reset_s) >= cooldown_s || (now_s < last_reset_s);
}

// Compute IDLE base-speed scaling for mid-ceiling / low-longitudinal modes:
//   - Whenever effective clearance is safe (>= 0.03 m):
//     * MID ceiling zones keep >= 0.65x (~0.091 m/s, matching IN_PLACE_ADJUST).
//     * LOW sagittal zones keep >= 0.35x (~0.049 m/s), cleanly above the 0.015 m/s hard
//       actuator deadzone so initial foyer folding & narrow approaches never stall into
//       wheel-leg stiction.
//   - Only when clearance drops below the 3 cm redline (< 0.03 m) drop to 0.05x.
inline double idleMidLowArmBaseScale(bool want_mid_height_idle,
                                     double effective_clearance_m,
                                     double max_arm_err_rad) {
  const bool tight_and_unconverged =
      std::isfinite(effective_clearance_m) && effective_clearance_m < 0.08 &&
      std::isfinite(max_arm_err_rad) && max_arm_err_rad > 0.45;
  if (!tight_and_unconverged) {
    return 1.0;
  }
  if (!std::isfinite(effective_clearance_m) || effective_clearance_m < 0.03) {
    return 0.05;
  }
  return want_mid_height_idle ? 0.65 : 0.35;
}

// Determine whether mandatory overhead ceiling lowering is actively required:
//   - False when z_ceil_m is non-finite or rod_z_max_above_floor <= z_ceil_m - surface_margin_m.
//   - Also false once the arm has already converged to the low flat posture
//     (low_arm_max_err_rad < 0.25 rad) AND predicted 3D ESDF clearance is safe (>= 0.03 m),
//     preventing pitch/radius margin noise from triggering slow creeping under 0.95 m beams
//     and letting 3D ESDF + 50 Hz shield regulate cruise speed directly.
inline bool shouldThrottleForCeilingHeight(double z_ceil_m, double rod_z_max_above_floor,
                                           double low_arm_max_err_rad,
                                           double predicted_clearance_m,
                                           double surface_margin_m = 0.08) {
  if (!std::isfinite(z_ceil_m)) return false;
  if (rod_z_max_above_floor <= z_ceil_m - surface_margin_m) return false;
  if (low_arm_max_err_rad < 0.25 && std::isfinite(predicted_clearance_m) &&
      predicted_clearance_m >= 0.03) {
    return false;
  }
  return true;
}

// Forward-speed scale during mandatory high->low ceiling transition: slows forward motion so
// arm lowering finishes before reaching the low beam, while keeping cruise >= min_vx_m_s
// (default 0.06 m/s) so the base never drops into the ~0.015 m/s crawl zone that triggers
// IDLE <-> IN_PLACE_ADJUST watchdog oscillation.
inline double ceilingTransitionBaseScale(double base_scale, double max_vx_m_s,
                                         double min_vx_m_s = 0.06) {
  if (!(max_vx_m_s > 1e-4)) return std::min(base_scale, 0.25);
  const double floor_scale = std::clamp(min_vx_m_s / max_vx_m_s, 0.25, 1.0);
  return std::max(std::min(base_scale, floor_scale), floor_scale);
}

// Bounded reverse velocity magnitude (m/s) permitted during IN_PLACE_ADJUST in low-longitudinal
// obstacle courses:
//   - Normal safe navigation (effective_clearance_m >= 0.03 m): strictly forbid reverse (0.0 m/s)
//     to prevent forward/reverse ping-pong inside narrow corridors.
//   - Pinned below 3 cm redline (effective_clearance_m < 0.03 m): immediately unlock bounded
//     0.10 m/s reverse when consecutive MPPI full-rejection (>= 3 frames) OR the 50 Hz raw-cloud
//     shield reports a < 3 cm hard stop OR IN_PLACE_ADJUST has been stalled >= 1.0 s.
inline float inPlaceAdjustMaxReverseVx(bool use_low_long_mode,
                                       int consecutive_mppi_failures,
                                       double effective_clearance_m,
                                       bool shield_hard_stop_below_3cm = false,
                                       double in_place_stalled_s = 0.0) {
  if (!use_low_long_mode) return 0.0f;
  if (std::isfinite(effective_clearance_m) && effective_clearance_m >= 0.03) {
    return 0.0f;
  }
  const bool pinned_wall_lock =
      (consecutive_mppi_failures >= 3) ||
      shield_hard_stop_below_3cm ||
      (std::isfinite(in_place_stalled_s) && in_place_stalled_s >= 1.0);
  return pinned_wall_lock ? 0.10f : 0.0f;
}

// Coordinated IN_PLACE_ADJUST velocity/subgoal directive resolving greedy-forward wall lock:
//   - When adjust_reverse_vx > 1e-4f (< 3 cm pinned wall/shield-stop/stall pull-back):
//     clamp max_vx = 0.0f, pull solver_goal 0.30 m behind start along -heading, relax
//     goal_yaw_weight to 0.5f around start_yaw (so MPPI never wrenches the chassis/rod into a
//     side wall while backing out), and set prefer_reverse = true & enable_reverse_prior = true.
//   - When adjust_reverse_vx <= 1e-4f (normal >= 3 cm clearance): keep forward solver_goal,
//     in_place_target_yaw with goal_yaw_weight = 5.0f, and max_vx = 0.65 * base_max_vx.
struct InPlaceAdjustDirective {
  bool reverse_pullback_active{false};
  float max_vx{0.0f};
  float max_reverse_vx{0.0f};
  float goal_yaw_weight{5.0f};
  bool prefer_reverse{false};
  bool enable_reverse_prior{false};
  double goal_x{0.0};
  double goal_y{0.0};
  double goal_yaw{0.0};
};

// Hysteresis latch for IN_PLACE_ADJUST < 3 cm reverse pull-back:
//   - Latches ON strictly when effective_clearance_m < 0.03 m meets the pinned-wall trigger.
//   - Stays latched across 0.029 <-> 0.031 m raw-cloud chatter for a crisp pull-back burst
//     until clearance recovers to >= 0.045 m, OR the robot backs off >= 0.12 m, OR 1.5 s
//     elapses (so narrow 0.90 m corridors never lock in reverse).
inline bool updateInPlacePullbackLatch(bool currently_latched,
                                       bool use_low_long_mode,
                                       int consecutive_mppi_failures,
                                       double effective_clearance_m,
                                       bool shield_hard_stop_below_3cm,
                                       double in_place_stalled_s,
                                       double pulled_back_dist_m,
                                       double latched_elapsed_s) {
  if (!use_low_long_mode) return false;
  if (!currently_latched) {
    return inPlaceAdjustMaxReverseVx(
               use_low_long_mode, consecutive_mppi_failures,
               effective_clearance_m, shield_hard_stop_below_3cm,
               in_place_stalled_s) > 1e-4f;
  }
  const bool clear_enough =
      std::isfinite(effective_clearance_m) && effective_clearance_m >= 0.045;
  const bool backed_out_safely =
      std::isfinite(pulled_back_dist_m) && pulled_back_dist_m >= 0.12;
  const bool timed_out =
      std::isfinite(latched_elapsed_s) && latched_elapsed_s >= 1.5;
  return !(clear_enough || backed_out_safely || timed_out);
}

inline InPlaceAdjustDirective buildInPlaceAdjustDirective(
    bool use_low_long_mode, int consecutive_mppi_failures,
    double effective_clearance_m, bool shield_hard_stop_below_3cm,
    double in_place_stalled_s, float base_max_vx,
    double start_x, double start_y, double start_yaw,
    double forward_goal_x, double forward_goal_y,
    double forward_goal_yaw = 0.0,
    double pull_back_m = 0.30,
    bool pullback_latched = false) {
  InPlaceAdjustDirective out;
  out.max_reverse_vx = inPlaceAdjustMaxReverseVx(
      use_low_long_mode, consecutive_mppi_failures, effective_clearance_m,
      shield_hard_stop_below_3cm, in_place_stalled_s);
  if (out.max_reverse_vx > 1e-4f || (use_low_long_mode && pullback_latched)) {
    out.reverse_pullback_active = true;
    out.max_vx = 0.0f;
    // 0.22 m/s ensures even at 0.25..0.35 shield protection scale (0.055..0.077 m/s)
    // the reverse pull-back cleanly overcomes wheel-leg stiction while staying well
    // within the 0.30 m/s shield reverse ceiling.
    out.max_reverse_vx = std::max(out.max_reverse_vx, 0.22f);
    out.goal_yaw_weight = 0.5f;
    out.prefer_reverse = true;
    out.enable_reverse_prior = true;
    out.goal_x = start_x - pull_back_m * std::cos(start_yaw);
    out.goal_y = start_y - pull_back_m * std::sin(start_yaw);
    out.goal_yaw = start_yaw;
  } else {
    out.reverse_pullback_active = false;
    out.max_vx = static_cast<float>(base_max_vx * 0.65);
    out.goal_yaw_weight = 5.0f;
    out.prefer_reverse = false;
    out.enable_reverse_prior = false;
    out.goal_x = forward_goal_x;
    out.goal_y = forward_goal_y;
    out.goal_yaw = forward_goal_yaw;
  }
  return out;
}

// Clearance-adaptive MPPI arm_goal_weight distinguishing safe 3D obstacle avoidance from
// mandatory overhead height-limit lowering:
//   - ceiling_height_exceeded (e.g. rod_z_max > z_ceil_m - 0.15 m): retain 3.5 pull so large-stroke
//     vertical -> flat/mid lowering completes decisively before entering a low beam/lintel.
//   - IN_PLACE_ADJUST or clearance < 0.15 m (within ceiling envelope): decays into [0.20, 0.50] so
//     arm_goal_cost stays strictly below soft_clearance_cost max (~1.41) for free 3D ESDF motion.
//   - Open space (clearance >= 0.15 m): gentle regularization in [1.50, 2.30].
inline double clearanceAdaptiveArmWeight(double clearance_m, bool in_place_adjust,
                                         bool ceiling_height_exceeded = false) {
  if (ceiling_height_exceeded) return 3.5;
  if (in_place_adjust) return 0.35;
  if (!std::isfinite(clearance_m) || clearance_m < 0.15) {
    const double c = std::isfinite(clearance_m) ? clearance_m : 0.03;
    const double t = std::clamp((c - 0.03) / 0.12, 0.0, 1.0);
    return 0.20 + 0.30 * t;
  }
  const double t = std::clamp((clearance_m - 0.15) / 0.15, 0.0, 1.0);
  return 1.50 + 0.80 * t;
}

// Scan along global A* guide_world_path over arc length [min_dist_m, max_dist_m] (default 0.30..1.60 m)
// ahead of robot_xy and return the maximum turning angle (rad) to trigger pre-emptive posture lifts
// before entering sharp narrow bends.
inline double computeAheadTurnAngleRad(const std::vector<std::array<double, 3>>& world_path,
                                       double robot_x, double robot_y, double robot_yaw,
                                       double min_dist_m = 0.30, double max_dist_m = 1.60) {
  if (world_path.size() < 3) return 0.0;
  std::size_t best_idx = 0;
  double best_d2 = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < world_path.size(); ++i) {
    const double dx = world_path[i][0] - robot_x;
    const double dy = world_path[i][1] - robot_y;
    const double d2 = dx * dx + dy * dy;
    if (d2 < best_d2) {
      best_d2 = d2;
      best_idx = i;
    }
  }
  if (best_d2 > 2.25) return 0.0;
  std::vector<std::pair<double, double>> tangents;
  double accum = 0.0;
  std::size_t prev_i = best_idx;
  for (std::size_t i = best_idx + 1; i < world_path.size(); ++i) {
    const double ds = std::hypot(world_path[i][0] - world_path[i - 1][0],
                                 world_path[i][1] - world_path[i - 1][1]);
    accum += ds;
    const double chord = std::hypot(world_path[i][0] - world_path[prev_i][0],
                                    world_path[i][1] - world_path[prev_i][1]);
    if (chord >= 0.25) {
      tangents.emplace_back(accum, std::atan2(world_path[i][1] - world_path[prev_i][1],
                                              world_path[i][0] - world_path[prev_i][0]));
      prev_i = i;
    }
    if (accum >= max_dist_m) break;
  }
  if (tangents.empty()) return 0.0;
  double max_turn = 0.0;
  const double entry_yaw = tangents.front().second;
  for (std::size_t i = 0; i < tangents.size(); ++i) {
    if (tangents[i].first < min_dist_m) continue;
    const double d_entry = std::fabs(std::remainder(tangents[i].second - entry_yaw, 2.0 * M_PI));
    const double d_robot = std::fabs(std::remainder(tangents[i].second - robot_yaw, 2.0 * M_PI));
    max_turn = std::max(max_turn, std::max(d_entry, d_robot));
    if (i > 0) {
      const double d_local =
          std::fabs(std::remainder(tangents[i].second - tangents[i - 1].second, 2.0 * M_PI));
      max_turn = std::max(max_turn, d_local);
    }
  }
  return max_turn;
}

// Yaw-aligned XZ sagittal-plane overhead clearance OBB (boolean convenience wrapper):
// Transforms obstacle points into the robot body frame (x_local, y_local) using robot_yaw,
// and blocks ONLY points inside the homotopic rod lift corridor:
//   |x_local| <= half_x (default 0.85 m), |y_local| <= half_y (default 0.30 m),
//   z in [z_base + 0.45 m, z_base + 1.95 m].
// Catches overhanging crossbeams/TVs fore & aft along the rod while ignoring full-height
// narrow-corridor side walls (e.g., |y_local| = 0.54 m in a 1.08 m S-bend).
inline bool isOverheadClear(double robot_x, double robot_y, double z_base, double robot_yaw,
                            const std::vector<std::array<float, 3>>& obstacle_points,
                            double half_x = 0.85, double half_y = 0.30) {
  const double c = std::cos(robot_yaw);
  const double s = std::sin(robot_yaw);
  const double z_lo = z_base + 0.45;
  const double z_hi = z_base + 1.95;
  for (const auto& p : obstacle_points) {
    const double pz = static_cast<double>(p[2]);
    if (pz < z_lo || pz > z_hi) continue;
    const double dx = static_cast<double>(p[0]) - robot_x;
    const double dy = static_cast<double>(p[1]) - robot_y;
    const double x_local = c * dx + s * dy;
    const double y_local = -s * dx + c * dy;
    if (std::fabs(x_local) <= half_x && std::fabs(y_local) <= half_y) return false;
  }
  return true;
}

// Legacy isotropic circular overhead check preserved for backward compatibility with older unit tests.
inline bool isOverheadClear(double robot_x, double robot_y, double z_base,
                            const std::vector<std::array<float, 3>>& obstacle_points,
                            double radius_xy = 0.85) {
  const double r2 = radius_xy * radius_xy;
  const double z_lo = z_base + 0.45;
  const double z_hi = z_base + 1.95;
  for (const auto& p : obstacle_points) {
    const double pz = static_cast<double>(p[2]);
    if (pz < z_lo || pz > z_hi) continue;
    const double dx = static_cast<double>(p[0]) - robot_x;
    const double dy = static_cast<double>(p[1]) - robot_y;
    if (dx * dx + dy * dy <= r2) return false;
  }
  return true;
}

// Narrow-corridor ahead threshold (0.65 m) covers 1.05 m gates (0.525 m half-width)
// and 1.12 m L-corridors so the 1.5 m rod pre-emptively stows before entering.
constexpr double kNarrowCorridorAheadThresholdM = 0.65;
constexpr double kGoalStartupGraceS = 2.5;

inline bool isNarrowCorridorAhead(double w_ahead_m, double local_clearance_m,
                                  double threshold_m = kNarrowCorridorAheadThresholdM) {
  return (w_ahead_m < threshold_m) || (local_clearance_m < threshold_m);
}

// Continuous heading-modulated forward speed factor: max(0, cos(delta_psi))^1.5.
inline double continuousHeadingVxScale(double yaw_err_rad) {
  const double c = std::max(0.0, std::cos(yaw_err_rad));
  return std::pow(c, 1.5);
}

// Continuous base speed/yaw scaling while stowing toward a compact arm posture:
// alpha = clamp(1 - (e_arm - 0.25) / 1.50, 0.30, 1.0).
inline double armConvergenceBaseScale(bool stowing_compact, double max_joint_err_rad) {
  if (!stowing_compact || max_joint_err_rad <= 0.25) return 1.0;
  return std::clamp(1.0 - (max_joint_err_rad - 0.25) / 1.50, 0.30, 1.0);
}

// Physics-based total stow timeout cap: T_max = (delta_q_max / v_arm_max) * 1.5 + 0.5 s.
inline double dynamicStowTimeoutS(double delta_q_max_rad, double v_arm_max_rad_s) {
  const double v = std::max(0.10, v_arm_max_rad_s);
  return (std::max(0.0, delta_q_max_rad) / v) * 1.5 + 0.5;
}

struct WholeBodyWatchdogInput {
  double now_s{0.0};
  double x{0.0}, y{0.0}, yaw{0.0};
  bool stowing_arm{false};
  double arm_max_err_rad{0.0};
  double max_arm_vel_rad_s{0.75};
  bool on_stairs{false};
  bool dynamic_blocking{false};
  // Combined continuous base speed modulation (vx_scale * arm_scale).
  // When < 0.60 on flat ground, the flat detection window scales smoothly up to 4.5 s.
  double speed_scale{1.0};
  // True during the 2.5 s startup grace window after a new goal is issued.
  bool in_startup_grace{false};
};

// Whole-body net-progress watchdog with startup grace, speed-scaled flat window (3.0~4.5 s),
// dynamic obstacle freeze, and physics-based T_max cap.
class WholeBodyProgressWatchdog {
 public:
  void reset() {
    initialized_ = false;
    window_since_s_ = 0.0;
    episode_since_s_ = 0.0;
    pos_since_s_ = 0.0;
    episode_initial_arm_err_ = 0.0;
    frozen_elapsed_window_s_ = 0.0;
    frozen_elapsed_episode_s_ = 0.0;
    frozen_elapsed_pos_s_ = 0.0;
    was_frozen_ = false;
  }

  static double flatWindowLimitS(double speed_scale) {
    if (speed_scale >= 0.60) return 3.0;
    const double eff = std::clamp(speed_scale, 0.25, 0.60);
    return std::min(4.5, 3.0 * (0.60 / eff));
  }

  // Returns true when no net whole-body progress occurs within the detection window
  // (3.0~4.5 s flat, 6.0 s stairs), arm-only stow exceeds max(window, T_max), or
  // flat translation stays < 0.08 m for 8.0 s (catching in-place yaw oscillation in dead-ends).
  bool update(const WholeBodyWatchdogInput& in) {
    if (in.in_startup_grace) {
      reset();
      return false;
    }
    if (in.dynamic_blocking) {
      if (initialized_ && !was_frozen_) {
        frozen_elapsed_window_s_ = std::max(0.0, in.now_s - window_since_s_);
        frozen_elapsed_episode_s_ = std::max(0.0, in.now_s - episode_since_s_);
        frozen_elapsed_pos_s_ = std::max(0.0, in.now_s - pos_since_s_);
        was_frozen_ = true;
      }
      return false;
    }
    if (!initialized_) {
      initialized_ = true;
      window_since_s_ = in.now_s;
      episode_since_s_ = in.now_s;
      pos_since_s_ = in.now_s;
      anchor_x_ = in.x;
      anchor_y_ = in.y;
      pos_anchor_x_ = in.x;
      pos_anchor_y_ = in.y;
      anchor_yaw_ = in.yaw;
      anchor_arm_err_ = in.arm_max_err_rad;
      episode_initial_arm_err_ = in.arm_max_err_rad;
      was_frozen_ = false;
      return false;
    }
    if (was_frozen_) {
      window_since_s_ = in.now_s - frozen_elapsed_window_s_;
      episode_since_s_ = in.now_s - frozen_elapsed_episode_s_;
      pos_since_s_ = in.now_s - frozen_elapsed_pos_s_;
      was_frozen_ = false;
    }
    const double moved = std::hypot(in.x - anchor_x_, in.y - anchor_y_);
    const double pos_moved = std::hypot(in.x - pos_anchor_x_, in.y - pos_anchor_y_);
    if (pos_moved >= 0.08) {
      pos_since_s_ = in.now_s;
      pos_anchor_x_ = in.x;
      pos_anchor_y_ = in.y;
    }
    const double yaw_delta = std::fabs(std::remainder(in.yaw - anchor_yaw_, 2.0 * M_PI));
    const double arm_reduction = in.stowing_arm ? (anchor_arm_err_ - in.arm_max_err_rad) : 0.0;
    const bool base_progress = (moved >= 0.05 || yaw_delta >= 0.15);
    const bool arm_progress = (in.stowing_arm && arm_reduction >= 0.15);
    if (base_progress) {
      window_since_s_ = in.now_s;
      episode_since_s_ = in.now_s;
      anchor_x_ = in.x;
      anchor_y_ = in.y;
      anchor_yaw_ = in.yaw;
      anchor_arm_err_ = in.arm_max_err_rad;
      episode_initial_arm_err_ = in.arm_max_err_rad;
      if (!in.on_stairs && (in.now_s - pos_since_s_) >= 8.0) {
        return true;
      }
      return false;
    }
    if (arm_progress) {
      window_since_s_ = in.now_s;
      anchor_x_ = in.x;
      anchor_y_ = in.y;
      anchor_yaw_ = in.yaw;
      anchor_arm_err_ = in.arm_max_err_rad;
    }
    const double window_limit_s = in.on_stairs ? 6.0 : flatWindowLimitS(in.speed_scale);
    if ((in.now_s - window_since_s_) >= window_limit_s) {
      return true;
    }
    if (in.stowing_arm && !in.on_stairs) {
      const double t_max = std::max(
          window_limit_s, dynamicStowTimeoutS(episode_initial_arm_err_, in.max_arm_vel_rad_s));
      if ((in.now_s - episode_since_s_) >= t_max) {
        return true;
      }
    }
    if (!in.on_stairs && (in.now_s - pos_since_s_) >= 8.0) {
      return true;
    }
    return false;
  }

 private:
  bool initialized_{false};
  bool was_frozen_{false};
  double window_since_s_{0.0}, episode_since_s_{0.0}, pos_since_s_{0.0};
  double frozen_elapsed_window_s_{0.0}, frozen_elapsed_episode_s_{0.0}, frozen_elapsed_pos_s_{0.0};
  double anchor_x_{0.0}, anchor_y_{0.0}, pos_anchor_x_{0.0}, pos_anchor_y_{0.0}, anchor_yaw_{0.0};
  double anchor_arm_err_{0.0}, episode_initial_arm_err_{0.0};
};

// Local dead-end escape budget: hard single-round, cross-round cumulative distance, and
// consecutive no-progress attempt caps. Automatically resets once the robot leaves the
// previous stall neighborhood (>= reset_displacement_m = 1.50 m in IDLE) or reduces goal
// distance by >= forward_reset_m (0.50 m), preventing earlier escapes from locking later stages.
struct BacktrackBudget {
  double max_single_m{0.45};
  double max_cumulative_m{0.80};
  double forward_reset_m{0.50};
  double reset_displacement_m{1.50};
  double min_timeout_charge_m{0.25};
  int max_no_progress_attempts{3};
  double cumulative_used_m{0.0};
  int consecutive_no_progress_attempts{0};
  bool has_forward_anchor{false};
  double anchor_goal_dist_m{0.0};
  bool has_last_backtrack_xy{false};
  double last_backtrack_x{0.0};
  double last_backtrack_y{0.0};
  bool has_goal_generation{false};
  std::uint64_t last_goal_generation{0};

  void reset() {
    cumulative_used_m = 0.0;
    consecutive_no_progress_attempts = 0;
    has_forward_anchor = false;
    anchor_goal_dist_m = 0.0;
    has_last_backtrack_xy = false;
    last_backtrack_x = 0.0;
    last_backtrack_y = 0.0;
  }

  // Always reset local backtrack budget when a new navigation goal generation arrives so
  // budget spent on an earlier route never locks recovery for the new mission.
  void onNewGoal(std::uint64_t goal_generation) {
    if (!has_goal_generation || goal_generation != last_goal_generation) {
      reset();
      last_goal_generation = goal_generation;
      has_goal_generation = true;
    }
  }

  void markBacktrackAnchor(double x, double y) {
    if (std::isfinite(x) && std::isfinite(y)) {
      has_last_backtrack_xy = true;
      last_backtrack_x = x;
      last_backtrack_y = y;
    }
  }

  // Call during normal IDLE progress; clears local backtrack debt once the robot moves
  // >= reset_displacement_m (1.50 m) away from the last backtrack spot OR reduces distance
  // to goal by >= forward_reset_m (0.50 m).
  void observeIdleProgress(double x, double y, double goal_x, double goal_y) {
    const double cur_dist = std::hypot(goal_x - x, goal_y - y);
    if (has_last_backtrack_xy &&
        std::hypot(x - last_backtrack_x, y - last_backtrack_y) >= reset_displacement_m) {
      cumulative_used_m = 0.0;
      consecutive_no_progress_attempts = 0;
      has_last_backtrack_xy = false;
      anchor_goal_dist_m = cur_dist;
      has_forward_anchor = true;
      return;
    }
    if (!has_forward_anchor) {
      has_forward_anchor = true;
      anchor_goal_dist_m = cur_dist;
      return;
    }
    if (anchor_goal_dist_m - cur_dist >= forward_reset_m) {
      cumulative_used_m = 0.0;
      consecutive_no_progress_attempts = 0;
      has_last_backtrack_xy = false;
      anchor_goal_dist_m = cur_dist;
    }
  }

  double remainingForNextRound() const {
    const double rem = std::max(0.0, max_cumulative_m - cumulative_used_m);
    return std::min(max_single_m, rem);
  }

  bool canBacktrack(double min_useful_m = 0.08) const {
    return (consecutive_no_progress_attempts < max_no_progress_attempts) &&
           (remainingForNextRound() >= min_useful_m);
  }

  void recordBacktrackResult(double actual_retreated_m, bool timed_out,
                             double anchor_x = std::numeric_limits<double>::quiet_NaN(),
                             double anchor_y = std::numeric_limits<double>::quiet_NaN()) {
    const double retreated = std::max(0.0, actual_retreated_m);
    const double charged = timed_out ? std::max(retreated, min_timeout_charge_m) : retreated;
    cumulative_used_m += charged;
    ++consecutive_no_progress_attempts;
    has_forward_anchor = false;
    if (std::isfinite(anchor_x) && std::isfinite(anchor_y)) {
      markBacktrackAnchor(anchor_x, anchor_y);
    }
  }

  void recordBacktrackDistance(double dist_m) {
    recordBacktrackResult(dist_m, false);
  }
};

class DeadendEscapeFsm {
 public:
  EscapeState trigger(bool route_failed, bool whole_body_blocked,
                      bool prefer_in_place_first = false) {
    if (state_ == EscapeState::IDLE && (route_failed || whole_body_blocked)) {
      state_ = prefer_in_place_first ? EscapeState::IN_PLACE_ADJUST
                                     : EscapeState::FIND_BACKTRACK;
    }
    return state_;
  }
  EscapeState in_place_resolved(bool recovered) {
    if (state_ == EscapeState::IN_PLACE_ADJUST) {
      state_ = recovered ? EscapeState::IDLE : EscapeState::FIND_BACKTRACK;
    }
    return state_;
  }
  EscapeState direction_found(bool found){if(state_==EscapeState::FIND_BACKTRACK)state_=found?EscapeState::BACKTRACK:EscapeState::FAILED;return state_;}
  EscapeState backtrack_done(bool clear_space){if(state_==EscapeState::BACKTRACK)state_=clear_space?EscapeState::COMPACT_TURN:EscapeState::FAILED;return state_;}
  EscapeState posture_compact(bool verified){if(state_==EscapeState::COMPACT_TURN)state_=verified?EscapeState::REPLAN:EscapeState::FAILED;return state_;}
  EscapeState reset(){state_=EscapeState::IDLE;return state_;}
  EscapeState state()const{return state_;}
 private:EscapeState state_{EscapeState::IDLE};
};
}  // namespace go_planner_topology
