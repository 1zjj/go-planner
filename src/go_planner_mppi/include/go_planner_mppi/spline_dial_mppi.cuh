#pragma once
#include <array>
#include <cstdint>
#include <vector>
#include "go_planner_common/types.hpp"

namespace go_planner_mppi {
constexpr int kControlDim=9;
constexpr int kSplineKnots=5;
constexpr int kHorizonSteps=25;

struct GridSnapshot {
  int nx{0},ny{0},nz{0};
  float resolution{0.05f};
  float origin_x{0.f},origin_y{0.f},origin_z{0.f};
  std::uint64_t map_version{0};
  std::vector<std::uint8_t> observed;
  std::vector<std::uint8_t> esdf_cm;
  // Exact current robot volume. This never mutates observed/free evidence;
  // only an unknown query inside these cells may be attributed to self.
  std::vector<std::uint8_t> self_mask;
  // Optional XY support layer. Empty vectors mean flat/support_z from start.
  // When provided, all four arrays must have nx*ny entries; unknown contact
  // cells are rejected rather than bilinearly averaged across stair treads.
  std::vector<float> support_z,support_roll,support_pitch;
  std::vector<std::uint8_t> support_valid,stair;
  // Provenance is diagnostic only: interpolated support does not modify 3D
  // observed/free evidence and stance cells are not point-cloud observations.
  std::vector<std::uint8_t> support_measured,support_stance,support_interpolated;
  // Optional L1 GPU views. They are borrowed from the immutable map snapshot;
  // the caller must keep the map's snapshot lock for the duration of solve().
  const std::uint8_t* device_observed{nullptr};
  const std::uint8_t* device_esdf_cm{nullptr};
  const std::uint8_t* device_self_mask{nullptr};
  const std::uint8_t* device_support_valid{nullptr};
  const std::uint8_t* device_stair{nullptr};
  const float* device_support_z{nullptr};
  const float* device_support_roll{nullptr};
  const float* device_support_pitch{nullptr};
  bool valid() const;
};

struct DynamicEllipse {
  float x{0.f},y{0.f},z{0.f};
  float vx{0.f},vy{0.f};
  float radius_x{0.3f},radius_y{0.3f},half_height{0.5f};
  float valid_for{2.0f};
};

struct WarmStart {
  bool valid{false};
  double elapsed_s{0.0};
  std::vector<std::array<float,kControlDim>> controls;
};

struct Goal { double x{0.0},y{0.0},z{0.0},yaw{0.0}; std::array<double,6> arm{}; };
struct PayloadMount {std::array<double,3> xyz{{0.0,0.0,0.10}};
  std::array<double,3> rpy{{0.0,0.0,0.0}};};
struct Limits {
  std::array<double,6> lower{{-2.618,0.0,-2.967,-1.745,-1.22,-2.0944}};
  std::array<double,6> upper{{2.168,3.14,0.0,1.745,1.22,2.0944}};
  std::array<double,6> velocity{{3,3,3,3,3,3}};
};
struct Parameters {
  int samples{1024};
  int iterations{3};
  float dt{0.08f};
  // When true, use non-uniform step spacing (10 x 0.08 s + 15 x 0.16 s = 3.20 s).
  // Defaults to false so legacy fixed-dt unit tests remain unchanged.
  bool use_nonuniform_dt{false};
  float temperature{8.f};
  float noise_decay{0.65f};
  float control_noise[9]{0.18f,0.0f,0.35f,0.20f,0.20f,0.20f,0.18f,0.18f,0.18f};
  float max_vx{0.35f},max_reverse_vx{0.20f},max_vy{0.0f},max_wz{0.8f};
  // support_z is the contact/support surface, not the base_link origin.
  float base_height_m{0.32f};
  float min_clearance{0.03f};
  // Continuous soft clearance repulsion for clearance in [min_clearance, soft_clearance_m).
  float soft_clearance_m{0.22f};
  float w_soft_clearance{40.f};
  // Minimum payload-to-base/proximal-link surface clearance to prevent self-collision.
  float min_self_clearance{0.02f};
  bool enable_mixed_priors{true};
  // Gate Pool C reverse priors off in normal forward navigation (FOV safety).
  bool enable_reverse_prior{false};
  // Unknown remains unknown in the map. Its normalized trajectory exposure is
  // a planning cost, never a free-space or collision-clearance certificate.
  float w_unknown{4.f};
  float unknown_fraction_speed_limit{0.10f};
  float unknown_max_speed_m_s{0.25f};
  float goal_position_weight{8.f},goal_yaw_weight{1.5f};
  // Coupled payload-COM horizontal progress weight as a fraction of goal_position_weight.
  float payload_progress_weight{0.15f};
  // WBC-friendly payload COM comfort costs (subordinate to 3 cm clearance & progress):
  // support-polygon deadband hinge (|x_base|<=0.25, |y_base|<=0.15) and yaw-rate inertia coupling.
  float w_com_hinge{0.4f};
  float w_com_inertia{0.3f};
  float arm_goal_weight{0.8f},smoothness_weight{0.15f};
  // Per-axis base control weights (non-holonomic wheeled base suppresses vy)
  // and arm joint velocity damping to prevent open-space arm jitter.
  float w_vx{0.02f},w_vy{10.0f},w_wz{0.02f},w_arm_vel{0.35f};
  // Optional Group-B de-biased neutral seed, 3D ESDF neighborhood openness guidance,
  // and arm joint acceleration / comfort / limit-margin regularization (all default off
  // to preserve legacy task15 / task1 behavior bit-for-bit).
  bool use_neutral_arm_seed{false};
  float w_esdf_openness{0.0f};
  float esdf_openness_gate_m{0.38f};
  float esdf_openness_delta_m{0.15f};
  float w_arm_accel{0.0f};
  float w_arm_comfort{0.0f};
  float w_arm_limit_margin{0.0f};
  float arm_limit_margin_rad{0.25f};
  std::array<float,6> prev_arm_vel{{0.f,0.f,0.f,0.f,0.f,0.f}};
  // Used by DeadendEscapeFsm::BACKTRACK to reverse along history without spinning.
  bool prefer_reverse{false};
  std::uint32_t seed{1};
};
struct Candidate {
  bool valid{false};
  std::uint64_t map_version{0};
  float total_cost{0.f};
  float predicted_clearance{0.f};
  float compute_ms{0.f};
  float rollout_kernel_ms{0.f};
  float update_kernel_ms{0.f};
  float unknown_fraction{0.f};
  float unknown_risk_cost{0.f};
  bool unknown_speed_limited{false};
  // Per-rollout first-failure histogram and the lowest-cost rejected sample.
  std::uint32_t failure_unknown_samples{0},failure_no_support_samples{0};
  std::uint32_t failure_below_clearance_samples{0},failure_other_samples{0};
  std::uint32_t failure_self_collision_samples{0};
  std::uint32_t first_failure_sample{0},first_failure_step{0};
  std::int32_t first_failure_geometry{-1};
  std::uint8_t first_failure_reason{0}; // 1=unknown, 2=no_support, 3=below_clearance, 4=other, 5=self_collision
  // The initial zero-noise nominal is the direct-progress comparator. Preserve
  // its result even when a later valid hovering/exploration sample is selected.
  bool nominal_valid{false};
  std::uint32_t nominal_first_failure_step{0};
  std::int32_t nominal_first_failure_geometry{-1};
  std::uint8_t nominal_first_failure_reason{0};
  // Control columns: body vx, body vy, yaw rate, then six arm joint rates.
  std::vector<std::array<float,kControlDim>> controls;
  std::vector<go_planner_common::WholeBodyState> states;
  std::vector<float> step_dts;
  std::vector<float> step_times;
};

void world_gradient_to_body_roll_pitch(float gx,float gy,float yaw,float& roll,float& pitch);
std::array<float,kHorizonSteps> build_step_dts(const Parameters& params);
std::array<float,kSplineKnots*kControlDim> build_shifted_nominal_knots(
    const std::vector<std::array<float,kControlDim>>& previous_controls,
    double elapsed_s,float dt,const Limits& limits,const Parameters& params);

class SplineDialMppi {
 public:
  Candidate solve(const go_planner_common::WholeBodyState& start,
      const Goal& goal,const GridSnapshot& snapshot,
      const std::vector<go_planner_common::PayloadSurfacePoint>& payload,
      const std::vector<DynamicEllipse>& obstacles,
      const Limits& limits=Limits{},const Parameters& params=Parameters{},
      const PayloadMount& payload_mount=PayloadMount{},
      const WarmStart& warm_start=WarmStart{}) const;
};
}  // namespace go_planner_mppi
