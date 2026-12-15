#pragma once
#include <cstdint>
#include <vector>

namespace go_planner_perception {
struct RayObservation {
  float sx, sy, sz, ex, ey, ez;
  // The endpoint lies inside the robot's modeled current self volume. The
  // measured ray is still carved up to (but not through) the endpoint.
  bool self_return{false};
  // The endpoint lies inside a confirmed dynamic obstacle box above ground.
  // Ray carving still updates free space ahead of it; static log-odds hit is skipped.
  bool dynamic_return{false};
};
struct VoxelBox {
  int min_x, min_y, min_z, max_x, max_y, max_z;
};
struct EsdfProfile {
  float initialize_ms{0.f},x_axis_ms{0.f},y_axis_ms{0.f},z_axis_ms{0.f};
  float quantize_ms{0.f},total_kernel_ms{0.f};
};

class GpuCircularMap {
 public:
  GpuCircularMap(int nx=200, int ny=200, int nz=80, float resolution=0.05f);
  ~GpuCircularMap();
  GpuCircularMap(const GpuCircularMap&) = delete;
  GpuCircularMap& operator=(const GpuCircularMap&) = delete;

  void integrate_rays(const std::vector<RayObservation>& rays);
  // Clears residual positive static log-odds inside confirmed dynamic obstacle
  // boxes (caller must clamp min_z above ground/stairs). Never mutates observed.
  void clear_dynamic_boxes(const std::vector<VoxelBox>& boxes);
  // Conservatively extends occupied columns upward ONLY into contiguous
  // unobserved (observed==0) voxels clipped by a downward-pitched LiDAR FOV.
  // Stops immediately at any observed-free voxel and never mutates observed.
  void extend_fov_clipped_columns(int min_z, int max_z);
  // Self occupancy is a separate semantic layer: it is not observed-free and
  // is used only to prevent the robot's own current body from becoming an
  // environmental ESDF obstacle.
  void set_self_mask(const std::vector<std::uint8_t>& logical_self_mask);
  void set_support(const std::vector<float>& z,const std::vector<float>& roll,
                   const std::vector<float>& pitch,
                   const std::vector<std::uint8_t>& valid,
                   const std::vector<std::uint8_t>& stair);
  // GPU 2D wall-above-support check (40 KB readback instead of 3D occupancy D2H).
  void compute_wall_above_2d(const std::vector<float>& support_z,
                             const std::vector<std::uint8_t>& support_valid,
                             float origin_z,
                             std::vector<std::uint8_t>& out_wall_above_2d);
  // GPU 2D support-band projection for async 2.5D A* (only 2 x 40 KB readback).
  // Requires set_support() to have uploaded current support_z/support_valid.
  void project_2d_layer(const std::vector<std::uint8_t>& near_stair,
                        float fallback_ground_z, float origin_z,
                        std::vector<std::uint8_t>& out_observed_2d,
                        std::vector<std::uint8_t>& out_occupied_2d);
  // Defer linearized device-view refreshes until rebuild_esdf() after a set of
  // self-mask/ray updates. Used by the online per-scan map transaction.
  void begin_batch_update() { defer_view_refresh_=true; }
  void set_occupancy(const std::vector<std::uint8_t>& logical_occupancy,
                     const std::vector<std::uint8_t>& logical_observed);
  void rebuild_esdf(bool mask_self_in_esdf = true);
  void enable_profiling(bool enabled) { profiling_enabled_ = enabled; }
  const EsdfProfile& last_profile() const { return last_profile_; }
  void slide(int dx, int dy, int dz);
  std::vector<std::uint8_t> occupancy() const;
  std::vector<std::uint8_t> observed() const;
  std::vector<std::uint8_t> self_mask() const;
  std::vector<std::uint8_t> esdf_cm() const;
  int origin_x() const { return origin_[0]; }
  int origin_y() const { return origin_[1]; }
  int origin_z() const { return origin_[2]; }
  int nx() const { return nx_; }
  int ny() const { return ny_; }
  int nz() const { return nz_; }
  float resolution() const { return resolution_; }
  // Linear, immutable-until-next-map-update device views. Callers that retain
  // them across a planning kernel must hold the owning map snapshot lock.
  const std::uint8_t* device_occupancy() const { return logical_occupied_; }
  const std::uint8_t* device_observed() const { return logical_observed_; }
  const std::uint8_t* device_self_mask() const { return logical_self_mask_; }
  const std::uint8_t* device_esdf_cm() const { return logical_esdf_; }
  const std::uint8_t* device_support_valid() const { return support_valid_; }
  const std::uint8_t* device_stair() const { return support_stair_; }
  const float* device_support_z() const { return support_z_; }
  const float* device_support_roll() const { return support_roll_; }
  const float* device_support_pitch() const { return support_pitch_; }

 private:
  std::size_t size() const;
  void refresh_logical_views(bool force=false);
  int nx_, ny_, nz_;
  float resolution_;
  int origin_[3]{0,0,0};
  int ring_[3]{0,0,0};
  std::int32_t* log_odds_{nullptr};
  std::uint8_t* occupied_{nullptr};
  std::uint8_t* self_mask_{nullptr};
  std::uint32_t* observed_{nullptr};
  std::uint8_t* ground_{nullptr};
  float* distance_a_{nullptr};
  float* distance_b_{nullptr};
  std::uint8_t* esdf_{nullptr};
  std::uint8_t *logical_occupied_{nullptr},*logical_observed_{nullptr};
  std::uint8_t *logical_self_mask_{nullptr},*logical_esdf_{nullptr};
  std::uint8_t *input_occupancy_{nullptr},*input_observed_{nullptr},*input_self_mask_{nullptr};
  RayObservation* ray_buffer_{nullptr};
  std::size_t ray_capacity_{0};
  VoxelBox* dynamic_box_buffer_{nullptr};
  std::size_t dynamic_box_capacity_{0};
  float *support_z_{nullptr},*support_roll_{nullptr},*support_pitch_{nullptr};
  std::uint8_t *support_valid_{nullptr},*support_stair_{nullptr};
  std::uint8_t *proj_observed_2d_{nullptr},*proj_occupied_2d_{nullptr};
  std::uint8_t *proj_near_stair_2d_{nullptr},*wall_above_2d_{nullptr};
  bool profiling_enabled_{false};
  bool defer_view_refresh_{false};
  EsdfProfile last_profile_{};
};
}  // namespace go_planner_perception
