#pragma once
#include <array>
#include <cstdint>

namespace go_planner_common {
struct WholeBodyState {
  double x{0.0}, y{0.0}, yaw{0.0}, support_z{0.0};
  double roll{0.0}, pitch{0.0};
  std::array<double, 6> arm{};
};

struct PayloadSurfacePoint {
  std::array<double, 3> xyz{};
  double radius{0.035};
  std::uint32_t part_index{0};
  bool is_corner{false};
};
}  // namespace go_planner_common
