#pragma once
#include <string>
#include <vector>
#include "go_planner_common/types.hpp"

namespace go_planner_common {
struct PayloadBox {
  std::array<double, 3> center{};
  std::array<double, 3> size{};
  std::array<double, 3> rpy{};
};

struct PayloadGeometry {
  std::string name;
  std::array<double, 3> mount_xyz{};
  std::array<double, 3> mount_rpy{};
  double mass_kg{0.0};
  std::vector<PayloadBox> boxes;
};

PayloadGeometry load_payload_yaml(const std::string& yaml_path,
                                  const std::string& payload_name);
std::vector<PayloadSurfacePoint> sample_payload_surface(
    const PayloadGeometry& payload, std::size_t point_count = 96,
    double point_radius = 0.035);
}  // namespace go_planner_common
