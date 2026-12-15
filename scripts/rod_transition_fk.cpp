// Diagnostic for long_rod_1500 on a fixed, level base. Run from the project root:
// g++ -std=c++17 -Isrc/go_planner_common/include scripts/rod_transition_fk.cpp -o /tmp/rod_fk
#include <go_planner_common/robot_kinematics.cuh>
#include <algorithm>
#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
using namespace go_planner_common;
using Arm = std::array<double, 6>;

void record(const char* name, double u, const Arm& q) {
  Transform3d links[7];
  piper_fk_from_base(q.data(), links);
  const auto rod = multiply(links[6], from_xyz_rpy(0,0,.10,0,0,0));
  const auto& a = rod.v;
  // Support function of the 45 x 1500 x 45 mm oriented box along body Y.
  const double extent = std::abs(a[7]) + .75*std::abs(a[5])
                      + .0225*(std::abs(a[4])+std::abs(a[6]));
  std::cout << name << ',' << u << ',' << extent << ',' << 1.5*std::hypot(a[1],a[5]);
  for (double side : {-.75, .75}) {
    std::cout << ',' << a[3]+side*a[1] << ',' << a[7]+side*a[5]
              << ',' << .438+a[11]+side*a[9];
  }
  std::cout << '\n';
}

int main() {
  // kVertPosArm from unverified_candidate_node.cpp, used only for a geometric contrast.
  const double upright[] = {-.0870,1.4143,-1.7817,.3970,.4873,1.2160};
  std::cout << std::setprecision(10) << "pair,u,max_abs_y_m,axis_xy_m,x0,y0,z0,x1,y1,z1\n";
  for (bool compact : {false,true}) {
    const auto* target = compact ? kHomotopicVertArm : upright;
    for (int i=0; i<=1000; ++i) {
      const double u = i/1000.;
      Arm q{};
      for (int j=0; j<6; ++j)
        q[j] = (1-u)*kHomotopicLowLongArm[j] + u*target[j];
      record(compact ? "paired_tilt" : "full_upright", u, q);
    }
  }
}
