#pragma once

// Piper FK constants copied from go_local_description/models/go2w_piper.urdf.
// This POD implementation is usable from ordinary C++ and CUDA translation
// units; CUDA compilation itself is intentionally gated by toolchain presence.
#include <cmath>

#if defined(__CUDACC__)
#define GO_PLANNER_HOST_DEVICE __host__ __device__
#else
#define GO_PLANNER_HOST_DEVICE
#endif

namespace go_planner_common {

struct Vec3d { double x, y, z; };
struct Transform3d { double v[16]; };

GO_PLANNER_HOST_DEVICE inline Transform3d identity_transform() {
  Transform3d t{};
  t.v[0] = t.v[5] = t.v[10] = t.v[15] = 1.0;
  return t;
}

GO_PLANNER_HOST_DEVICE inline Transform3d multiply(const Transform3d& a,
                                                   const Transform3d& b) {
  Transform3d c{};
  for (int r = 0; r < 4; ++r)
    for (int k = 0; k < 4; ++k)
      for (int col = 0; col < 4; ++col)
        c.v[4*r + col] += a.v[4*r + k] * b.v[4*k + col];
  return c;
}

GO_PLANNER_HOST_DEVICE inline Transform3d from_xyz_rpy(double x, double y,
    double z, double roll, double pitch, double yaw) {
  const double cr = ::cos(roll), sr = ::sin(roll);
  const double cp = ::cos(pitch), sp = ::sin(pitch);
  const double cy = ::cos(yaw), sy = ::sin(yaw);
  Transform3d t = identity_transform();
  // URDF fixed-axis roll-pitch-yaw: Rz(yaw) * Ry(pitch) * Rx(roll).
  t.v[0] = cy*cp; t.v[1] = cy*sp*sr - sy*cr; t.v[2] = cy*sp*cr + sy*sr;
  t.v[4] = sy*cp; t.v[5] = sy*sp*sr + cy*cr; t.v[6] = sy*sp*cr - cy*sr;
  t.v[8] = -sp;    t.v[9] = cp*sr;             t.v[10] = cp*cr;
  t.v[3] = x; t.v[7] = y; t.v[11] = z;
  return t;
}

GO_PLANNER_HOST_DEVICE inline Transform3d rotate_local_z(double q) {
  const double c = ::cos(q), s = ::sin(q);
  Transform3d t = identity_transform();
  t.v[0] = c; t.v[1] = -s; t.v[4] = s; t.v[5] = c;
  return t;
}

GO_PLANNER_HOST_DEVICE inline Transform3d piper_joint_origin(int i) {
  switch (i) {
    case 0: return from_xyz_rpy(0.0, 0.0, 0.123, 0.0, 0.0, 0.0);
    case 1: return from_xyz_rpy(0.0, 0.0, 0.0, 1.5708, -0.1359, -3.1416);
    case 2: return from_xyz_rpy(0.28503, 0.0, 0.0, 0.0, 0.0, -1.7939);
    case 3: return from_xyz_rpy(-0.021984, -0.25075, 0.0, 1.5708, 0.0, 0.0);
    case 4: return from_xyz_rpy(0.0, 0.0, 0.0, -1.5708, 0.0, 0.0);
    default:return from_xyz_rpy(0.000088259, -0.091, 0.0, 1.5708, 0.0, 0.0);
  }
}

// Output: link[0] is piper_base_link in base; link[1..6] are piper_link1..6.
GO_PLANNER_HOST_DEVICE inline void piper_fk_from_base(const double q[6],
                                                       Transform3d link[7]) {
  Transform3d t = from_xyz_rpy(0.1934, 0.0, 0.103833983287, 0.0, 0.0, 0.0);
  link[0] = t;
  for (int i = 0; i < 6; ++i) {
    t = multiply(t, piper_joint_origin(i));
    t = multiply(t, rotate_local_z(q[i]));
    link[i + 1] = t;
  }
}

GO_PLANNER_HOST_DEVICE inline Vec3d translation(const Transform3d& t) {
  return Vec3d{t.v[3], t.v[7], t.v[11]};
}

// Homotopic XZ sagittal-plane 6-DOF posture family for long_rod_1500.
// Both endpoints belong to the same continuous counter-offset IK branch (q1 < 0, q4 > 0)
// strictly inside URDF joint limits so any linear interpolation q(u) and any independent
// per-joint rate-limited transition keeps the 1.5 m rod inside the chassis sagittal corridor
// (linear max |y_rod_surface| = 0.203 m, rate-limited max |y_rod_surface| = 0.212 m <= 0.22 m)
// with >= +0.0339 m exact surface-box self-collision clearance throughout:
//   - kHomotopicLowLongArm: rod_z in [0.775, 0.776] m at level base_z=0.438 m (clears 0.70 m
//                           pedestals while leaving >= 0.095 m vertical clearance below 0.95 m
//                           crossbeams even under -5.3 deg physical pitch + 0.0575 m envelope),
//                           all arm links |y|+r <= 0.260 m, max |y_rod_surface| = 0.203 m.
//   - kHomotopicVertArm:    rod_z in [0.283, 1.639] m (dz = 1.356 m, Δq_max = 0.724 rad),
//                           max |y_rod_surface| = 0.203 m, min_self = +0.0339 m.
constexpr double kHomotopicLowLongArm[6] = {
    -2.3115, 0.0832, -0.0400, 1.6444, 0.7351, 1.5456};
constexpr double kHomotopicVertArm[6] = {
    -2.4500, 0.0400, -0.7640, 1.5083, 1.1494, 1.1410};

// Mid-height 6-DOF topological seed postures (rod_z in [1.14, 1.26] m at level base_z=0.438 m)
// bridging the gap between kHomotopicLowLongArm (0.775 m) and kHomotopicVertArm (1.639 m):
//   - kMidHeightCenteredArm:  rod_z in [1.160, 1.200] m, |y_rod| <= 0.001 m, |elbow_y| <= 0.001 m,
//                             q1=0.0 / q4=0.0 (far from joint limits, margin >= 0.373 rad),
//                             min_self = +0.109 m; linear transitions from kHomotopicLowLongArm
//                             (max_z = 1.485 m < 1.55 m, min_self = +0.085 m) and to kHomotopicVertArm
//                             (min_self = +0.074 m) are strictly collision-free.
//   - kMidHeightSideRightArm: rod_z in [1.140, 1.260] m, rod shifted right (-Y: [-0.60, -0.04] m)
//                             with tucked elbow (elbow_y = +0.012 m), limit_margin = 0.525 rad,
//                             min_self = +0.109 m — borrows 3D airspace above right-side workbenches.
//   - kMidHeightSideLeftArm:  rod_z in [1.140, 1.260] m, rod shifted left (+Y: [+0.22, +0.42] m)
//                             with tucked elbow (elbow_y = +0.004 m), limit_margin = 0.555 rad,
//                             min_self = +0.109 m — borrows 3D airspace above left-side workbenches.
constexpr double kMidHeightCenteredArm[6] = {
    0.0000, 0.3731, -1.0261, 0.0000, -0.8040, 1.5708};
constexpr double kMidHeightSideRightArm[6] = {
    -1.0866, 1.3856, -1.7811, 1.1268, -0.6947, 1.4646};
constexpr double kMidHeightSideLeftArm[6] = {
    0.9866, 1.4535, -1.7136, -0.5744, -0.6654, 0.7711};

// De-biased neutral sagittal-plane vertical posture (q1=0, q4=0, q6=pi/2):
//   - rod_z in [0.253, 1.753] m, |y_rod| <= 0.001 m, min_self = +0.057 m,
//     limit_margin = 0.524 rad; linear path to kMidHeightCenteredArm stays in y=0 plane.
constexpr double kNeutralVertArm[6] = {
    0.0000, 1.2656, -1.3219, 0.0000, 0.1432, 1.5708};

// Symmetric left/right low longitudinal mirror pair for <= 1.05 m low beams:
//   - rod_z in [0.784, 0.785] m, rod_y = +/-0.174 m, min_self = +0.083 m, |q1| = 0.578 rad.
constexpr double kLowRightMirrorArm[6] = {
    -0.5784, 0.0800, -0.0800, 1.5355, -0.9888, 1.5168};
constexpr double kLowLeftMirrorArm[6] = {
    0.5784, 0.0800, -0.0800, -1.5355, -0.9888, -1.5168};

}  // namespace go_planner_common

#undef GO_PLANNER_HOST_DEVICE
