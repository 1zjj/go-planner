# Go2W + Piper Local Planner — Core Code Snapshot for Review

- Packages: `go_planner_msgs`, `go_planner_common`, `go_planner_perception`, `go_planner_topology`, `go_planner_mppi`, `go_planner_runtime`, `go_planner_control`, `go_planner_bringup`
- Total files: 44

## Table of Contents

- `src/go_planner_msgs/CMakeLists.txt`
- `src/go_planner_msgs/msg/DynamicObstacle.msg`
- `src/go_planner_msgs/msg/DynamicObstacleArray.msg`
- `src/go_planner_msgs/msg/PlannerState.msg`
- `src/go_planner_msgs/msg/WbcCommand.msg`
- `src/go_planner_msgs/msg/WholeBodyTraj.msg`
- `src/go_planner_msgs/msg/WholeBodyTrajPoint.msg`
- `src/go_planner_common/CMakeLists.txt`
- `src/go_planner_common/include/go_planner_common/payload_sampler.hpp`
- `src/go_planner_common/include/go_planner_common/robot_kinematics.cuh`
- `src/go_planner_common/include/go_planner_common/types.hpp`
- `src/go_planner_common/src/payload_sampler.cpp`
- `src/go_planner_common/tests/test_payload_sampler.cpp`
- `src/go_planner_common/tests/test_robot_kinematics.cpp`
- `src/go_planner_perception/CMakeLists.txt`
- `src/go_planner_perception/include/go_planner_perception/dynamic_tracker.hpp`
- `src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh`
- `src/go_planner_perception/include/go_planner_perception/gpu_circular_map.cuh`
- `src/go_planner_perception/src/dynamic_tracker_node.cpp`
- `src/go_planner_perception/src/gpu_circular_map.cu`
- `src/go_planner_perception/tests/test_elevation.cpp`
- `src/go_planner_perception/tests/test_gpu_map.cpp`
- `src/go_planner_topology/CMakeLists.txt`
- `src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp`
- `src/go_planner_topology/include/go_planner_topology/projected_astar.hpp`
- `src/go_planner_topology/include/go_planner_topology/terrain_fsm.hpp`
- `src/go_planner_topology/tests/test_projected_astar.cpp`
- `src/go_planner_mppi/CMakeLists.txt`
- `src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh`
- `src/go_planner_mppi/src/spline_dial_mppi.cu`
- `src/go_planner_mppi/tests/test_mppi.cpp`
- `src/go_planner_runtime/CMakeLists.txt`
- `src/go_planner_runtime/src/unverified_candidate_node.cpp`
- `src/go_planner_control/CMakeLists.txt`
- `src/go_planner_control/include/go_planner_control/controller_backend.hpp`
- `src/go_planner_control/include/go_planner_control/mujoco_bridge_interface.hpp`
- `src/go_planner_control/include/go_planner_control/official_sdk_backend.hpp`
- `src/go_planner_control/include/go_planner_control/rl_wbc_backend_stub.hpp`
- `src/go_planner_control/include/go_planner_control/safety_core.hpp`
- `src/go_planner_control/launch/safety_shield.launch`
- `src/go_planner_control/src/safety_shield_node.cpp`
- `src/go_planner_control/tests/test_safety_core.cpp`
- `src/go_planner_bringup/CMakeLists.txt`
- `src/go_planner_bringup/launch/task15_candidate_preview.launch`

---

## `src/go_planner_msgs/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_msgs)
find_package(catkin REQUIRED COMPONENTS geometry_msgs message_generation std_msgs trajectory_msgs)
add_message_files(FILES
  PlannerState.msg
  WholeBodyTrajPoint.msg
  WholeBodyTraj.msg
  DynamicObstacle.msg
  DynamicObstacleArray.msg
  WbcCommand.msg)
generate_messages(DEPENDENCIES geometry_msgs std_msgs trajectory_msgs)
catkin_package(CATKIN_DEPENDS geometry_msgs message_runtime std_msgs trajectory_msgs)
```

---

## `src/go_planner_msgs/msg/DynamicObstacle.msg`

```text
uint64 track_id
geometry_msgs/Point center
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 radii
float64 confidence
duration prediction_valid_for
```

---

## `src/go_planner_msgs/msg/DynamicObstacleArray.msg`

```text
std_msgs/Header header
go_planner_msgs/DynamicObstacle[] obstacles
```

---

## `src/go_planner_msgs/msg/PlannerState.msg`

```text
std_msgs/Header header
uint8 TERRAIN_FLAT=0
uint8 TERRAIN_STAIR=1
uint8 ESCAPE_NONE=0
uint8 ESCAPE_BACKTRACK=1
uint8 ESCAPE_COMPACT_TURN=2
uint8 HEALTH_OK=0
uint8 HEALTH_DEGRADED=1
uint8 HEALTH_STOP=2
uint8 terrain_mode
uint8 escape_state
uint8 health_state
bool force_replan
string reason
uint64 snapshot_version
```

---

## `src/go_planner_msgs/msg/WbcCommand.msg`

```text
std_msgs/Header header
geometry_msgs/Twist base_twist
float64 body_height
float64 body_height_rate
float64[6] arm_position
float64[6] arm_velocity
uint8 terrain_mode
```

---

## `src/go_planner_msgs/msg/WholeBodyTraj.msg`

```text
std_msgs/Header header
uint64 trajectory_id
uint64 goal_generation
uint64 snapshot_version
uint32 horizon_steps
duration dt
go_planner_msgs/WholeBodyTrajPoint[] points
```

---

## `src/go_planner_msgs/msg/WholeBodyTrajPoint.msg`

```text
# One synchronized base/arm sample. hz is support-surface elevation in world;
# candidate-preview messages are not certified and must never be executed.
float64 x
float64 y
float64 yaw
float64 hz
float64[6] q
float64 vx
float64 vy
float64 wz
float64 dhz
float64[6] dq
```

---

## `src/go_planner_common/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_common)
find_package(catkin REQUIRED COMPONENTS go_local_description kdl_parser)
find_package(Eigen3 REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(YAML_CPP REQUIRED yaml-cpp)

catkin_package(INCLUDE_DIRS include LIBRARIES go_planner_common
  CATKIN_DEPENDS go_local_description DEPENDS EIGEN3)
include_directories(include ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${YAML_CPP_INCLUDE_DIRS})
add_library(go_planner_common src/payload_sampler.cpp)
target_compile_features(go_planner_common PUBLIC cxx_std_17)
target_link_libraries(go_planner_common ${YAML_CPP_LIBRARIES})
target_compile_options(go_planner_common PRIVATE ${YAML_CPP_CFLAGS_OTHER})

if(CATKIN_ENABLE_TESTING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  catkin_add_gtest(test_robot_kinematics tests/test_robot_kinematics.cpp)
  target_compile_definitions(test_robot_kinematics PRIVATE
    GO_PLANNER_TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../third_party/go_local_description/models/go2w_piper.urdf")
  target_link_libraries(test_robot_kinematics ${catkin_LIBRARIES} Threads::Threads)
  catkin_add_gtest(test_payload_sampler tests/test_payload_sampler.cpp)
  target_compile_definitions(test_payload_sampler PRIVATE
    GO_PLANNER_TEST_PAYLOADS="${CMAKE_CURRENT_SOURCE_DIR}/../third_party/go_local_description/config/payloads.yaml")
  target_link_libraries(test_payload_sampler go_planner_common ${YAML_CPP_LIBRARIES} Threads::Threads)
endif()
```

---

## `src/go_planner_common/include/go_planner_common/payload_sampler.hpp`

```cpp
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
```

---

## `src/go_planner_common/include/go_planner_common/robot_kinematics.cuh`

```cuda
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

}  // namespace go_planner_common

#undef GO_PLANNER_HOST_DEVICE
```

---

## `src/go_planner_common/include/go_planner_common/types.hpp`

```cpp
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
```

---

## `src/go_planner_common/src/payload_sampler.cpp`

```cpp
#include "go_planner_common/payload_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace go_planner_common {
namespace {
std::array<double, 3> read_vec3(const YAML::Node& node,
                               const std::array<double, 3>& fallback) {
  if (!node) return fallback;
  if (!node.IsSequence() || node.size() != 3)
    throw std::runtime_error("Expected a three-element YAML vector");
  return {node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
}

std::array<double, 3> rotate_rpy(const std::array<double, 3>& p,
                                const std::array<double, 3>& rpy) {
  const double cr=std::cos(rpy[0]), sr=std::sin(rpy[0]);
  const double cp=std::cos(rpy[1]), sp=std::sin(rpy[1]);
  const double cy=std::cos(rpy[2]), sy=std::sin(rpy[2]);
  return {{(cy*cp)*p[0] + (cy*sp*sr-sy*cr)*p[1] + (cy*sp*cr+sy*sr)*p[2],
           (sy*cp)*p[0] + (sy*sp*sr+cy*cr)*p[1] + (sy*sp*cr-cy*sr)*p[2],
           (-sp)*p[0] + (cp*sr)*p[1] + (cp*cr)*p[2]}};
}

double surface_area(const PayloadBox& b) {
  const auto& s=b.size;
  return 2.0*(s[0]*s[1]+s[0]*s[2]+s[1]*s[2]);
}

void add_point(std::vector<PayloadSurfacePoint>& out, const PayloadBox& box,
               std::size_t index, const std::array<double,3>& local,
               double radius, bool corner) {
  const auto rotated=rotate_rpy(local, box.rpy);
  PayloadSurfacePoint p;
  for (int i=0;i<3;++i) p.xyz[i]=box.center[i]+rotated[i];
  p.radius=radius; p.part_index=static_cast<std::uint32_t>(index);
  p.is_corner=corner; out.push_back(p);
}
}  // namespace

PayloadGeometry load_payload_yaml(const std::string& yaml_path,
                                  const std::string& payload_name) {
  const YAML::Node root=YAML::LoadFile(yaml_path);
  const YAML::Node entry=root[payload_name];
  if (!entry || !entry.IsMap())
    throw std::runtime_error("Payload not found in YAML: "+payload_name);
  PayloadGeometry result;
  result.name=payload_name;
  result.mount_xyz=read_vec3(entry["mount_xyz"], {{0,0,0}});
  result.mount_rpy=read_vec3(entry["mount_rpy"], {{0,0,0}});
  if (entry["mass_kg"]) result.mass_kg=entry["mass_kg"].as<double>();
  const YAML::Node parts=entry["parts"];
  if (!parts || !parts.IsSequence() || parts.size()==0)
    throw std::runtime_error("Payload has no parts: "+payload_name);
  for (const auto& part: parts) {
    PayloadBox box;
    box.center=read_vec3(part["center"], {{0,0,0}});
    box.size=read_vec3(part["size"], {{0,0,0}});
    box.rpy=read_vec3(part["rpy"], {{0,0,0}});
    for (double side:box.size) if (!(side>0.0))
      throw std::runtime_error("Payload box dimensions must be positive");
    result.boxes.push_back(box);
  }
  return result;
}

std::vector<PayloadSurfacePoint> sample_payload_surface(
    const PayloadGeometry& payload, std::size_t point_count,
    double point_radius) {
  if (payload.boxes.empty() || point_count < 8 || point_radius < 0.0)
    throw std::invalid_argument("Invalid payload surface sampling request");
  const std::size_t n=payload.boxes.size();
  const std::size_t corners=8*n;
  if (point_count < corners)
    throw std::invalid_argument("point_count cannot retain 8 corners per box");

  std::vector<std::size_t> allocation(n,8);
  const std::size_t remaining=point_count-corners;
  const double area_sum=std::accumulate(payload.boxes.begin(),payload.boxes.end(),0.0,
      [](double a,const PayloadBox& b){return a+surface_area(b);});
  std::vector<std::pair<double,std::size_t>> remainders;
  std::size_t assigned=0;
  for (std::size_t i=0;i<n;++i) {
    const double exact=remaining*surface_area(payload.boxes[i])/area_sum;
    const auto whole=static_cast<std::size_t>(std::floor(exact));
    allocation[i]+=whole; assigned+=whole;
    remainders.emplace_back(exact-whole,i);
  }
  std::sort(remainders.begin(),remainders.end(),[](auto a,auto b){
    if (a.first!=b.first) return a.first>b.first;
    return a.second<b.second;
  });
  for (std::size_t i=0;i<remaining-assigned;++i) ++allocation[remainders[i].second];

  std::vector<PayloadSurfacePoint> out; out.reserve(point_count);
  for (std::size_t part=0;part<n;++part) {
    const auto& b=payload.boxes[part];
    const std::array<double,3> h{{b.size[0]*0.5,b.size[1]*0.5,b.size[2]*0.5}};
    // Keep all eight AABB corners explicitly for conservative long-payload coverage.
    for (int mask=0;mask<8;++mask)
      add_point(out,b,part,{{(mask&1)?h[0]:-h[0],(mask&2)?h[1]:-h[1],
                            (mask&4)?h[2]:-h[2]}},point_radius,true);
    const std::size_t extra=allocation[part]-8;
    for (std::size_t j=0;j<extra;++j) {
      const std::size_t face=j%6;
      const double u=(static_cast<double>(j/6)+0.5)/
                     std::max(1.0,std::ceil(static_cast<double>(extra)/6.0));
      const double v=std::fmod((j+1)*0.6180339887498949,1.0);
      std::array<double,3> p{{(2*u-1)*h[0],(2*v-1)*h[1],(2*std::fmod(u+v,1.)-1)*h[2]}};
      switch(face) {
        case 0:p[0]=-h[0];break; case 1:p[0]=h[0];break;
        case 2:p[1]=-h[1];break; case 3:p[1]=h[1];break;
        case 4:p[2]=-h[2];break; default:p[2]=h[2];break;
      }
      add_point(out,b,part,p,point_radius,false);
    }
  }
  if (out.size()!=point_count)
    throw std::logic_error("Payload surface sampler returned unexpected count");
  return out;
}
}  // namespace go_planner_common
```

---

## `src/go_planner_common/tests/test_payload_sampler.cpp`

```cpp
#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include "go_planner_common/payload_sampler.hpp"

TEST(PayloadSampler, LongRodHasNinetySixPointsAndAllCorners) {
  const auto payload=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  ASSERT_EQ(payload.boxes.size(),1u);
  EXPECT_NEAR(payload.boxes[0].size[1],1.5,1e-12);
  EXPECT_NEAR(payload.mass_kg,1.2,1e-12);
  const auto points=go_planner_common::sample_payload_surface(payload,96,0.035);
  ASSERT_EQ(points.size(),96u);
  const auto corners=std::count_if(points.begin(),points.end(),[](const auto& p){return p.is_corner;});
  EXPECT_EQ(corners,8);
  for (const auto& p:points) EXPECT_NEAR(p.radius,0.035,1e-12);
  for (int mask=0;mask<8;++mask) {
    const double x=(mask&1)?0.0225:-0.0225;
    const double y=(mask&2)?0.75:-0.75;
    const double z=(mask&4)?0.0225:-0.0225;
    EXPECT_TRUE(std::any_of(points.begin(),points.end(),[&](const auto& p){
      return p.is_corner && std::abs(p.xyz[0]-x)<1e-12 &&
             std::abs(p.xyz[1]-y)<1e-12 && std::abs(p.xyz[2]-z)<1e-12;
    }));
  }
}

TEST(PayloadSampler, CompositeGeometryRetainsEightCornersPerPart) {
  const auto payload=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"irregular_frame");
  const auto points=go_planner_common::sample_payload_surface(payload,96,0.035);
  ASSERT_EQ(points.size(),96u);
  const auto corners=std::count_if(points.begin(),points.end(),[](const auto& p){return p.is_corner;});
  EXPECT_EQ(corners,8*payload.boxes.size());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
```

---

## `src/go_planner_common/tests/test_robot_kinematics.cpp`

```cpp
#include <gtest/gtest.h>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <random>
#include "go_planner_common/robot_kinematics.cuh"

TEST(PiperForwardKinematics, MatchesUrdfKdlAcrossRandomJointStates) {
  KDL::Tree tree;
  ASSERT_TRUE(kdl_parser::treeFromFile(GO_PLANNER_TEST_URDF, tree));
  KDL::Chain chain;
  ASSERT_TRUE(tree.getChain("base", "piper_link6", chain));
  KDL::ChainFkSolverPos_recursive solver(chain);
  std::mt19937_64 rng(20261211);
  std::uniform_real_distribution<double> d(-1.0,1.0);
  for (int sample=0;sample<1000;++sample) {
    double q[6];
    q[0]=d(rng)*2.0; q[1]=1.5+d(rng)*1.2; q[2]=-1.4+d(rng)*1.2;
    q[3]=d(rng)*1.2; q[4]=d(rng)*0.9; q[5]=d(rng)*1.5;
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q,links);
    KDL::JntArray joints(6);
    for (int i=0;i<6;++i) joints(i)=q[i];
    KDL::Frame expected;
    ASSERT_EQ(0,solver.JntToCart(joints,expected));
    for (int r=0;r<3;++r) {
      EXPECT_NEAR(links[6].v[4*r+3],expected.p[r],1e-5);
      for (int c=0;c<3;++c)
        EXPECT_NEAR(links[6].v[4*r+c],expected.M(r,c),1e-5);
    }
  }
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
```

---

## `src/go_planner_perception/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_perception)
find_package(catkin REQUIRED COMPONENTS
  go_planner_common go_planner_msgs roscpp sensor_msgs nav_msgs geometry_msgs)
find_package(CUDA 11.8 REQUIRED)
catkin_package(INCLUDE_DIRS include LIBRARIES go_planner_perception
  CATKIN_DEPENDS go_planner_common go_planner_msgs roscpp sensor_msgs nav_msgs geometry_msgs)
include_directories(include ${catkin_INCLUDE_DIRS} ${CUDA_INCLUDE_DIRS})
set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} -O3 --use_fast_math -std=c++17
  -gencode=arch=compute_87,code=sm_87 -gencode=arch=compute_89,code=sm_89)
cuda_add_library(go_planner_perception src/gpu_circular_map.cu)
set_target_properties(go_planner_perception PROPERTIES CUDA_SEPARABLE_COMPILATION ON)
target_link_libraries(go_planner_perception ${CUDA_LIBRARIES})
add_executable(go_planner_dynamic_tracker_node src/dynamic_tracker_node.cpp)
target_compile_features(go_planner_dynamic_tracker_node PRIVATE cxx_std_17)
target_link_libraries(go_planner_dynamic_tracker_node ${catkin_LIBRARIES})
add_dependencies(go_planner_dynamic_tracker_node ${catkin_EXPORTED_TARGETS})
install(TARGETS go_planner_dynamic_tracker_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  catkin_add_gtest(test_gpu_map tests/test_gpu_map.cpp)
  target_link_libraries(test_gpu_map go_planner_perception ${CUDA_LIBRARIES} Threads::Threads)
  catkin_add_gtest(test_elevation tests/test_elevation.cpp)
  target_compile_features(test_elevation PRIVATE cxx_std_17)
  target_link_libraries(test_elevation Threads::Threads)
endif()
```

---

## `src/go_planner_perception/include/go_planner_perception/dynamic_tracker.hpp`

```cpp
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <stdexcept>

namespace go_planner_perception {
inline std::array<double,3> observedBoxCenter(const std::array<double,3>& lo,
    const std::array<double,3>& hi){
  return {{.5*(lo[0]+hi[0]),.5*(lo[1]+hi[1]),.5*(lo[2]+hi[2])}};
}
inline bool compatibleTrackShape(const std::array<double,3>& a,const std::array<double,3>& b){
  for(int axis=0;axis<3;++axis)
    if(std::fabs(a[axis]-b[axis])>std::max(.12,.40*std::max(a[axis],b[axis])))return false;
  return true;
}
// A CV fit alone is not motion evidence: sparse returns can move a static
// component's apparent center, or a component can split/merge. Require several
// consistent horizontal displacements; vertical centroid jitter is not a
// moving obstacle on the ground. This conservative classifier may miss motion
// during occlusion, so the raw-return safety shield must remain independent.
struct HorizontalMotionEvidence {
  struct Sample {double stamp;std::array<double,3> position;};
  std::deque<Sample> samples;
  void add(const std::array<double,3>& position,double stamp){
    if(!samples.empty()&&(stamp<=samples.back().stamp||stamp-samples.back().stamp>.30))samples.clear();
    samples.push_back({stamp,position});
    while(samples.size()>2&&(stamp-samples.front().stamp>1.0||samples.size()>10))samples.pop_front();
  }
  bool coherent(double minimum_speed=.12)const{
    if(samples.size()<6)return false;
    const double span=samples.back().stamp-samples.front().stamp;
    if(span<.45)return false;
    const double dx=samples.back().position[0]-samples.front().position[0];
    const double dy=samples.back().position[1]-samples.front().position[1];
    const double distance=std::hypot(dx,dy);
    if(distance<.08||distance/span<minimum_speed)return false;
    double traveled=0.;unsigned coherent_steps=0;
    for(std::size_t i=1;i<samples.size();++i){
      const double sx=samples[i].position[0]-samples[i-1].position[0],sy=samples[i].position[1]-samples[i-1].position[1];
      traveled+=std::hypot(sx,sy);
      if((sx*dx+sy*dy)/distance>.005)++coherent_steps;
    }
    return distance>=.70*traveled&&coherent_steps>=3&&coherent_steps>=.60*(samples.size()-1);
  }
};
struct DynamicTrack {
  std::uint64_t id{0};
  std::array<double,3> position{{0,0,0}};
  std::array<double,3> velocity{{0,0,0}};
  std::array<double,3> radii{{0.25,0.25,0.5}};
  double confidence{0.0};
  double stamp_s{0.0};
  std::array<double,3> position_variance{{0.25,0.25,0.25}};
  std::array<double,3> velocity_variance{{1.0,1.0,1.0}};
  std::array<double,3> position_velocity_covariance{{0.0,0.0,0.0}};

  // Independent-axis constant-velocity Kalman filter (white-acceleration
  // process model, position-only cluster-centroid measurement).
  void update(const std::array<double,3>& measurement,double stamp,
              double measurement_variance=0.04,double acceleration_noise=0.8) {
    const double dt=stamp-stamp_s;
    if(!(dt>0.0)||dt>1.0||!(measurement_variance>0.0)||!(acceleration_noise>0.0))
      throw std::invalid_argument("non-monotone or stale track update");
    for(int i=0;i<3;++i){
      const double predicted_position=position[i]+velocity[i]*dt;
      const double predicted_velocity=velocity[i];
      const double q=acceleration_noise*acceleration_noise;
      const double p00=position_variance[i]+2.0*dt*position_velocity_covariance[i]+
          dt*dt*velocity_variance[i]+.25*dt*dt*dt*dt*q;
      const double p01=position_velocity_covariance[i]+dt*velocity_variance[i]+
          .5*dt*dt*dt*q;
      const double p11=velocity_variance[i]+dt*dt*q;
      const double gain_position=p00/(p00+measurement_variance);
      const double gain_velocity=p01/(p00+measurement_variance);
      const double residual=measurement[i]-predicted_position;
      position[i]=predicted_position+gain_position*residual;
      velocity[i]=predicted_velocity+gain_velocity*residual;
      position_variance[i]=std::max(1e-6,(1.0-gain_position)*p00);
      position_velocity_covariance[i]=(1.0-gain_position)*p01;
      velocity_variance[i]=std::max(1e-6,p11-gain_velocity*p01);
    }
    stamp_s=stamp;confidence=std::min(1.0,confidence+0.2);
  }
  std::array<double,3> predict(double dt) const {
    return {{position[0]+velocity[0]*dt,position[1]+velocity[1]*dt,
             position[2]+velocity[2]*dt}};
  }
};
}  // namespace go_planner_perception
```

---

## `src/go_planner_perception/include/go_planner_perception/elevation_stair_layer.cuh`

```cuda
#pragma once
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace go_planner_perception {
struct ElevationSample { float height{0.f}; float slope_rad{0.f}; bool valid{false}; };

inline bool is_continuous_stair(const std::vector<float>& heights,
    float max_step_m=0.18f,float min_rise_m=0.04f) {
  if (heights.size()<3) return false;
  int sign=0;float rise_sum=0.f;
  for(std::size_t i=1;i<heights.size();++i){
    const float delta=heights[i]-heights[i-1];
    if(std::fabs(delta)>max_step_m||std::fabs(delta)<min_rise_m)return false;
    const int current=(delta>0.f)?1:-1;
    if(sign&&current!=sign)return false;
    sign=current;rise_sum+=std::fabs(delta);
  }
  return sign!=0&&rise_sum>=2.f*min_rise_m;
}

inline bool valid_support_sample(const ElevationSample& sample,
    float max_slope_rad=0.45f) {
  return sample.valid&&std::isfinite(sample.height)&&
         std::isfinite(sample.slope_rad)&&std::fabs(sample.slope_rad)<=max_slope_rad;
}

// Time-accumulated 2.5D support layer. Coordinates are local grid cells and
// must be shifted with the matching 3D circular-map slide. This layer never
// modifies the 3D observed/free or occupancy evidence.
class ElevationStairLayer {
 public:
  ElevationStairLayer(int nx, int ny, float resolution)
      : nx_(nx), ny_(ny), resolution_(resolution),
        height_(checkedSize(nx, ny), 0.f), pending_height_(height_.size(), 0.f),
        confidence_(height_.size(), 0), pending_count_(height_.size(), 0),
        measured_(height_.size(), 0), stance_(height_.size(), 0) {
    if (!(resolution > 0.f)) throw std::invalid_argument("support resolution must be positive");
  }

  void slide(int dx, int dy) {
    std::vector<float> height(height_.size(), 0.f), pending(height_.size(), 0.f);
    std::vector<std::uint8_t> confidence(height_.size(), 0), pending_count(height_.size(), 0);
    std::vector<std::uint8_t> measured(height_.size(), 0), stance(height_.size(), 0);
    for (int y = 0; y < ny_; ++y) for (int x = 0; x < nx_; ++x) {
      const int old_x = x + dx, old_y = y + dy;
      if (old_x < 0 || old_y < 0 || old_x >= nx_ || old_y >= ny_) continue;
      const auto dst = index(x, y), src = index(old_x, old_y);
      height[dst] = height_[src]; pending[dst] = pending_height_[src];
      confidence[dst] = confidence_[src]; pending_count[dst] = pending_count_[src];
      measured[dst] = measured_[src]; stance[dst] = stance_[src];
    }
    height_.swap(height); pending_height_.swap(pending);
    confidence_.swap(confidence); pending_count_.swap(pending_count);
    measured_.swap(measured); stance_.swap(stance);
  }

  void observe(int x, int y, float z, unsigned points_in_cell = 1) {
    if (!inside(x, y) || !std::isfinite(z) || points_in_cell == 0) return;
    const auto id = index(x, y);
    if (!measured_[id]) {
      height_[id] = z; measured_[id] = 1; stance_[id] = 0;
      confidence_[id] = static_cast<std::uint8_t>(std::min(8u, points_in_cell));
      pending_count_[id] = 0;
      return;
    }
    if (std::fabs(height_[id] - z) <= 0.03f) {
      stance_[id] = 0;
      const unsigned weight = std::max(1u, static_cast<unsigned>(confidence_[id]));
      height_[id] = (height_[id] * weight + z * points_in_cell) /
          static_cast<float>(weight + points_in_cell);
      confidence_[id] = static_cast<std::uint8_t>(std::min(8u, weight + points_in_cell));
      pending_count_[id] = 0;
      return;
    }
    // A changed height is accepted only after repeated current scans, so a
    // single stray return cannot move a persistent tread to another surface.
    if (pending_count_[id] && std::fabs(pending_height_[id] - z) <= 0.03f)
      pending_count_[id] = static_cast<std::uint8_t>(std::min(2, pending_count_[id] + 1));
    else { pending_height_[id] = z; pending_count_[id] = 1; }
    if (pending_count_[id] >= 2) {
      height_[id] = z; confidence_[id] = static_cast<std::uint8_t>(std::min(8u, points_in_cell));
      stance_[id] = 0;measured_[id]=1;
      pending_count_[id] = 0;
    }
  }

  // Seed only the present stance footprint. This is support evidence from
  // the robot being physically settled, not a 3D free-space observation.
  void seedDualCylinderFootprint(float cx, float cy, float yaw, float ground_z,
      float cylinder_radius = 0.22f, float center_offset = 0.22f) {
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(yaw) ||
        !std::isfinite(ground_z)) return;
    const float c = std::cos(yaw), s = std::sin(yaw);
    for (int side : {-1, 1}) {
      const float center_x = cx + side * center_offset * c;
      const float center_y = cy + side * center_offset * s;
      const int min_x = static_cast<int>(std::floor((center_x-cylinder_radius)/resolution_));
      const int max_x = static_cast<int>(std::floor((center_x+cylinder_radius)/resolution_));
      const int min_y = static_cast<int>(std::floor((center_y-cylinder_radius)/resolution_));
      const int max_y = static_cast<int>(std::floor((center_y+cylinder_radius)/resolution_));
      for (int y = min_y; y <= max_y; ++y) for (int x = min_x; x <= max_x; ++x) {
        if (!inside(x,y)) continue;
        const float px = (x + .5f) * resolution_ - center_x;
        const float py = (y + .5f) * resolution_ - center_y;
        if (px*px + py*py > cylinder_radius*cylinder_radius) continue;
        const auto id=index(x,y);
        if (!measured_[id]) { height_[id]=ground_z; stance_[id]=1; }
      }
    }
  }

  void materialize(std::vector<float>& height, std::vector<std::uint8_t>& valid,
      std::vector<std::uint8_t>& measured, std::vector<std::uint8_t>& stance,
      std::vector<std::uint8_t>& interpolated) const {
    height = height_; measured = measured_; stance = stance_;
    valid = measured_;
    for (std::size_t i=0; i<valid.size(); ++i) if (stance_[i]) valid[i]=1;
    interpolated.assign(height_.size(), 0);
    // Fill at most one 5 cm cell, based only on persistent measured cells.
    // Never feed newly interpolated cells back into this pass.
    const auto original_valid = valid;
    for (int y=0; y<ny_; ++y) for (int x=0; x<nx_; ++x) {
      const auto id=index(x,y); if (original_valid[id]) continue;
      float sum=0.f, minimum=std::numeric_limits<float>::infinity();
      float maximum=-std::numeric_limits<float>::infinity(); int count=0;
      const int dx[4]={-1,1,0,0},dy[4]={0,0,-1,1};
      for(int k=0;k<4;++k){const int xx=x+dx[k],yy=y+dy[k];
        if(!inside(xx,yy))continue;const auto neighbor=index(xx,yy);
        if(!measured_[neighbor])continue;
        sum+=height_[neighbor];minimum=std::min(minimum,height_[neighbor]);
        maximum=std::max(maximum,height_[neighbor]);++count;
      }
      if(count>=2&&maximum-minimum<=0.03f){
        height[id]=sum/count;valid[id]=1;interpolated[id]=1;
      }
    }
  }

  int nx() const { return nx_; }
  int ny() const { return ny_; }
  float resolution() const { return resolution_; }

 private:
  static std::size_t checkedSize(int nx,int ny){
    if(nx<=0||ny<=0)throw std::invalid_argument("support dimensions must be positive");
    return static_cast<std::size_t>(nx)*ny;
  }
  bool inside(int x,int y)const{return x>=0&&y>=0&&x<nx_&&y<ny_;}
  std::size_t index(int x,int y)const{return static_cast<std::size_t>(y)*nx_+x;}
  int nx_,ny_;float resolution_;
  std::vector<float> height_,pending_height_;
  std::vector<std::uint8_t> confidence_,pending_count_,measured_,stance_;
};
}  // namespace go_planner_perception
```

---

## `src/go_planner_perception/include/go_planner_perception/gpu_circular_map.cuh`

```cuda
#pragma once
#include <cstdint>
#include <vector>

namespace go_planner_perception {
struct RayObservation {
  float sx, sy, sz, ex, ey, ez;
  // The endpoint lies inside the robot's modeled current self volume. The
  // measured ray is still carved up to (but not through) the endpoint.
  bool self_return{false};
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
  // Self occupancy is a separate semantic layer: it is not observed-free and
  // is used only to prevent the robot's own current body from becoming an
  // environmental ESDF obstacle.
  void set_self_mask(const std::vector<std::uint8_t>& logical_self_mask);
  void set_support(const std::vector<float>& z,const std::vector<float>& roll,
                   const std::vector<float>& pitch,
                   const std::vector<std::uint8_t>& valid,
                   const std::vector<std::uint8_t>& stair);
  // Defer linearized device-view refreshes until rebuild_esdf() after a set of
  // self-mask/ray updates. Used by the online per-scan map transaction.
  void begin_batch_update() { defer_view_refresh_=true; }
  void set_occupancy(const std::vector<std::uint8_t>& logical_occupancy,
                     const std::vector<std::uint8_t>& logical_observed);
  void rebuild_esdf();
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
  float *support_z_{nullptr},*support_roll_{nullptr},*support_pitch_{nullptr};
  std::uint8_t *support_valid_{nullptr},*support_stair_{nullptr};
  bool profiling_enabled_{false};
  bool defer_view_refresh_{false};
  EsdfProfile last_profile_{};
};
}  // namespace go_planner_perception
```

---

## `src/go_planner_perception/src/dynamic_tracker_node.cpp`

```cpp
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/Point.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <go_planner_msgs/DynamicObstacle.h>
#include <go_planner_msgs/DynamicObstacleArray.h>
#include "go_planner_perception/dynamic_tracker.hpp"

namespace {
struct Key {
  int x,y,z;
  bool operator==(const Key& other) const { return x==other.x&&y==other.y&&z==other.z; }
};
struct KeyHash {
  std::size_t operator()(const Key& k) const {
    std::uint64_t h=static_cast<std::uint32_t>(k.x)*0x9e3779b185ebca87ULL;
    h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y))*0xc2b2ae3d27d4eb4fULL;
    h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.z))*0x165667b19e3779f9ULL;
    return static_cast<std::size_t>(h^(h>>32));
  }
};
struct Cell {
  std::array<double,3> sum{{0,0,0}};
  std::array<double,3> lo{{INFINITY,INFINITY,INFINITY}};
  std::array<double,3> hi{{-INFINITY,-INFINITY,-INFINITY}};
  unsigned count{0};
};
struct Cluster {std::array<double,3> center,radii;unsigned points;};
struct TrackRecord {go_planner_perception::DynamicTrack filter;
  go_planner_perception::HorizontalMotionEvidence motion;unsigned missed{0};};

class DynamicTrackerNode {
 public:
  DynamicTrackerNode():nh_(),pnh_("~"){
    const auto resolution=pnh_.param("cluster_voxel_m",.15);
    voxel_=std::clamp(resolution,.08,.30);
    base_height_=pnh_.param("base_height_m",.3921332061704855);
    cloud_sub_=nh_.subscribe("/cloud_registered",2,&DynamicTrackerNode::cloudCallback,this);
    odom_sub_=nh_.subscribe("/lio/odom",10,&DynamicTrackerNode::odomCallback,this);
    publisher_=nh_.advertise<go_planner_msgs::DynamicObstacleArray>("/planning/dynamic_obstacles",2);
    ROS_INFO("Sensor-only dynamic tracker publishes CV-filtered moving clusters; no truth input is subscribed.");
  }
 private:
  void odomCallback(const nav_msgs::OdometryConstPtr& msg){
    if(msg->header.frame_id!="world"||msg->child_frame_id!="base"||msg->header.stamp.isZero())return;
    odom_=*msg;have_odom_=true;
  }
  std::vector<Cluster> clusterCloud(const sensor_msgs::PointCloud2& cloud,double ground_z,
      double base_x,double base_y){
    std::unordered_map<Key,Cell,KeyHash> cells;cells.reserve(cloud.width*cloud.height/2+1);
    try{
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
      for(std::size_t i=0;i<static_cast<std::size_t>(cloud.width)*cloud.height;++i,++x,++y,++z){
        if(!std::isfinite(*x)||!std::isfinite(*y)||!std::isfinite(*z))continue;
        // Remove the floor band and the robot's immediate base volume. This is
        // a clustering filter only; it does not create map-free evidence.
        if(*z<ground_z+.12||*z>ground_z+2.0)continue;
        if(std::hypot(*x-base_x,*y-base_y)<.48&&*z<ground_z+1.25)continue;
        const Key key{static_cast<int>(std::floor(*x/voxel_)),
          static_cast<int>(std::floor(*y/voxel_)),static_cast<int>(std::floor(*z/voxel_))};
        auto& cell=cells[key];const double p[3]={*x,*y,*z};
        for(int d=0;d<3;++d){cell.sum[d]+=p[d];cell.lo[d]=std::min(cell.lo[d],p[d]);cell.hi[d]=std::max(cell.hi[d],p[d]);}
        ++cell.count;
      }
    }catch(const std::runtime_error& e){ROS_WARN_THROTTLE(2.0,"dynamic tracker rejected cloud fields: %s",e.what());return {};}
    std::unordered_map<Key,std::size_t,KeyHash> ids;ids.reserve(cells.size());
    std::vector<Key> keys;keys.reserve(cells.size());for(const auto& entry:cells)keys.push_back(entry.first);
    std::sort(keys.begin(),keys.end(),[](const Key&a,const Key&b){
      return a.x!=b.x?a.x<b.x:(a.y!=b.y?a.y<b.y:a.z<b.z);});
    for(std::size_t i=0;i<keys.size();++i)ids.emplace(keys[i],i);
    std::vector<std::uint8_t> visited(keys.size(),0);std::vector<Cluster> clusters;
    std::deque<std::size_t> queue;
    for(std::size_t seed=0;seed<keys.size();++seed){if(visited[seed])continue;
      visited[seed]=1;queue.push_back(seed);std::array<double,3> sum{{0,0,0}},lo{{INFINITY,INFINITY,INFINITY}},hi{{-INFINITY,-INFINITY,-INFINITY}};
      unsigned count=0;std::size_t voxels=0;
      while(!queue.empty()){
        const auto index=queue.front();queue.pop_front();const auto& cell=cells.at(keys[index]);++voxels;count+=cell.count;
        for(int d=0;d<3;++d){sum[d]+=cell.sum[d];lo[d]=std::min(lo[d],cell.lo[d]);hi[d]=std::max(hi[d],cell.hi[d]);}
        for(int dz=-1;dz<=1;++dz)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
          if(!dx&&!dy&&!dz)continue;const Key next{keys[index].x+dx,keys[index].y+dy,keys[index].z+dz};
          const auto it=ids.find(next);if(it!=ids.end()&&!visited[it->second]){visited[it->second]=1;queue.push_back(it->second);}
        }
      }
      if(count<10||count>2500||voxels<2)continue;
      bool size_ok=true;const auto center=go_planner_perception::observedBoxCenter(lo,hi);std::array<double,3> radii{};
      // Point-density-weighted centroids move as the robot changes its view of
      // an otherwise static wall. Bounding midpoint removes density weighting;
      // shape and multi-frame motion gates below handle changing visibility.
      for(int d=0;d<3;++d){const double extent=hi[d]-lo[d];
        if(extent>.0&&extent>1.8)size_ok=false;radii[d]=std::clamp(extent*.5+.08,.12,.9);}
      if(size_ok)clusters.push_back({center,radii,count});
    }
    return clusters;
  }
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud){
    if(cloud->header.frame_id!="world"||cloud->header.stamp.isZero()||!have_odom_)return;
    const double age=(ros::Time::now()-odom_.header.stamp).toSec();
    const double cloud_age=(ros::Time::now()-cloud->header.stamp).toSec();
    if(age<-.01||age>.15||cloud_age<-.01||cloud_age>.20)return;
    const double stamp=cloud->header.stamp.toSec();
    if(last_stamp_&&stamp<=last_stamp_){tracks_.clear();last_stamp_=0.;return;}
    last_stamp_=stamp;
    const double bx=odom_.pose.pose.position.x,by=odom_.pose.pose.position.y;
    const double ground=odom_.pose.pose.position.z-base_height_;
    const auto clusters=clusterCloud(*cloud,ground,bx,by);
    for(auto& entry:tracks_)entry.second.missed++;
    struct Match {double distance;std::uint64_t track;std::size_t cluster;};
    std::vector<Match> matches;
    for(std::size_t i=0;i<clusters.size();++i)for(const auto& entry:tracks_){
      if(!go_planner_perception::compatibleTrackShape(entry.second.filter.radii,clusters[i].radii))continue;
      const double dt=stamp-entry.second.filter.stamp_s;if(dt<=0.||dt>.6)continue;
      const auto prediction=entry.second.filter.predict(dt);double d2=0.;
      for(int axis=0;axis<3;++axis){const double delta=clusters[i].center[axis]-prediction[axis];d2+=delta*delta;}
      if(d2<.75*.75)matches.push_back({d2,entry.first,i});
    }
    std::sort(matches.begin(),matches.end(),[](const Match&a,const Match&b){
      if(a.distance!=b.distance)return a.distance<b.distance;
      if(a.track!=b.track)return a.track<b.track;return a.cluster<b.cluster;});
    std::unordered_map<std::uint64_t,bool> assigned;std::vector<std::uint64_t> cluster_match(clusters.size(),0);
    for(const auto& match:matches)if(!assigned[match.track]&&!cluster_match[match.cluster]){
      assigned[match.track]=true;cluster_match[match.cluster]=match.track;}
    for(std::size_t index=0;index<clusters.size();++index){const auto& cluster=clusters[index];
      auto best=tracks_.find(cluster_match[index]);
      if(best==tracks_.end()){
        TrackRecord record;record.filter.id=next_id_++;record.filter.position=cluster.center;
        record.filter.radii=cluster.radii;record.filter.stamp_s=stamp;record.filter.confidence=.1;
        best=tracks_.emplace(record.filter.id,record).first;
      }else{
        try{best->second.filter.update(cluster.center,stamp);}catch(const std::invalid_argument&){continue;}
        for(int axis=0;axis<3;++axis)best->second.filter.radii[axis]=
            .7*best->second.filter.radii[axis]+.3*cluster.radii[axis];
      }
      best->second.motion.add(cluster.center,stamp);best->second.missed=0;
    }
    for(auto it=tracks_.begin();it!=tracks_.end();){
      if(it->second.missed>5||(stamp-it->second.filter.stamp_s)>.6)it=tracks_.erase(it);else ++it;
    }
    go_planner_msgs::DynamicObstacleArray output;output.header=cloud->header;
    for(const auto& entry:tracks_){const auto& track=entry.second.filter;
      const double speed=std::hypot(track.velocity[0],track.velocity[1]);
      if(track.confidence<.55||speed<.12||speed>3.0||entry.second.missed||!entry.second.motion.coherent())continue;
      go_planner_msgs::DynamicObstacle obstacle;obstacle.track_id=track.id;
      obstacle.center.x=track.position[0];obstacle.center.y=track.position[1];obstacle.center.z=track.position[2];
      obstacle.velocity.x=track.velocity[0];obstacle.velocity.y=track.velocity[1];obstacle.velocity.z=track.velocity[2];
      obstacle.radii.x=track.radii[0];obstacle.radii.y=track.radii[1];obstacle.radii.z=track.radii[2];
      obstacle.confidence=track.confidence;obstacle.prediction_valid_for=ros::Duration(.6);
      output.obstacles.push_back(obstacle);
    }
    publisher_.publish(output);
    ROS_DEBUG_THROTTLE(2.0,"dynamic tracker clusters=%zu active_tracks=%zu emitted=%zu",
        clusters.size(),tracks_.size(),output.obstacles.size());
  }
  ros::NodeHandle nh_,pnh_;ros::Subscriber cloud_sub_,odom_sub_;ros::Publisher publisher_;
  nav_msgs::Odometry odom_;bool have_odom_{false};double voxel_{.15},last_stamp_{0.},base_height_{.3921332061704855};
  std::uint64_t next_id_{1};std::unordered_map<std::uint64_t,TrackRecord> tracks_;
};
}

int main(int argc,char** argv){ros::init(argc,argv,"go_planner_dynamic_tracker");DynamicTrackerNode node;ros::spin();return 0;}
```

---

## `src/go_planner_perception/src/gpu_circular_map.cu`

```cuda
#include "go_planner_perception/gpu_circular_map.cuh"
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace go_planner_perception {
namespace {
constexpr float kInf=1.0e20f;
void check(cudaError_t e,const char* what) {
  if(e!=cudaSuccess) throw std::runtime_error(std::string(what)+": "+cudaGetErrorString(e));
}
__host__ __device__ int wrap(int x,int n) { x%=n; return x<0?x+n:x; }
__host__ __device__ std::size_t index3(int x,int y,int z,int nx,int ny) {
  return (static_cast<std::size_t>(z)*ny+y)*nx+x;
}
__host__ __device__ std::size_t physical_index(int x,int y,int z,int nx,int ny,int nz,
                                                int ox,int oy,int oz) {
  return index3(wrap(x+ox,nx),wrap(y+oy,ny),wrap(z+oz,nz),nx,ny);
}

__global__ void set_log_kernel(const std::uint8_t* in_occ,const std::uint8_t* in_obs,
    std::int32_t* logodds,std::uint8_t* occ,std::uint32_t* obs,int nx,int ny,int nz,
    int ox,int oy,int oz) {
  const std::size_t logical=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(logical>=n)return;
  const int x=logical%nx,y=(logical/nx)%ny,z=logical/(static_cast<std::size_t>(nx)*ny);
  const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
  const bool hit=in_occ[logical]!=0; occ[p]=hit?1:0;obs[p]=in_obs[logical];logodds[p]=hit?100:0;
}

__global__ void set_self_mask_kernel(const std::uint8_t* input,std::uint8_t* output,
    int nx,int ny,int nz,int ox,int oy,int oz) {
  const std::size_t logical=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(logical>=n)return;
  const int x=logical%nx,y=(logical/nx)%ny,z=logical/(static_cast<std::size_t>(nx)*ny);
  output[physical_index(x,y,z,nx,ny,nz,ox,oy,oz)]=input[logical];
}

__global__ void carve_rays_kernel(const RayObservation* rays,int count,
    std::int32_t* logodds,std::uint32_t* observed,int nx,int ny,int nz,
    int ox,int oy,int oz) {
  const int r=blockIdx.x*blockDim.x+threadIdx.x;if(r>=count)return;
  const auto a=rays[r];
  int x=floorf(a.sx),y=floorf(a.sy),z=floorf(a.sz);
  const int ex=floorf(a.ex),ey=floorf(a.ey),ez=floorf(a.ez);
  const float dx=a.ex-a.sx,dy=a.ey-a.sy,dz=a.ez-a.sz;
  const int sx=(dx>0)-(dx<0),sy=(dy>0)-(dy<0),sz=(dz>0)-(dz<0);
  const float inf=INFINITY;
  const float txd=sx?fabsf(1.f/dx):inf,tyd=sy?fabsf(1.f/dy):inf,tzd=sz?fabsf(1.f/dz):inf;
  float tx=sx?((sx>0?x+1.f:x)-a.sx)/dx:inf;
  float ty=sy?((sy>0?y+1.f:y)-a.sy)/dy:inf;
  float tz=sz?((sz>0?z+1.f:z)-a.sz)/dz:inf;
  const int max_steps=nx+ny+nz+8;
  for(int step=0;step<max_steps && (x!=ex||y!=ey||z!=ez);++step) {
    if(x>=0&&x<nx&&y>=0&&y<ny&&z>=0&&z<nz) {
      const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
      atomicAdd(logodds+p,-40);atomicExch(observed+p,1u);
    }
    if(tx<=ty&&tx<=tz){x+=sx;tx+=txd;}
    else if(ty<=tz){y+=sy;ty+=tyd;}
    else {z+=sz;tz+=tzd;}
  }
}

__global__ void hit_rays_kernel(const RayObservation* rays,int count,
    std::int32_t* logodds,std::uint32_t* observed,int nx,int ny,int nz,
    int ox,int oy,int oz) {
  const int r=blockIdx.x*blockDim.x+threadIdx.x;if(r>=count)return;
  const auto a=rays[r];if(a.self_return)return;
  const int x=floorf(a.ex),y=floorf(a.ey),z=floorf(a.ez);
  if(x<0||x>=nx||y<0||y>=ny||z<0||z>=nz)return;
  const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
  atomicAdd(logodds+p,85);atomicExch(observed+p,1u);
}

__global__ void classify_kernel(std::int32_t* logodds,std::uint8_t* occupied,
                                std::size_t n) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
  int value=logodds[i];value=max(-200,min(200,value));logodds[i]=value;
  occupied[i]=value>=50?1:0;
}

__global__ void clear_slid_kernel(std::int32_t* logodds,std::uint8_t* occupied,
    std::uint8_t* self_mask,std::uint32_t* observed,std::uint8_t* ground,float* da,float* db,
    int nx,int ny,int nz,int ox,int oy,int oz,int dx,int dy,int dz) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(i>=n)return;
  const int x=i%nx,y=(i/nx)%ny,z=i/(static_cast<std::size_t>(nx)*ny);
  const bool cx=dx>=nx||dx<=-nx||(dx>0&&x>=nx-dx)||(dx<0&&x< -dx);
  const bool cy=dy>=ny||dy<=-ny||(dy>0&&y>=ny-dy)||(dy<0&&y< -dy);
  const bool cz=dz>=nz||dz<=-nz||(dz>0&&z>=nz-dz)||(dz<0&&z< -dz);
  if(cx||cy||cz){const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
    logodds[p]=0;occupied[p]=0;self_mask[p]=0;observed[p]=0;ground[p]=0;da[p]=kInf;db[p]=kInf;}
}

__global__ void logical_copy_kernel(const std::uint8_t* src,std::uint8_t* dst,
    int nx,int ny,int nz,int ox,int oy,int oz) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(i>=n)return;
  const int x=i%nx,y=(i/nx)%ny,z=i/(static_cast<std::size_t>(nx)*ny);
  dst[i]=src[physical_index(x,y,z,nx,ny,nz,ox,oy,oz)];
}

__global__ void logical_observed_copy_kernel(const std::uint32_t* src,std::uint8_t* dst,
    int nx,int ny,int nz,int ox,int oy,int oz) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(i>=n)return;
  const int x=i%nx,y=(i/nx)%ny,z=i/(static_cast<std::size_t>(nx)*ny);
  dst[i]=src[physical_index(x,y,z,nx,ny,nz,ox,oy,oz)]?1:0;
}

__global__ void init_edt_kernel(const std::uint8_t* occ,const std::uint8_t* self_mask,
    float* d,std::size_t n) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  if(i<n)d[i]=(occ[i]&&!self_mask[i])?0.f:kInf;
}

// Exact Felzenszwalb-Huttenlocher 1-D squared-distance transform. One CTA
// handles one axis-aligned line; dimensions are capped at 255 for shared memory.
__global__ void edt_axis_kernel(const float* src,float* dst,int nx,int ny,int nz,int axis) {
  // Sixteen independent lines improve lane utilization and coalesce the Y/Z
  // passes (adjacent lanes are adjacent X cells). 3 x 16 x 256 x 4 B = 48 KiB.
  __shared__ float f[16][256],z[16][256];__shared__ int v[16][256];
  const int lines=axis==0?ny*nz:(axis==1?nx*nz:nx*ny);
  const int lane=threadIdx.x;const int line=blockIdx.x*16+lane;if(line>=lines)return;
  const int length=axis==0?nx:(axis==1?ny:nz);
  for(int q=0;q<length;++q){
    const int x=axis==0?q:(axis==1?line%nx:line%nx);
    const int y=axis==0?line%ny:(axis==1?q:line/nx);
    const int zz=axis==0?line/ny:(axis==1?line/nx:q);
    f[lane][q]=src[index3(x,y,zz,nx,ny)];
  }
  int k=0;v[lane][0]=0;z[lane][0]=-INFINITY;z[lane][1]=INFINITY;
  for(int q=1;q<length;++q){
    float s;
    do {const int vk=v[lane][k];s=((f[lane][q]+q*q)-(f[lane][vk]+vk*vk))/(2.f*(q-vk));
      if(s<=z[lane][k])--k;else break;} while(k>=0);
    if(k<0){k=0;v[lane][0]=q;z[lane][0]=-INFINITY;z[lane][1]=INFINITY;}
    else {++k;v[lane][k]=q;z[lane][k]=s;z[lane][k+1]=INFINITY;}
  }
  k=0;
  for(int q=0;q<length;++q){
    while(z[lane][k+1]<q)++k;
    const int vk=v[lane][k];const float delta=static_cast<float>(q-vk);
    const int x=axis==0?q:(axis==1?line%nx:line%nx);
    const int y=axis==0?line%ny:(axis==1?q:line/nx);
    const int zz=axis==0?line/ny:(axis==1?line/nx:q);
    dst[index3(x,y,zz,nx,ny)]=delta*delta+f[lane][vk];
  }
}

__global__ void quantize_edt_kernel(const float* squared,std::uint8_t* out,
                                    std::size_t n,float resolution) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
  float meters=sqrtf(squared[i])*resolution;
  int cm=static_cast<int>(roundf(meters*100.f));cm=max(0,min(255,cm));out[i]=cm;
}
}  // namespace

GpuCircularMap::GpuCircularMap(int nx,int ny,int nz,float resolution)
    :nx_(nx),ny_(ny),nz_(nz),resolution_(resolution) {
  if(nx<=0||ny<=0||nz<=0||nx>255||ny>255||nz>255||resolution<=0)
    throw std::invalid_argument("map dimensions must be 1..255 and resolution positive");
  const auto n=size();
  check(cudaMalloc(&log_odds_,n*sizeof(std::int32_t)),"alloc log odds");
  check(cudaMalloc(&occupied_,n),"alloc occupancy");check(cudaMalloc(&self_mask_,n),"alloc self mask");
  check(cudaMalloc(&observed_,n*sizeof(std::uint32_t)),"alloc observed");
  check(cudaMalloc(&ground_,n),"alloc ground");check(cudaMalloc(&distance_a_,n*sizeof(float)),"alloc EDT A");
  check(cudaMalloc(&distance_b_,n*sizeof(float)),"alloc EDT B");check(cudaMalloc(&esdf_,n),"alloc ESDF");
  check(cudaMalloc(&logical_occupied_,n),"alloc linear occupancy view");
  check(cudaMalloc(&logical_observed_,n),"alloc linear observed view");
  check(cudaMalloc(&logical_self_mask_,n),"alloc linear self-mask view");
  check(cudaMalloc(&logical_esdf_,n),"alloc linear ESDF view");
  check(cudaMalloc(&input_occupancy_,n),"alloc occupancy input staging");
  check(cudaMalloc(&input_observed_,n),"alloc observed input staging");
  check(cudaMalloc(&input_self_mask_,n),"alloc self-mask input staging");
  check(cudaMalloc(&support_z_,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"alloc support heights");
  check(cudaMalloc(&support_roll_,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"alloc support rolls");
  check(cudaMalloc(&support_pitch_,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"alloc support pitches");
  check(cudaMalloc(&support_valid_,static_cast<std::size_t>(nx_)*ny_),"alloc support validity");
  check(cudaMalloc(&support_stair_,static_cast<std::size_t>(nx_)*ny_),"alloc stair flags");
  ray_capacity_=65536;
  check(cudaMalloc(&ray_buffer_,ray_capacity_*sizeof(RayObservation)),"alloc ray input buffer");
  check(cudaMemset(log_odds_,0,n*sizeof(std::int32_t)),"init log odds");
  check(cudaMemset(occupied_,0,n),"init occupancy");check(cudaMemset(self_mask_,0,n),"init self mask");
  check(cudaMemset(observed_,0,n*sizeof(std::uint32_t)),"init observed");
  check(cudaMemset(ground_,0,n),"init ground");
  check(cudaMemset(logical_occupied_,0,n),"init linear occupancy");
  check(cudaMemset(logical_observed_,0,n),"init linear observation");
  check(cudaMemset(logical_self_mask_,0,n),"init linear self-mask");
  check(cudaMemset(logical_esdf_,255,n),"init linear ESDF");
  check(cudaMemset(support_z_,0,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"init support heights");
  check(cudaMemset(support_roll_,0,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"init support rolls");
  check(cudaMemset(support_pitch_,0,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"init support pitches");
  check(cudaMemset(support_valid_,0,static_cast<std::size_t>(nx_)*ny_),"init support validity");
  check(cudaMemset(support_stair_,0,static_cast<std::size_t>(nx_)*ny_),"init stair flags");
}

GpuCircularMap::~GpuCircularMap(){cudaFree(log_odds_);cudaFree(occupied_);cudaFree(self_mask_);cudaFree(observed_);
  cudaFree(ground_);cudaFree(distance_a_);cudaFree(distance_b_);cudaFree(esdf_);
  cudaFree(logical_occupied_);cudaFree(logical_observed_);cudaFree(logical_self_mask_);cudaFree(logical_esdf_);
  cudaFree(input_occupancy_);cudaFree(input_observed_);cudaFree(input_self_mask_);cudaFree(ray_buffer_);
  cudaFree(support_z_);cudaFree(support_roll_);cudaFree(support_pitch_);cudaFree(support_valid_);cudaFree(support_stair_);}

std::size_t GpuCircularMap::size()const{return static_cast<std::size_t>(nx_)*ny_*nz_;}

void GpuCircularMap::refresh_logical_views(bool force){
  if(defer_view_refresh_&&!force)return;
  const int blocks=static_cast<int>((size()+255)/256);
  logical_copy_kernel<<<blocks,256>>>(occupied_,logical_occupied_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
  logical_observed_copy_kernel<<<blocks,256>>>(observed_,logical_observed_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
  logical_copy_kernel<<<blocks,256>>>(self_mask_,logical_self_mask_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
  check(cudaGetLastError(),"refresh linear map views");
  check(cudaDeviceSynchronize(),"sync linear map views");
}

void GpuCircularMap::set_occupancy(const std::vector<std::uint8_t>& occ,
                                   const std::vector<std::uint8_t>& obs){
  if(occ.size()!=size()||obs.size()!=size())throw std::invalid_argument("map buffer size mismatch");
  {check(cudaMemcpy(input_occupancy_,occ.data(),size(),cudaMemcpyHostToDevice),"copy occupancy");
    check(cudaMemcpy(input_observed_,obs.data(),size(),cudaMemcpyHostToDevice),"copy observed");
    const int blocks=static_cast<int>((size()+255)/256);
    set_log_kernel<<<blocks,256>>>(input_occupancy_,input_observed_,log_odds_,occupied_,observed_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"set map launch");check(cudaDeviceSynchronize(),"set map sync");}
  refresh_logical_views();
}

void GpuCircularMap::set_self_mask(const std::vector<std::uint8_t>& mask){
  if(mask.size()!=size())throw std::invalid_argument("self-mask buffer size mismatch");
  {
    check(cudaMemcpy(input_self_mask_,mask.data(),size(),cudaMemcpyHostToDevice),"copy logical self mask");
    const int blocks=static_cast<int>((size()+255)/256);
    set_self_mask_kernel<<<blocks,256>>>(input_self_mask_,self_mask_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"set self mask launch");check(cudaDeviceSynchronize(),"set self mask sync");
  }
  refresh_logical_views();
}

void GpuCircularMap::set_support(const std::vector<float>& z,const std::vector<float>& roll,
    const std::vector<float>& pitch,const std::vector<std::uint8_t>& valid,
    const std::vector<std::uint8_t>& stair){
  const auto nxy=static_cast<std::size_t>(nx_)*ny_;
  if(z.size()!=nxy||roll.size()!=nxy||pitch.size()!=nxy||valid.size()!=nxy||stair.size()!=nxy)
    throw std::invalid_argument("support buffer size mismatch");
  check(cudaMemcpy(support_z_,z.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support heights");
  check(cudaMemcpy(support_roll_,roll.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support rolls");
  check(cudaMemcpy(support_pitch_,pitch.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support pitches");
  check(cudaMemcpy(support_valid_,valid.data(),nxy,cudaMemcpyHostToDevice),"copy support validity");
  check(cudaMemcpy(support_stair_,stair.data(),nxy,cudaMemcpyHostToDevice),"copy stair flags");
}

void GpuCircularMap::integrate_rays(const std::vector<RayObservation>& rays){
  if(rays.empty())return;
  if(rays.size()>ray_capacity_){cudaFree(ray_buffer_);ray_capacity_=std::max(rays.size(),ray_capacity_*2);
    check(cudaMalloc(&ray_buffer_,ray_capacity_*sizeof(RayObservation)),"grow persistent ray buffer");}
  {check(cudaMemcpy(ray_buffer_,rays.data(),rays.size()*sizeof(RayObservation),cudaMemcpyHostToDevice),"copy rays");
    const int blocks=static_cast<int>((rays.size()+127)/128);
    carve_rays_kernel<<<blocks,128>>>(ray_buffer_,rays.size(),log_odds_,observed_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"ray carve launch");
    hit_rays_kernel<<<blocks,128>>>(ray_buffer_,rays.size(),log_odds_,observed_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"ray hit launch");
    const int map_blocks=static_cast<int>((size()+255)/256);
    classify_kernel<<<map_blocks,256>>>(log_odds_,occupied_,size());
    check(cudaGetLastError(),"classify launch");check(cudaDeviceSynchronize(),"ray integration sync");
  }
  refresh_logical_views();
}

void GpuCircularMap::rebuild_esdf(){
  // A map transaction can batch self-mask and ray writes. Materialize the
  // logical-order views exactly once immediately before the ESDF pass.
  refresh_logical_views(true);
  defer_view_refresh_=false;
  const int blocks=static_cast<int>((size()+255)/256);
  cudaEvent_t events[12]{};
  if(profiling_enabled_)for(auto& event:events)check(cudaEventCreate(&event),"create ESDF profile event");
  auto record=[&](int event){if(profiling_enabled_)check(cudaEventRecord(events[event]),"record ESDF profile event");};
  record(0);
  record(1);
  init_edt_kernel<<<blocks,256>>>(logical_occupied_,logical_self_mask_,distance_a_,size());check(cudaGetLastError(),"EDT init");
  record(2);
  record(3);
  edt_axis_kernel<<<(ny_*nz_+15)/16,16>>>(distance_a_,distance_b_,nx_,ny_,nz_,0);check(cudaGetLastError(),"EDT X");
  record(4);
  record(5);
  edt_axis_kernel<<<(nx_*nz_+15)/16,16>>>(distance_b_,distance_a_,nx_,ny_,nz_,1);check(cudaGetLastError(),"EDT Y");
  record(6);
  record(7);
  edt_axis_kernel<<<(nx_*ny_+15)/16,16>>>(distance_a_,distance_b_,nx_,ny_,nz_,2);check(cudaGetLastError(),"EDT Z");
  record(8);
  record(9);
  quantize_edt_kernel<<<blocks,256>>>(distance_b_,logical_esdf_,size(),resolution_);
  check(cudaGetLastError(),"EDT quantize");record(10);record(11);
  check(cudaDeviceSynchronize(),"EDT sync");
  last_profile_={};
  if(profiling_enabled_){
    check(cudaEventElapsedTime(&last_profile_.total_kernel_ms,events[0],events[11]),"measure ESDF total");
    check(cudaEventElapsedTime(&last_profile_.initialize_ms,events[1],events[2]),"measure ESDF init");
    check(cudaEventElapsedTime(&last_profile_.x_axis_ms,events[3],events[4]),"measure ESDF x axis");
    check(cudaEventElapsedTime(&last_profile_.y_axis_ms,events[5],events[6]),"measure ESDF y axis");
    check(cudaEventElapsedTime(&last_profile_.z_axis_ms,events[7],events[8]),"measure ESDF z axis");
    check(cudaEventElapsedTime(&last_profile_.quantize_ms,events[9],events[10]),"measure ESDF quantize");
    for(auto event:events)cudaEventDestroy(event);
  }
}

void GpuCircularMap::slide(int dx,int dy,int dz){
  origin_[0]+=dx;origin_[1]+=dy;origin_[2]+=dz;
  ring_[0]=wrap(ring_[0]+dx,nx_);ring_[1]=wrap(ring_[1]+dy,ny_);ring_[2]=wrap(ring_[2]+dz,nz_);
  const int blocks=static_cast<int>((size()+255)/256);
  clear_slid_kernel<<<blocks,256>>>(log_odds_,occupied_,self_mask_,observed_,ground_,distance_a_,distance_b_,
      nx_,ny_,nz_,ring_[0],ring_[1],ring_[2],dx,dy,dz);
  check(cudaGetLastError(),"clear slid map");check(cudaDeviceSynchronize(),"slide sync");
  refresh_logical_views();
}

std::vector<std::uint8_t> GpuCircularMap::occupancy()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_occupied_,size(),cudaMemcpyDeviceToHost),"read linear occupancy");return out;}
std::vector<std::uint8_t> GpuCircularMap::observed()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_observed_,size(),cudaMemcpyDeviceToHost),"read linear observation");return out;}
std::vector<std::uint8_t> GpuCircularMap::self_mask()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_self_mask_,size(),cudaMemcpyDeviceToHost),"read linear self mask");return out;}
std::vector<std::uint8_t> GpuCircularMap::esdf_cm()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_esdf_,size(),cudaMemcpyDeviceToHost),"read linear ESDF");return out;}
}  // namespace go_planner_perception
```

---

## `src/go_planner_perception/tests/test_elevation.cpp`

```cpp
#include <gtest/gtest.h>
#include "go_planner_perception/elevation_stair_layer.cuh"
#include "go_planner_perception/dynamic_tracker.hpp"

TEST(ElevationLayer, StairRequiresRepeatedConsistentRise) {
  EXPECT_TRUE(go_planner_perception::is_continuous_stair({0.f,.15f,.30f},.18f,.04f));
  EXPECT_FALSE(go_planner_perception::is_continuous_stair({0.f,.15f,.15f},.18f,.04f));
  EXPECT_FALSE(go_planner_perception::is_continuous_stair({0.f,.15f,.05f},.18f,.04f));
}

TEST(ElevationLayer, AccumulatesSlidesAndOnlyFillsOneLocallySupportedCell) {
  go_planner_perception::ElevationStairLayer layer(8,8,.05f);
  layer.observe(2,3,.20f,3);layer.observe(4,3,.22f,2);
  std::vector<float> height;std::vector<std::uint8_t> valid,measured,stance,interpolated;
  layer.materialize(height,valid,measured,stance,interpolated);
  const auto center=3u*8u+3u;
  EXPECT_EQ(valid[center],1);EXPECT_EQ(measured[center],0);EXPECT_EQ(interpolated[center],1);
  EXPECT_NEAR(height[center],.21f,1e-5);
  // No recursive fill: a cell supported only by the interpolated center stays unknown.
  EXPECT_EQ(valid[3u*8u+2u],1);  // direct observation
  EXPECT_EQ(valid[2u*8u+3u],0);
  layer.slide(1,0);
  layer.materialize(height,valid,measured,stance,interpolated);
  EXPECT_EQ(measured[3u*8u+1u],1);  // preserved overlap, shifted with the 3D map
  EXPECT_EQ(measured[3u*8u+7u],0);  // newly exposed strip is unknown
}

TEST(ElevationLayer, StanceSeedIsSupportOnlyAndDoesNotBecomeMeasured) {
  go_planner_perception::ElevationStairLayer layer(20,20,.05f);
  layer.seedDualCylinderFootprint(.50f,.50f,0.f,.12f);
  std::vector<float> height;std::vector<std::uint8_t> valid,measured,stance,interpolated;
  layer.materialize(height,valid,measured,stance,interpolated);
  const auto center=10u*20u+10u;
  EXPECT_EQ(valid[center],1);EXPECT_EQ(stance[center],1);EXPECT_EQ(measured[center],0);
}

TEST(DynamicTrack, ConstantVelocityPredictionIsFiniteAndMonotone) {
  go_planner_perception::DynamicTrack track;track.stamp_s=1.;track.confidence=.2;
  track.update({1.,0.,0.},1.1);track.update({1.1,0.,0.},1.2);
  const auto future=track.predict(.5);EXPECT_TRUE(std::isfinite(future[0]));
  EXPECT_GT(future[0],track.position[0]);EXPECT_GT(track.velocity[0],0.);
}
TEST(DynamicTrack, BoundingCenterDoesNotUseChangingReturnDensity){
  const auto center=go_planner_perception::observedBoxCenter({1.,2.,3.},{3.,4.,5.});
  EXPECT_DOUBLE_EQ(center[0],2.);EXPECT_DOUBLE_EQ(center[1],3.);EXPECT_DOUBLE_EQ(center[2],4.);
  EXPECT_FALSE(go_planner_perception::compatibleTrackShape({.2,.2,.2},{.8,.2,.2}));
  EXPECT_TRUE(go_planner_perception::compatibleTrackShape({.28,.33,.62},{.29,.32,.61}));
}
TEST(DynamicTrack, HorizontalEvidenceRejectsVerticalJitterAndOneFrameJump){
  go_planner_perception::HorizontalMotionEvidence vertical,jump,jitter;
  for(int i=0;i<10;++i){
    vertical.add({1.,2.,.04*i},1.+.1*i);
    jump.add({i<4?0.:.30,0.,0.},1.+.1*i);
    jitter.add({i%2?.02:-.02,0.,0.},1.+.1*i);
  }
  EXPECT_FALSE(vertical.coherent());EXPECT_FALSE(jump.coherent());EXPECT_FALSE(jitter.coherent());
}
TEST(DynamicTrack, HorizontalEvidenceAcceptsPersistentMotionAndResetsAcrossGap){
  go_planner_perception::HorizontalMotionEvidence moving;
  for(int i=0;i<8;++i)moving.add({1.,-.035*i,0.},1.+.1*i);
  EXPECT_TRUE(moving.coherent());
  moving.add({1.,-.3,0.},3.);EXPECT_FALSE(moving.coherent());
}

int main(int argc,char** argv){
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
```

---

## `src/go_planner_perception/tests/test_gpu_map.cpp`

```cpp
#include <gtest/gtest.h>
#include <cuda_runtime.h>
#include <chrono>
#include <string>
#include "go_planner_perception/gpu_circular_map.cuh"

namespace {
bool gpu_available(){int n=0;return cudaGetDeviceCount(&n)==cudaSuccess&&n>0;}
std::size_t at(int x,int y,int z,int nx,int ny){return (static_cast<std::size_t>(z)*ny+y)*nx+x;}
}

TEST(GpuCircularMap, ExactEuclideanDistanceAndIntegerSlide) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=9,ny=9,nz=7;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  std::vector<std::uint8_t> occ(nx*ny*nz,0),obs(nx*ny*nz,1);
  occ[at(4,4,3,nx,ny)]=1;map.set_occupancy(occ,obs);map.rebuild_esdf();
  auto d=map.esdf_cm();EXPECT_EQ(d[at(4,4,3,nx,ny)],0);
  EXPECT_EQ(d[at(7,4,3,nx,ny)],15);
  EXPECT_EQ(d[at(5,5,3,nx,ny)],7);
  map.slide(2,0,0);EXPECT_EQ(map.origin_x(),2);
  auto moved=map.occupancy();EXPECT_EQ(moved[at(2,4,3,nx,ny)],1);
  EXPECT_EQ(moved[at(7,4,3,nx,ny)],0);
  auto seen=map.observed();EXPECT_EQ(seen[at(7,4,3,nx,ny)],0);
}

TEST(GpuCircularMap, DdaRayCarvesFreeCellsAndMarksEndpoint) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=12,ny=8,nz=6;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  map.integrate_rays({{1.5f,2.5f,2.5f,7.5f,2.5f,2.5f}});
  const auto occ=map.occupancy();const auto obs=map.observed();
  for(int x=1;x<7;++x){EXPECT_EQ(occ[at(x,2,2,nx,ny)],0);EXPECT_EQ(obs[at(x,2,2,nx,ny)],1);}
  EXPECT_EQ(occ[at(7,2,2,nx,ny)],1);EXPECT_EQ(obs[at(7,2,2,nx,ny)],1);
  std::vector<std::uint8_t> direct(obs.size());
  ASSERT_EQ(cudaMemcpy(direct.data(),map.device_observed(),direct.size(),cudaMemcpyDeviceToHost),cudaSuccess);
  EXPECT_EQ(direct,obs);
}

TEST(GpuCircularMap, SupportLayerHasPersistentDeviceView){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  go_planner_perception::GpuCircularMap map(4,3,2,.05f);const std::size_t n=12;
  std::vector<float> z(n,.15f),roll(n,0.f),pitch(n,0.f);
  std::vector<std::uint8_t> valid(n,1),stair(n,0);stair[5]=1;
  map.set_support(z,roll,pitch,valid,stair);
  std::vector<std::uint8_t> gpu_stair(n);std::vector<float> gpu_z(n);
  ASSERT_EQ(cudaMemcpy(gpu_stair.data(),map.device_stair(),n,cudaMemcpyDeviceToHost),cudaSuccess);
  ASSERT_EQ(cudaMemcpy(gpu_z.data(),map.device_support_z(),n*sizeof(float),cudaMemcpyDeviceToHost),cudaSuccess);
  EXPECT_EQ(gpu_stair[5],1);EXPECT_NEAR(gpu_z[5],.15f,1e-6);
}

TEST(GpuCircularMap, SelfReturnDoesNotBecomeEnvironmentObstacleOrObservedFree) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=12,ny=8,nz=6;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  std::vector<std::uint8_t> self(nx*ny*nz,0);self[at(7,2,2,nx,ny)]=1;map.set_self_mask(self);
  map.integrate_rays({{1.5f,2.5f,2.5f,7.5f,2.5f,2.5f,true}});
  map.rebuild_esdf();
  const auto occ=map.occupancy();const auto obs=map.observed();const auto sm=map.self_mask();
  for(int x=1;x<7;++x){EXPECT_EQ(occ[at(x,2,2,nx,ny)],0);EXPECT_EQ(obs[at(x,2,2,nx,ny)],1);}
  EXPECT_EQ(occ[at(7,2,2,nx,ny)],0);
  EXPECT_EQ(obs[at(7,2,2,nx,ny)],0);
  EXPECT_EQ(sm[at(7,2,2,nx,ny)],1);
  EXPECT_EQ(map.esdf_cm()[at(7,2,2,nx,ny)],255);
}

TEST(GpuCircularMap, FullLocalVolumeEsdfBenchmarkAndEmptyMapSaturatesFar){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  go_planner_perception::GpuCircularMap map(200,200,100,.05f);
  map.enable_profiling(true);
  const auto t0=std::chrono::steady_clock::now();map.rebuild_esdf();
  const auto elapsed=std::chrono::duration<float,std::milli>(std::chrono::steady_clock::now()-t0).count();
  const auto esdf=map.esdf_cm();ASSERT_EQ(esdf.size(),4000000u);
  EXPECT_EQ(esdf[esdf.size()/2],255);
  testing::Test::RecordProperty("esdf_200x200x100_ms",std::to_string(elapsed));
  const auto& profile=map.last_profile();
  testing::Test::RecordProperty("esdf_kernel_total_ms",std::to_string(profile.total_kernel_ms));
  testing::Test::RecordProperty("esdf_axis_x_ms",std::to_string(profile.x_axis_ms));
  testing::Test::RecordProperty("esdf_axis_y_ms",std::to_string(profile.y_axis_ms));
  testing::Test::RecordProperty("esdf_axis_z_ms",std::to_string(profile.z_axis_ms));
  testing::Test::RecordProperty("esdf_init_ms",std::to_string(profile.initialize_ms));
  testing::Test::RecordProperty("esdf_quantize_ms",std::to_string(profile.quantize_ms));
}

int main(int argc,char** argv){
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
```

---

## `src/go_planner_topology/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_topology)
find_package(catkin REQUIRED COMPONENTS go_planner_common)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS go_planner_common)
include_directories(include ${catkin_INCLUDE_DIRS})
if(CATKIN_ENABLE_TESTING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  catkin_add_gtest(test_projected_astar tests/test_projected_astar.cpp)
  target_compile_features(test_projected_astar PRIVATE cxx_std_17)
  target_link_libraries(test_projected_astar Threads::Threads)
endif()
```

---

## `src/go_planner_topology/include/go_planner_topology/deadend_escape_fsm.hpp`

```cpp
#pragma once
#include <cstdint>
namespace go_planner_topology {
enum class EscapeState:std::uint8_t{IDLE=0,FIND_BACKTRACK=1,BACKTRACK=2,COMPACT_TURN=3,REPLAN=4,FAILED=5};
class DeadendEscapeFsm {
 public:
  EscapeState trigger(bool route_failed,bool whole_body_blocked){
    if(state_==EscapeState::IDLE&&(route_failed||whole_body_blocked))state_=EscapeState::FIND_BACKTRACK;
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
```

---

## `src/go_planner_topology/include/go_planner_topology/projected_astar.hpp`

```cpp
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <limits>
#include <queue>
#include <vector>

namespace go_planner_topology {
struct Grid2p5D {
  int nx{0},ny{0};double resolution{0.05},origin_x{0},origin_y{0};
  std::vector<float> ground_z;
  std::vector<std::uint8_t> observed,occupied,stair,support_valid;
  // Optional explicit exclusions for measured terrain that failed the slope /
  // support tests. Absence of a support measurement alone is NOT an exclusion.
  std::vector<std::uint8_t> terrain_blocked;
  bool valid()const{const auto n=static_cast<std::size_t>(nx)*ny;
    return nx>0&&ny>0&&resolution>0&&ground_z.size()==n&&observed.size()==n&&
      occupied.size()==n&&stair.size()==n&&support_valid.size()==n&&
      (terrain_blocked.empty()||terrain_blocked.size()==n);}
  std::size_t index(int x,int y)const{return static_cast<std::size_t>(y)*nx+x;}
};
inline bool guide_cell_known(const Grid2p5D& g,std::size_t i){
  // support-only cells may guide the advisory 2.5D search, but are not
  // converted into observed-free voxels and cannot authorize MPPI execution.
  return g.observed[i]||g.support_valid[i];
}
struct GridPose { int x{0},y{0},yaw_bin{0}; };
struct AstarBudget {
  // Zero means unlimited, for deterministic small offline comparisons. Online
  // callers must supply a finite budget; TIMEOUT is not geometric NO_PATH.
  std::size_t max_expansions{0};
  double max_wall_time_ms{0.};
};
enum class AstarStatus { INVALID_INPUT, NO_PATH, SUCCESS, TIMEOUT };
inline const char* astar_status_name(AstarStatus value) {
  switch(value){case AstarStatus::INVALID_INPUT:return "invalid_input";
    case AstarStatus::NO_PATH:return "no_path";case AstarStatus::SUCCESS:return "success";
    case AstarStatus::TIMEOUT:return "timeout";}
  return "invalid_input";
}
struct AstarResult { bool success{false};double cost{0};std::vector<GridPose> path;
  std::size_t unknown_path_cells{0};
  bool timed_out{false};AstarStatus status{AstarStatus::INVALID_INPUT};
  std::size_t expanded_nodes{0},footprint_evaluations{0},footprint_cache_hits{0};
  double compute_ms{0.}; };

inline bool terrain_transition_clear(const Grid2p5D& g,int ax,int ay,int bx,int by,
    double max_step_m,double max_slope_rad) {
  const auto a=g.index(ax,ay),b=g.index(bx,by);
  if(!g.terrain_blocked.empty()&&(g.terrain_blocked[a]||g.terrain_blocked[b]))return false;
  // Unknown height is not a zero-height measurement. This is advisory search,
  // not a support certificate; unknown traversal receives risk cost below.
  if(!g.support_valid[a]||!g.support_valid[b])return true;
  if(!std::isfinite(g.ground_z[a])||!std::isfinite(g.ground_z[b]))return false;
  const double dz=std::fabs(g.ground_z[b]-g.ground_z[a]);
  const double run=std::hypot(bx-ax,by-ay)*g.resolution;
  return dz<=max_step_m&&(run<=1e-9||std::atan2(dz,run)<=max_slope_rad);
}

struct FootprintCheck { bool clear{true};bool unknown{false}; };
inline FootprintCheck inspect_footprint(const Grid2p5D& g,int x,int y,int yaw_bin,
    double radius,double offset,double max_step_m,double max_slope_rad) {
  FootprintCheck result;
  const double yaw=2.*M_PI*yaw_bin/16.;
  for(double along:{-offset,offset}){
    const double cx=x+along*std::cos(yaw)/g.resolution;
    const double cy=y+along*std::sin(yaw)/g.resolution;
    const int cr=static_cast<int>(std::ceil(radius/g.resolution));
    for(int dy=-cr;dy<=cr;++dy)for(int dx=-cr;dx<=cr;++dx){
      if(dx*dx+dy*dy>cr*cr)continue;
      const int ix=static_cast<int>(std::floor(cx))+dx,iy=static_cast<int>(std::floor(cy))+dy;
      if(ix<0||iy<0||ix>=g.nx||iy>=g.ny)return {false,false};
      const auto i=g.index(ix,iy);
      if(g.occupied[i]||(!g.terrain_blocked.empty()&&g.terrain_blocked[i]))return {false,false};
      result.unknown|=!g.observed[i];
      // Check measured terrain under the full footprint, not only its centre.
      // Stair labels are annotations, never permission to bypass hard limits.
      if(ix+1<g.nx&&!terrain_transition_clear(g,ix,iy,ix+1,iy,max_step_m,max_slope_rad))return {false,false};
      if(iy+1<g.ny&&!terrain_transition_clear(g,ix,iy,ix,iy+1,max_step_m,max_slope_rad))return {false,false};
    }
  }
  return result;
}

inline bool footprint_clear(const Grid2p5D& g,int x,int y,int yaw_bin,
                           double radius=.25,double offset=.18) {
  return inspect_footprint(g,x,y,yaw_bin,radius,offset,.18,.45).clear;
}

inline AstarResult projected_astar(const Grid2p5D& g,GridPose start,GridPose goal,
    double max_step_m=.18,double max_slope_rad=.45,double radius=.25,double offset=.18,
    double unknown_cost_multiplier=4.,AstarBudget budget={}) {
  const auto started=std::chrono::steady_clock::now();AstarResult result;
  const auto elapsed=[&](){return std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-started).count();};
  const auto finish=[&](){result.compute_ms=elapsed();return result;};
  const auto time_expired=[&](){return budget.max_wall_time_ms>0.&&elapsed()>=budget.max_wall_time_ms;};
  const auto timeout=[&](){result.timed_out=true;result.status=AstarStatus::TIMEOUT;return finish();};
  if(!g.valid()||start.x<0||start.y<0||start.x>=g.nx||start.y>=g.ny||
      goal.x<0||goal.y<0||goal.x>=g.nx||goal.y>=g.ny||
      !std::isfinite(unknown_cost_multiplier)||unknown_cost_multiplier<1.||
      !std::isfinite(budget.max_wall_time_ms)||budget.max_wall_time_ms<0.||
      max_step_m<0.||max_slope_rad<0.||radius<0.||offset<0.)return finish();
  result.status=AstarStatus::NO_PATH;
  const auto count=static_cast<std::size_t>(g.nx)*g.ny*16;
  const auto encode=[&](GridPose p){return (static_cast<std::size_t>(p.y)*g.nx+p.x)*16+(p.yaw_bin&15);};
  const auto decode=[&](std::size_t id){GridPose p;p.yaw_bin=id%16;id/=16;p.x=id%g.nx;p.y=id/g.nx;return p;};
  struct Q {double f,g;std::size_t id;bool operator<(const Q& o)const{return f>o.f;}};
  std::priority_queue<Q> open;std::vector<double> costs(count,std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parent(count,count);const auto sid=encode(start);
  std::vector<std::uint8_t> footprint_cache(count,0);
  const auto footprint=[&](GridPose p){const auto id=encode(p);auto& cached=footprint_cache[id];
    if(!cached){const auto check=inspect_footprint(g,p.x,p.y,p.yaw_bin,radius,offset,max_step_m,max_slope_rad);
      ++result.footprint_evaluations;cached=!check.clear?1:(check.unknown?3:2);}
    else ++result.footprint_cache_hits;
    return FootprintCheck{cached!=1,cached==3};};
  if(time_expired())return timeout();
  if(!footprint(start).clear)return finish();
  // Search reaches the goal XY with any feasible heading. If none can fit,
  // avoid exhausting every reachable heading state in the whole local map.
  bool goal_fits=false;
  for(int yaw=0;yaw<16;++yaw){if(time_expired())return timeout();
    if(footprint({goal.x,goal.y,yaw}).clear){goal_fits=true;break;}}
  if(!goal_fits)return finish();
  costs[sid]=0;open.push({0,0,sid});
  const int dxs[8]={1,1,0,-1,-1,-1,0,1},dys[8]={0,1,1,1,0,-1,-1,-1};
  std::size_t reached=count;
  while(!open.empty()){
    if(time_expired())return timeout();
    const auto top=open.top();open.pop();if(top.g!=costs[top.id])continue;
    const auto p=decode(top.id);if(p.x==goal.x&&p.y==goal.y){reached=top.id;break;}
    if(budget.max_expansions&&result.expanded_nodes>=budget.max_expansions)return timeout();
    ++result.expanded_nodes;
    auto relax=[&](GridPose q,double edge){const auto check=footprint(q);if(!check.clear)return;
      if(!terrain_transition_clear(g,p.x,p.y,q.x,q.y,max_step_m,max_slope_rad))return;
      const auto a=g.index(p.x,p.y),b=g.index(q.x,q.y);
      const double dz=g.support_valid[a]&&g.support_valid[b]?std::fabs(g.ground_z[b]-g.ground_z[a]):0.;
      const auto id=encode(q);const double next=top.g+edge*(check.unknown?unknown_cost_multiplier:1.)+dz;
      if(next<costs[id]){costs[id]=next;parent[id]=top.id;
        const double h=std::hypot(goal.x-q.x,goal.y-q.y)*g.resolution;
        open.push({next+h,next,id});}
    };
    for(int d=0;d<8;++d){GridPose q{p.x+dxs[d],p.y+dys[d],d*2};if(q.x<0||q.y<0||q.x>=g.nx||q.y>=g.ny)continue;
      // Unknown corners are costly advisory space, but occupied / excessive
      // terrain corners remain forbidden, including the complete footprint.
      if(d%2==1){const int sx=p.x+dxs[d],sy=p.y;const int tx=p.x,ty=p.y+dys[d];
        if(sx<0||tx<0||sy<0||ty<0||sx>=g.nx||tx>=g.nx||sy>=g.ny||ty>=g.ny)continue;
        if(!footprint({sx,sy,q.yaw_bin}).clear||!footprint({tx,ty,q.yaw_bin}).clear||
            !terrain_transition_clear(g,p.x,p.y,sx,sy,max_step_m,max_slope_rad)||
            !terrain_transition_clear(g,p.x,p.y,tx,ty,max_step_m,max_slope_rad)||
            !terrain_transition_clear(g,sx,sy,q.x,q.y,max_step_m,max_slope_rad)||
            !terrain_transition_clear(g,tx,ty,q.x,q.y,max_step_m,max_slope_rad))continue;}
      const double move=(d%2?1.41421356237:1.0)*g.resolution;relax(q,move);
    }
    // In-place yaw steps are available in open areas but still check swept footprint.
    for(int turn:{-1,1}){GridPose q{p.x,p.y,(p.yaw_bin+turn+16)%16};relax(q,0.04);}
  }
  if(reached==count)return finish();result.success=true;result.status=AstarStatus::SUCCESS;result.cost=costs[reached];
  for(auto id=reached;id!=count;id=parent[id]){result.path.push_back(decode(id));if(id==sid)break;}
  for(const auto p:result.path)if(footprint(p).unknown)++result.unknown_path_cells;
  std::reverse(result.path.begin(),result.path.end());return finish();
}
inline AstarResult projected_astar(const Grid2p5D& g,GridPose start,GridPose goal,AstarBudget budget) {
  return projected_astar(g,start,goal,.18,.45,.25,.18,4.,budget);
}
}  // namespace go_planner_topology
```

---

## `src/go_planner_topology/include/go_planner_topology/terrain_fsm.hpp`

```cpp
#pragma once
#include <cmath>
#include <cstdint>

namespace go_planner_topology {
enum class TerrainMode : std::uint8_t { FLAT=0, STAIR=1 };
class TerrainFsm {
 public:
  TerrainMode update(double stamp,double mean_slope_rad,bool continuous_stairs) {
    return update_hysteresis(stamp,mean_slope_rad,continuous_stairs);
  }
  TerrainMode mode()const{return mode_;}
 private:
  TerrainMode mode_{TerrainMode::FLAT};
  double enter_slope_{0.2094395102}; // 12 degrees
  double exit_slope_{0.1047197551};  // 6 degrees
  double enter_hold_{0.2},exit_hold_{0.4};
  struct OptionalTime { bool set{false}; double value{0}; };
  OptionalTime enter_time_,exit_time_;
  OptionalTime& enter_since_ref(){return enter_time_;}
  OptionalTime& exit_since_ref(){return exit_time_;}

  TerrainMode update_hysteresis(double stamp,double slope,bool stairs) {
    if(!std::isfinite(stamp)||!std::isfinite(slope))return mode_;
    if(mode_==TerrainMode::FLAT){
      if(stairs&&std::fabs(slope)>enter_slope_){
        auto& t=enter_since_ref();if(!t.set){t={true,stamp};}
        if(stamp-t.value>=enter_hold_)mode_=TerrainMode::STAIR;
      }else enter_since_ref().set=false;
    }else{
      if(!stairs&&std::fabs(slope)<exit_slope_){
        auto& t=exit_since_ref();if(!t.set){t={true,stamp};}
        if(stamp-t.value>=exit_hold_)mode_=TerrainMode::FLAT;
      }else exit_since_ref().set=false;
    }
    return mode_;
  }
};
}  // namespace go_planner_topology
```

---

## `src/go_planner_topology/tests/test_projected_astar.cpp`

```cpp
#include <gtest/gtest.h>
#include <algorithm>
#include "go_planner_topology/projected_astar.hpp"
#include "go_planner_topology/terrain_fsm.hpp"
#include "go_planner_topology/deadend_escape_fsm.hpp"

TEST(ProjectedAstar, RoutesAroundOccupiedWall) {
  go_planner_topology::Grid2p5D g;g.nx=24;g.ny=20;g.resolution=.1;
  const auto n=g.nx*g.ny;g.ground_z.assign(n,0);g.observed.assign(n,1);g.occupied.assign(n,0);g.stair.assign(n,0);g.support_valid.assign(n,0);
  // The opening must exceed the dual-circle footprint diameter, not just one cell.
  for(int y=0;y<g.ny;++y)if(y<13||y>17){const auto i=g.index(12,y);g.occupied[i]=1;}
  g.observed[g.index(8,8)]=0;
  // Start/goal remain in a broad, fully observed band; obstacle wall has one gap.
  auto result=go_planner_topology::projected_astar(g,{4,4,0},{19,4,0},.18,.45,.05,.0);
  ASSERT_TRUE(result.success);ASSERT_FALSE(result.path.empty());
  EXPECT_TRUE(std::any_of(result.path.begin(),result.path.end(),[](auto p){return p.y>=14;}));
}

namespace {
go_planner_topology::Grid2p5D grid(int nx=20,int ny=12,double resolution=.1){
  go_planner_topology::Grid2p5D g;g.nx=nx;g.ny=ny;g.resolution=resolution;
  const auto n=static_cast<std::size_t>(nx)*ny;
  g.ground_z.assign(n,0.f);g.observed.assign(n,1);g.occupied.assign(n,0);
  g.stair.assign(n,0);g.support_valid.assign(n,1);return g;
}
}

TEST(ProjectedAstar, UnknownAdvisoryRoutePaysFourfoldCostWithoutChangingEvidence){
  auto g=grid();std::fill(g.observed.begin(),g.observed.end(),0);
  std::fill(g.support_valid.begin(),g.support_valid.end(),0);
  const auto before=g;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{12,5,0},.18,.45,0.,0.);
  ASSERT_TRUE(result.success);EXPECT_NEAR(result.cost,4.,1e-6);
  EXPECT_EQ(result.unknown_path_cells,result.path.size());
  EXPECT_EQ(g.observed,before.observed);EXPECT_EQ(g.support_valid,before.support_valid);
  EXPECT_EQ(g.occupied,before.occupied);EXPECT_EQ(g.ground_z,before.ground_z);
}

TEST(ProjectedAstar, PrefersObservedDetourOverShortUnknownCorridor){
  auto g=grid();
  for(int x=5;x<=12;++x)g.observed[g.index(x,5)]=0;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.);
  ASSERT_TRUE(result.success);EXPECT_EQ(result.unknown_path_cells,0u);
  EXPECT_TRUE(std::any_of(result.path.begin(),result.path.end(),[](auto p){return p.y!=5;}));
}

TEST(ProjectedAstar, OccupiedBarrierRemainsHardRejectedInUnknownSpace){
  auto g=grid();std::fill(g.observed.begin(),g.observed.end(),0);
  for(int y=0;y<g.ny;++y)g.occupied[g.index(9,y)]=1;
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, UnknownCannotCutAnOccupiedDiagonalCorner){
  auto g=grid(3,3);std::fill(g.observed.begin(),g.observed.end(),0);
  g.occupied[g.index(1,0)]=1;g.occupied[g.index(0,1)]=1;
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{0,0,0},{2,2,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, ExcessiveMeasuredSlopeCannotBeBypassedWithStairFlag){
  auto g=grid();
  for(int y=0;y<g.ny;++y)for(int x=9;x<g.nx;++x){
    g.ground_z[g.index(x,y)]=.08f;g.stair[g.index(x,y)]=1;
  }
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, ExcessiveMeasuredStepCannotBeBypassedWithStairFlag){
  auto g=grid(20,12,1.);
  for(int y=0;y<g.ny;++y)for(int x=9;x<g.nx;++x){
    g.ground_z[g.index(x,y)]=.21f;g.stair[g.index(x,y)]=1;
  }
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, ExplicitInvalidTerrainIsNotReinterpretedAsUnknown){
  auto g=grid();g.terrain_blocked.assign(g.nx*g.ny,0);
  for(int y=0;y<g.ny;++y){const auto i=g.index(9,y);g.support_valid[i]=0;g.terrain_blocked[i]=1;}
  EXPECT_FALSE(go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.).success);
}

TEST(ProjectedAstar, MissingHeightsDoNotCreateFictitiousCliffs){
  auto g=grid();
  for(int y=0;y<g.ny;++y){const auto i=g.index(9,y);g.support_valid[i]=0;
    g.observed[i]=0;g.ground_z[i]=std::numeric_limits<float>::quiet_NaN();}
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.);
  ASSERT_TRUE(result.success);EXPECT_GT(result.unknown_path_cells,0u);
}

TEST(ProjectedAstar, FullFootprintCannotOverlapOccupiedOrBlockedTerrain){
  auto g=grid();g.occupied[g.index(6,5)]=1;
  EXPECT_FALSE(go_planner_topology::footprint_clear(g,5,5,0,.1,0.));
  g.occupied[g.index(6,5)]=0;g.terrain_blocked.assign(g.nx*g.ny,0);
  g.terrain_blocked[g.index(6,5)]=1;
  EXPECT_FALSE(go_planner_topology::footprint_clear(g,5,5,0,.1,0.));
}

TEST(ProjectedAstar, UnreachableGoalExpansionBudgetReturnsTimeoutNotPartialPath){
  auto g=grid(40,30);for(int y=0;y<g.ny;++y)g.occupied[g.index(20,y)]=1;
  const auto result=go_planner_topology::projected_astar(g,{5,15,0},{32,15,0},.18,.45,0.,0.,4.,{12,0.});
  EXPECT_FALSE(result.success);EXPECT_TRUE(result.timed_out);EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::TIMEOUT);
  EXPECT_EQ(result.expanded_nodes,12u);EXPECT_GT(result.footprint_cache_hits,0u);
  EXPECT_GT(result.compute_ms,0.);
}

TEST(ProjectedAstar, UnreachableGoalWallClockBudgetIsExplicit){
  auto g=grid(200,200);for(int y=0;y<g.ny;++y)g.occupied[g.index(100,y)]=1;
  // A tiny but positive budget deterministically expires during allocation /
  // setup and must never leak an uncertified partial path.
  const auto result=go_planner_topology::projected_astar(g,{25,100,0},{175,100,0},
      go_planner_topology::AstarBudget{0,.000001});
  EXPECT_FALSE(result.success);EXPECT_TRUE(result.timed_out);EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::TIMEOUT);
}

TEST(ProjectedAstar, BlockedGoalReportsNoPathWithoutExhaustiveSearch){
  auto g=grid();g.occupied[g.index(16,5)]=1;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{16,5,0},.18,.45,0.,0.,4.,{2,20.});
  EXPECT_FALSE(result.success);EXPECT_FALSE(result.timed_out);EXPECT_TRUE(result.path.empty());
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::NO_PATH);
  EXPECT_EQ(result.expanded_nodes,0u);
}

TEST(ProjectedAstar, BoundedSuccessfulSearchRetainsEvidenceAndMemoization){
  auto g=grid();const auto before=g;
  const auto result=go_planner_topology::projected_astar(g,{2,5,0},{10,5,0},.18,.45,0.,0.,4.,{100,1000.});
  ASSERT_TRUE(result.success);EXPECT_FALSE(result.timed_out);
  EXPECT_EQ(result.status,go_planner_topology::AstarStatus::SUCCESS);
  EXPECT_GT(result.footprint_cache_hits,0u);
  EXPECT_LE(result.footprint_evaluations,static_cast<std::size_t>(g.nx)*g.ny*16);
  EXPECT_EQ(g.observed,before.observed);EXPECT_EQ(g.occupied,before.occupied);
}

TEST(ProjectedAstar, SupportOnlyRegionMayGuideButDoesNotBecomeObservedFree){
  go_planner_topology::Grid2p5D g;g.nx=32;g.ny=24;g.resolution=.1;
  const auto n=static_cast<std::size_t>(g.nx)*g.ny;g.ground_z.assign(n,0.f);
  g.observed.assign(n,0);g.occupied.assign(n,0);g.stair.assign(n,0);g.support_valid.assign(n,1);
  const auto result=go_planner_topology::projected_astar(g,{4,10,0},{25,10,0},.18,.45,.05,0.);
  EXPECT_TRUE(result.success);
  EXPECT_TRUE(std::all_of(g.observed.begin(),g.observed.end(),[](std::uint8_t value){return value==0;}));
}

TEST(TerrainFsm, UsesEntryAndExitHysteresis) {
  go_planner_topology::TerrainFsm f;
  using M=go_planner_topology::TerrainMode;
  EXPECT_EQ(f.update(0.,.25,true),M::FLAT);
  EXPECT_EQ(f.update(.21,.25,true),M::STAIR);
  EXPECT_EQ(f.update(.3,.05,false),M::STAIR);
  EXPECT_EQ(f.update(.71,.05,false),M::FLAT);
}

int main(int argc,char** argv){
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}

TEST(DeadendEscape, RequiresVerifiedBacktrackAndCompactPosture) {
  go_planner_topology::DeadendEscapeFsm f;
  using S=go_planner_topology::EscapeState;
  EXPECT_EQ(f.trigger(false,true),S::FIND_BACKTRACK);
  EXPECT_EQ(f.direction_found(true),S::BACKTRACK);
  EXPECT_EQ(f.backtrack_done(true),S::COMPACT_TURN);
  EXPECT_EQ(f.posture_compact(true),S::REPLAN);
  EXPECT_EQ(f.reset(),S::IDLE);
}
```

---

## `src/go_planner_mppi/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_mppi)
find_package(catkin REQUIRED COMPONENTS go_planner_common go_planner_perception)
find_package(CUDA 11.8 REQUIRED)
catkin_package(INCLUDE_DIRS include LIBRARIES go_planner_mppi
  CATKIN_DEPENDS go_planner_common go_planner_perception)
include_directories(include ${catkin_INCLUDE_DIRS} ${CUDA_INCLUDE_DIRS})
set(CUDA_NVCC_FLAGS ${CUDA_NVCC_FLAGS} -O3 --use_fast_math -std=c++17
  -gencode=arch=compute_87,code=sm_87 -gencode=arch=compute_89,code=sm_89)
cuda_add_library(go_planner_mppi src/spline_dial_mppi.cu)
set_target_properties(go_planner_mppi PROPERTIES CUDA_SEPARABLE_COMPILATION ON)
target_link_libraries(go_planner_mppi ${catkin_LIBRARIES} ${CUDA_LIBRARIES})
if(CATKIN_ENABLE_TESTING)
  find_package(GTest REQUIRED)
  find_package(Threads REQUIRED)
  catkin_add_gtest(test_mppi tests/test_mppi.cpp)
  target_compile_features(test_mppi PRIVATE cxx_std_17)
  target_compile_definitions(test_mppi PRIVATE
    GO_PLANNER_TEST_PAYLOADS="${CMAKE_CURRENT_SOURCE_DIR}/../third_party/go_local_description/config/payloads.yaml")
  target_link_libraries(test_mppi go_planner_mppi ${catkin_LIBRARIES}
    ${CUDA_LIBRARIES} Threads::Threads)
endif()
```

---

## `src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh`

```cuda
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
  float temperature{8.f};
  float noise_decay{0.65f};
  float control_noise[9]{0.18f,0.12f,0.35f,0.20f,0.20f,0.20f,0.18f,0.18f,0.18f};
  float max_vx{0.35f},max_vy{0.15f},max_wz{0.8f};
  // support_z is the contact/support surface, not the base_link origin.
  float base_height_m{0.32f};
  float min_clearance{0.03f};
  // Unknown remains unknown in the map. Its normalized trajectory exposure is
  // a planning cost, never a free-space or collision-clearance certificate.
  float w_unknown{4.f};
  float unknown_fraction_speed_limit{0.10f};
  float unknown_max_speed_m_s{0.25f};
  float goal_position_weight{8.f},goal_yaw_weight{1.5f};
  float arm_goal_weight{0.8f},smoothness_weight{0.15f};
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
  std::uint32_t first_failure_sample{0},first_failure_step{0};
  std::int32_t first_failure_geometry{-1};
  std::uint8_t first_failure_reason{0}; // 1=unknown, 2=no_support, 3=below_clearance, 4=other
  // The initial zero-noise nominal is the direct-progress comparator. Preserve
  // its result even when a later valid hovering/exploration sample is selected.
  bool nominal_valid{false};
  std::uint32_t nominal_first_failure_step{0};
  std::int32_t nominal_first_failure_geometry{-1};
  std::uint8_t nominal_first_failure_reason{0};
  // Control columns: body vx, body vy, yaw rate, then six arm joint rates.
  std::vector<std::array<float,kControlDim>> controls;
  std::vector<go_planner_common::WholeBodyState> states;
};

class SplineDialMppi {
 public:
  Candidate solve(const go_planner_common::WholeBodyState& start,
      const Goal& goal,const GridSnapshot& snapshot,
      const std::vector<go_planner_common::PayloadSurfacePoint>& payload,
      const std::vector<DynamicEllipse>& obstacles,
      const Limits& limits=Limits{},const Parameters& params=Parameters{},
      const PayloadMount& payload_mount=PayloadMount{}) const;
};
}  // namespace go_planner_mppi
```

---

## `src/go_planner_mppi/src/spline_dial_mppi.cu`

```cuda
#include "go_planner_mppi/spline_dial_mppi.cuh"
#include "go_planner_common/robot_kinematics.cuh"
#include <cuda_runtime.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>

namespace go_planner_mppi {
namespace {
using go_planner_common::Transform3d;
constexpr int kNoiseSize=kSplineKnots*kControlDim;
constexpr int kMaxDynamicObstacles=64;
struct DevicePoint {float x,y,z,r;};
struct DeviceEllipse {float x,y,z,vx,vy,rx,ry,hz;};
struct DeviceMap {
  const std::uint8_t* observed;const std::uint8_t* esdf;const std::uint8_t* self_mask;
  const std::uint8_t* support_valid;const std::uint8_t* stair;
  const float* support_z;const float* support_roll;const float* support_pitch;
  int nx,ny,nz;float resolution,ox,oy,oz;
};
struct DeviceState {float x,y,yaw,z,roll,pitch,q[6];};
struct DeviceGoal {float x,y,z,yaw,q[6];};
struct DeviceTransform {float r[9],t[3];};
struct DeviceKinematics {DeviceTransform origins[6];};
struct DeviceLimits {float lower[6],upper[6],velocity[6];};
struct DeviceWeights {float noise[9],dt,temp,max_vx,max_vy,max_wz,min_clearance;
  float base_height,w_unknown,unknown_fraction_limit,unknown_max_speed;
  float goal_pos,goal_yaw,arm_goal,smoothness;std::uint32_t seed;};
void check(cudaError_t e,const char* where){if(e!=cudaSuccess)
  throw std::runtime_error(std::string(where)+": "+cudaGetErrorString(e));}
template<class T> T* allocate(std::size_t n){T* p=nullptr;check(cudaMalloc(reinterpret_cast<void**>(&p),n*sizeof(T)),"cudaMalloc");return p;}
template<class T> void ensure_capacity(T*& pointer,std::size_t& capacity,std::size_t needed){
  if(capacity>=needed)return;
  if(pointer)check(cudaFree(pointer),"free undersized persistent buffer");
  pointer=allocate<T>(needed);capacity=needed;
}
std::size_t cells(const GridSnapshot& m){return static_cast<std::size_t>(m.nx)*m.ny*m.nz;}

struct DeviceBest;
struct DeviceFailureDiagnostics;
struct PersistentWorkspace {
  std::mutex mutex;
  DevicePoint *payload{nullptr};DeviceEllipse *ellipses{nullptr};DeviceBest *best{nullptr};
  DeviceFailureDiagnostics *diagnostics{nullptr};
  std::uint32_t *first_failure{nullptr};
  std::uint8_t *observed{nullptr},*esdf{nullptr},*self_mask{nullptr},*valid{nullptr},*speed_limited{nullptr};
  std::uint8_t *support_valid{nullptr},*stair{nullptr};
  float *noise{nullptr},*costs{nullptr},*clearance{nullptr},*nominal{nullptr},*unknown_fraction{nullptr};
  float *support_z{nullptr},*support_roll{nullptr},*support_pitch{nullptr};
  std::size_t payload_capacity{0},ellipse_capacity{0},sample_capacity{0};
  std::size_t cell_capacity{0},xy_capacity{0},noise_capacity{0};
  cudaEvent_t events[32]{};bool events_ready{false};
  ~PersistentWorkspace(){
    if(events_ready)for(auto event:events)cudaEventDestroy(event);
    cudaFree(payload);cudaFree(ellipses);cudaFree(best);cudaFree(diagnostics);cudaFree(first_failure);
    cudaFree(observed);cudaFree(esdf);cudaFree(self_mask);cudaFree(valid);cudaFree(speed_limited);cudaFree(unknown_fraction);
    cudaFree(support_valid);cudaFree(stair);cudaFree(noise);cudaFree(costs);cudaFree(clearance);
    cudaFree(nominal);cudaFree(support_z);cudaFree(support_roll);cudaFree(support_pitch);
  }
  void ensure_events(){if(events_ready)return;for(auto& event:events)
    check(cudaEventCreate(&event),"create persistent MPPI event");events_ready=true;}
};
PersistentWorkspace& workspace(){static PersistentWorkspace instance;return instance;}

__device__ std::uint32_t mix(std::uint32_t x){x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;x^=x>>16;return x;}
__device__ float uniform01(std::uint32_t x){return (mix(x)+1.f)/4294967297.f;}
__device__ float normal_sample(std::uint32_t seed){
  const float a=fmaxf(uniform01(seed),1.e-7f),b=uniform01(seed^0x9e3779b9u);
  return sqrtf(-2.f*logf(a))*cosf(6.28318530718f*b);
}
__device__ float wrap_angle(float a){while(a>3.14159265f)a-=6.2831853f;while(a< -3.14159265f)a+=6.2831853f;return a;}
__device__ float clampf(float v,float lo,float hi){return fminf(hi,fmaxf(lo,v));}
__device__ float spline_value(const float* nominal,const float* noise,int rollout,
    int step,int dim,int horizon,const DeviceWeights& w){
  const float u=(static_cast<float>(step)*(kSplineKnots-1))/(horizon-1);
  const int i=min(kSplineKnots-2,static_cast<int>(u));const float t=u-i,t2=t*t,t3=t2*t;
  const int i0=max(0,i-1),i1=i,i2=i+1,i3=min(kSplineKnots-1,i+2);
  const auto value=[&](int k){const int ni=rollout*kNoiseSize+k*kControlDim+dim;
    return nominal[k*kControlDim+dim]+noise[ni]*w.noise[dim];};
  const float p0=value(i0),p1=value(i1),p2=value(i2),p3=value(i3);
  return .5f*((2.f*p1)+(-p0+p2)*t+(2.f*p0-5.f*p1+4.f*p2-p3)*t2+
    (-p0+3.f*p1-3.f*p2+p3)*t3);
}

__device__ float lookup_clearance(const DeviceMap& map,float x,float y,float z,float radius,bool& known){
  const int ix=static_cast<int>(floorf((x-map.ox)/map.resolution));
  const int iy=static_cast<int>(floorf((y-map.oy)/map.resolution));
  const int iz=static_cast<int>(floorf((z-map.oz)/map.resolution));
  if(ix<0||iy<0||iz<0||ix>=map.nx||iy>=map.ny||iz>=map.nz){known=false;return -1.f;}
  const std::size_t id=(static_cast<std::size_t>(iz)*map.ny+iy)*map.nx+ix;
  // Self occupancy is not made free or observed. It is only a local semantic
  // exception for the exact modeled robot volume. Other in-window unknown
  // cells receive a separate risk cost; occupied-distance checks still apply.
  known=map.observed[id]!=0||(map.self_mask&&map.self_mask[id]!=0);
  return static_cast<float>(map.esdf[id])*.01f-radius;
}
__device__ bool query_support(const DeviceMap& map,float x,float y,float& z,float& roll,float& pitch,bool& stair){
  if(!map.support_valid)return true;
  const int ix=static_cast<int>(floorf((x-map.ox)/map.resolution));
  const int iy=static_cast<int>(floorf((y-map.oy)/map.resolution));
  if(ix<0||iy<0||ix>=map.nx||iy>=map.ny)return false;
  const auto id=static_cast<std::size_t>(iy)*map.nx+ix;
  if(!map.support_valid[id])return false;
  z=map.support_z[id];roll=map.support_roll[id];pitch=map.support_pitch[id];stair=map.stair[id]!=0;
  return isfinite(z)&&isfinite(roll)&&isfinite(pitch);
}
DeviceTransform to_device_transform(const Transform3d& source){
  DeviceTransform out{};
  for(int r=0;r<3;++r){for(int c=0;c<3;++c)out.r[r*3+c]=static_cast<float>(source.v[r*4+c]);
    out.t[r]=static_cast<float>(source.v[r*4+3]);}
  return out;
}
__device__ DeviceTransform multiply_device(const DeviceTransform& a,const DeviceTransform& b){
  DeviceTransform c{};
  for(int r=0;r<3;++r)for(int k=0;k<3;++k)for(int col=0;col<3;++col)
    c.r[r*3+col]+=a.r[r*3+k]*b.r[k*3+col];
  for(int r=0;r<3;++r)c.t[r]=a.t[r]+a.r[r*3]*b.t[0]+a.r[r*3+1]*b.t[1]+a.r[r*3+2]*b.t[2];
  return c;
}
__device__ DeviceTransform base_transform(const DeviceState& state,float base_height){
  float sr,cr,sp,cp,sy,cy;sincosf(state.roll,&sr,&cr);sincosf(state.pitch,&sp,&cp);sincosf(state.yaw,&sy,&cy);
  DeviceTransform t{};
  t.r[0]=cy*cp;t.r[1]=cy*sp*sr-sy*cr;t.r[2]=cy*sp*cr+sy*sr;
  t.r[3]=sy*cp;t.r[4]=sy*sp*sr+cy*cr;t.r[5]=sy*sp*cr-cy*sr;
  t.r[6]=-sp;t.r[7]=cp*sr;t.r[8]=cp*cr;
  t.t[0]=state.x;t.t[1]=state.y;t.t[2]=state.z+base_height;
  return t;
}
__device__ void piper_fk_float(const DeviceState& state,const DeviceKinematics& model,
    DeviceTransform links[7]){
  links[0]={};links[0].r[0]=links[0].r[4]=links[0].r[8]=1.f;
  links[0].t[0]=.1934f;links[0].t[2]=.1038339833f;
  for(int i=0;i<6;++i){
    DeviceTransform t=multiply_device(links[i],model.origins[i]);
    float s,c;sincosf(state.q[i],&s,&c);
    DeviceTransform rz{};rz.r[0]=c;rz.r[1]=-s;rz.r[3]=s;rz.r[4]=c;rz.r[8]=1.f;
    links[i+1]=multiply_device(t,rz);
  }
}
__device__ void transform_point(const DeviceTransform& t,float x,float y,float z,
    float& ox,float& oy,float& oz){
  ox=t.r[0]*x+t.r[1]*y+t.r[2]*z+t.t[0];
  oy=t.r[3]*x+t.r[4]*y+t.r[5]*z+t.t[1];
  oz=t.r[6]*x+t.r[7]*y+t.r[8]*z+t.t[2];
}
__device__ void write_state_geometry(const DeviceState& state,const DeviceWeights& weights,
    const DeviceKinematics& model,const DeviceTransform& payload_mount,
    const DevicePoint* payload,int payload_count,float* geometry){
  const auto base_tf=base_transform(state,weights.base_height);
  int index=0;float bx,by,bz;
  for(int base_sample=0;base_sample<3;++base_sample){
    const float along=(base_sample-1)*.22f;transform_point(base_tf,along,0.f,0.f,bx,by,bz);
    geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=.26f;++index;}
  DeviceTransform links[7];piper_fk_float(state,model,links);
  const float link_radius[7]={.095f,.060f,.060f,.055f,.050f,.045f,.040f};
  DeviceTransform tool_world{};
  for(int i=0;i<7;++i){const auto world=multiply_device(base_tf,links[i]);
    if(i==6)tool_world=world;
    transform_point(world,0.f,0.f,0.f,bx,by,bz);
    geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=link_radius[i];++index;}
  const auto payload_tf=multiply_device(tool_world,payload_mount);
  for(int i=0;i<payload_count;++i){transform_point(payload_tf,payload[i].x,payload[i].y,payload[i].z,bx,by,bz);
    geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=payload[i].r;++index;}
}
__device__ float check_sphere(const DeviceMap& map,float x,float y,float z,float radius,
    const DeviceEllipse* ellipses,int ellipse_count,float time,float required_clearance,
    bool& unknown,bool& safe,std::uint8_t& failure){
  bool known=false;float clearance=lookup_clearance(map,x,y,z,radius,known);
  unknown=!known;
  // Leaving the supplied world snapshot is not an in-window unknown risk.
  // No ESDF evidence exists there, so the candidate cannot be evaluated.
  if(x<map.ox||y<map.oy||z<map.oz||x>=map.ox+map.nx*map.resolution||
      y>=map.oy+map.ny*map.resolution||z>=map.oz+map.nz*map.resolution){safe=false;failure=4;}
  else if(clearance<required_clearance){safe=false;failure=3;}
  for(int i=0;i<ellipse_count;++i){const auto& e=ellipses[i];
    const float rx=fmaxf(e.rx,1.e-3f),ry=fmaxf(e.ry,1.e-3f),rz=fmaxf(e.hz,1.e-3f);
    const float dx=(x-(e.x+e.vx*time))/rx;
    const float dy=(y-(e.y+e.vy*time))/ry;
    const float dz=(z-e.z)/rz;
    const float norm=sqrtf(dx*dx+dy*dy+dz*dz);
    // A conservative distance bound, exact for a spherical obstacle. The
    // prior inflated-ellipse overlap test both omitted the 3 cm margin and
    // reported only static-map clearance in Candidate.predicted_clearance.
    const float axis=norm>=1.f?fminf(rx,fminf(ry,rz)):fmaxf(rx,fmaxf(ry,rz));
    const float dynamic_clearance=axis*(norm-1.f)-radius;
    clearance=fminf(clearance,dynamic_clearance);
    if(dynamic_clearance<required_clearance){safe=false;if(!failure)failure=3;}
  }
  return clearance;
}

__global__ void generate_noise_kernel(float* noise,int count,std::uint32_t seed){
  const int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=count)return;
  const int sample=i/kNoiseSize,k=i%kNoiseSize;
  // Always compare exploration against the current nominal, including its
  // zero-joint-rate hold. Without this sample every selected trajectory is
  // forced to carry random arm noise even on an unconstrained straight path.
  // The remaining K-1 samples still explore all nine control dimensions.
  noise[i]=sample==0?0.f:normal_sample(seed^(sample*0x9e3779b9u)^(k*0x85ebca6bu));
}

struct DeviceBest {
  float cost,clearance,unknown_fraction;
  std::uint32_t valid,speed_limited;
  float controls[kHorizonSteps*kControlDim];
};
struct DeviceFailureDiagnostics {
  std::uint32_t unknown, no_support, below_clearance, other;
  std::uint32_t best_sample, best_code;
  std::uint32_t nominal_valid,nominal_first_code;
  float best_cost;
};

// One block owns one candidate. Thread 0 integrates the complete 9D rollout
// and writes all per-step FK geometry to shared memory. Threads then check
// space-time samples independently and reduce once, avoiding per-step barriers.
__global__ void rollout_kernel(const float* nominal,const float* noise,const DeviceMap map,
  const DevicePoint* payload,int payload_count,const DeviceEllipse* ellipses,int ellipse_count,
  const DeviceState start,const DeviceGoal goal,const DeviceTransform payload_mount,
  const DeviceKinematics model,const DeviceLimits limits,
  const DeviceWeights weights,int samples,int horizon,float* costs,float* minimum_clearance,
  std::uint8_t* valid,std::uint32_t* first_failure,float* unknown_fraction,
  std::uint8_t* speed_limited,bool limit_unknown_speed){
  const int sample=blockIdx.x;if(sample>=samples)return;
  // Only high-risk samples need this second integration. All points and all
  // dynamic-obstacle times are checked again after changing their controls.
  if(limit_unknown_speed&&unknown_fraction[sample]<weights.unknown_fraction_limit)return;
  constexpr int kWarps=128/32;
  const int geometry_count=10+payload_count;
  extern __shared__ float sphere_data[];
  __shared__ DeviceState state;
  __shared__ float path_total,warp_min[kWarps],warp_penalty[kWarps];
  __shared__ int path_bad,warp_bad[kWarps],warp_unknown[kWarps];
  if(threadIdx.x==0){
    state=start;path_total=0.f;path_bad=0;first_failure[sample]=0xffffffffu;
    speed_limited[sample]=limit_unknown_speed?1:0;
    // State zero is the measured start. It is checked even if the first
    // control would move out of an initially occupied voxel.
    write_state_geometry(state,weights,model,payload_mount,payload,payload_count,sphere_data);
    float previous[9]={0.f};
    for(int step=0;step<horizon;++step){
      const float previous_x=state.x,previous_y=state.y,previous_z=state.z;
      float u[9];for(int d=0;d<9;++d)u[d]=spline_value(nominal,noise,sample,step,d,horizon,weights);
      u[0]=clampf(u[0],-.20f,weights.max_vx);u[1]=clampf(u[1],-weights.max_vy,weights.max_vy);
      u[2]=clampf(u[2],-weights.max_wz,weights.max_wz);
      if(limit_unknown_speed){const float speed=hypotf(u[0],u[1]);
        if(speed>weights.unknown_max_speed){const float scale=weights.unknown_max_speed/speed;u[0]*=scale;u[1]*=scale;}}
      for(int j=0;j<6;++j){u[3+j]=clampf(u[3+j],-limits.velocity[j],limits.velocity[j]);
        const float next=state.q[j]+u[3+j]*weights.dt;
        if(next<limits.lower[j]||next>limits.upper[j]){path_total+=100.f+25.f*fabsf(next-clampf(next,limits.lower[j],limits.upper[j]));path_bad=1;
          atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+4));}
        state.q[j]=clampf(next,limits.lower[j],limits.upper[j]);}
      const float c=cosf(state.yaw),s=sinf(state.yaw);
      state.x+=(c*u[0]-s*u[1])*weights.dt;state.y+=(s*u[0]+c*u[1])*weights.dt;
      state.yaw=wrap_angle(state.yaw+u[2]*weights.dt);
      float support_z=state.z,support_roll=state.roll,support_pitch=state.pitch;bool stair=false;
      if(!query_support(map,state.x,state.y,support_z,support_roll,support_pitch,stair)){
        path_total+=500.f;path_bad=1;
        atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+2));
      }else if(map.support_valid){
        const int previous_ix=static_cast<int>(floorf((previous_x-map.ox)/map.resolution));
        const int previous_iy=static_cast<int>(floorf((previous_y-map.oy)/map.resolution));
        const int current_ix=static_cast<int>(floorf((state.x-map.ox)/map.resolution));
        const int current_iy=static_cast<int>(floorf((state.y-map.oy)/map.resolution));
        const float cell_run=hypotf(static_cast<float>(current_ix-previous_ix),
            static_cast<float>(current_iy-previous_iy))*map.resolution;
        float previous_support_z=previous_z;
        if(previous_ix>=0&&previous_iy>=0&&previous_ix<map.nx&&previous_iy<map.ny){
          const auto previous_id=static_cast<std::size_t>(previous_iy)*map.nx+previous_ix;
          if(map.support_valid[previous_id])previous_support_z=map.support_z[previous_id];
        }
        const float terrain_rise=fabsf(support_z-previous_support_z);
        // Contact-map heights are cell samples. Dividing their discontinuity
        // by a partial-cell, speed-dependent rollout step falsely rejects
        // gentle terrain at low speed (1 cm/5 cm at .15 m/s became 0.69 rad).
        const float edge_slope=cell_run>1.e-6f?atan2f(terrain_rise,cell_run):0.f;
        const float normal_slope=acosf(clampf(cosf(support_roll)*cosf(support_pitch),-1.f,1.f));
        if(fabsf(support_z-previous_z)>.18f||terrain_rise>.18f||
            edge_slope>.45f||normal_slope>.45f){path_total+=250.f;path_bad=1;
          atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+2));}
        state.z=support_z;state.roll=support_roll;state.pitch=support_pitch;
      }
      for(int d=0;d<9;++d){path_total+=weights.smoothness*(u[d]-previous[d])*(u[d]-previous[d]);previous[d]=u[d];}

      float* step_geometry=sphere_data+static_cast<std::size_t>(step+1)*geometry_count*4;
      write_state_geometry(state,weights,model,payload_mount,payload,payload_count,step_geometry);
      const float remaining=hypotf(goal.x-state.x,goal.y-state.y);
      path_total+=weights.goal_pos*remaining*remaining*weights.dt;
      path_total+=.02f*(u[0]*u[0]+u[1]*u[1]+u[2]*u[2]);
    }
  }
  __syncthreads();
  float local_min=10.f,local_penalty=0.f;int local_bad=0,local_unknown=0;
  for(int step=0;step<=horizon;++step){
    const float* step_geometry=sphere_data+static_cast<std::size_t>(step)*geometry_count*4;
    for(int i=threadIdx.x;i<geometry_count;i+=blockDim.x){
      bool sphere_safe=true,unknown=false;std::uint8_t failure=0;const auto* p=step_geometry+i*4;
      const float clearance=check_sphere(map,p[0],p[1],p[2],p[3],ellipses,ellipse_count,
          step*weights.dt,weights.min_clearance,unknown,sphere_safe,failure);
      if(unknown)++local_unknown;
      local_min=fminf(local_min,clearance);
      if(clearance<weights.min_clearance)local_penalty+=80.f+300.f*(weights.min_clearance-clearance);
      if(!sphere_safe)++local_bad;
      if(failure)atomicMin(first_failure+sample,
          static_cast<std::uint32_t>((step*(geometry_count+1)+(i+1))*16+failure));
    }
  }
  const int lane=threadIdx.x&31,warp=threadIdx.x>>5;
  for(int offset=16;offset>0;offset>>=1){
    local_min=fminf(local_min,__shfl_down_sync(0xffffffff,local_min,offset));
    local_penalty+=__shfl_down_sync(0xffffffff,local_penalty,offset);
    local_bad+=__shfl_down_sync(0xffffffff,local_bad,offset);
    local_unknown+=__shfl_down_sync(0xffffffff,local_unknown,offset);
  }
  if(lane==0){warp_min[warp]=local_min;warp_penalty[warp]=local_penalty;warp_bad[warp]=local_bad;warp_unknown[warp]=local_unknown;}
  __syncthreads();
  if(warp==0){
    float m=lane<kWarps?warp_min[lane]:10.f;
    float p=lane<kWarps?warp_penalty[lane]:0.f;
    int b=lane<kWarps?warp_bad[lane]:0;
    int unknown=lane<kWarps?warp_unknown[lane]:0;
    for(int offset=16;offset>0;offset>>=1){
      m=fminf(m,__shfl_down_sync(0xffffffff,m,offset));
      p+=__shfl_down_sync(0xffffffff,p,offset);b+=__shfl_down_sync(0xffffffff,b,offset);
      unknown+=__shfl_down_sync(0xffffffff,unknown,offset);
    }
    if(lane==0){
      const float dx=goal.x-state.x,dy=goal.y-state.y,dyaw=wrap_angle(goal.yaw-state.yaw);
      const float dz=goal.z-state.z;float total=path_total+p;
      unknown_fraction[sample]=static_cast<float>(unknown)/((horizon+1)*geometry_count);
      total+=weights.w_unknown*unknown_fraction[sample];
      total+=weights.goal_pos*(dx*dx+dy*dy+dz*dz)+weights.goal_yaw*dyaw*dyaw;
      for(int j=0;j<6;++j){const float dq=goal.q[j]-state.q[j];total+=weights.arm_goal*dq*dq;}
      costs[sample]=total;minimum_clearance[sample]=m;
      valid[sample]=(path_bad||b)?0:1;
    }
  }
}

__global__ void record_initial_nominal_diagnostics(const std::uint8_t* valid,
    const std::uint32_t* first_failure,DeviceFailureDiagnostics* diagnostics){
  if(blockIdx.x||threadIdx.x)return;
  diagnostics->nominal_valid=valid[0];
  diagnostics->nominal_first_code=first_failure[0];
}

__global__ void reduce_failure_diagnostics(const float* costs,const std::uint8_t* valid,
    const std::uint32_t* first_failure,int samples,DeviceFailureDiagnostics* diagnostics){
  if(blockIdx.x||threadIdx.x)return;
  DeviceFailureDiagnostics out{};out.best_code=0xffffffffu;out.best_cost=INFINITY;
  out.nominal_valid=diagnostics->nominal_valid;
  out.nominal_first_code=diagnostics->nominal_first_code;
  for(int i=0;i<samples;++i){
    if(valid[i])continue;
    const auto code=first_failure[i];const auto reason=code&0x0fu;
    if(reason==1)++out.unknown;else if(reason==2)++out.no_support;
    else if(reason==3)++out.below_clearance;else ++out.other;
    if(code!=0xffffffffu&&costs[i]<out.best_cost){
      out.best_cost=costs[i];out.best_sample=i;out.best_code=code;
    }
  }
  *diagnostics=out;
}

__global__ void initialize_best_kernel(DeviceBest* best){
  if(blockIdx.x||threadIdx.x)return;
  best->cost=INFINITY;best->clearance=0.f;best->valid=0;
  best->unknown_fraction=0.f;best->speed_limited=0;
  for(int i=0;i<kHorizonSteps*kControlDim;++i)best->controls[i]=0.f;
}

__global__ void record_best_kernel(const float* nominal,const float* noise,
    const float* costs,const float* clearance,const std::uint8_t* valid,
    const float* unknown_fraction,const std::uint8_t* speed_limited,
    int samples,int horizon,const DeviceWeights weights,const DeviceLimits limits,
    DeviceBest* best){
  if(blockIdx.x||threadIdx.x)return;
  int index=-1;float cost=INFINITY;
  for(int i=0;i<samples;++i)if(valid[i]&&costs[i]<cost){cost=costs[i];index=i;}
  if(index<0||cost>=best->cost)return;
  best->cost=cost;best->clearance=clearance[index];best->valid=1;
  best->unknown_fraction=unknown_fraction[index];best->speed_limited=speed_limited[index];
  for(int t=0;t<horizon;++t)for(int d=0;d<9;++d){
    float command=spline_value(nominal,noise,index,t,d,horizon,weights);
    if(d==0)command=clampf(command,-.20f,weights.max_vx);
    else if(d==1)command=clampf(command,-weights.max_vy,weights.max_vy);
    else if(d==2)command=clampf(command,-weights.max_wz,weights.max_wz);
    else command=clampf(command,-limits.velocity[d-3],limits.velocity[d-3]);
    best->controls[t*9+d]=command;
  }
  if(best->speed_limited)for(int t=0;t<horizon;++t){
    const float speed=hypotf(best->controls[t*9],best->controls[t*9+1]);
    if(speed>weights.unknown_max_speed){const float scale=weights.unknown_max_speed/speed;
      best->controls[t*9]*=scale;best->controls[t*9+1]*=scale;}
  }
}

__global__ void update_nominal_kernel(float* nominal,const float* noise,const float* costs,
    const std::uint8_t* valid,int samples,const DeviceWeights weights,const DeviceLimits limits){
  const int coefficient=blockIdx.x;if(coefficient>=kNoiseSize)return;
  constexpr int kWarps=128/32;const int lane=threadIdx.x&31,warp=threadIdx.x>>5;
  __shared__ float warp_min[kWarps],minimum,warp_weight[kWarps],warp_delta[kWarps];
  float local_min=INFINITY;
  for(int i=threadIdx.x;i<samples;i+=blockDim.x)if(valid[i])local_min=fminf(local_min,costs[i]);
  for(int offset=16;offset>0;offset>>=1)local_min=fminf(local_min,__shfl_down_sync(0xffffffff,local_min,offset));
  if(lane==0)warp_min[warp]=local_min;
  __syncthreads();
  if(warp==0){float value=lane<kWarps?warp_min[lane]:INFINITY;
    for(int offset=16;offset>0;offset>>=1)value=fminf(value,__shfl_down_sync(0xffffffff,value,offset));
    if(lane==0)minimum=value;}
  __syncthreads();
  if(!isfinite(minimum))return;
  float sum_weight=0.f,sum_delta=0.f;
  for(int i=threadIdx.x;i<samples;i+=blockDim.x)if(valid[i]){
    const float weight=expf(-fminf(80.f,(costs[i]-minimum)/weights.temp));
    sum_weight+=weight;sum_delta+=weight*noise[i*kNoiseSize+coefficient];
  }
  for(int offset=16;offset>0;offset>>=1){
    sum_weight+=__shfl_down_sync(0xffffffff,sum_weight,offset);
    sum_delta+=__shfl_down_sync(0xffffffff,sum_delta,offset);
  }
  if(lane==0){warp_weight[warp]=sum_weight;warp_delta[warp]=sum_delta;}
  __syncthreads();
  if(warp==0){float w=lane<kWarps?warp_weight[lane]:0.f;
    float d=lane<kWarps?warp_delta[lane]:0.f;
    for(int offset=16;offset>0;offset>>=1){w+=__shfl_down_sync(0xffffffff,w,offset);d+=__shfl_down_sync(0xffffffff,d,offset);}
    if(lane==0&&w>1.e-12f){
      float lo,hi;
      if(coefficient%9==0){lo=-.20f;hi=weights.max_vx;}
      else if(coefficient%9==1){lo=-weights.max_vy;hi=weights.max_vy;}
      else if(coefficient%9==2){lo=-weights.max_wz;hi=weights.max_wz;}
      else {lo=-limits.velocity[coefficient%9-3];hi=limits.velocity[coefficient%9-3];}
      nominal[coefficient]=clampf(nominal[coefficient]+.65f*d/w*weights.noise[coefficient%9],lo,hi);
    }}
}

void integrate_host(go_planner_common::WholeBodyState& s,const std::array<float,9>& u,float dt){
  const double c=std::cos(s.yaw),sn=std::sin(s.yaw);
  s.x+=(c*u[0]-sn*u[1])*dt;s.y+=(sn*u[0]+c*u[1])*dt;
  s.yaw=std::remainder(s.yaw+u[2]*dt,2.*M_PI);
  for(int j=0;j<6;++j)s.arm[j]+=u[3+j]*dt;
}
bool host_support(const GridSnapshot& map,go_planner_common::WholeBodyState& state){
  if(map.support_valid.empty())return true;
  const int ix=static_cast<int>(std::floor((state.x-map.origin_x)/map.resolution));
  const int iy=static_cast<int>(std::floor((state.y-map.origin_y)/map.resolution));
  if(ix<0||iy<0||ix>=map.nx||iy>=map.ny)return false;
  const auto id=static_cast<std::size_t>(iy)*map.nx+ix;if(!map.support_valid[id])return false;
  state.support_z=map.support_z[id];state.roll=map.support_roll[id];state.pitch=map.support_pitch[id];
  return std::isfinite(state.support_z)&&std::isfinite(state.roll)&&std::isfinite(state.pitch);
}
}  // namespace

bool GridSnapshot::valid()const{
  if(nx<=0||ny<=0||nz<=0||resolution<=0.f||!std::isfinite(resolution)||
      !std::isfinite(origin_x)||!std::isfinite(origin_y)||!std::isfinite(origin_z))return false;
  const auto n=cells(*this),nxy=static_cast<std::size_t>(nx)*ny;
  const bool any_terrain=!support_z.empty()||!support_roll.empty()||!support_pitch.empty()||
    !support_valid.empty()||!stair.empty();
  const bool terrain_ok=!any_terrain||(support_z.size()==nxy&&support_roll.size()==nxy&&
    support_pitch.size()==nxy&&support_valid.size()==nxy&&stair.size()==nxy);
  const bool self_ok=self_mask.empty()||self_mask.size()==n;
  const bool provenance_ok=(support_measured.empty()||support_measured.size()==nxy)&&
      (support_stance.empty()||support_stance.size()==nxy)&&
      (support_interpolated.empty()||support_interpolated.size()==nxy);
  const bool device_map_ok=(!device_observed&&!device_esdf_cm&&!device_self_mask)||
      (device_observed&&device_esdf_cm&&device_self_mask);
  const bool device_terrain_ok=(!device_support_valid&&!device_stair&&!device_support_z&&
      !device_support_roll&&!device_support_pitch)||(device_support_valid&&device_stair&&
      device_support_z&&device_support_roll&&device_support_pitch);
  return observed.size()==n&&esdf_cm.size()==n&&self_ok&&terrain_ok&&provenance_ok&&
      device_map_ok&&device_terrain_ok;
}

Candidate SplineDialMppi::solve(const go_planner_common::WholeBodyState& start,
    const Goal& goal,const GridSnapshot& snapshot,
    const std::vector<go_planner_common::PayloadSurfacePoint>& payload,
    const std::vector<DynamicEllipse>& obstacles,const Limits& limits,const Parameters& p,
    const PayloadMount& payload_mount)const{
  const auto solve_begin=std::chrono::steady_clock::now();
  auto& ws=workspace();std::unique_lock<std::mutex> workspace_lock(ws.mutex);
  if(!snapshot.valid())throw std::invalid_argument("MPPI requires a complete observed/ESDF snapshot");
  if(p.samples<8||p.iterations<1||p.iterations>8||p.dt<=0||p.temperature<=0)
    throw std::invalid_argument("invalid MPPI sampling parameters");
  if(!std::isfinite(p.min_clearance)||p.min_clearance<.03f)
    throw std::invalid_argument("MPPI clearance must be finite and at least 0.03 m");
  if(!std::isfinite(p.base_height_m)||p.base_height_m<=0.f||
      !std::isfinite(p.w_unknown)||p.w_unknown<0.f||
      !std::isfinite(p.unknown_fraction_speed_limit)||p.unknown_fraction_speed_limit<0.f||
      p.unknown_fraction_speed_limit>1.f||!std::isfinite(p.unknown_max_speed_m_s)||
      p.unknown_max_speed_m_s<=0.f||p.unknown_max_speed_m_s>.25f)
    throw std::invalid_argument("invalid MPPI base height or unknown-risk parameters");
  if(payload.size()>4096||obstacles.size()>kMaxDynamicObstacles)
    throw std::invalid_argument("payload or dynamic-obstacle count exceeds kernel limit");
  const int sample_count=p.samples,horizon=kHorizonSteps;
  DeviceMap dm{};dm.nx=snapshot.nx;dm.ny=snapshot.ny;dm.nz=snapshot.nz;dm.resolution=snapshot.resolution;
  dm.ox=snapshot.origin_x;dm.oy=snapshot.origin_y;dm.oz=snapshot.origin_z;
  DeviceState ds{};ds.x=start.x;ds.y=start.y;ds.yaw=start.yaw;ds.z=start.support_z;ds.roll=start.roll;ds.pitch=start.pitch;
  for(int j=0;j<6;++j)ds.q[j]=start.arm[j];
  DeviceGoal dg{};dg.x=goal.x;dg.y=goal.y;dg.z=goal.z;dg.yaw=goal.yaw;for(int j=0;j<6;++j)dg.q[j]=goal.arm[j];
  const auto payload_mount_matrix=to_device_transform(go_planner_common::from_xyz_rpy(
      payload_mount.xyz[0],payload_mount.xyz[1],payload_mount.xyz[2],payload_mount.rpy[0],
      payload_mount.rpy[1],payload_mount.rpy[2]));
  DeviceKinematics model{};
  for(int i=0;i<6;++i)model.origins[i]=to_device_transform(go_planner_common::piper_joint_origin(i));
  DeviceLimits dl{};for(int j=0;j<6;++j){dl.lower[j]=limits.lower[j];dl.upper[j]=limits.upper[j];dl.velocity[j]=limits.velocity[j];}
  DeviceWeights dw{};dw.dt=p.dt;dw.temp=p.temperature;dw.max_vx=p.max_vx;dw.max_vy=p.max_vy;dw.max_wz=p.max_wz;
  dw.min_clearance=p.min_clearance;dw.goal_pos=p.goal_position_weight;dw.goal_yaw=p.goal_yaw_weight;
  dw.arm_goal=p.arm_goal_weight;dw.smoothness=p.smoothness_weight;dw.seed=p.seed;
  dw.base_height=p.base_height_m;dw.w_unknown=p.w_unknown;
  dw.unknown_fraction_limit=p.unknown_fraction_speed_limit;
  dw.unknown_max_speed=p.unknown_max_speed_m_s;
  for(int d=0;d<9;++d)dw.noise[d]=p.control_noise[d];

  const auto n=cells(snapshot),nxy=static_cast<std::size_t>(snapshot.nx)*snapshot.ny;
  ensure_capacity(ws.payload,ws.payload_capacity,std::max<std::size_t>(1,payload.size()));
  ensure_capacity(ws.ellipses,ws.ellipse_capacity,std::max<std::size_t>(1,obstacles.size()));
  if(!ws.best)ws.best=allocate<DeviceBest>(1);
  if(!ws.diagnostics)ws.diagnostics=allocate<DeviceFailureDiagnostics>(1);
  if(!ws.nominal)ws.nominal=allocate<float>(kNoiseSize);
  if(ws.sample_capacity<static_cast<std::size_t>(sample_count)){
    cudaFree(ws.costs);cudaFree(ws.clearance);cudaFree(ws.valid);cudaFree(ws.first_failure);
    cudaFree(ws.unknown_fraction);cudaFree(ws.speed_limited);
    ws.sample_capacity=sample_count;ws.costs=allocate<float>(ws.sample_capacity);
    ws.clearance=allocate<float>(ws.sample_capacity);ws.valid=allocate<std::uint8_t>(ws.sample_capacity);
    ws.first_failure=allocate<std::uint32_t>(ws.sample_capacity);
    ws.unknown_fraction=allocate<float>(ws.sample_capacity);
    ws.speed_limited=allocate<std::uint8_t>(ws.sample_capacity);
  }
  const auto required_noise=static_cast<std::size_t>(sample_count)*kNoiseSize;
  ensure_capacity(ws.noise,ws.noise_capacity,required_noise);
  if(!snapshot.device_observed||!snapshot.device_esdf_cm||!snapshot.device_self_mask){
    if(ws.cell_capacity<n){cudaFree(ws.observed);cudaFree(ws.esdf);cudaFree(ws.self_mask);
      ws.cell_capacity=n;ws.observed=allocate<std::uint8_t>(n);ws.esdf=allocate<std::uint8_t>(n);
      ws.self_mask=allocate<std::uint8_t>(n);}
  }
  if(!snapshot.support_valid.empty()&&!snapshot.device_support_valid&&ws.xy_capacity<nxy){
    cudaFree(ws.support_valid);cudaFree(ws.stair);cudaFree(ws.support_z);cudaFree(ws.support_roll);cudaFree(ws.support_pitch);
    ws.xy_capacity=nxy;ws.support_valid=allocate<std::uint8_t>(nxy);ws.stair=allocate<std::uint8_t>(nxy);
    ws.support_z=allocate<float>(nxy);ws.support_roll=allocate<float>(nxy);ws.support_pitch=allocate<float>(nxy);
  }
  ws.ensure_events();
  DevicePoint* dp=ws.payload;DeviceEllipse* de=ws.ellipses;DeviceBest* dbest=ws.best;
  DeviceFailureDiagnostics* ddiag=ws.diagnostics;std::uint32_t* dfirst=ws.first_failure;
  std::uint8_t *do_=ws.observed,*dd=ws.esdf,*dsm=ws.self_mask,*dv=ws.valid;
  const bool need_support_copy=!snapshot.support_valid.empty()&&!snapshot.device_support_valid;
  std::uint8_t *dsv=need_support_copy?ws.support_valid:nullptr;
  std::uint8_t *dst=need_support_copy?ws.stair:nullptr;
  float *dn=ws.noise,*dc=ws.costs,*dcl=ws.clearance,*dnom=ws.nominal;
  float *dsz=need_support_copy?ws.support_z:nullptr;
  float *dsr=need_support_copy?ws.support_roll:nullptr;
  float *dsp=need_support_copy?ws.support_pitch:nullptr;
  // Host staging arrays are intentionally ordinary vectors; only the search and collision-heavy rollouts run on CUDA.
  std::vector<DevicePoint> pv;pv.reserve(payload.size());for(const auto& v:payload)pv.push_back({static_cast<float>(v.xyz[0]),static_cast<float>(v.xyz[1]),static_cast<float>(v.xyz[2]),static_cast<float>(v.radius)});
  std::vector<DeviceEllipse> ev;ev.reserve(obstacles.size());for(const auto& e:obstacles)ev.push_back({e.x,e.y,e.z,e.vx,e.vy,e.radius_x,e.radius_y,e.half_height});
  if(!snapshot.device_observed)check(cudaMemcpy(do_,snapshot.observed.data(),n,cudaMemcpyHostToDevice),"copy observed snapshot");
  if(!snapshot.device_esdf_cm)check(cudaMemcpy(dd,snapshot.esdf_cm.data(),n,cudaMemcpyHostToDevice),"copy ESDF snapshot");
  if(!snapshot.device_self_mask){if(snapshot.self_mask.empty())check(cudaMemset(dsm,0,n),"clear self mask");
    else check(cudaMemcpy(dsm,snapshot.self_mask.data(),n,cudaMemcpyHostToDevice),"copy self mask snapshot");}
  if(dsv){check(cudaMemcpy(dsv,snapshot.support_valid.data(),nxy,cudaMemcpyHostToDevice),"copy support validity");
    check(cudaMemcpy(dst,snapshot.stair.data(),nxy,cudaMemcpyHostToDevice),"copy stair support flags");
    check(cudaMemcpy(dsz,snapshot.support_z.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support height");
    check(cudaMemcpy(dsr,snapshot.support_roll.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support roll");
    check(cudaMemcpy(dsp,snapshot.support_pitch.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support pitch");
    dm.support_valid=dsv;dm.stair=dst;dm.support_z=dsz;dm.support_roll=dsr;dm.support_pitch=dsp;}
  else if(snapshot.device_support_valid){dm.support_valid=snapshot.device_support_valid;
    dm.stair=snapshot.device_stair;dm.support_z=snapshot.device_support_z;
    dm.support_roll=snapshot.device_support_roll;dm.support_pitch=snapshot.device_support_pitch;}
  if(!pv.empty())check(cudaMemcpy(dp,pv.data(),pv.size()*sizeof(DevicePoint),cudaMemcpyHostToDevice),"copy payload samples");
  if(!ev.empty())check(cudaMemcpy(de,ev.data(),ev.size()*sizeof(DeviceEllipse),cudaMemcpyHostToDevice),"copy dynamic obstacles");
  dm.observed=snapshot.device_observed?snapshot.device_observed:do_;
  dm.esdf=snapshot.device_esdf_cm?snapshot.device_esdf_cm:dd;
  dm.self_mask=snapshot.device_self_mask?snapshot.device_self_mask:dsm;

  float nominal[kNoiseSize]{};const float target_yaw=std::atan2(goal.y-start.y,goal.x-start.x);
  const float yaw_error=static_cast<float>(std::remainder(target_yaw-start.yaw,2.*M_PI));
  const float initial_vx=std::min(p.max_vx,std::max(-.20f,static_cast<float>(std::hypot(goal.x-start.x,goal.y-start.y))/(horizon*p.dt)));
  for(int k=0;k<kSplineKnots;++k){nominal[k*kControlDim]=initial_vx;nominal[k*kControlDim+2]=std::clamp(yaw_error,-p.max_wz,p.max_wz);
    for(int j=0;j<6;++j)nominal[k*kControlDim+3+j]=std::clamp(static_cast<float>((goal.arm[j]-start.arm[j])/(horizon*p.dt)),-.35f,.35f);}
  Candidate best;best.map_version=snapshot.map_version;
  check(cudaMemcpy(dnom,nominal,sizeof(nominal),cudaMemcpyHostToDevice),"copy initial spline nominal");
  check(cudaMemset(dbest,0,sizeof(DeviceBest)),"clear best candidate");
  initialize_best_kernel<<<1,1>>>(dbest);
  check(cudaGetLastError(),"initialize MPPI best candidate");
  const int noise_count=sample_count*kNoiseSize;
  const std::size_t shared_bytes=4u*static_cast<std::size_t>(horizon+1)*(10+payload.size())*sizeof(float);
  if(shared_bytes>48u*1024u)
    check(cudaFuncSetAttribute(rollout_kernel,cudaFuncAttributeMaxDynamicSharedMemorySize,
        static_cast<int>(shared_bytes)),"raise MPPI dynamic shared-memory limit");
  for(int iteration=0;iteration<p.iterations;++iteration){
    auto iter_weights=dw;iter_weights.temp=p.temperature/(1.f+.35f*iteration);
    for(int d=0;d<9;++d)iter_weights.noise[d]=p.control_noise[d]*std::pow(p.noise_decay,iteration);
    generate_noise_kernel<<<(noise_count+255)/256,256>>>(dn,noise_count,
        p.seed+static_cast<std::uint32_t>(iteration)*0x9e3779b9u);
    check(cudaGetLastError(),"generate MPPI noise");
    check(cudaEventRecord(ws.events[iteration*4]),"record rollout start");
    rollout_kernel<<<sample_count,128,shared_bytes>>>(dnom,dn,dm,dp,pv.size(),de,ev.size(),ds,dg,
        payload_mount_matrix,model,dl,
        iter_weights,sample_count,horizon,dc,dcl,dv,dfirst,ws.unknown_fraction,ws.speed_limited,false);
    check(cudaGetLastError(),"launch MPPI cooperative rollout");
    rollout_kernel<<<sample_count,128,shared_bytes>>>(dnom,dn,dm,dp,pv.size(),de,ev.size(),ds,dg,
        payload_mount_matrix,model,dl,iter_weights,sample_count,horizon,dc,dcl,dv,dfirst,
        ws.unknown_fraction,ws.speed_limited,true);
    check(cudaGetLastError(),"re-evaluate high-unknown speed-limited rollouts");
    if(iteration==0){record_initial_nominal_diagnostics<<<1,1>>>(dv,dfirst,ddiag);
      check(cudaGetLastError(),"record initial nominal failure diagnostics");}
    check(cudaEventRecord(ws.events[iteration*4+1]),"record rollout end");
    record_best_kernel<<<1,1>>>(dnom,dn,dc,dcl,dv,ws.unknown_fraction,ws.speed_limited,
        sample_count,horizon,iter_weights,dl,dbest);
    check(cudaGetLastError(),"record best MPPI candidate");
    check(cudaEventRecord(ws.events[iteration*4+2]),"record nominal update start");
    update_nominal_kernel<<<kNoiseSize,128>>>(dnom,dn,dc,dv,sample_count,iter_weights,dl);
    check(cudaGetLastError(),"launch GPU MPPI weighted update");
    check(cudaEventRecord(ws.events[iteration*4+3]),"record nominal update end");
  }
  reduce_failure_diagnostics<<<1,1>>>(dc,dv,dfirst,sample_count,ddiag);
  check(cudaGetLastError(),"reduce MPPI failure diagnostics");
  DeviceBest device_best{};
  check(cudaMemcpy(&device_best,dbest,sizeof(DeviceBest),cudaMemcpyDeviceToHost),"read final best candidate");
  best.valid=device_best.valid!=0;best.total_cost=device_best.cost;best.predicted_clearance=device_best.clearance;
  best.unknown_fraction=device_best.unknown_fraction;
  best.unknown_risk_cost=p.w_unknown*best.unknown_fraction;
  best.unknown_speed_limited=device_best.speed_limited!=0;
  DeviceFailureDiagnostics diagnostics{};
  check(cudaMemcpy(&diagnostics,ddiag,sizeof(diagnostics),cudaMemcpyDeviceToHost),"read MPPI diagnostics");
  best.failure_unknown_samples=diagnostics.unknown;
  best.failure_no_support_samples=diagnostics.no_support;
  best.failure_below_clearance_samples=diagnostics.below_clearance;
  best.failure_other_samples=diagnostics.other;
  best.nominal_valid=diagnostics.nominal_valid!=0;
  if(diagnostics.nominal_first_code!=0xffffffffu){
    const auto packed=diagnostics.nominal_first_code>>4;
    const auto stride=11u+static_cast<std::uint32_t>(payload.size());
    best.nominal_first_failure_step=packed/stride;
    const auto geometry=packed%stride;
    best.nominal_first_failure_geometry=geometry?static_cast<std::int32_t>(geometry-1):-1;
    best.nominal_first_failure_reason=static_cast<std::uint8_t>(diagnostics.nominal_first_code&0x0fu);
  }
  if(diagnostics.best_code!=0xffffffffu){
    best.first_failure_sample=diagnostics.best_sample;
    const auto packed=diagnostics.best_code>>4;
    const auto stride=11u+static_cast<std::uint32_t>(payload.size());
    best.first_failure_step=packed/stride;
    const auto geometry=packed%stride;
    best.first_failure_geometry=geometry?static_cast<std::int32_t>(geometry-1):-1;
    best.first_failure_reason=static_cast<std::uint8_t>(diagnostics.best_code&0x0fu);
  }
  if(best.valid){best.controls.resize(horizon);
    for(int t=0;t<horizon;++t)for(int d=0;d<kControlDim;++d)
      best.controls[t][d]=device_best.controls[t*kControlDim+d];}
  for(int i=0;i<p.iterations;++i){float elapsed=0.f;
    check(cudaEventElapsedTime(&elapsed,ws.events[i*4],ws.events[i*4+1]),"measure rollout event");best.rollout_kernel_ms+=elapsed;
    check(cudaEventElapsedTime(&elapsed,ws.events[i*4+2],ws.events[i*4+3]),"measure update event");best.update_kernel_ms+=elapsed;}
  if(best.valid){go_planner_common::WholeBodyState state=start;best.states.reserve(horizon);
    for(const auto& control:best.controls){integrate_host(state,control,p.dt);if(!host_support(snapshot,state)){best.valid=false;break;}best.states.push_back(state);}}
  best.compute_ms=std::chrono::duration<float,std::milli>(std::chrono::steady_clock::now()-solve_begin).count();
  return best;
}
}  // namespace go_planner_mppi
```

---

## `src/go_planner_mppi/tests/test_mppi.cpp`

```cpp
#include <gtest/gtest.h>
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>
#include "go_planner_common/payload_sampler.hpp"
#include "go_planner_common/robot_kinematics.cuh"
#include "go_planner_mppi/spline_dial_mppi.cuh"
#include "go_planner_perception/gpu_circular_map.cuh"

namespace {
go_planner_mppi::GridSnapshot open_snapshot(){
  go_planner_mppi::GridSnapshot s;s.nx=100;s.ny=100;s.nz=50;s.resolution=.05f;
  s.origin_x=-2.5f;s.origin_y=-2.5f;s.origin_z=-.5f;s.map_version=17;
  const auto n=static_cast<std::size_t>(s.nx)*s.ny*s.nz;s.observed.assign(n,1);s.esdf_cm.assign(n,255);return s;
}
bool gpu_available(){int n=0;return cudaGetDeviceCount(&n)==cudaSuccess&&n>0;}
}

TEST(SplineDialMppi, GeneratesWholeBodyCandidateOnObservedMap){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto geometry=go_planner_common::load_payload_yaml(
    GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.y=.0;goal.yaw=0.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;params.seed=11;
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
  const auto map=open_snapshot();go_planner_mppi::SplineDialMppi planner;
  const auto warmup=planner.solve(start,goal,map,points,{},go_planner_mppi::Limits{},params,mount);
  ASSERT_TRUE(warmup.valid);
  std::vector<float> times;go_planner_mppi::Candidate result;
  for(int i=0;i<5;++i){result=planner.solve(start,goal,map,points,{},go_planner_mppi::Limits{},params,mount);
    ASSERT_TRUE(result.valid);times.push_back(result.compute_ms);}
  std::sort(times.begin(),times.end());
  ASSERT_TRUE(result.valid);EXPECT_EQ(result.map_version,17u);EXPECT_EQ(result.controls.size(),25u);
  EXPECT_EQ(result.states.size(),25u);EXPECT_GT(result.predicted_clearance,.03f);
  EXPECT_GT(result.states.back().x,start.x);
  testing::Test::RecordProperty("mppi_1024x3_median_ms",std::to_string(times[times.size()/2]));
  testing::Test::RecordProperty("mppi_1024x3_max_ms",std::to_string(times.back()));
  testing::Test::RecordProperty("mppi_gpu_rollout_kernels_ms",std::to_string(result.rollout_kernel_ms));
  testing::Test::RecordProperty("mppi_gpu_nominal_update_kernels_ms",std::to_string(result.update_kernel_ms));
}

TEST(SplineDialMppi, FullCallWithBorrowedL1DeviceViews){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=100,ny=100,nz=50;go_planner_perception::GpuCircularMap gpu(nx,ny,nz,.05f);
  const auto n=static_cast<std::size_t>(nx)*ny*nz,nxy=static_cast<std::size_t>(nx)*ny;
  std::vector<std::uint8_t> occupied(n,0),observed(n,1),self(n,0),support_valid(nxy,1),stair(nxy,0);
  std::vector<float> support_z(nxy,0.f),support_roll(nxy,0.f),support_pitch(nxy,0.f);
  gpu.set_occupancy(occupied,observed);gpu.set_self_mask(self);
  gpu.set_support(support_z,support_roll,support_pitch,support_valid,stair);gpu.rebuild_esdf();
  auto map=open_snapshot();map.observed=observed;map.esdf_cm=gpu.esdf_cm();map.self_mask=self;
  map.support_z=support_z;map.support_roll=support_roll;map.support_pitch=support_pitch;
  map.support_valid=support_valid;map.stair=stair;
  map.device_observed=gpu.device_observed();map.device_esdf_cm=gpu.device_esdf_cm();
  map.device_self_mask=gpu.device_self_mask();map.device_support_valid=gpu.device_support_valid();
  map.device_stair=gpu.device_stair();map.device_support_z=gpu.device_support_z();
  map.device_support_roll=gpu.device_support_roll();map.device_support_pitch=gpu.device_support_pitch();
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;params.seed=119;
  const auto payload=go_planner_common::sample_payload_surface(
      go_planner_common::load_payload_yaml(GO_PLANNER_TEST_PAYLOADS,"long_rod_1500"),96,.035);
  go_planner_mppi::SplineDialMppi planner;ASSERT_TRUE(planner.solve(start,goal,map,payload,{},
      go_planner_mppi::Limits{},params).valid);
  std::vector<float> times;
  for(int i=0;i<5;++i){const auto result=planner.solve(start,goal,map,payload,{},
      go_planner_mppi::Limits{},params);ASSERT_TRUE(result.valid);times.push_back(result.compute_ms);}
  std::sort(times.begin(),times.end());
  testing::Test::RecordProperty("mppi_l1_device_view_median_ms",std::to_string(times[times.size()/2]));
  testing::Test::RecordProperty("mppi_l1_device_view_max_ms",std::to_string(times.back()));
}

TEST(SplineDialMppi, HalfAndOneMeterWorldGoalsProduceClearCandidates){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};go_planner_mppi::Parameters params;
  params.samples=256;params.iterations=2;params.seed=71;
  for(const double distance:{.5,1.0}){
    go_planner_mppi::Goal goal;goal.x=distance;goal.y=0.;goal.z=start.support_z;
    goal.yaw=0.;goal.arm=start.arm;
    const auto candidate=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
        go_planner_mppi::Limits{},params);
    ASSERT_TRUE(candidate.valid)<<"world goal x="<<distance;
    EXPECT_GT(candidate.predicted_clearance,params.min_clearance);
    EXPECT_EQ(candidate.states.size(),static_cast<std::size_t>(go_planner_mppi::kHorizonSteps));
  }
}

TEST(SplineDialMppi, NominalComparatorDoesNotForceUnnecessaryArmDrift){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.30;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;
  // Isolate arm exploration: all 1023 noisy samples retain their six joint
  // noise channels, while the nominal straight-body path is shared.
  params.control_noise[0]=params.control_noise[1]=params.control_noise[2]=0.f;
  params.max_vx=.15f;
  for(const std::uint32_t seed:{1u,11u,71u}){
    params.seed=seed;
    const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
        go_planner_mppi::Limits{},params);
    ASSERT_TRUE(result.valid);
    EXPECT_TRUE(result.nominal_valid);
    EXPECT_EQ(result.nominal_first_failure_reason,0u);
    EXPECT_GT(result.states.back().x,.29);
    for(std::size_t t=0;t<result.controls.size();++t)for(int j=0;j<6;++j){
      EXPECT_FLOAT_EQ(result.controls[t][j+3],0.f);
      EXPECT_NEAR(result.states[t].arm[j],start.arm[j],1e-7);
    }
  }
}

TEST(SplineDialMppi, NominalFailureSurvivesSelectionOfAValidAlternative){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  // Nominal traverses this single unsupported contact cell. Lateral noisy
  // samples can avoid it, so successful candidate output must not erase the
  // diagnostic explaining why direct progress was unavailable.
  map.support_valid[static_cast<std::size_t>(50)*map.nx+52]=0;
  go_planner_common::WholeBodyState start;start.y=.012;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.30;goal.y=start.y;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;params.max_vx=.15f;params.seed=31;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);EXPECT_FALSE(result.nominal_valid);
  EXPECT_EQ(result.nominal_first_failure_reason,2u);
  EXPECT_EQ(result.nominal_first_failure_geometry,-1);
  EXPECT_GT(result.nominal_first_failure_step,0u);
  EXPECT_LE(result.nominal_first_failure_step,25u);
  // A subsequent solve uses the same persistent GPU diagnostics buffer; the
  // initial nominal metadata must be replaced, not inherited from this run.
  map.support_valid[static_cast<std::size_t>(50)*map.nx+52]=1;
  const auto reopened=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(reopened.valid);EXPECT_TRUE(reopened.nominal_valid);
  EXPECT_EQ(reopened.nominal_first_failure_reason,0u);
  EXPECT_EQ(reopened.nominal_first_failure_geometry,-1);
}

TEST(SplineDialMppi, UnknownSpaceIsSoftRiskAndEnforcesReevaluatedSpeedLimit){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.observed.begin(),map.observed.end(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.failure_unknown_samples,0u);
  EXPECT_FLOAT_EQ(result.unknown_fraction,1.f);
  EXPECT_FLOAT_EQ(result.unknown_risk_cost,params.w_unknown);
  EXPECT_TRUE(result.unknown_speed_limited);
  double integrated_x=start.x,integrated_y=start.y,yaw=start.yaw;
  for(std::size_t i=0;i<result.controls.size();++i){const auto& u=result.controls[i];
    EXPECT_LE(std::hypot(u[0],u[1]),.250001f);
    integrated_x+=(std::cos(yaw)*u[0]-std::sin(yaw)*u[1])*params.dt;
    integrated_y+=(std::sin(yaw)*u[0]+std::cos(yaw)*u[1])*params.dt;
    yaw=std::remainder(yaw+u[2]*params.dt,2.*M_PI);
    EXPECT_NEAR(result.states[i].x,integrated_x,1e-6);
    EXPECT_NEAR(result.states[i].y,integrated_y,1e-6);
  }
  EXPECT_NEAR(result.states.back().x,.5,1e-5);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
}

TEST(SplineDialMppi, LeavingCurrentSelfMaskAddsRiskWithoutInventingObservedFree){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.observed.begin(),map.observed.end(),0);
  map.self_mask.assign(map.observed.size(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  const auto base=go_planner_common::from_xyz_rpy(start.x,start.y,start.support_z+.32,0,0,start.yaw);
  const auto mark=[&](double x,double y,double z,double radius){
    const int min_x=std::max(0,static_cast<int>(std::floor((x-radius-map.origin_x)/map.resolution)));
    const int max_x=std::min(map.nx-1,static_cast<int>(std::floor((x+radius-map.origin_x)/map.resolution)));
    const int min_y=std::max(0,static_cast<int>(std::floor((y-radius-map.origin_y)/map.resolution)));
    const int max_y=std::min(map.ny-1,static_cast<int>(std::floor((y+radius-map.origin_y)/map.resolution)));
    const int min_z=std::max(0,static_cast<int>(std::floor((z-radius-map.origin_z)/map.resolution)));
    const int max_z=std::min(map.nz-1,static_cast<int>(std::floor((z+radius-map.origin_z)/map.resolution)));
    for(int iz=min_z;iz<=max_z;++iz)for(int iy=min_y;iy<=max_y;++iy)for(int ix=min_x;ix<=max_x;++ix){
      const double half=.5*map.resolution;
      const double dx=std::max(0.,std::fabs(map.origin_x+(ix+.5)*map.resolution-x)-half);
      const double dy=std::max(0.,std::fabs(map.origin_y+(iy+.5)*map.resolution-y)-half);
      const double dz=std::max(0.,std::fabs(map.origin_z+(iz+.5)*map.resolution-z)-half);
      if(dx*dx+dy*dy+dz*dz<=radius*radius)
        map.self_mask[(static_cast<std::size_t>(iz)*map.ny+iy)*map.nx+ix]=1;
    }
  };
  for(int i=0;i<3;++i){const double x=(i-1)*.22;
    mark(base.v[0]*x+base.v[3],base.v[4]*x+base.v[7],base.v[8]*x+base.v[11],.26);}
  double q[6];for(int i=0;i<6;++i)q[i]=start.arm[i];
  go_planner_common::Transform3d links[7];go_planner_common::piper_fk_from_base(q,links);
  constexpr double radii[7]={.095,.060,.060,.055,.050,.045,.040};
  for(int i=0;i<7;++i){const auto world=go_planner_common::multiply(base,links[i]);
    mark(world.v[3],world.v[7],world.v[11],radii[i]);}
  go_planner_mppi::Parameters params;params.samples=8;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  go_planner_mppi::Goal goal;goal.x=start.x;goal.y=start.y;goal.z=start.support_z;
  goal.yaw=start.yaw;goal.arm=start.arm;
  const auto hold=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_TRUE(hold.valid);
  EXPECT_FLOAT_EQ(hold.unknown_fraction,0.f);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
  goal.x=.05;
  const auto near_body=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_TRUE(near_body.valid);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
  goal.x=.5;
  const auto forward=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_TRUE(forward.valid);
  EXPECT_GT(forward.unknown_fraction,0.f);
  EXPECT_GT(forward.unknown_risk_cost,0.f);
  EXPECT_TRUE(forward.unknown_speed_limited);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
}

TEST(SplineDialMppi, UnknownDoesNotBypassOccupiedDistanceHardRejection){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.observed.begin(),map.observed.end(),0);
  std::fill(map.esdf_cm.begin(),map.esdf_cm.end(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);EXPECT_EQ(result.first_failure_reason,3u);
  EXPECT_GT(result.failure_below_clearance_samples,0u);
  EXPECT_EQ(result.failure_unknown_samples,0u);
}

TEST(SplineDialMppi, SpeedLimitedControlsAreRecheckedAgainstDynamicObstacleTimes){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  // A moving object follows just behind the rear base sphere. The original
  // .35 m/s candidate pulls away, but simply scaling it to .25 m/s would hit
  // this object. Re-integration must therefore invalidate the limited path.
  go_planner_mppi::DynamicEllipse obstacle;
  obstacle.x=-.565f;obstacle.y=0.f;obstacle.z=params.base_height_m;
  obstacle.vx=.30f;obstacle.radius_x=.05f;obstacle.radius_y=.05f;obstacle.half_height=.05f;
  const auto observed=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {obstacle},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(observed.valid);EXPECT_FALSE(observed.unknown_speed_limited);
  EXPECT_NEAR(observed.predicted_clearance,.035f,1e-5);
  std::fill(map.observed.begin(),map.observed.end(),0);
  const auto unknown=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {obstacle},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(unknown.valid);EXPECT_EQ(unknown.first_failure_reason,3u);
  EXPECT_GT(unknown.failure_below_clearance_samples,0u);
}

TEST(SplineDialMppi, OccupiedInitialPoseCannotEscapeTheFirstSampleCheck){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  go_planner_common::WholeBodyState start;start.x=.049;start.y=.012;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  const int x=static_cast<int>(std::floor((start.x-map.origin_x)/map.resolution));
  const int y=static_cast<int>(std::floor((start.y-map.origin_y)/map.resolution));
  const int z=static_cast<int>(std::floor((.32-map.origin_z)/map.resolution));
  // The first .028 m command leaves this center cell, but t=0 is occupied.
  map.esdf_cm[(static_cast<std::size_t>(z)*map.ny+y)*map.nx+x]=0;
  go_planner_mppi::Goal goal;goal.x=1.;goal.y=start.y;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  const auto candidate=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(candidate.valid);EXPECT_EQ(candidate.first_failure_reason,3u);
  EXPECT_EQ(candidate.first_failure_step,0u);
  EXPECT_EQ(candidate.first_failure_geometry,1);
}

TEST(SplineDialMppi, OutsideSnapshotRemainsHardRejected){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();map.origin_x=3.f;
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);EXPECT_EQ(result.first_failure_reason,4u);
  EXPECT_GT(result.failure_other_samples,0u);
}

TEST(SplineDialMppi, CalibratedBaseHeightIsAppliedToCollisionGeometry){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  for(int z=0;z<map.nz;++z){const float height=map.origin_z+(z+.5f)*map.resolution;
    if(height<.30f||height>=.35f)continue;
    for(int y=0;y<map.ny;++y)for(int x=0;x<map.nx;++x)
      map.esdf_cm[(static_cast<std::size_t>(z)*map.ny+y)*map.nx+x]=0;
  }
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  EXPECT_FALSE(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params).valid);
  params.base_height_m=.3921332061704855f;
  EXPECT_TRUE(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params).valid);
}

TEST(SplineDialMppi, UnknownSupportCannotBecomeAValidCandidate){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,0);map.stair.assign(nxy,0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.2;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);
  EXPECT_GT(result.failure_no_support_samples,0u);
  EXPECT_EQ(result.first_failure_reason,2u);
}

TEST(SplineDialMppi, ClearanceFailureIsReportedSeparately){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.esdf_cm.begin(),map.esdf_cm.end(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.2;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);EXPECT_GT(result.failure_below_clearance_samples,0u);
  EXPECT_EQ(result.first_failure_reason,3u);
}

TEST(SplineDialMppi, GentleSupportHeightChangeDoesNotDependOnSpeed){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  for(int y=0;y<map.ny;++y)for(int x=52;x<map.nx;++x){const auto i=static_cast<std::size_t>(y)*map.nx+x;
    map.support_z[i]=.01f;}
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;params.seed=31;
  params.max_vx=.15f;for(float& noise:params.control_noise)noise=0.f;
  const auto points=go_planner_common::sample_payload_surface(
    go_planner_common::load_payload_yaml(GO_PLANNER_TEST_PAYLOADS,"long_rod_1500"),96,.035);
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
    go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);ASSERT_FALSE(result.states.empty());
  EXPECT_NEAR(result.states.back().support_z,.01,1e-6);
  params.max_vx=.05f;
  const auto slower=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
      go_planner_mppi::Limits{},params);
  EXPECT_TRUE(slower.valid);
}

TEST(SplineDialMppi, TerrainLimitsRemainHardEvenWithStairFlag){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,1);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;params.max_vx=.15f;
  for(float& noise:params.control_noise)noise=0.f;
  for(float height:{.04f,.20f}){
    for(int y=0;y<map.ny;++y)for(int x=52;x<map.nx;++x)
      map.support_z[static_cast<std::size_t>(y)*map.nx+x]=height;
    const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
        go_planner_mppi::Limits{},params);
    EXPECT_FALSE(result.valid);EXPECT_EQ(result.first_failure_reason,2u);
  }
  std::fill(map.support_z.begin(),map.support_z.end(),0.f);
  std::fill(map.support_pitch.begin(),map.support_pitch.end(),.46f);
  EXPECT_FALSE(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params).valid);
}

TEST(SplineDialMppi, StationaryInferredHeightOffsetIsNotAnInfiniteTerrainSlope){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,.01f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);EXPECT_NEAR(result.states.front().support_z,.01,1e-6);
}

TEST(SplineDialMppi, ClearanceCannotBeConfiguredBelowThreeCentimeters){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  go_planner_mppi::Goal goal;go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  params.min_clearance=.029f;
  EXPECT_THROW(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params),std::invalid_argument);
  params.min_clearance=std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params),std::invalid_argument);
}

int main(int argc,char** argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
```

---

## `src/go_planner_runtime/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_runtime)

find_package(catkin REQUIRED COMPONENTS
  roscpp sensor_msgs nav_msgs geometry_msgs std_msgs message_filters
  tf2 tf2_geometry_msgs visualization_msgs go_planner_msgs go_planner_common
  go_planner_perception go_planner_mppi go_planner_topology)

catkin_package(CATKIN_DEPENDS
  roscpp sensor_msgs nav_msgs geometry_msgs std_msgs message_filters
  tf2 tf2_geometry_msgs visualization_msgs go_planner_msgs go_planner_common
  go_planner_perception go_planner_mppi go_planner_topology)

include_directories(${catkin_INCLUDE_DIRS})
add_executable(unverified_candidate_node src/unverified_candidate_node.cpp)
target_compile_features(unverified_candidate_node PRIVATE cxx_std_17)
target_link_libraries(unverified_candidate_node ${catkin_LIBRARIES})
add_dependencies(unverified_candidate_node ${catkin_EXPORTED_TARGETS})

install(TARGETS unverified_candidate_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
```

---

## `src/go_planner_runtime/src/unverified_candidate_node.cpp`

```cpp
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/PoseStamped.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/subscriber.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <go_planner_common/payload_sampler.hpp>
#include <go_planner_common/robot_kinematics.cuh>
#include <go_planner_common/types.hpp>
#include <go_planner_msgs/PlannerState.h>
#include <go_planner_msgs/DynamicObstacleArray.h>
#include <go_planner_msgs/WholeBodyTraj.h>
#include <go_planner_perception/gpu_circular_map.cuh>
#include <go_planner_perception/elevation_stair_layer.cuh>
#include <go_planner_mppi/spline_dial_mppi.cuh>
#include <go_planner_topology/projected_astar.hpp>

namespace {
using Cloud = sensor_msgs::PointCloud2;
using Pose = geometry_msgs::PoseStamped;
using SyncPolicy = message_filters::sync_policies::ApproximateTime<Cloud, Pose>;

struct SelfSphere { double x, y, z, radius; };
struct JointSample { ros::Time stamp; std::array<double, 6> position; };
struct WorldReturn { float x, y, z; bool self; };

void transformPoint(const go_planner_common::Transform3d& tf,
    double x, double y, double z, double& wx, double& wy, double& wz) {
  wx = tf.v[0] * x + tf.v[1] * y + tf.v[2] * z + tf.v[3];
  wy = tf.v[4] * x + tf.v[5] * y + tf.v[6] * z + tf.v[7];
  wz = tf.v[8] * x + tf.v[9] * y + tf.v[10] * z + tf.v[11];
}

class CandidateNode {
 public:
  CandidateNode() : nh_(), private_nh_("~"),
      cloud_sub_(nh_, "/cloud_registered", 2),
      lidar_pose_sub_(nh_, "/lio/lidar_pose", 2),
      synchronizer_(SyncPolicy(4), cloud_sub_, lidar_pose_sub_),
      map_(kNx, kNy, kNz, 0.05f), support_layer_(kNx, kNy, 0.05f) {
    synchronizer_.setMaxIntervalDuration(ros::Duration(
        private_nh_.param("cloud_pose_tolerance_s", 0.005)));
    synchronizer_.registerCallback(boost::bind(&CandidateNode::cloudCallback,
        this, boost::placeholders::_1, boost::placeholders::_2));
    odom_sub_ = nh_.subscribe("/lio/odom", 5, &CandidateNode::odomCallback, this);
    joints_sub_ = nh_.subscribe("/joint_states", 5, &CandidateNode::jointCallback, this);
    goal_sub_ = nh_.subscribe("/planning/goal_3d", 2, &CandidateNode::goalCallback, this);
    dynamic_sub_ = nh_.subscribe("/planning/dynamic_obstacles", 5,
        &CandidateNode::dynamicObstacleCallback, this);
    replan_sub_ = nh_.subscribe<std_msgs::Bool>("/planning/FORCE_REPLAN", 1,
        [this](const std_msgs::BoolConstPtr& msg) {
          const auto now=ros::SteadyTime::now();
          if(msg->data&&(now-last_event_replan_).toSec()>=.10){
            last_event_replan_=now;solveCallback(ros::TimerEvent{});
          }
        });
    candidate_pub_ = nh_.advertise<go_planner_msgs::WholeBodyTraj>(
        "/planning/candidates/unverified", 1);
    publish_clearance_checked_ = private_nh_.param("publish_clearance_checked", false);
    if (publish_clearance_checked_) checked_pub_ = nh_.advertise<go_planner_msgs::WholeBodyTraj>(
        "/planning/candidates/clearance_checked", 1);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/planning/markers", 2);
    state_pub_ = nh_.advertise<go_planner_msgs::PlannerState>("/planning/state", 1, true);

    const std::string payload_file = private_nh_.param<std::string>("payload_yaml", "");
    const std::string payload_name = private_nh_.param<std::string>("payload_name", "long_rod_1500");
    if (payload_file.empty()) throw std::runtime_error("~payload_yaml must name the payload YAML");
    const auto payload = go_planner_common::load_payload_yaml(payload_file, payload_name);
    payload_mount_.xyz = payload.mount_xyz;
    payload_mount_.rpy = payload.mount_rpy;
    payload_points_ = go_planner_common::sample_payload_surface(payload, 96, 0.035);

    parameters_.samples = private_nh_.param("samples", 512);
    parameters_.iterations = private_nh_.param("iterations", 3);
    parameters_.max_vx = private_nh_.param("max_vx", 0.30f);
    parameters_.max_vy = private_nh_.param("max_vy", 0.12f);
    parameters_.max_wz = private_nh_.param("max_wz", 0.5f);
    parameters_.min_clearance = private_nh_.param("candidate_clearance_m", 0.03f);
    if(!std::isfinite(parameters_.min_clearance)||parameters_.min_clearance<.03f)
      throw std::invalid_argument("candidate_clearance_m must be >= 0.03 m");
    // Copied URDF's fixed wheel/leg stance: Robot.nominal_h, not world Z.
    base_height_m_ = private_nh_.param("base_height_m", 0.3921332061704855);
    parameters_.base_height_m = base_height_m_;
    parameters_.w_unknown = private_nh_.param("w_unknown", 4.f);
    parameters_.unknown_fraction_speed_limit = private_nh_.param("unknown_fraction_speed_limit", .10f);
    parameters_.unknown_max_speed_m_s = private_nh_.param("unknown_max_speed_m_s", .25f);
    astar_budget_ms_ = private_nh_.param("astar_budget_ms", 20.);
    if(!std::isfinite(astar_budget_ms_)||astar_budget_ms_<=0.||astar_budget_ms_>50.)
      throw std::invalid_argument("online astar_budget_ms must be in (0, 50]");
    const double hz = private_nh_.param("candidate_hz", 2.0);
    timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(0.2, hz)),
        &CandidateNode::solveCallback, this);
    ROS_WARN("MPPI started: discrete experimental control output=%s; no continuous certificate",
        publish_clearance_checked_ ? "enabled" : "disabled");
    publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
        "candidate_only_no_continuous_certifier_or_executor");
  }

 private:
  static constexpr int kNx = 200, kNy = 200, kNz = 100;
  static constexpr double kJointFreshnessS = 0.05;
  static constexpr double kStateFreshnessS = 0.15;
  static constexpr double kStateBracketMaxS = 0.025;
  static constexpr double kStateHistoryS = 3.0;

  static bool interpolateOdomAt(const std::deque<nav_msgs::Odometry>& history,
      const ros::Time& stamp, nav_msgs::Odometry& output) {
    if (history.empty() || stamp.isZero()) return false;
    const auto upper = std::lower_bound(history.begin(), history.end(), stamp,
        [](const nav_msgs::Odometry& sample, const ros::Time& t) {
          return sample.header.stamp < t;
        });
    if (upper != history.end() && upper->header.stamp == stamp) {
      output = *upper;
      return true;
    }
    if (upper == history.begin() || upper == history.end()) return false;
    const auto lower = std::prev(upper);
    const double span = (upper->header.stamp - lower->header.stamp).toSec();
    if (!(span > 0.0) || span > kStateBracketMaxS) return false;
    const double alpha = (stamp - lower->header.stamp).toSec() / span;
    output = *lower;
    output.header.stamp = stamp;
    output.pose.pose.position.x += alpha * (upper->pose.pose.position.x - lower->pose.pose.position.x);
    output.pose.pose.position.y += alpha * (upper->pose.pose.position.y - lower->pose.pose.position.y);
    output.pose.pose.position.z += alpha * (upper->pose.pose.position.z - lower->pose.pose.position.z);
    tf2::Quaternion qa, qb;
    tf2::fromMsg(lower->pose.pose.orientation, qa);
    tf2::fromMsg(upper->pose.pose.orientation, qb);
    if (qa.length2() < 1e-12 || qb.length2() < 1e-12) return false;
    qa.normalize(); qb.normalize();
    output.pose.pose.orientation = tf2::toMsg(qa.slerp(qb, alpha).normalized());
    return true;
  }

  static bool interpolateJointsAt(const std::deque<JointSample>& history,
      const ros::Time& stamp, std::array<double, 6>& output) {
    if (history.empty() || stamp.isZero()) return false;
    const auto upper = std::lower_bound(history.begin(), history.end(), stamp,
        [](const JointSample& sample, const ros::Time& t) { return sample.stamp < t; });
    if (upper != history.end() && upper->stamp == stamp) {
      output = upper->position;
      return true;
    }
    if (upper == history.begin() || upper == history.end()) return false;
    const auto lower = std::prev(upper);
    const double span = (upper->stamp - lower->stamp).toSec();
    if (!(span > 0.0) || span > kStateBracketMaxS) return false;
    const double alpha = (stamp - lower->stamp).toSec() / span;
    for (int i = 0; i < 6; ++i) {
      const double delta = std::atan2(std::sin(upper->position[i] - lower->position[i]),
          std::cos(upper->position[i] - lower->position[i]));
      output[i] = lower->position[i] + alpha * delta;
    }
    return true;
  }

  template <typename Sample, typename Stamp>
  static void trimHistory(std::deque<Sample>& history, const ros::Time& newest, Stamp stamp_of) {
    while (!history.empty() && (newest - stamp_of(history.front())).toSec() > kStateHistoryS)
      history.pop_front();
    while (history.size() > 512) history.pop_front();
  }

  std::vector<SelfSphere> currentSelfSpheres(const nav_msgs::Odometry& odom,
      const std::array<double, 6>& arm) const {
    std::vector<SelfSphere> spheres;
    spheres.reserve(3 + 7 + payload_points_.size());
    const double x = odom.pose.pose.position.x, y = odom.pose.pose.position.y;
    const double z = odom.pose.pose.position.z;
    const double yaw = tf2::getYaw(odom.pose.pose.orientation);
    tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
    double roll, pitch, unused_yaw; tf2::Matrix3x3(orientation).getRPY(roll,pitch,unused_yaw);
    const auto base = go_planner_common::from_xyz_rpy(x, y, z, roll, pitch, yaw);
    // Reuse the current MPPI base proxy. The copied URDF has a rectangular
    // base collision, not a verified dual-cylinder model.
    for (int i = 0; i < 3; ++i) {
      double wx, wy, wz;
      transformPoint(base, (i - 1) * 0.22, 0.0, 0.0, wx, wy, wz);
      spheres.push_back({wx, wy, wz, 0.26});
    }
    double q[6]; for (int i = 0; i < 6; ++i) q[i] = arm[i];
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q, links);
    constexpr double radii[7] = {0.095, 0.060, 0.060, 0.055, 0.050, 0.045, 0.040};
    for (int i = 0; i < 7; ++i) {
      const auto world_link = go_planner_common::multiply(base, links[i]);
      spheres.push_back({world_link.v[3], world_link.v[7], world_link.v[11], radii[i]});
    }
    const auto mount = go_planner_common::from_xyz_rpy(payload_mount_.xyz[0],
        payload_mount_.xyz[1], payload_mount_.xyz[2], payload_mount_.rpy[0],
        payload_mount_.rpy[1], payload_mount_.rpy[2]);
    const auto payload_tf = go_planner_common::multiply(
        go_planner_common::multiply(base, links[6]), mount);
    for (const auto& point : payload_points_) {
      double wx, wy, wz;
      transformPoint(payload_tf, point.xyz[0], point.xyz[1], point.xyz[2], wx, wy, wz);
      spheres.push_back({wx, wy, wz, point.radius});
    }
    return spheres;
  }

  static void rasterizeSelfMask(const std::vector<SelfSphere>& spheres,
      const std::array<int, 3>& origin_voxel, double resolution,
      std::vector<std::uint8_t>& mask) {
    const double ox = origin_voxel[0] * resolution;
    const double oy = origin_voxel[1] * resolution;
    const double oz = origin_voxel[2] * resolution;
    for (const auto& sphere : spheres) {
      const int min_x = std::max(0, static_cast<int>(std::floor((sphere.x-sphere.radius-ox)/resolution)));
      const int max_x = std::min(kNx-1, static_cast<int>(std::floor((sphere.x+sphere.radius-ox)/resolution)));
      const int min_y = std::max(0, static_cast<int>(std::floor((sphere.y-sphere.radius-oy)/resolution)));
      const int max_y = std::min(kNy-1, static_cast<int>(std::floor((sphere.y+sphere.radius-oy)/resolution)));
      const int min_z = std::max(0, static_cast<int>(std::floor((sphere.z-sphere.radius-oz)/resolution)));
      const int max_z = std::min(kNz-1, static_cast<int>(std::floor((sphere.z+sphere.radius-oz)/resolution)));
      const double r2 = sphere.radius * sphere.radius;
      for (int iz=min_z; iz<=max_z; ++iz) for (int iy=min_y; iy<=max_y; ++iy)
        for (int ix=min_x; ix<=max_x; ++ix) {
          const double half=0.5*resolution;
          const double dx=std::max(0.0,std::fabs(ox+(ix+.5)*resolution-sphere.x)-half);
          const double dy=std::max(0.0,std::fabs(oy+(iy+.5)*resolution-sphere.y)-half);
          const double dz=std::max(0.0,std::fabs(oz+(iz+.5)*resolution-sphere.z)-half);
          if (dx*dx+dy*dy+dz*dz<=r2)
            mask[(static_cast<std::size_t>(iz)*kNy+iy)*kNx+ix]=1;
        }
    }
  }

  void odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    const auto& q=msg->pose.pose.orientation;
    const double qnorm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    const double age=(ros::Time::now()-msg->header.stamp).toSec();
    if (msg->header.frame_id != "world" || msg->child_frame_id != "base" || msg->header.stamp.isZero() ||
        age<-.01||age>kStateFreshnessS||!std::isfinite(qnorm)||std::fabs(qnorm-1.)>.05||
        !std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
        !std::isfinite(msg->pose.pose.position.z)) {
      ROS_WARN_THROTTLE(2.0, "Rejecting odometry with wrong frame or non-finite position");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!odom_history_.empty() && msg->header.stamp + ros::Duration(1.0) < odom_history_.back().header.stamp)
      odom_history_.clear();
    const auto it = std::lower_bound(odom_history_.begin(), odom_history_.end(), msg->header.stamp,
        [](const nav_msgs::Odometry& sample, const ros::Time& t) { return sample.header.stamp < t; });
    if (it == odom_history_.end() || it->header.stamp != msg->header.stamp)
      odom_history_.insert(it, *msg);
    else *it = *msg;
    trimHistory(odom_history_, odom_history_.back().header.stamp,
        [](const nav_msgs::Odometry& sample) { return sample.header.stamp; });
    if (!odom_received_ || msg->header.stamp >= odom_.header.stamp) {
      odom_ = *msg;
      odom_received_ = true;
    }
  }

  void jointCallback(const sensor_msgs::JointStateConstPtr& msg) {
    const double age=(ros::Time::now()-msg->header.stamp).toSec();
    if(age<-.01||age>kJointFreshnessS)return;
    if (msg->name.size() != msg->position.size()) return;
    std::array<double, 6> q{};
    for (int j = 0; j < 6; ++j) {
      const std::string wanted = "piper_joint" + std::to_string(j + 1);
      const auto it = std::find(msg->name.begin(), msg->name.end(), wanted);
      if (it == msg->name.end()) return;
      const auto index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
      q[j] = msg->position[index];
      if (!std::isfinite(q[j])) return;
    }
    if (msg->header.stamp.isZero()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joint_history_.empty() && msg->header.stamp + ros::Duration(1.0) < joint_history_.back().stamp)
      joint_history_.clear();
    const auto it = std::lower_bound(joint_history_.begin(), joint_history_.end(), msg->header.stamp,
        [](const JointSample& sample, const ros::Time& t) { return sample.stamp < t; });
    if (it == joint_history_.end() || it->stamp != msg->header.stamp)
      joint_history_.insert(it, JointSample{msg->header.stamp, q});
    else it->position = q;
    trimHistory(joint_history_, joint_history_.back().stamp,
        [](const JointSample& sample) { return sample.stamp; });
    if (!joints_received_ || msg->header.stamp >= joints_stamp_) {
      arm_ = q;
      joints_stamp_ = msg->header.stamp;
      joints_received_ = true;
    }
  }

  void goalCallback(const Pose::ConstPtr& msg) {
    if (msg->header.frame_id != "world" || msg->header.stamp.isZero()) {
      ROS_WARN("Rejecting goal: require a stamped world-frame PoseStamped");
      return;
    }
    const auto& p = msg->pose.position;
    const double yaw = tf2::getYaw(msg->pose.orientation);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(yaw)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    goal_.x = p.x; goal_.y = p.y; goal_.z = p.z; goal_.yaw = yaw;
    goal_received_ = true; ++goal_generation_;
    for (int j = 0; j < 6; ++j) goal_.arm[j] = arm_[j];
  }

  void dynamicObstacleCallback(const go_planner_msgs::DynamicObstacleArrayConstPtr& msg) {
    if (msg->header.frame_id != "world" || msg->header.stamp.isZero()) return;
    const ros::Time now=ros::Time::now();
    const double age=(now-msg->header.stamp).toSec();
    if(age<-.01||age>.25)return;
    std::vector<go_planner_mppi::DynamicEllipse> tracks;
    tracks.reserve(msg->obstacles.size());
    for(const auto& obstacle:msg->obstacles){
      if(obstacle.confidence<=0.0||obstacle.radii.x<=0.0||obstacle.radii.y<=0.0||
          obstacle.radii.z<=0.0)continue;
      const double valid_for=obstacle.prediction_valid_for.toSec();
      if(valid_for<=0.0)continue;
      const float beyond=static_cast<float>(std::max(0.0,parameters_.dt*
          go_planner_mppi::kHorizonSteps-valid_for));
      go_planner_mppi::DynamicEllipse track;
      track.x=obstacle.center.x+obstacle.velocity.x*age;
      track.y=obstacle.center.y+obstacle.velocity.y*age;
      track.z=obstacle.center.z+obstacle.velocity.z*age;
      track.vx=obstacle.velocity.x;track.vy=obstacle.velocity.y;
      track.radius_x=obstacle.radii.x+std::fabs(obstacle.velocity.x)*beyond;
      track.radius_y=obstacle.radii.y+std::fabs(obstacle.velocity.y)*beyond;
      track.half_height=obstacle.radii.z+std::fabs(obstacle.velocity.z)*beyond;
      tracks.push_back(track);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    dynamic_obstacles_=std::move(tracks);
    dynamic_stamp_=now;
  }

  void cloudCallback(const Cloud::ConstPtr& cloud, const Pose::ConstPtr& lidar_pose) {
    if (cloud->header.frame_id != "world" || lidar_pose->header.frame_id != "world") {
      ROS_WARN_THROTTLE(2.0, "Rejecting scan/pose pair: both frame_ids must be world");
      return;
    }
    const double dt = std::abs((cloud->header.stamp - lidar_pose->header.stamp).toSec());
    if (!std::isfinite(dt) || dt > 0.005 || cloud->header.stamp.isZero()) return;

    nav_msgs::Odometry odom;
    std::array<double, 6> arm;
    ros::Time latest_odom_stamp, joints_stamp;
    bool joints_received, self_state_synchronized;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!odom_received_) return;
      latest_odom_stamp = odom_.header.stamp;
      self_state_synchronized = interpolateOdomAt(odom_history_, cloud->header.stamp, odom) &&
          interpolateJointsAt(joint_history_, cloud->header.stamp, arm);
      if (!self_state_synchronized) {
        odom = odom_;
        arm = arm_;
      }
      joints_stamp = joints_stamp_;
      joints_received = joints_received_;
    }
    const double now = ros::Time::now().toSec();
    if (!self_state_synchronized || now-cloud->header.stamp.toSec() < -.01 ||
        now-cloud->header.stamp.toSec() > .20) return;
    if (now - latest_odom_stamp.toSec() > kStateFreshnessS ||
        latest_odom_stamp.toSec() - now > 0.01) return;
    self_state_synchronized = self_state_synchronized && joints_received;

    constexpr double res = 0.05;
    const int desired_x = static_cast<int>(std::floor(odom.pose.pose.position.x / res)) - kNx / 2;
    const int desired_y = static_cast<int>(std::floor(odom.pose.pose.position.y / res)) - kNy / 2;
    const int desired_z = static_cast<int>(std::floor((odom.pose.pose.position.z - 0.5) / res));
    std::lock_guard<std::mutex> map_lock(map_mutex_);
    if (!map_initialized_) {
      world_origin_voxel_ = {{desired_x, desired_y, desired_z}};
      map_initialized_ = true;
    } else {
      const int dx = desired_x - world_origin_voxel_[0];
      const int dy = desired_y - world_origin_voxel_[1];
      const int dz = desired_z - world_origin_voxel_[2];
      if (dx || dy || dz) {
        map_.slide(dx, dy, dz);
        support_layer_.slide(dx, dy);
        world_origin_voxel_[0] = desired_x;
        world_origin_voxel_[1] = desired_y;
        world_origin_voxel_[2] = desired_z;
        ++slide_epoch_;
      }
    }

    const double sx = (lidar_pose->pose.position.x - world_origin_voxel_[0] * res) / res;
    const double sy = (lidar_pose->pose.position.y - world_origin_voxel_[1] * res) / res;
    const double sz = (lidar_pose->pose.position.z - world_origin_voxel_[2] * res) / res;
    std::vector<std::uint8_t> self_mask(static_cast<std::size_t>(kNx) * kNy * kNz, 0);
    if (self_state_synchronized) {
      const auto self_spheres = currentSelfSpheres(odom, arm);
      rasterizeSelfMask(self_spheres, world_origin_voxel_, res, self_mask);
    }
    const auto self_mask_cells = static_cast<std::size_t>(std::count(self_mask.begin(), self_mask.end(), 1));
    std::vector<go_planner_perception::RayObservation> rays;
    rays.reserve(static_cast<std::size_t>(cloud->width) * cloud->height);
    std::vector<WorldReturn> returns;
    returns.reserve(static_cast<std::size_t>(cloud->width) * cloud->height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x"), y(*cloud, "y"), z(*cloud, "z");
      const int max_points = static_cast<int>(cloud->width * cloud->height);
      for (int i = 0; i < max_points; ++i, ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
        const double range = std::hypot(std::hypot(*x - lidar_pose->pose.position.x,
            *y - lidar_pose->pose.position.y), *z - lidar_pose->pose.position.z);
        if (range < 0.10 || range > 30.0) continue;
        const float ex = static_cast<float>((*x - world_origin_voxel_[0] * res) / res);
        const float ey = static_cast<float>((*y - world_origin_voxel_[1] * res) / res);
        const float ez = static_cast<float>((*z - world_origin_voxel_[2] * res) / res);
        if (ex < 0 || ey < 0 || ez < 0 || ex >= kNx || ey >= kNy || ez >= kNz) continue;
        const int ix = static_cast<int>(std::floor(ex));
        const int iy = static_cast<int>(std::floor(ey));
        const int iz = static_cast<int>(std::floor(ez));
        const auto endpoint = (static_cast<std::size_t>(iz) * kNy + iy) * kNx + ix;
        const bool self_return = self_state_synchronized && self_mask[endpoint] != 0;
        rays.push_back({static_cast<float>(sx), static_cast<float>(sy), static_cast<float>(sz),
            ex, ey, ez, self_return});
        returns.push_back({*x, *y, *z, self_return});
      }
    } catch (const std::runtime_error& e) {
      ROS_WARN_THROTTLE(2.0, "Rejecting registered cloud without float x/y/z fields: %s", e.what());
      return;
    }
    if (rays.empty()) return;
    // Accumulate one robust low-ground return per XY cell from this scan;
    // the support layer itself persists until the matching 3D window slides.
    struct CellHit { float z; unsigned count; };
    std::vector<CellHit> floor_hits(static_cast<std::size_t>(kNx)*kNy,
        {std::numeric_limits<float>::infinity(),0});
    for (const auto& point : returns) {
      const double ground = odom.pose.pose.position.z - base_height_m_;
      if (point.self || point.z < ground - .12 || point.z > ground + .24) continue;
      const int ix=static_cast<int>(std::floor((point.x-world_origin_voxel_[0]*res)/res));
      const int iy=static_cast<int>(std::floor((point.y-world_origin_voxel_[1]*res)/res));
      if(ix<0||iy<0||ix>=kNx||iy>=kNy)continue;
      auto& hit=floor_hits[static_cast<std::size_t>(iy)*kNx+ix];
      hit.z=std::min(hit.z,point.z);++hit.count;
    }
    for(int y=0;y<kNy;++y)for(int x=0;x<kNx;++x){
      const auto& hit=floor_hits[static_cast<std::size_t>(y)*kNx+x];
      if(hit.count)support_layer_.observe(x,y,hit.z,hit.count);
    }
    const float local_base_x=static_cast<float>(odom.pose.pose.position.x-world_origin_voxel_[0]*res);
    const float local_base_y=static_cast<float>(odom.pose.pose.position.y-world_origin_voxel_[1]*res);
    const float stance_ground=static_cast<float>(odom.pose.pose.position.z-base_height_m_);
    support_layer_.seedDualCylinderFootprint(local_base_x,local_base_y,
        static_cast<float>(tf2::getYaw(odom.pose.pose.orientation)),stance_ground);
    map_.begin_batch_update();
    map_.set_self_mask(self_mask);
    map_.integrate_rays(rays);
    map_.rebuild_esdf();
    go_planner_mppi::GridSnapshot snapshot;
    snapshot.nx = kNx; snapshot.ny = kNy; snapshot.nz = kNz; snapshot.resolution = res;
    snapshot.origin_x = world_origin_voxel_[0] * res;
    snapshot.origin_y = world_origin_voxel_[1] * res;
    snapshot.origin_z = world_origin_voxel_[2] * res;
    snapshot.map_version = ++map_version_;
    snapshot.observed = map_.observed();
    snapshot.esdf_cm = map_.esdf_cm();
    snapshot.self_mask = map_.self_mask();
    snapshot.support_roll.assign(static_cast<std::size_t>(kNx)*kNy,0.f);
    snapshot.support_pitch.assign(static_cast<std::size_t>(kNx)*kNy,0.f);
    snapshot.stair.assign(static_cast<std::size_t>(kNx)*kNy,0);
    support_layer_.materialize(snapshot.support_z,snapshot.support_valid,
        snapshot.support_measured,snapshot.support_stance,snapshot.support_interpolated);
    snapshot.device_observed=map_.device_observed();
    snapshot.device_esdf_cm=map_.device_esdf_cm();
    snapshot.device_self_mask=map_.device_self_mask();
    snapshot.device_support_valid=map_.device_support_valid();
    snapshot.device_stair=map_.device_stair();
    snapshot.device_support_z=map_.device_support_z();
    snapshot.device_support_roll=map_.device_support_roll();
    snapshot.device_support_pitch=map_.device_support_pitch();
    observed_voxels_ = static_cast<std::size_t>(std::count_if(snapshot.observed.begin(),
        snapshot.observed.end(), [](std::uint8_t value) { return value != 0; }));
    latest_snapshot_ = std::move(snapshot);
    snapshot_received_ = true;
    last_cloud_stamp_ = cloud->header.stamp;
    last_ray_count_ = rays.size();
    latest_scan_returns_ = std::move(returns);
    ROS_INFO_THROTTLE(2.0, "scan-time self model: synchronized=%s, mask_voxels=%zu, scan age=%.1f ms",
        self_state_synchronized ? "true" : "false", self_mask_cells,
        1000.0 * (ros::Time::now() - cloud->header.stamp).toSec());
  }

  void solveCallback(const ros::TimerEvent&) {
    std::unique_lock<std::mutex> solve_lock(solve_mutex_, std::try_to_lock);
    if (!solve_lock.owns_lock()) return;
    go_planner_mppi::GridSnapshot snapshot;
    go_planner_mppi::Goal goal;
    nav_msgs::Odometry odom;
    std::array<double, 6> arm;
    ros::Time joints_stamp, cloud_stamp;
    std::uint64_t generation;
    std::size_t observed_voxels, ray_count;
    std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles;
    bool dynamic_stale=false;
    std::vector<std::uint8_t> occupancy;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!odom_received_ || !joints_received_ || !goal_received_) {
        publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "waiting_for_odom_joint_state_or_goal");
        return;
      }
      odom = odom_; arm = arm_; joints_stamp = joints_stamp_;
      goal = goal_; generation = goal_generation_;
      dynamic_obstacles = dynamic_obstacles_;
      const double dynamic_age=(ros::Time::now()-dynamic_stamp_).toSec();
      dynamic_stale=!dynamic_obstacles.empty()&&(dynamic_age<-.01||dynamic_age>.25);
      for(auto& track:dynamic_obstacles){
        track.x+=track.vx*dynamic_age;track.y+=track.vy*dynamic_age;
      }
    }
    if(dynamic_stale){publishState(go_planner_msgs::PlannerState::HEALTH_STOP,
        "stale_dynamic_track_prediction");return;}
    {
      std::lock_guard<std::mutex> lock(map_mutex_);
      if (!snapshot_received_) {
        publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "waiting_for_synchronized_scan");
        return;
      }
      snapshot = latest_snapshot_; cloud_stamp = last_cloud_stamp_;
      observed_voxels = observed_voxels_; ray_count = last_ray_count_;
      occupancy = map_.occupancy();
    }
    const ros::Time now = ros::Time::now();
    if ((now - odom.header.stamp).toSec() < -.01 || (now-joints_stamp).toSec() < -.01 ||
        (now-cloud_stamp).toSec() < -.01 || (now - odom.header.stamp).toSec() > kStateFreshnessS ||
        (now - joints_stamp).toSec() > kJointFreshnessS ||
        (now - cloud_stamp).toSec() > 0.20) {
      publishState(go_planner_msgs::PlannerState::HEALTH_STOP, "stale_state_or_map_snapshot");
      return;
    }
    // Keep the goal's carrying posture reference across replans. Resetting it
    // to noisy executed joints every cycle turns sampling deviations into an
    // unbounded posture random walk; MPPI can still move joints around hazards.
    go_planner_common::WholeBodyState start;
    start.x = odom.pose.pose.position.x; start.y = odom.pose.pose.position.y;
    start.support_z = odom.pose.pose.position.z - base_height_m_;
    start.yaw = tf2::getYaw(odom.pose.pose.orientation);
    tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
    double unused_yaw; tf2::Matrix3x3(orientation).getRPY(start.roll,start.pitch,unused_yaw);
    start.arm = arm;
    go_planner_mppi::Goal solver_goal = goal;
    std::vector<go_planner_topology::GridPose> guide_path;
    go_planner_topology::AstarResult guide_result;
    deriveTerrainAndGuide(snapshot, occupancy, start, goal, solver_goal, guide_path, guide_result);
    const std::string guide_diagnostic =
        " astar_status=" + std::string(go_planner_topology::astar_status_name(guide_result.status)) +
        " astar_ms=" + std::to_string(guide_result.compute_ms) +
        " astar_expanded=" + std::to_string(guide_result.expanded_nodes);
    go_planner_mppi::Candidate candidate;
    std::unique_lock<std::mutex> gpu_snapshot_lock(map_mutex_);
    if(!snapshot_received_||latest_snapshot_.map_version!=snapshot.map_version){
      publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
          "discarded_stale_gpu_map_snapshot"+guide_diagnostic,snapshot.map_version);
      return;
    }
    try {
      // The support/stair arrays were finalized from this immutable snapshot;
      // upload them once to the L1-owned persistent buffers before MPPI.
      map_.set_support(snapshot.support_z,snapshot.support_roll,snapshot.support_pitch,
          snapshot.support_valid,snapshot.stair);
      candidate = solver_.solve(start, solver_goal, snapshot, payload_points_, dynamic_obstacles,
          limits_, parameters_, payload_mount_);
    } catch (const std::exception& e) {
      ROS_ERROR_THROTTLE(2.0, "MPPI candidate generation failed: %s", e.what());
      publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "candidate_compute_error");
      return;
    }
    gpu_snapshot_lock.unlock();
    publishMarkers(candidate, goal, dynamic_obstacles, guide_path, snapshot, now);
    if (!candidate.valid || candidate.states.empty() || candidate.map_version != snapshot.map_version) {
      const auto probe = probeCurrentGeometry(snapshot, odom, arm);
      const auto support_cells=static_cast<std::size_t>(std::count(snapshot.support_valid.begin(),
          snapshot.support_valid.end(),1));
      const auto support_measured=static_cast<std::size_t>(std::count(snapshot.support_measured.begin(),
          snapshot.support_measured.end(),1));
      const auto support_stance=static_cast<std::size_t>(std::count(snapshot.support_stance.begin(),
          snapshot.support_stance.end(),1));
      const auto support_interpolated=static_cast<std::size_t>(std::count(snapshot.support_interpolated.begin(),
          snapshot.support_interpolated.end(),1));
      const std::string reason = "no_candidate_passed_discrete_observed_clearance_check: map=" +
          std::to_string(snapshot.map_version) + " observed_voxels=" +
          std::to_string(observed_voxels) + " rays=" + std::to_string(ray_count) +
          " support(valid/measured/stance/local_interp)=" + std::to_string(support_cells) + "/"+
          std::to_string(support_measured)+"/"+std::to_string(support_stance)+"/"+
          std::to_string(support_interpolated) +
          " astar_guide_cells=" + std::to_string(guide_path.size()) + guide_diagnostic +
          " start_unknown(base/arm/payload)=" + std::to_string(probe.unknown[0]) + "/" +
          std::to_string(probe.unknown[1]) + "/" + std::to_string(probe.unknown[2]) +
          " self_masked(base/arm/payload)=" + std::to_string(probe.self_masked[0]) + "/" +
          std::to_string(probe.self_masked[1]) + "/" + std::to_string(probe.self_masked[2]) +
          " start_below_3cm(base/arm/payload)=" + std::to_string(probe.unsafe[0]) + "/" +
          std::to_string(probe.unsafe[1]) + "/" + std::to_string(probe.unsafe[2]) +
          " rejected_samples(unknown/no_support/below_clearance/other)=" +
          std::to_string(candidate.failure_unknown_samples) + "/" +
          std::to_string(candidate.failure_no_support_samples) + "/" +
          std::to_string(candidate.failure_below_clearance_samples) + "/" +
          std::to_string(candidate.failure_other_samples) +
          " best_rejected(sample/step/geometry/reason)=" +
          std::to_string(candidate.first_failure_sample) + "/" +
          std::to_string(candidate.first_failure_step) + "/" +
          std::to_string(candidate.first_failure_geometry) + "/" +
          std::to_string(candidate.first_failure_reason);
      publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, reason, snapshot.map_version);
      ROS_WARN_THROTTLE(2.0, "%s", reason.c_str());
      return;
    }
    go_planner_msgs::WholeBodyTraj msg;
    msg.header.stamp = now; msg.header.frame_id = "world";
    msg.trajectory_id = ++candidate_id_; msg.goal_generation = generation;
    msg.snapshot_version = candidate.map_version;
    msg.horizon_steps = candidate.states.size(); msg.dt = ros::Duration(parameters_.dt);
    msg.points.resize(candidate.states.size());
    for (std::size_t i = 0; i < candidate.states.size(); ++i) {
      auto& p = msg.points[i]; const auto& s = candidate.states[i]; const auto& u = candidate.controls[i];
      p.x = s.x; p.y = s.y; p.yaw = s.yaw; p.hz = s.support_z;
      for (int j = 0; j < 6; ++j) p.q[j] = s.arm[j];
      p.vx = u[0]; p.vy = u[1]; p.wz = u[2];
      p.dhz = 0.0;
      for (int j = 0; j < 6; ++j) p.dq[j] = u[3 + j];
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (goal_generation_ != generation) {
        publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
            "discarded_candidate_for_superseded_goal", snapshot.map_version);
        return;
      }
      candidate_pub_.publish(msg);
      if (publish_clearance_checked_) checked_pub_.publish(msg);
    }
    publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
        std::string(publish_clearance_checked_ ? "discrete_clearance_candidate_experimental_control" :
        "candidate_published_unverified_no_execution_authority") +
        " astar_guide_cells=" + std::to_string(guide_path.size()) + guide_diagnostic +
        " clearance_m=" + std::to_string(candidate.predicted_clearance) +
        " unknown_fraction=" + std::to_string(candidate.unknown_fraction) +
        " unknown_risk_cost=" + std::to_string(candidate.unknown_risk_cost) +
        " unknown_speed_limited=" + std::to_string(candidate.unknown_speed_limited) +
        " nominal_valid=" + std::to_string(candidate.nominal_valid) +
        " nominal_failure_reason=" + std::to_string(candidate.nominal_first_failure_reason) +
        " nominal_failure_step=" + std::to_string(candidate.nominal_first_failure_step) +
        " nominal_failure_geometry=" + std::to_string(candidate.nominal_first_failure_geometry) +
        " rejected_no_support=" + std::to_string(candidate.failure_no_support_samples) +
        " rejected_clearance=" + std::to_string(candidate.failure_below_clearance_samples) +
        " compute_ms=" + std::to_string(candidate.compute_ms), candidate.map_version);
    ROS_INFO_THROTTLE(2.0, "Unverified candidate %llu: %zu states, %.1f ms, clearance %.3f m, %zu rays",
        static_cast<unsigned long long>(msg.trajectory_id), msg.points.size(), candidate.compute_ms,
        candidate.predicted_clearance, ray_count);
  }

  void deriveTerrainAndGuide(go_planner_mppi::GridSnapshot& snapshot,
      const std::vector<std::uint8_t>& occupancy,
      const go_planner_common::WholeBodyState& start, const go_planner_mppi::Goal& user_goal,
      go_planner_mppi::Goal& solver_goal,
      std::vector<go_planner_topology::GridPose>& guide_path,
      go_planner_topology::AstarResult& guide_result) const {
    const auto nxy=static_cast<std::size_t>(snapshot.nx)*snapshot.ny;
    if(occupancy.size()!=snapshot.observed.size()||nxy==0)return;
    // Keep measured/stance heights: odometry is base origin, NOT support Z.
    if(snapshot.support_z.size()!=nxy||snapshot.support_valid.size()!=nxy)return;
    snapshot.support_roll.assign(nxy,0.f);snapshot.support_pitch.assign(nxy,0.f);
    const auto& support_measured=snapshot.support_measured.empty()?
        snapshot.support_valid:snapshot.support_measured;
    // Estimate slope only from directly measured neighbors on the same tread.
    // A height discontinuity is preserved as a possible riser, not averaged.
    for(int y=0;y<snapshot.ny;++y)for(int x=0;x<snapshot.nx;++x){
      const auto id=static_cast<std::size_t>(y)*snapshot.nx+x;
      if(!support_measured[id])continue;
      float gx=0.f,gy=0.f;int nx=0,ny=0;
      if(x>0){const auto j=id-1;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gx+=(snapshot.support_z[id]-snapshot.support_z[j])/snapshot.resolution;++nx;}}
      if(x+1<snapshot.nx){const auto j=id+1;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gx+=(snapshot.support_z[j]-snapshot.support_z[id])/snapshot.resolution;++nx;}}
      if(y>0){const auto j=id-snapshot.nx;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gy+=(snapshot.support_z[id]-snapshot.support_z[j])/snapshot.resolution;++ny;}}
      if(y+1<snapshot.ny){const auto j=id+snapshot.nx;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gy+=(snapshot.support_z[j]-snapshot.support_z[id])/snapshot.resolution;++ny;}}
      if(nx)gx/=nx;if(ny)gy/=ny;
      snapshot.support_pitch[id]=-std::atan(gx);
      snapshot.support_roll[id]=std::atan(gy);
      const float slope=std::atan(std::hypot(gx,gy));
      if(!go_planner_perception::valid_support_sample({snapshot.support_z[id],slope,true},.45f))
        snapshot.support_valid[id]=0;
    }
    // Mark only a measured riser bracketed by two locally level tread samples.
    // This avoids treating arbitrary height noise or a single isolated return
    // as a stair. Unknown cells remain invalid and are never filled.
    for(int y=0;y<snapshot.ny;++y)for(int x=0;x<snapshot.nx;++x){
      for(const auto direction:std::array<std::array<int,2>,2>{{{{1,0}},{{0,1}}}}){
        const int x0=x-direction[0],y0=y-direction[1];
        const int x1=x+direction[0],y1=y+direction[1];
        const int x2=x+2*direction[0],y2=y+2*direction[1];
        if(x0<0||y0<0||x2>=snapshot.nx||y2>=snapshot.ny)continue;
        const auto i0=static_cast<std::size_t>(y0)*snapshot.nx+x0;
        const auto i1=static_cast<std::size_t>(y)*snapshot.nx+x;
        const auto i2=static_cast<std::size_t>(y1)*snapshot.nx+x1;
        const auto i3=static_cast<std::size_t>(y2)*snapshot.nx+x2;
        if(!snapshot.support_valid[i0]||!snapshot.support_valid[i1]||
            !snapshot.support_valid[i2]||!snapshot.support_valid[i3])continue;
        const float tread_a=std::fabs(snapshot.support_z[i1]-snapshot.support_z[i0]);
        const float rise=std::fabs(snapshot.support_z[i2]-snapshot.support_z[i1]);
        const float tread_b=std::fabs(snapshot.support_z[i3]-snapshot.support_z[i2]);
        if(tread_a<=.03f&&tread_b<=.03f&&rise>=.04f&&rise<=.18f){
          snapshot.stair[i1]=1;snapshot.stair[i2]=1;
        }
      }
    }

    go_planner_topology::Grid2p5D grid;
    grid.nx=snapshot.nx;grid.ny=snapshot.ny;grid.resolution=snapshot.resolution;
    grid.origin_x=snapshot.origin_x;grid.origin_y=snapshot.origin_y;
    grid.ground_z=snapshot.support_z;grid.observed.assign(nxy,0);grid.occupied.assign(nxy,0);
    grid.stair=snapshot.stair;grid.support_valid=snapshot.support_valid;
    grid.terrain_blocked.assign(nxy,0);
    for(std::size_t i=0;i<nxy;++i)
      grid.terrain_blocked[i]=support_measured[i]&&!snapshot.support_valid[i];
    for(int y=0;y<snapshot.ny;++y)for(int x=0;x<snapshot.nx;++x){
      const auto id=static_cast<std::size_t>(y)*snapshot.nx+x;
      const float ground=snapshot.support_valid[id]?snapshot.support_z[id]:static_cast<float>(start.support_z);
      const int z0=std::max(0,static_cast<int>(std::floor((ground+.05-snapshot.origin_z)/snapshot.resolution)));
      const int z1=std::min(snapshot.nz-1,static_cast<int>(std::ceil((ground+.80-snapshot.origin_z)/snapshot.resolution)));
      for(int z=z0;z<=z1;++z){
        const auto voxel=(static_cast<std::size_t>(z)*snapshot.ny+y)*snapshot.nx+x;
        grid.observed[id]|=snapshot.observed[voxel];
        grid.occupied[id]|=occupancy[voxel];
      }
      // Exact current self cells may anchor the projected start, but they do
      // not propagate to neighboring cells and never alter 3-D observations.
      if(!grid.observed[id]&&snapshot.self_mask.size()==snapshot.observed.size()){
        for(int z=z0;z<=z1;++z){const auto voxel=(static_cast<std::size_t>(z)*snapshot.ny+y)*snapshot.nx+x;
          if(snapshot.self_mask[voxel]){grid.observed[id]=1;break;}}
      }
      if(!snapshot.support_valid[id])grid.observed[id]=0;
    }
    const int sx=static_cast<int>(std::floor((start.x-snapshot.origin_x)/snapshot.resolution));
    const int sy=static_cast<int>(std::floor((start.y-snapshot.origin_y)/snapshot.resolution));
    const int gx=static_cast<int>(std::floor((user_goal.x-snapshot.origin_x)/snapshot.resolution));
    const int gy=static_cast<int>(std::floor((user_goal.y-snapshot.origin_y)/snapshot.resolution));
    if(!grid.valid()||std::hypot(user_goal.x-start.x,user_goal.y-start.y)>3.0||
        sx<0||sy<0||gx<0||gy<0||sx>=grid.nx||gx>=grid.nx||sy>=grid.ny||gy>=grid.ny)return;
    const int syaw=(static_cast<int>(std::lround(start.yaw*16./(2.*M_PI)))+16)%16;
    const int gyaw=(static_cast<int>(std::lround(user_goal.yaw*16./(2.*M_PI)))+16)%16;
    // A guide has no execution authority. Do not spend seconds exhaustively
    // searching an unreachable goal and starve sensor/MPPI callbacks. Timeout
    // yields no partial guide, is reported separately, and is not a collision.
    guide_result=go_planner_topology::projected_astar(grid,{sx,sy,syaw},{gx,gy,gyaw},
        go_planner_topology::AstarBudget{0,astar_budget_ms_});
    const auto& route=guide_result;
    if(!route.success)return;
    guide_path=route.path;
    double length=0.;std::size_t guide_index=0;
    for(std::size_t i=1;i<route.path.size();++i){
      const double step=std::hypot(route.path[i].x-route.path[i-1].x,
          route.path[i].y-route.path[i-1].y)*grid.resolution;
      length+=step;guide_index=i;
      if(length>=.50)break;
    }
    const double route_length=length;
    if(route_length>1e-6&&guide_index+1<route.path.size()){
      const auto& p=route.path[guide_index];
      solver_goal.x=snapshot.origin_x+(p.x+.5)*snapshot.resolution;
      solver_goal.y=snapshot.origin_y+(p.y+.5)*snapshot.resolution;
      const auto id=grid.index(p.x,p.y);
      if(snapshot.support_valid[id])solver_goal.z=snapshot.support_z[id];
    }
  }

  void publishMarkers(const go_planner_mppi::Candidate& candidate,
      const go_planner_mppi::Goal& goal,
      const std::vector<go_planner_mppi::DynamicEllipse>& obstacles,
      const std::vector<go_planner_topology::GridPose>& guide_path,
      const go_planner_mppi::GridSnapshot& snapshot,const ros::Time& stamp) {
    visualization_msgs::MarkerArray array;
    visualization_msgs::Marker line;
    line.header.frame_id="world";line.header.stamp=stamp;line.ns="unverified_candidate";
    line.id=0;line.type=visualization_msgs::Marker::LINE_STRIP;line.action=visualization_msgs::Marker::ADD;
    line.pose.orientation.w=1.;line.scale.x=.025;line.color.r=.1;line.color.g=.65;line.color.b=1.;line.color.a=.9;
    line.lifetime=ros::Duration(.6);
    for(const auto& state:candidate.states){geometry_msgs::Point p;p.x=state.x;p.y=state.y;p.z=state.support_z+base_height_m_;
      line.points.push_back(p);}
    array.markers.push_back(line);
    visualization_msgs::Marker goal_marker;
    goal_marker.header.frame_id="world";goal_marker.header.stamp=stamp;goal_marker.ns="goal_3d";
    goal_marker.id=1;goal_marker.type=visualization_msgs::Marker::SPHERE;goal_marker.action=visualization_msgs::Marker::ADD;
    goal_marker.pose.position.x=goal.x;goal_marker.pose.position.y=goal.y;goal_marker.pose.position.z=goal.z;
    goal_marker.pose.orientation.w=1.;goal_marker.scale.x=goal_marker.scale.y=goal_marker.scale.z=.15;
    goal_marker.color.r=1.;goal_marker.color.g=.2;goal_marker.color.a=.9;goal_marker.lifetime=ros::Duration(.6);
    array.markers.push_back(goal_marker);
    visualization_msgs::Marker guide;guide.header.frame_id="world";guide.header.stamp=stamp;
    guide.ns="support_astar_advisory_unverified";guide.id=2;guide.type=visualization_msgs::Marker::LINE_STRIP;
    guide.action=visualization_msgs::Marker::ADD;guide.pose.orientation.w=1.;guide.scale.x=.035;
    guide.color.r=1.;guide.color.g=.65;guide.color.b=.05;guide.color.a=.9;guide.lifetime=ros::Duration(.6);
    for(const auto& p:guide_path){const auto id=static_cast<std::size_t>(p.y)*snapshot.nx+p.x;
      geometry_msgs::Point point;point.x=snapshot.origin_x+(p.x+.5)*snapshot.resolution;
      point.y=snapshot.origin_y+(p.y+.5)*snapshot.resolution;
      point.z=(snapshot.support_valid[id]?snapshot.support_z[id]:snapshot.origin_z)+.03;
      guide.points.push_back(point);}
    array.markers.push_back(guide);
    for(std::size_t i=0;i<obstacles.size();++i){const auto& obstacle=obstacles[i];
      visualization_msgs::Marker marker;marker.header.frame_id="world";marker.header.stamp=stamp;
      marker.ns="tracked_dynamic_obstacles";marker.id=100+static_cast<int>(i);
      marker.type=visualization_msgs::Marker::SPHERE;marker.action=visualization_msgs::Marker::ADD;
      marker.pose.position.x=obstacle.x;marker.pose.position.y=obstacle.y;marker.pose.position.z=obstacle.z;
      marker.pose.orientation.w=1.;marker.scale.x=2.*obstacle.radius_x;marker.scale.y=2.*obstacle.radius_y;
      marker.scale.z=2.*obstacle.half_height;marker.color.r=1.;marker.color.g=.45;marker.color.a=.45;
      marker.lifetime=ros::Duration(.6);array.markers.push_back(marker);
    }
    marker_pub_.publish(array);
  }

  struct GeometryProbe {
    std::array<std::size_t, 3> unknown{{0, 0, 0}};
    std::array<std::size_t, 3> self_masked{{0, 0, 0}};
    std::array<std::size_t, 3> unsafe{{0, 0, 0}};
  };

  GeometryProbe probeCurrentGeometry(const go_planner_mppi::GridSnapshot& snapshot,
      const nav_msgs::Odometry& odom, const std::array<double, 6>& arm) const {
    GeometryProbe result;
    const double x = odom.pose.pose.position.x, y = odom.pose.pose.position.y;
    const double z = odom.pose.pose.position.z;
    const double yaw = tf2::getYaw(odom.pose.pose.orientation);
    tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
    double roll, pitch, unused_yaw; tf2::Matrix3x3(orientation).getRPY(roll,pitch,unused_yaw);
    const auto base = go_planner_common::from_xyz_rpy(x, y, z, roll, pitch, yaw);
    const auto inspect = [&](const go_planner_common::Transform3d& tf,
        double lx, double ly, double lz, double radius, std::size_t group) {
      const double wx = tf.v[0] * lx + tf.v[1] * ly + tf.v[2] * lz + tf.v[3];
      const double wy = tf.v[4] * lx + tf.v[5] * ly + tf.v[6] * lz + tf.v[7];
      const double wz = tf.v[8] * lx + tf.v[9] * ly + tf.v[10] * lz + tf.v[11];
      const int ix = static_cast<int>(std::floor((wx - snapshot.origin_x) / snapshot.resolution));
      const int iy = static_cast<int>(std::floor((wy - snapshot.origin_y) / snapshot.resolution));
      const int iz = static_cast<int>(std::floor((wz - snapshot.origin_z) / snapshot.resolution));
      if (ix < 0 || iy < 0 || iz < 0 || ix >= snapshot.nx || iy >= snapshot.ny || iz >= snapshot.nz) {
        ++result.unknown[group]; return;
      }
      const auto index = (static_cast<std::size_t>(iz) * snapshot.ny + iy) * snapshot.nx + ix;
      if (!snapshot.observed[index]) {
        const bool self = snapshot.self_mask.size() == snapshot.observed.size() &&
            snapshot.self_mask[index] != 0;
        if (self) ++result.self_masked[group]; else ++result.unknown[group];
        if (!self) return;
      }
      const double clearance = snapshot.esdf_cm[index] * 0.01 - radius;
      if (clearance < parameters_.min_clearance) ++result.unsafe[group];
    };
    for (int i = 0; i < 3; ++i) inspect(base, (i - 1) * 0.22, 0.0, 0.0, 0.26, 0);
    double q[6]; for (int i = 0; i < 6; ++i) q[i] = arm[i];
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q, links);
    constexpr double radii[7] = {0.095, 0.060, 0.060, 0.055, 0.050, 0.045, 0.040};
    for (int i = 0; i < 7; ++i) {
      const auto world_link = go_planner_common::multiply(base, links[i]);
      inspect(world_link, 0.0, 0.0, 0.0, radii[i], 1);
    }
    const auto mount = go_planner_common::from_xyz_rpy(payload_mount_.xyz[0], payload_mount_.xyz[1],
        payload_mount_.xyz[2], payload_mount_.rpy[0], payload_mount_.rpy[1], payload_mount_.rpy[2]);
    const auto payload_tf = go_planner_common::multiply(
        go_planner_common::multiply(base, links[6]), mount);
    for (const auto& point : payload_points_)
      inspect(payload_tf, point.xyz[0], point.xyz[1], point.xyz[2], point.radius, 2);
    return result;
  }

  void publishState(std::uint8_t health, const std::string& reason, std::uint64_t version = 0) {
    go_planner_msgs::PlannerState msg;
    msg.header.stamp = ros::Time::now(); msg.header.frame_id = "world";
    msg.health_state = health; msg.reason = reason;
    msg.snapshot_version = version;
    state_pub_.publish(msg);
  }

  ros::NodeHandle nh_, private_nh_;
  message_filters::Subscriber<Cloud> cloud_sub_;
  message_filters::Subscriber<Pose> lidar_pose_sub_;
  message_filters::Synchronizer<SyncPolicy> synchronizer_;
  ros::Subscriber odom_sub_, joints_sub_, goal_sub_, dynamic_sub_, replan_sub_;
  ros::SteadyTime last_event_replan_;
  ros::Publisher candidate_pub_, checked_pub_, state_pub_, marker_pub_;
  bool publish_clearance_checked_{false};
  double base_height_m_{0.3921332061704855};
  double astar_budget_ms_{20.};
  ros::Timer timer_;
  go_planner_perception::GpuCircularMap map_;
  go_planner_perception::ElevationStairLayer support_layer_;
  go_planner_mppi::SplineDialMppi solver_;
  go_planner_mppi::Parameters parameters_;
  go_planner_mppi::Limits limits_;
  go_planner_mppi::PayloadMount payload_mount_;
  std::vector<go_planner_common::PayloadSurfacePoint> payload_points_;
  std::vector<WorldReturn> latest_scan_returns_;
  std::mutex mutex_, map_mutex_, solve_mutex_;
  nav_msgs::Odometry odom_;
  std::deque<nav_msgs::Odometry> odom_history_;
  std::deque<JointSample> joint_history_;
  std::array<double, 6> arm_{};
  std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles_;
  go_planner_mppi::Goal goal_;
  bool odom_received_{false}, joints_received_{false}, goal_received_{false};
  bool map_initialized_{false}, snapshot_received_{false};
  ros::Time joints_stamp_, last_cloud_stamp_, dynamic_stamp_;
  go_planner_mppi::GridSnapshot latest_snapshot_;
  std::array<int, 3> world_origin_voxel_{{0, 0, 0}};
  std::uint64_t map_version_{0}, slide_epoch_{0}, goal_generation_{0}, candidate_id_{0};
  std::size_t last_ray_count_{0}, observed_voxels_{0};
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "unverified_candidate_node");
  try {
    CandidateNode node;
    ros::AsyncSpinner spinner(2);
    spinner.start();
    ros::waitForShutdown();
  } catch (const std::exception& e) {
    ROS_FATAL("Candidate node startup failed: %s", e.what());
    return 2;
  }
  return 0;
}
```

---

## `src/go_planner_control/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_control)
find_package(catkin REQUIRED COMPONENTS roscpp geometry_msgs nav_msgs sensor_msgs
  trajectory_msgs std_msgs go_planner_msgs go_planner_common tf2_geometry_msgs)
catkin_package(INCLUDE_DIRS include CATKIN_DEPENDS roscpp geometry_msgs nav_msgs
  sensor_msgs trajectory_msgs std_msgs go_planner_msgs go_planner_common tf2_geometry_msgs)
include_directories(include ${catkin_INCLUDE_DIRS})
add_executable(safety_shield_node src/safety_shield_node.cpp)
target_compile_features(safety_shield_node PRIVATE cxx_std_17)
target_link_libraries(safety_shield_node ${catkin_LIBRARIES})
add_dependencies(safety_shield_node ${catkin_EXPORTED_TARGETS})
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_safety_core tests/test_safety_core.cpp)
  if(TARGET test_safety_core)
    target_compile_features(test_safety_core PRIVATE cxx_std_17)
    target_link_libraries(test_safety_core ${catkin_LIBRARIES})
    add_dependencies(test_safety_core ${catkin_EXPORTED_TARGETS})
  endif()
endif()
install(TARGETS safety_shield_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
```

---

## `src/go_planner_control/include/go_planner_control/controller_backend.hpp`

```cpp
#pragma once
#include <string>
#include <geometry_msgs/Twist.h>
#include <trajectory_msgs/JointTrajectory.h>

namespace go_planner_control {
class IControllerBackend {
 public:
  virtual ~IControllerBackend()=default;
  virtual bool sendBase(const geometry_msgs::Twist& command,std::string& reason)=0;
  virtual bool sendArm(const trajectory_msgs::JointTrajectory& command,std::string& reason)=0;
};
}
```

---

## `src/go_planner_control/include/go_planner_control/mujoco_bridge_interface.hpp`

```cpp
#pragma once
#include <geometry_msgs/Twist.h>

namespace go_planner_control {
class MujocoBridgeInterface {
 public:
  virtual ~MujocoBridgeInterface()=default;
  virtual bool step(const geometry_msgs::Twist& command,double dt)=0;
  virtual bool healthy() const=0;
};
}
```

---

## `src/go_planner_control/include/go_planner_control/official_sdk_backend.hpp`

```cpp
#pragma once
#include <ros/ros.h>
#include <go_planner_control/controller_backend.hpp>

namespace go_planner_control {
// ROS boundary for the Go2W base and Piper trajectory controller. This class
// does not itself certify motion; its caller must be the enabled safety gate.
class OfficialSdkBackend final : public IControllerBackend {
 public:
  OfficialSdkBackend(ros::NodeHandle& nh,bool enabled)
      :enabled_(enabled),base_pub_(nh.advertise<geometry_msgs::Twist>("/cmd_vel",1)),
       arm_pub_(nh.advertise<trajectory_msgs::JointTrajectory>(
           "/piper_trajectory_controller/command",1)){}
  bool sendBase(const geometry_msgs::Twist& command,std::string& reason) override {
    if(!enabled_){reason="actuation_disabled";return false;}base_pub_.publish(command);reason="published";return true;
  }
  bool sendArm(const trajectory_msgs::JointTrajectory& command,std::string& reason) override {
    if(!enabled_){reason="actuation_disabled";return false;}arm_pub_.publish(command);reason="published";return true;
  }
 private:
  bool enabled_;ros::Publisher base_pub_,arm_pub_;
};
}
```

---

## `src/go_planner_control/include/go_planner_control/rl_wbc_backend_stub.hpp`

```cpp
#pragma once
#include <ros/ros.h>
#include <go_planner_msgs/WbcCommand.h>

namespace go_planner_control {
class RlWbcBackendStub {
 public:
  RlWbcBackendStub(ros::NodeHandle& nh,bool enabled)
      :enabled_(enabled),publisher_(nh.advertise<go_planner_msgs::WbcCommand>("/wbc/cmd",1)){}
  bool send(const go_planner_msgs::WbcCommand& command){
    if(!enabled_)return false;publisher_.publish(command);return true;
  }
 private:bool enabled_;ros::Publisher publisher_;
};
}
```

---

## `src/go_planner_control/include/go_planner_control/safety_core.hpp`

```cpp
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <go_planner_msgs/WholeBodyTraj.h>
namespace go_planner_control {
inline double angleDifference(double a,double b){return std::atan2(std::sin(a-b),std::cos(a-b));}
inline bool freshStamp(double now,double stamp,double maximum_age){
  return std::isfinite(now)&&std::isfinite(stamp)&&stamp>0.&&now-stamp>=-.02&&now-stamp<=maximum_age;
}
inline bool validTrajectory(const go_planner_msgs::WholeBodyTraj& trajectory,std::string& reason){
  if(trajectory.header.frame_id!="world"||trajectory.header.stamp.isZero()||trajectory.trajectory_id==0||
     trajectory.points.empty()||trajectory.horizon_steps!=trajectory.points.size()||
     trajectory.dt.toSec()<.01||trajectory.dt.toSec()>.20){reason="invalid_trajectory_metadata";return false;}
  for(const auto& p:trajectory.points){
    for(double v:{p.x,p.y,p.yaw,p.hz,p.vx,p.vy,p.wz,p.dhz})
      if(!std::isfinite(v)){reason="nonfinite_trajectory";return false;}
    for(int i=0;i<6;++i)if(!std::isfinite(p.q[i])||!std::isfinite(p.dq[i])){
      reason="nonfinite_trajectory";return false;}
    if(std::hypot(p.vx,p.vy)>.251||std::fabs(p.wz)>.801){reason="trajectory_velocity_limit";return false;}
    for(double v:p.dq)if(std::fabs(v)>1.501){reason="trajectory_joint_velocity_limit";return false;}
  }
  reason="discrete_clearance_candidate";return true;
}
// Points represent states AFTER dt; reconstruct the first interval explicitly.
inline go_planner_msgs::WholeBodyTrajPoint trajectoryAt(const go_planner_msgs::WholeBodyTraj& trajectory,double elapsed){
  const double dt=trajectory.dt.toSec(),u=std::max(0.,elapsed)/dt;
  if(u<=1.){auto p=trajectory.points.front();const double back=(1.-u)*dt;
    p.yaw-=p.wz*back;const double c=std::cos(p.yaw),s=std::sin(p.yaw);
    p.x-=(c*p.vx-s*p.vy)*back;p.y-=(s*p.vx+c*p.vy)*back;
    for(int j=0;j<6;++j)p.q[j]-=p.dq[j]*back;return p;}
  const std::size_t first=std::min<std::size_t>(static_cast<std::size_t>(u)-1,trajectory.points.size()-1);
  const std::size_t second=std::min(first+1,trajectory.points.size()-1);const double f=std::clamp(u-1.-first,0.,1.);
  const auto& a=trajectory.points[first];const auto& b=trajectory.points[second];auto p=a;
  p.x=a.x+f*(b.x-a.x);p.y=a.y+f*(b.y-a.y);p.hz=a.hz+f*(b.hz-a.hz);p.yaw=a.yaw+f*angleDifference(b.yaw,a.yaw);
  p.vx=b.vx;p.vy=b.vy;p.wz=b.wz;
  for(int j=0;j<6;++j){p.q[j]=a.q[j]+f*(b.q[j]-a.q[j]);p.dq[j]=b.dq[j];}return p;
}
struct ShieldPoint {double x,y,z;};
struct ShieldSphere {double x,y,z,radius;};
struct ShieldPose2d {double x,y,yaw;};
// Exact planar constant-body-twist integration, including lateral correction
// and yaw. This models the command actually emitted, not its nominal source.
inline ShieldPose2d advanceBodyCommand(ShieldPose2d pose,double vx,double vy,double wz,double dt){
  double bx=vx*dt,by=vy*dt;
  if(std::fabs(wz)>1e-8){
    const double theta=wz*dt,s=std::sin(theta),c=std::cos(theta);
    bx=(vx*s+vy*(c-1.))/wz;by=(vx*(1.-c)+vy*s)/wz;
  }
  const double c=std::cos(pose.yaw),s=std::sin(pose.yaw);
  pose.x+=c*bx-s*by;pose.y+=s*bx+c*by;pose.yaw+=wz*dt;return pose;
}
inline double surfaceDistance(const ShieldPoint& p,const ShieldSphere& s){
  return std::sqrt((p.x-s.x)*(p.x-s.x)+(p.y-s.y)*(p.y-s.y)+(p.z-s.z)*(p.z-s.z))-s.radius;
}
inline bool insideCurrentSelf(const ShieldPoint& p,const std::vector<ShieldSphere>& self){
  for(const auto& s:self)if(surfaceDistance(p,s)<=0.)return true;return false;
}
// Raw-return preview only. Absence of returns is NOT certified free space.
inline double rawPreviewClearance(const std::vector<ShieldPoint>& points,const std::vector<ShieldSphere>& current,
    const std::vector<ShieldSphere>& preview,double support_z,bool filter_current_self_returns=false){
  double minimum=std::numeric_limits<double>::infinity();
  if(preview.empty())return minimum;
  // Exact broad phase: the union of sphere volumes is contained in this AABB.
  // Its unsigned distance is a lower bound only for points OUTSIDE the box;
  // points inside must still be tested because signed clearance may be < 0.
  std::array<double,3> lower{{minimum,minimum,minimum}},upper{{-minimum,-minimum,-minimum}};
  for(const auto& s:preview){
    const double center[3]={s.x,s.y,s.z};
    for(int k=0;k<3;++k){lower[k]=std::min(lower[k],center[k]-s.radius);upper[k]=std::max(upper[k],center[k]+s.radius);}
  }
  for(const auto& p:points){
    // Ignore intentional current ground contacts; raised obstacles remain.
    if(p.z<=support_z+.03)continue;
    // The simulator emits scene returns only, so an intrusion into a current
    // approximate proxy is a real obstacle return, not robot self reflection.
    // Real self filtering needs separately verified geometry and is opt-in.
    if(filter_current_self_returns&&insideCurrentSelf(p,current))continue;
    const double coordinate[3]={p.x,p.y,p.z};double box_distance_squared=0.;
    for(int k=0;k<3;++k){const double delta=std::max({lower[k]-coordinate[k],0.,coordinate[k]-upper[k]});box_distance_squared+=delta*delta;}
    if(box_distance_squared>0.&&(minimum<=0.||box_distance_squared>=minimum*minimum))continue;
    for(const auto& s:preview){
      // distance(center)-radius cannot improve minimum when any axis alone
      // exceeds minimum+radius. The squared bound also avoids nearly all sqrt.
      const double bound=minimum+s.radius;
      if(bound<=0.)continue;
      const double dx=p.x-s.x,dy=p.y-s.y,dz=p.z-s.z;
      if(std::fabs(dx)>=bound||std::fabs(dy)>=bound||std::fabs(dz)>=bound)continue;
      const double squared=dx*dx+dy*dy+dz*dz;
      if(squared<bound*bound)minimum=std::sqrt(squared)-s.radius;
    }
  }return minimum;
}
inline double protectionScale(double clearance){return std::clamp((clearance-.03)/.07,0.,1.);}
}
```

---

## `src/go_planner_control/launch/safety_shield.launch`

```xml
<launch>
  <!-- Observation-only default. The separate Task15 closed-loop test launch
       explicitly enables experimental discrete-clearance candidate execution. -->
  <node pkg="go_planner_control" type="safety_shield_node" name="go_planner_safety_shield" output="screen">
    <param name="enable_actuation" value="false"/>
    <param name="max_speed_m_s" value="0.10"/>
  </node>
</launch>
```

---

## `src/go_planner_control/src/safety_shield_node.cpp`

```cpp
#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <vector>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <go_planner_common/payload_sampler.hpp>
#include <go_planner_common/robot_kinematics.cuh>
#include <go_planner_control/official_sdk_backend.hpp>
#include <go_planner_control/safety_core.hpp>

namespace {
using namespace go_planner_control;
class SafetyShieldNode {
 public:
  SafetyShieldNode():nh_(),pnh_("~"),enabled_(pnh_.param("enable_actuation",false)),backend_(nh_,enabled_){
    max_speed_=std::clamp(pnh_.param("max_speed_m_s",.15),0.,.25);
    nominal_height_=pnh_.param("nominal_base_height",.3921332061704855);
    max_trajectory_age_=std::clamp(pnh_.param("max_trajectory_age_s",.4),.10,.8);
    filter_current_self_returns_=pnh_.param("filter_current_self_returns",false);
    if(enabled_&&filter_current_self_returns_)throw std::runtime_error(
        "actuation with approximate current-self return filtering is not verified");
    const auto yaml=pnh_.param<std::string>("payload_yaml","");
    if(!yaml.empty()){
      payload_=go_planner_common::load_payload_yaml(yaml,pnh_.param<std::string>("payload_name","long_rod_1500"));
      payload_points_=go_planner_common::sample_payload_surface(payload_,96,.035);
    }else if(enabled_)throw std::runtime_error("enabled shield requires ~payload_yaml");
    cloud_sub_=nh_.subscribe("/cloud_registered",2,&SafetyShieldNode::cloudCallback,this);
    odom_sub_=nh_.subscribe("/lio/odom",10,&SafetyShieldNode::odomCallback,this);
    joints_sub_=nh_.subscribe("/joint_states",10,&SafetyShieldNode::jointsCallback,this);
    trajectory_sub_=nh_.subscribe("/planning/candidates/clearance_checked",2,&SafetyShieldNode::trajectoryCallback,this);
    goal_sub_=nh_.subscribe("/planning/goal_3d",2,&SafetyShieldNode::goalCallback,this);
    replan_pub_=nh_.advertise<std_msgs::Bool>("/planning/FORCE_REPLAN",1);
    state_pub_=nh_.advertise<std_msgs::String>("/planning/control/shield_state",1,true);
    timer_=nh_.createTimer(ros::Duration(.02),&SafetyShieldNode::timerCallback,this);
    ROS_WARN("Control %s: experimental discrete-clearance trajectories + raw-cloud shield; no continuous certificate.",enabled_?"enabled for isolated low-speed tests":"disabled");
  }
 private:
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg){
    if(msg->header.frame_id!="world"||!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.20)){
      have_cloud_=false;return;
    }
    std::vector<ShieldPoint> points;points.reserve(msg->width*msg->height);
    try{sensor_msgs::PointCloud2ConstIterator<float>x(*msg,"x"),y(*msg,"y"),z(*msg,"z");
      for(std::size_t i=0;i<static_cast<std::size_t>(msg->width)*msg->height;++i,++x,++y,++z)
        if(std::isfinite(*x)&&std::isfinite(*y)&&std::isfinite(*z))points.push_back({*x,*y,*z});
    }catch(const std::runtime_error&){have_cloud_=false;return;}
    if(points.empty()){have_cloud_=false;return;}
    points_.swap(points);cloud_stamp_=msg->header.stamp;have_cloud_=true;
  }
  void odomCallback(const nav_msgs::OdometryConstPtr& msg){
    const auto& p=msg->pose.pose.position;const auto& q=msg->pose.pose.orientation;
    if(msg->header.frame_id!="world"||msg->child_frame_id!="base"||
       !freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.15)||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
       !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w)||
       std::fabs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.05){have_odom_=false;return;}
    odom_=*msg;have_odom_=true;
  }
  void jointsCallback(const sensor_msgs::JointStateConstPtr& msg){
    if(!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.10)){have_joints_=false;return;}
    for(int j=0;j<6;++j){const auto it=std::find(msg->name.begin(),msg->name.end(),"piper_joint"+std::to_string(j+1));
      if(it==msg->name.end()||static_cast<std::size_t>(it-msg->name.begin())>=msg->position.size()){
        have_joints_=false;return;}
      const double value=msg->position[it-msg->name.begin()];if(!std::isfinite(value)){have_joints_=false;return;}arm_[j]=value;
    }
    joints_stamp_=msg->header.stamp;have_joints_=true;
  }
  void goalCallback(const geometry_msgs::PoseStampedConstPtr& msg){
    have_trajectory_=false;have_goal_=msg->header.frame_id=="world"&&std::isfinite(msg->pose.position.x)&&std::isfinite(msg->pose.position.y);
    if(have_goal_){goal_=*msg;goal_stamp_=ros::Time::now();}
  }
  void trajectoryCallback(const go_planner_msgs::WholeBodyTrajConstPtr& msg){
    std::string reason;
    if(!validTrajectory(*msg,reason)){rejection_=reason;return;}
    if(!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),max_trajectory_age_)){
      rejection_="stale_candidate";return;}
    if(have_goal_&&msg->header.stamp+ros::Duration(.02)<goal_stamp_){rejection_="candidate_before_goal";return;}
    if(msg->goal_generation<last_generation_||
       (msg->goal_generation==last_generation_&&msg->trajectory_id<=last_id_)){rejection_="out_of_order_candidate";return;}
    trajectory_=*msg;last_id_=msg->trajectory_id;last_generation_=msg->goal_generation;have_trajectory_=true;rejection_.clear();
  }
  std::vector<ShieldSphere> spheres(double x,double y,double z,double roll,double pitch,double yaw,const std::array<double,6>& arm) const{
    using namespace go_planner_common;std::vector<ShieldSphere> result;result.reserve(106);
    const auto base=from_xyz_rpy(x,y,z,roll,pitch,yaw);
    const auto add=[&](const Transform3d&t,double px,double py,double pz,double radius){
      result.push_back({t.v[0]*px+t.v[1]*py+t.v[2]*pz+t.v[3],t.v[4]*px+t.v[5]*py+t.v[6]*pz+t.v[7],t.v[8]*px+t.v[9]*py+t.v[10]*pz+t.v[11],radius});};
    for(int i=0;i<3;++i)add(base,(i-1)*.22,0,0,.26);
    Transform3d links[7];piper_fk_from_base(arm.data(),links);
    constexpr double radii[7]={.095,.060,.060,.055,.050,.045,.040};
    for(int i=0;i<7;++i)add(multiply(base,links[i]),0,0,0,radii[i]);
    const auto mount=from_xyz_rpy(payload_.mount_xyz[0],payload_.mount_xyz[1],payload_.mount_xyz[2],payload_.mount_rpy[0],payload_.mount_rpy[1],payload_.mount_rpy[2]);
    const auto payload=multiply(multiply(base,links[6]),mount);
    for(const auto& point:payload_points_)add(payload,point.xyz[0],point.xyz[1],point.xyz[2],point.radius);
    return result;
  }
  void publish(const std::string& reason,bool replan,double clearance=std::numeric_limits<double>::quiet_NaN()){
    std_msgs::Bool flag;flag.data=replan;replan_pub_.publish(flag);
    std_msgs::String state;std::ostringstream s;s<<std::setprecision(12)<<"reason="<<reason<<" experimental_discrete=true trajectory_id="<<(have_trajectory_?trajectory_.trajectory_id:0)
      <<" snapshot="<<(have_trajectory_?trajectory_.snapshot_version:0)
      <<" raw_preview_evaluated="<<(!std::isnan(clearance))<<" raw_preview_clearance=";
    // A freshness/candidate hold returns before the point-cloud preview. Do
    // not publish +inf as if that branch had established unlimited clearance.
    if(std::isnan(clearance))s<<"NOT_EVALUATED";else s<<clearance;
    s<<" speed="<<std::hypot(previous_.linear.x,previous_.linear.y)
      <<" stamp="<<ros::Time::now().toSec()<<" compute_ms="
      <<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-timer_started_).count()
      <<" cycle_ms="<<cycle_ms_<<" rejection="<<rejection_;state.data=s.str();state_pub_.publish(state);
  }
  void armCommand(const std::array<double,6>& q,const std::array<double,6>& velocity){
    if(!have_joints_)return;trajectory_msgs::JointTrajectory message;message.header.stamp=ros::Time::now();message.points.resize(1);
    for(int j=0;j<6;++j)message.joint_names.push_back("piper_joint"+std::to_string(j+1));
    auto& p=message.points.front();p.positions.assign(q.begin(),q.end());p.velocities.assign(velocity.begin(),velocity.end());p.time_from_start=ros::Duration(.02);
    std::string reason;backend_.sendArm(message,reason);
  }
  void halt(const std::string& reason,bool force=true,double clearance=std::numeric_limits<double>::quiet_NaN()){
    previous_=geometry_msgs::Twist{};std::string error;backend_.sendBase(previous_,error);
    if(have_joints_&&freshStamp(ros::Time::now().toSec(),joints_stamp_.toSec(),.08))armCommand(arm_,{});
    publish(reason,force,clearance);
  }
  void timerCallback(const ros::TimerEvent& event){
    const auto tick=std::chrono::steady_clock::now();
    cycle_ms_=last_tick_.time_since_epoch().count()==0?0.:std::chrono::duration<double,std::milli>(tick-last_tick_).count();
    last_tick_=timer_started_=tick;
    if(!enabled_){publish("disabled_no_actuation",false);return;}
    const double now=ros::Time::now().toSec();
    if(!have_cloud_||!freshStamp(now,cloud_stamp_.toSec(),.20)){halt("hold_cloud_stale");return;}
    if(!have_odom_||!freshStamp(now,odom_.header.stamp.toSec(),.15)){halt("hold_odom_stale");return;}
    if(!have_joints_||!freshStamp(now,joints_stamp_.toSec(),.08)){halt("hold_joints_stale");return;}
    const auto& position=odom_.pose.pose.position;
    if(have_goal_&&std::hypot(position.x-goal_.pose.position.x,position.y-goal_.pose.position.y)<=.05){
      have_trajectory_=false;halt("goal_reached",false);return;}
    if(!have_trajectory_||!freshStamp(now,trajectory_.header.stamp.toSec(),max_trajectory_age_)){
      halt("hold_candidate_stale_or_missing");return;}
    const double elapsed=std::max(0.,now-trajectory_.header.stamp.toSec());
    if(elapsed+.20>=trajectory_.points.size()*trajectory_.dt.toSec()){halt("hold_trajectory_suffix_exhausted");return;}
    tf2::Quaternion quaternion;tf2::fromMsg(odom_.pose.pose.orientation,quaternion);double roll,pitch,yaw;
    tf2::Matrix3x3(quaternion).getRPY(roll,pitch,yaw);
    const auto desired=trajectoryAt(trajectory_,elapsed);
    if(std::hypot(desired.x-position.x,desired.y-position.y)>.20||std::fabs(angleDifference(desired.yaw,yaw))>.35){
      halt("hold_trajectory_tracking_error");return;}
    for(int j=0;j<6;++j)if(std::fabs(desired.q[j]-arm_[j])>.25){halt("hold_arm_tracking_error");return;}
    const double dt=std::clamp((event.current_real-event.last_real).toSec(),.005,.05);
    geometry_msgs::Twist command;const double ex=desired.x-position.x,ey=desired.y-position.y;
    command.linear.x=desired.vx+1.2*(std::cos(yaw)*ex+std::sin(yaw)*ey);
    command.linear.y=desired.vy+1.2*(-std::sin(yaw)*ex+std::cos(yaw)*ey);
    command.angular.z=std::clamp(desired.wz+1.2*angleDifference(desired.yaw,yaw),-.5,.5);
    const double speed=std::hypot(command.linear.x,command.linear.y);
    if(speed>max_speed_){command.linear.x*=max_speed_/speed;command.linear.y*=max_speed_/speed;}
    const auto current=spheres(position.x,position.y,position.z,roll,pitch,yaw,arm_);
    std::vector<ShieldSphere> preview=current;
    for(int i=1;i<=4;++i){const auto next=trajectoryAt(trajectory_,elapsed+.05*i);
      std::array<double,6> q;std::copy(next.q.begin(),next.q.end(),q.begin());
      const auto future=spheres(next.x,next.y,next.hz+nominal_height_,roll,pitch,next.yaw,q);
      preview.insert(preview.end(),future.begin(),future.end());
    }
    const double nominal_clearance=rawPreviewClearance(points_,current,preview,position.z-nominal_height_,filter_current_self_returns_);
    double clearance=nominal_clearance,scale=protectionScale(clearance);
    if(scale==0.){halt("raw_cloud_below_clearance_force_replan",true,clearance);return;}
    const geometry_msgs::Twist requested=command;
    std::array<double,6> q,dq;
    bool accepted=false;
    for(int attempt=0;attempt<3;++attempt){
      // Protective scaling is coupled for base and arm; acceleration limiting
      // may still alter the path, so preview the FINAL values after all limits.
      command=requested;
      command.linear.x=previous_.linear.x+std::clamp(scale*requested.linear.x-previous_.linear.x,-.5*dt,.5*dt);
      command.linear.y=previous_.linear.y+std::clamp(scale*requested.linear.y-previous_.linear.y,-.5*dt,.5*dt);
      command.angular.z=previous_.angular.z+std::clamp(scale*requested.angular.z-previous_.angular.z,-.8*dt,.8*dt);
      for(int j=0;j<6;++j){dq[j]=scale*std::clamp(desired.dq[j]+2.*(desired.q[j]-arm_[j]),-.8,.8);q[j]=arm_[j]+dq[j]*dt;}
      std::vector<ShieldSphere> actual_preview=current;
      ShieldPose2d actual{position.x,position.y,yaw};
      // Include one control-cycle response delay as a second path, without
      // assuming instantaneous convergence to a newly ramped command.
      ShieldPose2d delayed=actual;
      for(int i=1;i<=8;++i){
        actual=advanceBodyCommand(actual,command.linear.x,command.linear.y,command.angular.z,.025);
        const auto& delayed_command=i==1?previous_:command;
        delayed=advanceBodyCommand(delayed,delayed_command.linear.x,delayed_command.linear.y,delayed_command.angular.z,.025);
        std::array<double,6> future_q;
        for(int j=0;j<6;++j)future_q[j]=arm_[j]+dq[j]*(.025*i);
        for(const auto& pose:{actual,delayed}){
          const auto future=spheres(pose.x,pose.y,position.z,roll,pitch,pose.yaw,future_q);
          actual_preview.insert(actual_preview.end(),future.begin(),future.end());
        }
      }
      clearance=std::min(nominal_clearance,rawPreviewClearance(points_,current,actual_preview,
          position.z-nominal_height_,filter_current_self_returns_));
      const double revised_scale=protectionScale(clearance);
      if(revised_scale<=0.){halt("raw_cloud_actual_command_below_clearance_force_replan",true,clearance);return;}
      if(revised_scale+1e-3<scale){scale=revised_scale;continue;}
      accepted=true;break;
    }
    if(!accepted){halt("raw_cloud_scaling_unsettled_force_replan",true,clearance);return;}
    previous_=command;std::string error;backend_.sendBase(command,error);armCommand(q,dq);
    publish(scale<1.?"raw_cloud_slowdown_force_replan":"tracking_discrete_candidate",scale<1.,clearance);
  }
  ros::NodeHandle nh_,pnh_;bool enabled_;OfficialSdkBackend backend_;
  double max_speed_{.15},nominal_height_{.3921332061704855},max_trajectory_age_{.4};
  ros::Subscriber cloud_sub_,odom_sub_,joints_sub_,trajectory_sub_,goal_sub_;ros::Publisher replan_pub_,state_pub_;ros::Timer timer_;
  nav_msgs::Odometry odom_;geometry_msgs::PoseStamped goal_;go_planner_msgs::WholeBodyTraj trajectory_;
  geometry_msgs::Twist previous_;std::vector<ShieldPoint> points_;std::array<double,6>arm_{};
  go_planner_common::PayloadGeometry payload_;std::vector<go_planner_common::PayloadSurfacePoint>payload_points_;
  ros::Time cloud_stamp_,joints_stamp_,goal_stamp_;bool have_cloud_{false},have_odom_{false},have_joints_{false},have_trajectory_{false},have_goal_{false};
  std::uint64_t last_id_{0},last_generation_{0};std::string rejection_;
  bool filter_current_self_returns_{false};double cycle_ms_{0.};
  std::chrono::steady_clock::time_point timer_started_,last_tick_;
};
}
int main(int argc,char** argv){ros::init(argc,argv,"go_planner_safety_shield");SafetyShieldNode node;ros::spin();return 0;}
```

---

## `src/go_planner_control/tests/test_safety_core.cpp`

```cpp
#include <gtest/gtest.h>
#include <random>
#include <go_planner_control/safety_core.hpp>
using namespace go_planner_control;
go_planner_msgs::WholeBodyTraj makeTrajectory(){
  go_planner_msgs::WholeBodyTraj t;t.header.frame_id="world";t.header.stamp=ros::Time(10);
  t.trajectory_id=1;t.dt=ros::Duration(.08);t.horizon_steps=3;t.points.resize(3);
  for(int i=0;i<3;++i){t.points[i].x=.1*.08*(i+1);t.points[i].vx=.1;t.points[i].q[0]=.2*.08*(i+1);t.points[i].dq[0]=.2;}return t;
}
TEST(ControlSafety,FreshnessRejectsFutureAndStale){
  EXPECT_TRUE(freshStamp(10.,9.95,.1));EXPECT_FALSE(freshStamp(10.,9.8,.1));
  EXPECT_FALSE(freshStamp(10.,10.03,.1));EXPECT_FALSE(freshStamp(10.,0.,.1));
}
TEST(ControlSafety,CandidateValidation){
  auto t=makeTrajectory();std::string reason;EXPECT_TRUE(validTrajectory(t,reason));
  t.points[1].vx=.3;EXPECT_FALSE(validTrajectory(t,reason));
  t=makeTrajectory();t.points[1].q[2]=std::numeric_limits<double>::quiet_NaN();EXPECT_FALSE(validTrajectory(t,reason));
}
TEST(ControlSafety,AfterStepMessageInterpolatesWithoutInitialJump){
  auto t=makeTrajectory();EXPECT_NEAR(trajectoryAt(t,0.).x,0.,1e-9);EXPECT_NEAR(trajectoryAt(t,0.).q[0],0.,1e-9);
  EXPECT_NEAR(trajectoryAt(t,.04).x,.004,1e-9);EXPECT_NEAR(trajectoryAt(t,.12).x,.012,1e-9);
  EXPECT_NEAR(trajectoryAt(t,.12).q[0],.024,1e-9);
}
TEST(ControlSafety,RawShieldIgnoresGroundAndExactSelfOnly){
  std::vector<ShieldSphere> current{{0,0,.4,.2}},future{{.1,0,.4,.2}};
  EXPECT_TRUE(std::isinf(rawPreviewClearance({{.1,0,0}},current,future,0)));
  EXPECT_TRUE(std::isinf(rawPreviewClearance({{0,0,.4}},current,future,0,true)));
  EXPECT_NEAR(rawPreviewClearance({{.32,0,.4}},current,future,0),.02,1e-9);
}
TEST(ControlSafety,IntrudingScenePointInsideSelfProxyIsNotMasked){
  std::vector<ShieldSphere> current{{0,0,.4,.2}},future{{.1,0,.4,.2}};
  EXPECT_LT(rawPreviewClearance({{0,0,.4}},current,future,0),.03);
}
TEST(ControlSafety,HardClearanceAndSmoothSlowdown){
  EXPECT_EQ(protectionScale(.029),0.);EXPECT_EQ(protectionScale(.03),0.);
  EXPECT_NEAR(protectionScale(.065),.5,1e-9);EXPECT_EQ(protectionScale(.2),1.);
}
TEST(ControlSafety,ActualLateralFeedbackHitsEvenWhenNominalStraightIsClear){
  const std::vector<ShieldPoint> obstacle{{0.,.14,.4}};
  const std::vector<ShieldSphere> current{{0.,0.,.4,.1}};
  const auto nominal=advanceBodyCommand({0,0,0},.15,0.,0.,.2);
  const auto corrected=advanceBodyCommand({0,0,0},0.,.15,0.,.2);
  EXPECT_GT(rawPreviewClearance(obstacle,current,{{nominal.x,nominal.y,.4,.1}},0),.03);
  EXPECT_LT(rawPreviewClearance(obstacle,current,{{corrected.x,corrected.y,.4,.1}},0),.03);
}
TEST(ControlSafety,ActualBodyCommandUsesMeasuredYawAndYawRate){
  const auto rotated=advanceBodyCommand({0,0,1.5707963267948966},.1,0.,0.,1.);
  EXPECT_NEAR(rotated.x,0.,1e-10);EXPECT_NEAR(rotated.y,.1,1e-10);
  const auto turning=advanceBodyCommand({0,0,0},1.,0.,1.,1.5707963267948966);
  EXPECT_NEAR(turning.x,1.,1e-10);EXPECT_NEAR(turning.y,1.,1e-10);
}
TEST(ControlSafety,ExactBroadphaseMatchesExhaustiveIncludingSignedDistances){
  std::mt19937 generator(73421);
  std::uniform_real_distribution<double> center(-2.,2.),point(-8.,8.),radius(.02,.4);
  for(int fixture=0;fixture<80;++fixture){
    std::vector<ShieldSphere> spheres;std::vector<ShieldPoint> points;
    for(int i=0;i<40;++i)spheres.push_back({center(generator),center(generator),center(generator),radius(generator)});
    for(int i=0;i<100;++i)points.push_back({point(generator),point(generator),point(generator)});
    if(fixture%2==0){const auto& s=spheres[fixture%40];points.push_back({s.x,s.y,s.z});}
    double exhaustive=std::numeric_limits<double>::infinity();
    for(const auto& p:points)for(const auto& s:spheres)exhaustive=std::min(exhaustive,surfaceDistance(p,s));
    const double optimized=rawPreviewClearance(points,{},spheres,-100.);
    EXPECT_NEAR(optimized,exhaustive,1e-12)<<"fixture="<<fixture;
    EXPECT_EQ(optimized<.03,exhaustive<.03);
    EXPECT_NEAR(protectionScale(optimized),protectionScale(exhaustive),1e-12);
  }
}
TEST(ControlSafety,ExactBroadphaseDoesNotPruneDeeperPenetrationInsideAabb){
  const std::vector<ShieldSphere> spheres{{0,0,1,.1},{1,0,1,.4}};
  const std::vector<ShieldPoint> points{{0,0,1},{1,0,1},{50,50,50}};
  EXPECT_NEAR(rawPreviewClearance(points,{},spheres,0.),-.4,1e-12);
  EXPECT_TRUE(std::isinf(rawPreviewClearance(points,{}, {},0.)));
}
int main(int argc,char** argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
```

---

## `src/go_planner_bringup/CMakeLists.txt`

```cmake
cmake_minimum_required(VERSION 3.0.2)
project(go_planner_bringup)
find_package(catkin REQUIRED)
catkin_package()
```

---

## `src/go_planner_bringup/launch/task15_candidate_preview.launch`

```xml
<launch>
  <arg name="difficulty" default="easy"/>
  <arg name="seed" default="0"/>
  <arg name="start_rviz" default="true"/>
  <include file="$(find go_planner_sim_assets)/launch/task15_candidate_preview.launch">
    <arg name="difficulty" value="$(arg difficulty)"/>
    <arg name="seed" value="$(arg seed)"/>
  </include>
  <node if="$(arg start_rviz)" pkg="rviz" type="rviz" name="go_planner_rviz"
        args="-d $(find go_planner_bringup)/rviz/go_planner_preview.rviz" output="screen"/>
</launch>
```
