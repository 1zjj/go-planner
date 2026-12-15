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
