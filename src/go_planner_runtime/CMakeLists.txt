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
