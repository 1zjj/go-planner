cmake_minimum_required(VERSION 3.0.2)
project(go_planner_sim_assets)
find_package(catkin REQUIRED COMPONENTS rospy roscpp tf tf2_ros diagnostic_msgs
  geometry_msgs nav_msgs sensor_msgs std_msgs visualization_msgs livox_ros_driver fast_lio go_local_description)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS rospy tf tf2_ros diagnostic_msgs geometry_msgs nav_msgs
  sensor_msgs std_msgs visualization_msgs livox_ros_driver fast_lio go_local_description)
catkin_install_python(PROGRAMS
  scripts/mid360_sim.py scripts/fastlio_world_bridge.py scripts/go2w_move_bridge.py
  scripts/go2w_kinematic_sim.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch config worlds scenarios
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
