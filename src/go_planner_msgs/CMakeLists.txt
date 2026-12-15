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
