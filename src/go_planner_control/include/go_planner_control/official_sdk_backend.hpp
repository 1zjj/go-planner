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
