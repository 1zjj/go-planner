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
