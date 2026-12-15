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
