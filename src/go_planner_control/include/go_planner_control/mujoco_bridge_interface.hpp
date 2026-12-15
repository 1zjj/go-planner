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
