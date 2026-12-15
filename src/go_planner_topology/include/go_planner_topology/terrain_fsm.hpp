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
