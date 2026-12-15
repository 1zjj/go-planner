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
    if(std::fabs(a[axis]-b[axis])>std::max(.22,.55*std::max(a[axis],b[axis])))return false;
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
