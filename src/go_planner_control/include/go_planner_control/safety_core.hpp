#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <go_planner_msgs/WholeBodyTraj.h>
namespace go_planner_control {
constexpr double kCloudFreshnessS = 0.35;
inline double angleDifference(double a,double b){return std::atan2(std::sin(a-b),std::cos(a-b));}
inline bool freshStamp(double now,double stamp,double maximum_age){
  return std::isfinite(now)&&std::isfinite(stamp)&&stamp>0.&&now-stamp>=-.02&&now-stamp<=maximum_age;
}
inline bool hasNonUniformTimes(const go_planner_msgs::WholeBodyTraj& trajectory){
  return !trajectory.points.empty()&&trajectory.points.back().time_from_start>0.;
}
inline double trajectoryDuration(const go_planner_msgs::WholeBodyTraj& trajectory){
  if(trajectory.points.empty())return 0.;
  return hasNonUniformTimes(trajectory)?trajectory.points.back().time_from_start:
      trajectory.points.size()*trajectory.dt.toSec();
}
inline bool validTrajectory(const go_planner_msgs::WholeBodyTraj& trajectory,std::string& reason){
  if(trajectory.header.frame_id!="world"||trajectory.header.stamp.isZero()||trajectory.trajectory_id==0||
     trajectory.points.empty()||trajectory.horizon_steps!=trajectory.points.size()||
     trajectory.dt.toSec()<.01||trajectory.dt.toSec()>.20){reason="invalid_trajectory_metadata";return false;}
  const bool explicit_times=hasNonUniformTimes(trajectory);
  double prev_t=0.;
  for(const auto& p:trajectory.points){
    for(double v:{p.x,p.y,p.yaw,p.hz,p.vx,p.vy,p.wz,p.dhz})
      if(!std::isfinite(v)){reason="nonfinite_trajectory";return false;}
    if(!std::isfinite(p.time_from_start)||p.time_from_start<0.){
      reason="invalid_trajectory_metadata";return false;}
    if(explicit_times){
      const double step_dt=p.time_from_start-prev_t;
      if(step_dt<.01-1e-9||step_dt>.35+1e-9){reason="invalid_trajectory_metadata";return false;}
      prev_t=p.time_from_start;
    }else if(p.time_from_start>0.){
      reason="invalid_trajectory_metadata";return false;
    }
    for(int i=0;i<6;++i)if(!std::isfinite(p.q[i])||!std::isfinite(p.dq[i])){
      reason="nonfinite_trajectory";return false;}
    const double planar=std::hypot(p.vx,p.vy);
    const bool forward_over=(p.vx>=0.&&planar>.251);
    const bool reverse_over=(p.vx<0.&&(p.vx<-.301||planar>.351));
    if(forward_over||reverse_over||std::fabs(p.wz)>.801){reason="trajectory_velocity_limit";return false;}
    for(double v:p.dq)if(std::fabs(v)>1.501){reason="trajectory_joint_velocity_limit";return false;}
  }
  reason="discrete_clearance_candidate";return true;
}
// Points represent states AFTER each step; reconstruct the first interval explicitly.
inline go_planner_msgs::WholeBodyTrajPoint trajectoryAt(const go_planner_msgs::WholeBodyTraj& trajectory,double elapsed){
  const double t_q=std::max(0.,elapsed);
  if(hasNonUniformTimes(trajectory)){
    const double t0=trajectory.points.front().time_from_start;
    if(t_q<=t0){auto p=trajectory.points.front();const double back=t0-t_q;
      p.yaw-=p.wz*back;const double c=std::cos(p.yaw),s=std::sin(p.yaw);
      p.x-=(c*p.vx-s*p.vy)*back;p.y-=(s*p.vx+c*p.vy)*back;
      for(int j=0;j<6;++j)p.q[j]-=p.dq[j]*back;return p;}
    if(t_q>=trajectory.points.back().time_from_start)return trajectory.points.back();
    std::size_t second=1;
    while(second+1<trajectory.points.size()&&trajectory.points[second].time_from_start<t_q)++second;
    const std::size_t first=second-1;
    const auto& a=trajectory.points[first];const auto& b=trajectory.points[second];
    const double span=std::max(1e-9,b.time_from_start-a.time_from_start);
    const double f=std::clamp((t_q-a.time_from_start)/span,0.,1.);
    auto p=a;
    p.x=a.x+f*(b.x-a.x);p.y=a.y+f*(b.y-a.y);p.hz=a.hz+f*(b.hz-a.hz);p.yaw=a.yaw+f*angleDifference(b.yaw,a.yaw);
    p.vx=b.vx;p.vy=b.vy;p.wz=b.wz;p.time_from_start=t_q;
    for(int j=0;j<6;++j){p.q[j]=a.q[j]+f*(b.q[j]-a.q[j]);p.dq[j]=b.dq[j];}return p;
  }
  const double dt=trajectory.dt.toSec(),u=t_q/dt;
  if(u<=1.){auto p=trajectory.points.front();const double back=(1.-u)*dt;
    p.yaw-=p.wz*back;const double c=std::cos(p.yaw),s=std::sin(p.yaw);
    p.x-=(c*p.vx-s*p.vy)*back;p.y-=(s*p.vx+c*p.vy)*back;
    for(int j=0;j<6;++j)p.q[j]-=p.dq[j]*back;return p;}
  const std::size_t first=std::min<std::size_t>(static_cast<std::size_t>(u)-1,trajectory.points.size()-1);
  const std::size_t second=std::min(first+1,trajectory.points.size()-1);const double f=std::clamp(u-1.-first,0.,1.);
  const auto& a=trajectory.points[first];const auto& b=trajectory.points[second];auto p=a;
  p.x=a.x+f*(b.x-a.x);p.y=a.y+f*(b.y-a.y);p.hz=a.hz+f*(b.hz-a.hz);p.yaw=a.yaw+f*angleDifference(b.yaw,a.yaw);
  p.vx=b.vx;p.vy=b.vy;p.wz=b.wz;
  for(int j=0;j<6;++j){p.q[j]=a.q[j]+f*(b.q[j]-a.q[j]);p.dq[j]=b.dq[j];}return p;
}
struct ShieldPoint {double x,y,z;};
struct ShieldSphere {double x,y,z,radius;};
struct ShieldPose2d {double x,y,yaw;};
// Exact planar constant-body-twist integration, including lateral correction
// and yaw. This models the command actually emitted, not its nominal source.
inline ShieldPose2d advanceBodyCommand(ShieldPose2d pose,double vx,double vy,double wz,double dt){
  double bx=vx*dt,by=vy*dt;
  if(std::fabs(wz)>1e-8){
    const double theta=wz*dt,s=std::sin(theta),c=std::cos(theta);
    bx=(vx*s+vy*(c-1.))/wz;by=(vx*(1.-c)+vy*s)/wz;
  }
  const double c=std::cos(pose.yaw),s=std::sin(pose.yaw);
  pose.x+=c*bx-s*by;pose.y+=s*bx+c*by;pose.yaw+=wz*dt;return pose;
}
inline double surfaceDistance(const ShieldPoint& p,const ShieldSphere& s){
  return std::sqrt((p.x-s.x)*(p.x-s.x)+(p.y-s.y)*(p.y-s.y)+(p.z-s.z)*(p.z-s.z))-s.radius;
}
inline bool insideCurrentSelf(const ShieldPoint& p,const std::vector<ShieldSphere>& self){
  for(const auto& s:self)if(surfaceDistance(p,s)<=0.)return true;return false;
}
// Raw-return preview only. Absence of returns is NOT certified free space.
inline double rawPreviewClearance(const std::vector<ShieldPoint>& points,const std::vector<ShieldSphere>& current,
    const std::vector<ShieldSphere>& preview,double support_z,bool filter_current_self_returns=false){
  double minimum=std::numeric_limits<double>::infinity();
  if(preview.empty())return minimum;
  // Exact broad phase: the union of sphere volumes is contained in this AABB.
  // Its unsigned distance is a lower bound only for points OUTSIDE the box;
  // points inside must still be tested because signed clearance may be < 0.
  std::array<double,3> lower{{minimum,minimum,minimum}},upper{{-minimum,-minimum,-minimum}};
  for(const auto& s:preview){
    const double center[3]={s.x,s.y,s.z};
    for(int k=0;k<3;++k){lower[k]=std::min(lower[k],center[k]-s.radius);upper[k]=std::max(upper[k],center[k]+s.radius);}
  }
  for(const auto& p:points){
    // Ignore intentional current ground contacts; raised obstacles remain.
    if(p.z<=support_z+.03)continue;
    // The simulator emits scene returns only, so an intrusion into a current
    // approximate proxy is a real obstacle return, not robot self reflection.
    // Real self filtering needs separately verified geometry and is opt-in.
    if(filter_current_self_returns&&insideCurrentSelf(p,current))continue;
    const double coordinate[3]={p.x,p.y,p.z};double box_distance_squared=0.;
    for(int k=0;k<3;++k){const double delta=std::max({lower[k]-coordinate[k],0.,coordinate[k]-upper[k]});box_distance_squared+=delta*delta;}
    if(box_distance_squared>0.&&(minimum<=0.||box_distance_squared>=minimum*minimum))continue;
    for(const auto& s:preview){
      // distance(center)-radius cannot improve minimum when any axis alone
      // exceeds minimum+radius. The squared bound also avoids nearly all sqrt.
      const double bound=minimum+s.radius;
      if(bound<=0.)continue;
      const double dx=p.x-s.x,dy=p.y-s.y,dz=p.z-s.z;
      if(std::fabs(dx)>=bound||std::fabs(dy)>=bound||std::fabs(dz)>=bound)continue;
      const double squared=dx*dx+dy*dy+dz*dz;
      if(squared<bound*bound)minimum=std::sqrt(squared)-s.radius;
    }
  }return minimum;
}
// Decouple < 0.03 m hard-stop redline (strictly 0.0, including NaN) from executable
// slow-crawl floor in [0.03, 0.10) m ([0.25, 1.0]) so legal narrow-gap commands never
// collapse below actuator deadbands.
inline double protectionScale(double clearance){
  if(!(clearance>=.03))return 0.;
  if(clearance>=.10)return 1.;
  return .25+.75*(clearance-.03)/.07;
}
// Low-speed startup escape criterion when starting from rest/near-rest while
// grazing < 3 cm: allow escape only if the 0.20 s end pose strictly increases
// clearance by > 3 mm AND intermediate poses do not deepen penetration (> 2 mm).
inline bool startupEscapeAllowed(bool from_rest,double current_clearance,
    double preview_min_clearance,double preview_end_clearance){
  return from_rest&&current_clearance<.03&&
         preview_end_clearance>current_clearance+.003&&
         preview_min_clearance>=current_clearance-.002;
}
// Keep verified startup escape active across consecutive ticks while pulling
// out from < 3 cm, PROVIDED clearance never drops > 5 mm below the best
// clearance reached since escape began (monotone progress guard).
inline bool startupEscapeEligible(bool from_rest,bool in_startup_escape,
    double current_clearance,double escape_floor){
  if(!(current_clearance<.03))return false;
  if(from_rest)return true;
  return in_startup_escape&&current_clearance>=escape_floor-.005;
}
// Decouple arm joint velocity scaling from base slowdown in [0.03, 0.10) m so
// posture folding stays brisk while base speed scales in [0.25, 1.0). Still 100%
// subject to the 0.20 s 106-sphere >= 3 cm raw-cloud preview (reverts to coupled
// base_scale if preview fails or during < 3 cm startup escape / task15 floor=0).
inline double slowdownArmScale(double base_scale,double arm_scale_floor,
    bool startup_escape_mode,bool allow_arm_boost){
  if(startup_escape_mode||!allow_arm_boost||!(arm_scale_floor>0.)||
     !(base_scale>=.25&&base_scale<1.))return base_scale;
  return std::max(base_scale,std::clamp(arm_scale_floor,0.,1.));
}
// Minimum executable angular velocity floor during verified raw_cloud_startup_escape
// pure in-place turns (|vx| < 0.015 m/s, intentional |wz| >= 0.045 rad/s) so wheel-leg
// stiction never deadlocks escape while ignoring creeping turns and small jitter.
inline double applyStartupEscapeWzFloor(double vx,double wz,
    double min_effective_wz=.18,double max_wz=.50){
  if(std::fabs(vx)>=.015||std::fabs(wz)<.045)return std::clamp(wz,-max_wz,max_wz);
  const double floor_mag=std::min(min_effective_wz,max_wz);
  if(std::fabs(wz)>=floor_mag)return std::clamp(wz,-max_wz,max_wz);
  return std::copysign(floor_mag,wz);
}
}
