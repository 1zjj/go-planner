#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <iomanip>
#include <sstream>
#include <vector>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <go_planner_common/payload_sampler.hpp>
#include <go_planner_common/robot_kinematics.cuh>
#include <go_planner_control/official_sdk_backend.hpp>
#include <go_planner_control/safety_core.hpp>

namespace {
using namespace go_planner_control;
class SafetyShieldNode {
 public:
  SafetyShieldNode():nh_(),pnh_("~"),enabled_(pnh_.param("enable_actuation",false)),backend_(nh_,enabled_){
    max_speed_=std::clamp(pnh_.param("max_speed_m_s",.15),0.,.30);
    max_reverse_speed_=std::clamp(pnh_.param("max_reverse_speed_m_s",.30),0.,.35);
    max_yaw_rate_=std::clamp(pnh_.param("max_yaw_rate_rad_s",.50),.10,1.0);
    max_arm_vel_=std::clamp(pnh_.param("max_arm_vel_rad_s",.80),.10,1.50);
    max_base_accel_=std::clamp(pnh_.param("max_base_accel_m_s2",.50),.10,2.0);
    max_yaw_accel_=std::clamp(pnh_.param("max_yaw_accel_rad_s2",.80),.10,3.0);
    max_arm_accel_=std::clamp(pnh_.param("max_arm_accel_rad_s2",2.0),.20,6.0);
    slowdown_arm_scale_floor_=std::clamp(pnh_.param("slowdown_arm_scale_floor",0.),0.,1.);
    nominal_height_=pnh_.param("nominal_base_height",.3921332061704855);
    max_trajectory_age_=std::clamp(pnh_.param("max_trajectory_age_s",.4),.10,.8);
    filter_current_self_returns_=pnh_.param("filter_current_self_returns",false);
    if(enabled_&&filter_current_self_returns_)throw std::runtime_error(
        "actuation with approximate current-self return filtering is not verified");
    const auto yaml=pnh_.param<std::string>("payload_yaml","");
    if(!yaml.empty()){
      payload_=go_planner_common::load_payload_yaml(yaml,pnh_.param<std::string>("payload_name","long_rod_1500"));
      payload_points_=go_planner_common::sample_payload_surface(payload_,96,.035);
    }else if(enabled_)throw std::runtime_error("enabled shield requires ~payload_yaml");
    cloud_sub_=nh_.subscribe("/cloud_registered",2,&SafetyShieldNode::cloudCallback,this);
    odom_sub_=nh_.subscribe("/lio/odom",10,&SafetyShieldNode::odomCallback,this);
    joints_sub_=nh_.subscribe("/joint_states",10,&SafetyShieldNode::jointsCallback,this);
    trajectory_sub_=nh_.subscribe("/planning/candidates/clearance_checked",2,&SafetyShieldNode::trajectoryCallback,this);
    goal_sub_=nh_.subscribe("/planning/goal_3d",2,&SafetyShieldNode::goalCallback,this);
    replan_pub_=nh_.advertise<std_msgs::Bool>("/planning/FORCE_REPLAN",1);
    state_pub_=nh_.advertise<std_msgs::String>("/planning/control/shield_state",1,true);
    timer_=nh_.createTimer(ros::Duration(.02),&SafetyShieldNode::timerCallback,this);
    ROS_WARN("Control %s: experimental discrete-clearance trajectories + raw-cloud shield; no continuous certificate.",enabled_?"enabled for isolated low-speed tests":"disabled");
  }
 private:
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg){
    if(msg->header.frame_id!="world"||!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),kCloudFreshnessS)){
      have_cloud_=false;return;
    }
    std::vector<ShieldPoint> points;points.reserve(msg->width*msg->height);
    try{sensor_msgs::PointCloud2ConstIterator<float>x(*msg,"x"),y(*msg,"y"),z(*msg,"z");
      for(std::size_t i=0;i<static_cast<std::size_t>(msg->width)*msg->height;++i,++x,++y,++z)
        if(std::isfinite(*x)&&std::isfinite(*y)&&std::isfinite(*z))points.push_back({*x,*y,*z});
    }catch(const std::runtime_error&){have_cloud_=false;return;}
    if(points.empty()){have_cloud_=false;return;}
    points_.swap(points);cloud_stamp_=msg->header.stamp;have_cloud_=true;
  }
  void odomCallback(const nav_msgs::OdometryConstPtr& msg){
    const auto& p=msg->pose.pose.position;const auto& q=msg->pose.pose.orientation;
    if(msg->header.frame_id!="world"||msg->child_frame_id!="base"||
       !freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.15)||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
       !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w)||
       std::fabs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.05){have_odom_=false;return;}
    odom_=*msg;have_odom_=true;
  }
  void jointsCallback(const sensor_msgs::JointStateConstPtr& msg){
    if(!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.10)){have_joints_=false;return;}
    for(int j=0;j<6;++j){const auto it=std::find(msg->name.begin(),msg->name.end(),"piper_joint"+std::to_string(j+1));
      if(it==msg->name.end()||static_cast<std::size_t>(it-msg->name.begin())>=msg->position.size()){
        have_joints_=false;return;}
      const double value=msg->position[it-msg->name.begin()];if(!std::isfinite(value)){have_joints_=false;return;}arm_[j]=value;
    }
    joints_stamp_=msg->header.stamp;have_joints_=true;
  }
  void goalCallback(const geometry_msgs::PoseStampedConstPtr& msg){
    have_trajectory_=false;have_goal_=msg->header.frame_id=="world"&&std::isfinite(msg->pose.position.x)&&std::isfinite(msg->pose.position.y);
    if(have_goal_){goal_=*msg;goal_stamp_=ros::Time::now();}
  }
  void trajectoryCallback(const go_planner_msgs::WholeBodyTrajConstPtr& msg){
    std::string reason;
    if(!validTrajectory(*msg,reason)){rejection_=reason;return;}
    if(!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),max_trajectory_age_)){
      rejection_="stale_candidate";return;}
    if(have_goal_&&msg->header.stamp+ros::Duration(.02)<goal_stamp_){rejection_="candidate_before_goal";return;}
    if(msg->goal_generation<last_generation_||
       (msg->goal_generation==last_generation_&&msg->trajectory_id<=last_id_)){rejection_="out_of_order_candidate";return;}
    trajectory_=*msg;last_id_=msg->trajectory_id;last_generation_=msg->goal_generation;have_trajectory_=true;rejection_.clear();
  }
  std::vector<ShieldSphere> spheres(double x,double y,double z,double roll,double pitch,double yaw,const std::array<double,6>& arm) const{
    using namespace go_planner_common;std::vector<ShieldSphere> result;result.reserve(106);
    const auto base=from_xyz_rpy(x,y,z,roll,pitch,yaw);
    const auto add=[&](const Transform3d&t,double px,double py,double pz,double radius){
      result.push_back({t.v[0]*px+t.v[1]*py+t.v[2]*pz+t.v[3],t.v[4]*px+t.v[5]*py+t.v[6]*pz+t.v[7],t.v[8]*px+t.v[9]*py+t.v[10]*pz+t.v[11],radius});};
    for(int i=0;i<3;++i)add(base,(i-1)*.22,0,0,.26);
    Transform3d links[7];piper_fk_from_base(arm.data(),links);
    constexpr double radii[7]={.095,.060,.060,.055,.050,.045,.040};
    for(int i=0;i<7;++i)add(multiply(base,links[i]),0,0,0,radii[i]);
    const auto mount=from_xyz_rpy(payload_.mount_xyz[0],payload_.mount_xyz[1],payload_.mount_xyz[2],payload_.mount_rpy[0],payload_.mount_rpy[1],payload_.mount_rpy[2]);
    const auto payload=multiply(multiply(base,links[6]),mount);
    for(const auto& point:payload_points_)add(payload,point.xyz[0],point.xyz[1],point.xyz[2],point.radius);
    return result;
  }
  void publish(const std::string& reason,bool replan,double clearance=std::numeric_limits<double>::quiet_NaN()){
    std_msgs::Bool flag;flag.data=replan;replan_pub_.publish(flag);
    std_msgs::String state;std::ostringstream s;s<<std::setprecision(12)<<"reason="<<reason<<" experimental_discrete=true trajectory_id="<<(have_trajectory_?trajectory_.trajectory_id:0)
      <<" snapshot="<<(have_trajectory_?trajectory_.snapshot_version:0)
      <<" raw_preview_evaluated="<<(!std::isnan(clearance))<<" raw_preview_clearance=";
    // A freshness/candidate hold returns before the point-cloud preview. Do
    // not publish +inf as if that branch had established unlimited clearance.
    if(std::isnan(clearance))s<<"NOT_EVALUATED";else s<<clearance;
    s<<" speed="<<std::hypot(previous_.linear.x,previous_.linear.y)
      <<" stamp="<<ros::Time::now().toSec()<<" compute_ms="
      <<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-timer_started_).count()
      <<" cycle_ms="<<cycle_ms_<<" rejection="<<rejection_;state.data=s.str();state_pub_.publish(state);
  }
  void armCommand(const std::array<double,6>& q,const std::array<double,6>& velocity){
    if(!have_joints_)return;trajectory_msgs::JointTrajectory message;message.header.stamp=ros::Time::now();message.points.resize(1);
    for(int j=0;j<6;++j)message.joint_names.push_back("piper_joint"+std::to_string(j+1));
    auto& p=message.points.front();p.positions.assign(q.begin(),q.end());p.velocities.assign(velocity.begin(),velocity.end());p.time_from_start=ros::Duration(.02);
    std::string reason;backend_.sendArm(message,reason);
  }
  void halt(const std::string& reason,bool force=true,double clearance=std::numeric_limits<double>::quiet_NaN()){
    previous_=geometry_msgs::Twist{};previous_dq_.fill(0.0);in_startup_escape_=false;startup_escape_floor_=0.;std::string error;backend_.sendBase(previous_,error);
    if(have_joints_&&freshStamp(ros::Time::now().toSec(),joints_stamp_.toSec(),.08))armCommand(arm_,{});
    publish(reason,force,clearance);
  }
  void timerCallback(const ros::TimerEvent& event){
    const auto tick=std::chrono::steady_clock::now();
    cycle_ms_=last_tick_.time_since_epoch().count()==0?0.:std::chrono::duration<double,std::milli>(tick-last_tick_).count();
    last_tick_=timer_started_=tick;
    if(!enabled_){publish("disabled_no_actuation",false);return;}
    const double now=ros::Time::now().toSec();
    if(!have_cloud_||!freshStamp(now,cloud_stamp_.toSec(),kCloudFreshnessS)){halt("hold_cloud_stale");return;}
    if(!have_odom_||!freshStamp(now,odom_.header.stamp.toSec(),.15)){halt("hold_odom_stale");return;}
    if(!have_joints_||!freshStamp(now,joints_stamp_.toSec(),.08)){halt("hold_joints_stale");return;}
    const auto& position=odom_.pose.pose.position;
    tf2::Quaternion quaternion;tf2::fromMsg(odom_.pose.pose.orientation,quaternion);double roll,pitch,yaw;
    tf2::Matrix3x3(quaternion).getRPY(roll,pitch,yaw);
    const auto current=spheres(position.x,position.y,position.z,roll,pitch,yaw,arm_);
    const double current_clearance=rawPreviewClearance(
        points_,current,current,position.z-nominal_height_,filter_current_self_returns_);
    if(have_goal_&&std::hypot(position.x-goal_.pose.position.x,position.y-goal_.pose.position.y)<=.05){
      const bool hazard=current_clearance<.10;
      if(!hazard)have_trajectory_=false;
      halt(current_clearance<.03?"raw_cloud_stationary_below_clearance_force_replan":"goal_reached",
           hazard,current_clearance);
      return;
    }
    if(!have_trajectory_||!freshStamp(now,trajectory_.header.stamp.toSec(),max_trajectory_age_)){
      const bool hazard=current_clearance<.03;
      halt(hazard?"hold_candidate_stale_raw_hazard_force_replan":"hold_candidate_stale_or_missing",
           true,current_clearance);
      return;
    }
    const double elapsed=std::max(0.,now-trajectory_.header.stamp.toSec());
    if(elapsed+.20>=trajectoryDuration(trajectory_)){
      halt("hold_trajectory_suffix_exhausted",true,current_clearance);return;}
    const auto desired=trajectoryAt(trajectory_,elapsed);
    if(std::hypot(desired.x-position.x,desired.y-position.y)>.20||std::fabs(angleDifference(desired.yaw,yaw))>.35){
      halt("hold_trajectory_tracking_error",true,current_clearance);return;}
    for(int j=0;j<6;++j)if(std::fabs(desired.q[j]-arm_[j])>.25){
      halt("hold_arm_tracking_error",true,current_clearance);return;}
    const double dt=std::clamp((event.current_real-event.last_real).toSec(),.005,.05);
    geometry_msgs::Twist command;const double ex=desired.x-position.x,ey=desired.y-position.y;
    const double e_lon=std::cos(yaw)*ex+std::sin(yaw)*ey;
    const double e_lat=-std::sin(yaw)*ex+std::cos(yaw)*ey;
    command.linear.x=desired.vx+1.2*e_lon;
    command.linear.y=0.0;
    double wz_lat=0.0;
    if(std::fabs(desired.vx)>=.02){
      const double lat_sign=(desired.vx>=0.)?1.:-1.;
      wz_lat=std::clamp(lat_sign*1.0*e_lat,-.30,.30);
    }
    command.angular.z=std::clamp(desired.wz+1.2*angleDifference(desired.yaw,yaw)+wz_lat,-max_yaw_rate_,max_yaw_rate_);
    const double speed=std::fabs(command.linear.x);
    const double speed_cap=(command.linear.x<-1e-4)?std::max(max_speed_,max_reverse_speed_):max_speed_;
    if(speed>speed_cap){command.linear.x*=speed_cap/speed;}
    const bool from_rest=(std::fabs(previous_.linear.x)<.02&&std::fabs(previous_.angular.z)<.05);
    // Once a verified < 3 cm startup escape begins from rest, keep escape eligibility active
    // across consecutive ticks while current_clearance < 0.03 m AND clearance does not drop
    // > 5 mm below the monotone floor reached so far (every tick still strictly re-verifies
    // end > cur + 3 mm && min >= cur - 2 mm) so the shield never kills its own pull-back
    // when |vx| ramps above 0.02 m/s, yet immediately halts if clearance degrades.
    const bool startup_escape_eligible=startupEscapeEligible(
        from_rest,in_startup_escape_,current_clearance,startup_escape_floor_);
    std::vector<ShieldSphere> nominal_future;
    nominal_future.reserve(current.size() * 4);
    std::vector<ShieldSphere> nominal_end;
    for(int i=1;i<=4;++i){const auto next=trajectoryAt(trajectory_,elapsed+.05*i);
      std::array<double,6> q;std::copy(next.q.begin(),next.q.end(),q.begin());
      const auto future=spheres(next.x,next.y,next.hz+nominal_height_,roll,pitch,next.yaw,q);
      nominal_future.insert(nominal_future.end(),future.begin(),future.end());
      if(i==4)nominal_end=future;
    }
    const double nominal_future_clearance=rawPreviewClearance(points_,current,nominal_future,position.z-nominal_height_,filter_current_self_returns_);
    const double nominal_end_clearance=rawPreviewClearance(points_,current,nominal_end,position.z-nominal_height_,filter_current_self_returns_);
    // If the nominal trajectory strictly escapes away from a close raw obstacle
    // while keeping all future preview poses >= 0.03 m (or safely pulling away
    // from rest without deepening penetration), do not trap the robot in halt().
    const bool nominal_escaping=(nominal_future_clearance>current_clearance+.003&&nominal_future_clearance>=.03);
    const bool nominal_startup_escape=startupEscapeAllowed(startup_escape_eligible,current_clearance,
        nominal_future_clearance,nominal_end_clearance);
    const double nominal_clearance=nominal_escaping?nominal_future_clearance:std::min(current_clearance,nominal_future_clearance);
    double clearance=nominal_clearance,scale=protectionScale(clearance);
    if(nominal_startup_escape)scale=std::max(scale,.35);
    if(scale==0.){halt("raw_cloud_below_clearance_force_replan",true,clearance);return;}
    const geometry_msgs::Twist requested=command;
    std::array<double,6> q,dq;
    bool accepted=false;
    bool used_startup_escape=false;
    bool allow_wz_boost=true;
    bool allow_arm_boost=true;
    for(int attempt=0;attempt<5;++attempt){
      // Protective scaling is coupled for base and arm; in [0.03, 0.10) m slowdown
      // an optional arm_scale floor keeps posture folding brisk while EVERY candidate
      // still passes the full 0.20 s 106-sphere >= 3 cm raw-cloud preview below.
      const bool startup_escape_mode=(startup_escape_eligible&&current_clearance<.03);
      command=requested;
      const double target_vx=scale*requested.linear.x;
      const double raw_target_wz=scale*requested.angular.z;
      const double target_wz=(startup_escape_mode&&nominal_startup_escape&&allow_wz_boost)
          ? applyStartupEscapeWzFloor(target_vx,raw_target_wz,.18,max_yaw_rate_)
          : raw_target_wz;
      const bool wz_boosted=(std::fabs(target_wz-raw_target_wz)>1e-6);
      command.linear.x=previous_.linear.x+std::clamp(target_vx-previous_.linear.x,-max_base_accel_*dt,max_base_accel_*dt);
      command.linear.y=0.0;
      // During verified in-place startup escape from rest, overcome wheel-leg stiction cleanly
      // while the full 0.20 s raw-cloud preview below validates the boosted angular velocity.
      const double wz_step_limit=wz_boosted ? std::max(max_yaw_accel_*dt,.20) : (max_yaw_accel_*dt);
      command.angular.z=previous_.angular.z+std::clamp(target_wz-previous_.angular.z,-wz_step_limit,wz_step_limit);
      const double arm_scale=slowdownArmScale(scale,slowdown_arm_scale_floor_,startup_escape_mode,allow_arm_boost);
      const bool arm_boosted=(arm_scale>scale+1e-6);
      std::array<double,6> target_dq{};
      for(int j=0;j<6;++j){
        target_dq[j]=arm_scale*std::clamp(desired.dq[j]+2.*(desired.q[j]-arm_[j]),-max_arm_vel_,max_arm_vel_);
        dq[j]=previous_dq_[j]+std::clamp(target_dq[j]-previous_dq_[j],-max_arm_accel_*dt,max_arm_accel_*dt);
        q[j]=arm_[j]+dq[j]*dt;
      }
      std::vector<ShieldSphere> actual_future;
      actual_future.reserve(current.size() * (startup_escape_mode ? 8 : 16));
      std::vector<ShieldSphere> actual_end;
      ShieldPose2d actual{position.x,position.y,yaw};
      // Include one control-cycle response delay as a second path in normal
      // tracking; omit zero-velocity delayed pose during startup escape from rest
      // so i=1 stationary spheres cannot mathematically deadlock escape.
      ShieldPose2d delayed=actual;
      double sim_vx=command.linear.x,sim_wz=command.angular.z;
      std::array<double,6> sim_q=arm_,sim_dq=dq;
      for(int i=1;i<=8;++i){
        if(startup_escape_mode){
          if(i>1){
            sim_vx=sim_vx+std::clamp(target_vx-sim_vx,-max_base_accel_*.025,max_base_accel_*.025);
            sim_wz=sim_wz+std::clamp(target_wz-sim_wz,-max_yaw_accel_*.025,max_yaw_accel_*.025);
            for(int j=0;j<6;++j)sim_dq[j]=sim_dq[j]+std::clamp(target_dq[j]-sim_dq[j],-max_arm_accel_*.025,max_arm_accel_*.025);
          }
          actual=advanceBodyCommand(actual,sim_vx,0.0,sim_wz,.025);
          for(int j=0;j<6;++j)sim_q[j]+=sim_dq[j]*.025;
          const auto future=spheres(actual.x,actual.y,position.z,roll,pitch,actual.yaw,sim_q);
          actual_future.insert(actual_future.end(),future.begin(),future.end());
          if(i==8)actual_end=future;
        }else{
          actual=advanceBodyCommand(actual,command.linear.x,command.linear.y,command.angular.z,.025);
          const auto& delayed_command=i==1?previous_:command;
          delayed=advanceBodyCommand(delayed,delayed_command.linear.x,delayed_command.linear.y,delayed_command.angular.z,.025);
          std::array<double,6> future_q;
          for(int j=0;j<6;++j)future_q[j]=arm_[j]+dq[j]*(.025*i);
          for(const auto& pose:{actual,delayed}){
            const auto future=spheres(pose.x,pose.y,position.z,roll,pitch,pose.yaw,future_q);
            actual_future.insert(actual_future.end(),future.begin(),future.end());
          }
        }
      }
      const double actual_future_clearance=rawPreviewClearance(points_,current,actual_future,
          position.z-nominal_height_,filter_current_self_returns_);
      const double actual_end_clearance=startup_escape_mode?
          rawPreviewClearance(points_,current,actual_end,position.z-nominal_height_,filter_current_self_returns_):
          actual_future_clearance;
      const bool actual_escaping=(actual_future_clearance>current_clearance+.003&&actual_future_clearance>=.03);
      const bool actual_startup_escape=startupEscapeAllowed(startup_escape_eligible,current_clearance,
          actual_future_clearance,actual_end_clearance);
      const double actual_clearance=actual_escaping?actual_future_clearance:std::min(current_clearance,actual_future_clearance);
      clearance=std::min(nominal_clearance,actual_clearance);
      double revised_scale=protectionScale(clearance);
      if(nominal_startup_escape&&actual_startup_escape){
        revised_scale=std::max(revised_scale,.35);
        used_startup_escape=true;
      }
      if(revised_scale<=0.){
        if(wz_boosted){allow_wz_boost=false;continue;}
        if(arm_boosted){allow_arm_boost=false;continue;}
        halt("raw_cloud_actual_command_below_clearance_force_replan",true,clearance);
        return;
      }
      if(revised_scale+1e-3<scale){
        if(arm_boosted)allow_arm_boost=false;
        scale=revised_scale;continue;
      }
      accepted=true;break;
    }
    if(!accepted){halt("raw_cloud_scaling_unsettled_force_replan",true,clearance);return;}
    previous_=command;previous_dq_=dq;
    if(used_startup_escape){
      startup_escape_floor_=in_startup_escape_
          ?std::max(startup_escape_floor_,current_clearance):current_clearance;
      in_startup_escape_=true;
    }else{
      in_startup_escape_=false;startup_escape_floor_=0.;
    }
    std::string error;backend_.sendBase(command,error);armCommand(q,dq);
    const bool force_replan=(!used_startup_escape&&(scale<=0.||clearance<.03));
    publish(used_startup_escape?"raw_cloud_startup_escape":
            (scale<1.?"raw_cloud_slowdown":"tracking_discrete_candidate"),force_replan,clearance);
  }
  ros::NodeHandle nh_,pnh_;bool enabled_;OfficialSdkBackend backend_;
  double max_speed_{.15},max_reverse_speed_{.30},max_yaw_rate_{.50},max_arm_vel_{.80};
  double max_base_accel_{.50},max_yaw_accel_{.80},max_arm_accel_{2.0},slowdown_arm_scale_floor_{0.};
  double nominal_height_{.3921332061704855},max_trajectory_age_{.4};
  ros::Subscriber cloud_sub_,odom_sub_,joints_sub_,trajectory_sub_,goal_sub_;ros::Publisher replan_pub_,state_pub_;ros::Timer timer_;
  nav_msgs::Odometry odom_;geometry_msgs::PoseStamped goal_;go_planner_msgs::WholeBodyTraj trajectory_;
  geometry_msgs::Twist previous_;std::array<double,6> previous_dq_{};std::vector<ShieldPoint> points_;std::array<double,6>arm_{};
  go_planner_common::PayloadGeometry payload_;std::vector<go_planner_common::PayloadSurfacePoint>payload_points_;
  ros::Time cloud_stamp_,joints_stamp_,goal_stamp_;bool have_cloud_{false},have_odom_{false},have_joints_{false},have_trajectory_{false},have_goal_{false};
  std::uint64_t last_id_{0},last_generation_{0};std::string rejection_;
  bool filter_current_self_returns_{false},in_startup_escape_{false};double startup_escape_floor_{0.},cycle_ms_{0.};
  std::chrono::steady_clock::time_point timer_started_,last_tick_;
};
}
int main(int argc,char** argv){ros::init(argc,argv,"go_planner_safety_shield");SafetyShieldNode node;ros::spin();return 0;}
