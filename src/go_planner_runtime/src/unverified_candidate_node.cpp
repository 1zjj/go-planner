#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/PoseStamped.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/subscriber.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tf2/utils.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <go_planner_common/payload_sampler.hpp>
#include <go_planner_common/robot_kinematics.cuh>
#include <go_planner_common/types.hpp>
#include <go_planner_msgs/PlannerState.h>
#include <go_planner_msgs/DynamicObstacleArray.h>
#include <go_planner_msgs/WholeBodyTraj.h>
#include <go_planner_perception/gpu_circular_map.cuh>
#include <go_planner_perception/elevation_stair_layer.cuh>
#include <go_planner_mppi/spline_dial_mppi.cuh>
#include <go_planner_topology/deadend_escape_fsm.hpp>
#include <go_planner_topology/global_2p5d_map.hpp>
#include <go_planner_topology/projected_astar.hpp>
#include <go_planner_topology/terrain_fsm.hpp>

namespace {
using Cloud = sensor_msgs::PointCloud2;
using Pose = geometry_msgs::PoseStamped;
using SyncPolicy = message_filters::sync_policies::ApproximateTime<Cloud, Pose>;

struct SelfSphere { double x, y, z, radius; };
struct JointSample { ros::Time stamp; std::array<double, 6> position; };
struct WorldReturn { float x, y, z; bool self; };

void transformPoint(const go_planner_common::Transform3d& tf,
    double x, double y, double z, double& wx, double& wy, double& wz) {
  wx = tf.v[0] * x + tf.v[1] * y + tf.v[2] * z + tf.v[3];
  wy = tf.v[4] * x + tf.v[5] * y + tf.v[6] * z + tf.v[7];
  wz = tf.v[8] * x + tf.v[9] * y + tf.v[10] * z + tf.v[11];
}

class CandidateNode {
 public:
  CandidateNode() : nh_(), private_nh_("~"),
      cloud_sub_(nh_, "/cloud_registered", 2),
      lidar_pose_sub_(nh_, "/lio/lidar_pose", 2),
      synchronizer_(SyncPolicy(4), cloud_sub_, lidar_pose_sub_),
      map_(kNx, kNy, kNz, 0.05f), support_layer_(kNx, kNy, 0.05f) {
    synchronizer_.setMaxIntervalDuration(ros::Duration(
        private_nh_.param("cloud_pose_tolerance_s", 0.005)));
    synchronizer_.registerCallback(boost::bind(&CandidateNode::cloudCallback,
        this, boost::placeholders::_1, boost::placeholders::_2));
    odom_sub_ = nh_.subscribe("/lio/odom", 5, &CandidateNode::odomCallback, this);
    joints_sub_ = nh_.subscribe("/joint_states", 5, &CandidateNode::jointCallback, this);
    goal_sub_ = nh_.subscribe("/planning/goal_3d", 2, &CandidateNode::goalCallback, this);
    dynamic_sub_ = nh_.subscribe("/planning/dynamic_obstacles", 5,
        &CandidateNode::dynamicObstacleCallback, this);
    replan_sub_ = nh_.subscribe<std_msgs::Bool>("/planning/FORCE_REPLAN", 1,
        [this](const std_msgs::BoolConstPtr& msg) {
          last_force_replan_flag_.store(msg->data, std::memory_order_relaxed);
          if(msg->data){
            {
              std::lock_guard<std::mutex> lock(mutex_);
              force_replan_reset_warm_start_=true;
            }
            const auto now=ros::SteadyTime::now();
            if((now-last_event_replan_).toSec()>=.10){
              last_event_replan_=now;solveCallback(ros::TimerEvent{});
            }
          }
        });
    shield_state_sub_ = nh_.subscribe<std_msgs::String>("/planning/control/shield_state", 10,
        &CandidateNode::shieldStateCallback, this);
    candidate_pub_ = nh_.advertise<go_planner_msgs::WholeBodyTraj>(
        "/planning/candidates/unverified", 1);
    publish_clearance_checked_ = private_nh_.param("publish_clearance_checked", false);
    if (publish_clearance_checked_) checked_pub_ = nh_.advertise<go_planner_msgs::WholeBodyTraj>(
        "/planning/candidates/clearance_checked", 1);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/planning/markers", 2);
    state_pub_ = nh_.advertise<go_planner_msgs::PlannerState>("/planning/state", 1, true);

    const std::string payload_file = private_nh_.param<std::string>("payload_yaml", "");
    const std::string payload_name = private_nh_.param<std::string>("payload_name", "long_rod_1500");
    if (payload_file.empty()) throw std::runtime_error("~payload_yaml must name the payload YAML");
    const auto payload = go_planner_common::load_payload_yaml(payload_file, payload_name);
    payload_mount_.xyz = payload.mount_xyz;
    payload_mount_.rpy = payload.mount_rpy;
    payload_points_ = go_planner_common::sample_payload_surface(payload, 96, 0.035);

    parameters_.samples = private_nh_.param("samples", 512);
    parameters_.iterations = private_nh_.param("iterations", 3);
    parameters_.max_vx = private_nh_.param("max_vx", 0.30f);
    parameters_.max_reverse_vx = 0.0f;
    parameters_.max_vy = private_nh_.param("max_vy", 0.0f);
    parameters_.max_wz = private_nh_.param("max_wz", 0.5f);
    parameters_.use_nonuniform_dt = private_nh_.param("use_nonuniform_dt", true);
    parameters_.enable_reverse_prior = false;
    parameters_.min_clearance = private_nh_.param("candidate_clearance_m", 0.03f);
    if(!std::isfinite(parameters_.min_clearance)||parameters_.min_clearance<.03f)
      throw std::invalid_argument("candidate_clearance_m must be >= 0.03 m");
    parameters_.soft_clearance_m = private_nh_.param("soft_clearance_m", 0.22f);
    parameters_.w_soft_clearance = private_nh_.param("w_soft_clearance", 80.f);
    parameters_.min_self_clearance = private_nh_.param("min_self_clearance_m", 0.02f);
    parameters_.goal_position_weight = private_nh_.param("goal_position_weight", 12.f);
    parameters_.arm_goal_weight = private_nh_.param("arm_goal_weight", 0.05f);
    parameters_.w_vy = private_nh_.param("w_vy", 10.0f);
    parameters_.w_wz = private_nh_.param("w_wz", 0.02f);
    parameters_.control_noise[1] = 0.0f;
    parameters_.smoothness_weight = private_nh_.param("smoothness_weight", 0.35f);
    parameters_.w_arm_vel = private_nh_.param("w_arm_vel", 0.35f);
    parameters_.use_neutral_arm_seed = private_nh_.param("use_neutral_arm_seed", false);
    parameters_.w_esdf_openness = private_nh_.param("w_esdf_openness", 0.0f);
    parameters_.esdf_openness_gate_m = private_nh_.param("esdf_openness_gate_m", 0.38f);
    parameters_.esdf_openness_delta_m = private_nh_.param("esdf_openness_delta_m", 0.15f);
    parameters_.w_arm_accel = private_nh_.param("w_arm_accel", 0.0f);
    parameters_.w_arm_comfort = private_nh_.param("w_arm_comfort", 0.0f);
    parameters_.w_arm_limit_margin = private_nh_.param("w_arm_limit_margin", 0.0f);
    parameters_.arm_limit_margin_rad = private_nh_.param("arm_limit_margin_rad", 0.25f);
    base_seed_ = static_cast<std::uint32_t>(std::max(1, private_nh_.param("seed", 1)));
    parameters_.seed = base_seed_;
    filter_self_returns_in_map_ = private_nh_.param("filter_self_returns_in_map", true);
    const double max_arm_vel = std::clamp(private_nh_.param("max_arm_velocity", 0.75), 0.1, 1.45);
    limits_.velocity.fill(max_arm_vel);
    // Copied URDF's fixed wheel/leg stance: Robot.nominal_h, not world Z.
    base_height_m_ = private_nh_.param("base_height_m", 0.3921332061704855);
    parameters_.base_height_m = base_height_m_;
    prefer_low_longitudinal_narrow_ = private_nh_.param("prefer_low_longitudinal_narrow", false);
    parameters_.w_unknown = private_nh_.param("w_unknown", 4.f);
    parameters_.unknown_fraction_speed_limit = private_nh_.param("unknown_fraction_speed_limit", .10f);
    parameters_.unknown_max_speed_m_s = private_nh_.param("unknown_max_speed_m_s", .25f);
    astar_budget_ms_ = private_nh_.param("astar_budget_ms", 35.);
    if(!std::isfinite(astar_budget_ms_)||astar_budget_ms_<=0.||astar_budget_ms_>50.)
      throw std::invalid_argument("online astar_budget_ms must be in (0, 50]");
    const double hz = private_nh_.param("candidate_hz", 30.0);
    astar_hz_ = std::clamp(private_nh_.param("astar_hz", 7.0), 2.0, 15.0);
    astar_thread_ = std::thread(&CandidateNode::astarLoop, this);
    timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(0.2, hz)),
        &CandidateNode::solveCallback, this);
    ROS_WARN("MPPI started: discrete experimental control output=%s; candidate_hz=%.1f, astar_hz=%.1f, grid=%dx%dx%d; no continuous certificate",
        publish_clearance_checked_ ? "enabled" : "disabled", hz, astar_hz_, kNx, kNy, kNz);
    publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
        "candidate_only_no_continuous_certifier_or_executor");
  }

  ~CandidateNode() {
    stop_astar_thread_.store(true, std::memory_order_relaxed);
    astar_cv_.notify_all();
    if (astar_thread_.joinable()) astar_thread_.join();
  }

 private:
  static constexpr int kNx = 200, kNy = 200, kNz = 80;
  static constexpr double kWindowBottomOffsetM = 0.9;
  static constexpr double kGuideMaxAgeS = 0.5;
  static constexpr double kJointFreshnessS = 0.05;
  static constexpr double kStateFreshnessS = 0.15;
  static constexpr double kCloudFreshnessS = 0.35;
  static constexpr double kStateBracketMaxS = 0.025;
  static constexpr double kStateHistoryS = 3.0;

  static bool interpolateOdomAt(const std::deque<nav_msgs::Odometry>& history,
      const ros::Time& stamp, nav_msgs::Odometry& output) {
    if (history.empty() || stamp.isZero()) return false;
    const auto upper = std::lower_bound(history.begin(), history.end(), stamp,
        [](const nav_msgs::Odometry& sample, const ros::Time& t) {
          return sample.header.stamp < t;
        });
    if (upper != history.end() && upper->header.stamp == stamp) {
      output = *upper;
      return true;
    }
    if (upper == history.begin() || upper == history.end()) return false;
    const auto lower = std::prev(upper);
    const double span = (upper->header.stamp - lower->header.stamp).toSec();
    if (!(span > 0.0) || span > kStateBracketMaxS) return false;
    const double alpha = (stamp - lower->header.stamp).toSec() / span;
    output = *lower;
    output.header.stamp = stamp;
    output.pose.pose.position.x += alpha * (upper->pose.pose.position.x - lower->pose.pose.position.x);
    output.pose.pose.position.y += alpha * (upper->pose.pose.position.y - lower->pose.pose.position.y);
    output.pose.pose.position.z += alpha * (upper->pose.pose.position.z - lower->pose.pose.position.z);
    tf2::Quaternion qa, qb;
    tf2::fromMsg(lower->pose.pose.orientation, qa);
    tf2::fromMsg(upper->pose.pose.orientation, qb);
    if (qa.length2() < 1e-12 || qb.length2() < 1e-12) return false;
    qa.normalize(); qb.normalize();
    output.pose.pose.orientation = tf2::toMsg(qa.slerp(qb, alpha).normalized());
    return true;
  }

  static bool interpolateJointsAt(const std::deque<JointSample>& history,
      const ros::Time& stamp, std::array<double, 6>& output) {
    if (history.empty() || stamp.isZero()) return false;
    const auto upper = std::lower_bound(history.begin(), history.end(), stamp,
        [](const JointSample& sample, const ros::Time& t) { return sample.stamp < t; });
    if (upper != history.end() && upper->stamp == stamp) {
      output = upper->position;
      return true;
    }
    if (upper == history.begin() || upper == history.end()) return false;
    const auto lower = std::prev(upper);
    const double span = (upper->stamp - lower->stamp).toSec();
    if (!(span > 0.0) || span > kStateBracketMaxS) return false;
    const double alpha = (stamp - lower->stamp).toSec() / span;
    for (int i = 0; i < 6; ++i) {
      const double delta = std::atan2(std::sin(upper->position[i] - lower->position[i]),
          std::cos(upper->position[i] - lower->position[i]));
      output[i] = lower->position[i] + alpha * delta;
    }
    return true;
  }

  template <typename Sample, typename Stamp>
  static void trimHistory(std::deque<Sample>& history, const ros::Time& newest, Stamp stamp_of) {
    while (!history.empty() && (newest - stamp_of(history.front())).toSec() > kStateHistoryS)
      history.pop_front();
    while (history.size() > 512) history.pop_front();
  }

  std::vector<SelfSphere> currentSelfSpheres(const nav_msgs::Odometry& odom,
      const std::array<double, 6>& arm) const {
    std::vector<SelfSphere> spheres;
    spheres.reserve(3 + 7 + payload_points_.size());
    const double x = odom.pose.pose.position.x, y = odom.pose.pose.position.y;
    const double z = odom.pose.pose.position.z;
    const double yaw = tf2::getYaw(odom.pose.pose.orientation);
    tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
    double roll, pitch, unused_yaw; tf2::Matrix3x3(orientation).getRPY(roll,pitch,unused_yaw);
    const auto base = go_planner_common::from_xyz_rpy(x, y, z, roll, pitch, yaw);
    // Reuse the current MPPI base proxy. The copied URDF has a rectangular
    // base collision, not a verified dual-cylinder model.
    for (int i = 0; i < 3; ++i) {
      double wx, wy, wz;
      transformPoint(base, (i - 1) * 0.22, 0.0, 0.0, wx, wy, wz);
      spheres.push_back({wx, wy, wz, 0.26});
    }
    double q[6]; for (int i = 0; i < 6; ++i) q[i] = arm[i];
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q, links);
    constexpr double radii[7] = {0.095, 0.060, 0.060, 0.055, 0.050, 0.045, 0.040};
    for (int i = 0; i < 7; ++i) {
      const auto world_link = go_planner_common::multiply(base, links[i]);
      spheres.push_back({world_link.v[3], world_link.v[7], world_link.v[11], radii[i]});
    }
    const auto mount = go_planner_common::from_xyz_rpy(payload_mount_.xyz[0],
        payload_mount_.xyz[1], payload_mount_.xyz[2], payload_mount_.rpy[0],
        payload_mount_.rpy[1], payload_mount_.rpy[2]);
    const auto payload_tf = go_planner_common::multiply(
        go_planner_common::multiply(base, links[6]), mount);
    for (const auto& point : payload_points_) {
      double wx, wy, wz;
      transformPoint(payload_tf, point.xyz[0], point.xyz[1], point.xyz[2], wx, wy, wz);
      spheres.push_back({wx, wy, wz, point.radius});
    }
    return spheres;
  }

  static void rasterizeSelfMask(const std::vector<SelfSphere>& spheres,
      const std::array<int, 3>& origin_voxel, double resolution,
      std::vector<std::uint8_t>& mask) {
    const double ox = origin_voxel[0] * resolution;
    const double oy = origin_voxel[1] * resolution;
    const double oz = origin_voxel[2] * resolution;
    for (const auto& sphere : spheres) {
      const int min_x = std::max(0, static_cast<int>(std::floor((sphere.x-sphere.radius-ox)/resolution)));
      const int max_x = std::min(kNx-1, static_cast<int>(std::floor((sphere.x+sphere.radius-ox)/resolution)));
      const int min_y = std::max(0, static_cast<int>(std::floor((sphere.y-sphere.radius-oy)/resolution)));
      const int max_y = std::min(kNy-1, static_cast<int>(std::floor((sphere.y+sphere.radius-oy)/resolution)));
      const int min_z = std::max(0, static_cast<int>(std::floor((sphere.z-sphere.radius-oz)/resolution)));
      const int max_z = std::min(kNz-1, static_cast<int>(std::floor((sphere.z+sphere.radius-oz)/resolution)));
      const double r2 = sphere.radius * sphere.radius;
      for (int iz=min_z; iz<=max_z; ++iz) for (int iy=min_y; iy<=max_y; ++iy)
        for (int ix=min_x; ix<=max_x; ++ix) {
          const double half=0.5*resolution;
          const double dx=std::max(0.0,std::fabs(ox+(ix+.5)*resolution-sphere.x)-half);
          const double dy=std::max(0.0,std::fabs(oy+(iy+.5)*resolution-sphere.y)-half);
          const double dz=std::max(0.0,std::fabs(oz+(iz+.5)*resolution-sphere.z)-half);
          if (dx*dx+dy*dy+dz*dz<=r2)
            mask[(static_cast<std::size_t>(iz)*kNy+iy)*kNx+ix]=1;
        }
    }
  }

  void odomCallback(const nav_msgs::OdometryConstPtr& msg) {
    const auto& q=msg->pose.pose.orientation;
    const double qnorm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    const double age=(ros::Time::now()-msg->header.stamp).toSec();
    if (msg->header.frame_id != "world" || msg->child_frame_id != "base" || msg->header.stamp.isZero() ||
        age<-.01||age>kStateFreshnessS||!std::isfinite(qnorm)||std::fabs(qnorm-1.)>.05||
        !std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
        !std::isfinite(msg->pose.pose.position.z)) {
      ROS_WARN_THROTTLE(2.0, "Rejecting odometry with wrong frame or non-finite position");
      return;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!odom_history_.empty() && msg->header.stamp + ros::Duration(1.0) < odom_history_.back().header.stamp)
      odom_history_.clear();
    const auto it = std::lower_bound(odom_history_.begin(), odom_history_.end(), msg->header.stamp,
        [](const nav_msgs::Odometry& sample, const ros::Time& t) { return sample.header.stamp < t; });
    if (it == odom_history_.end() || it->header.stamp != msg->header.stamp)
      odom_history_.insert(it, *msg);
    else *it = *msg;
    trimHistory(odom_history_, odom_history_.back().header.stamp,
        [](const nav_msgs::Odometry& sample) { return sample.header.stamp; });
    if (!odom_received_ || msg->header.stamp >= odom_.header.stamp) {
      odom_ = *msg;
      odom_received_ = true;
    }
  }

  void jointCallback(const sensor_msgs::JointStateConstPtr& msg) {
    const double age=(ros::Time::now()-msg->header.stamp).toSec();
    if(age<-.01||age>kJointFreshnessS)return;
    if (msg->name.size() != msg->position.size()) return;
    std::array<double, 6> q{};
    for (int j = 0; j < 6; ++j) {
      const std::string wanted = "piper_joint" + std::to_string(j + 1);
      const auto it = std::find(msg->name.begin(), msg->name.end(), wanted);
      if (it == msg->name.end()) return;
      const auto index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
      q[j] = msg->position[index];
      if (!std::isfinite(q[j])) return;
    }
    if (msg->header.stamp.isZero()) return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (!joint_history_.empty() && msg->header.stamp + ros::Duration(1.0) < joint_history_.back().stamp)
      joint_history_.clear();
    const auto it = std::lower_bound(joint_history_.begin(), joint_history_.end(), msg->header.stamp,
        [](const JointSample& sample, const ros::Time& t) { return sample.stamp < t; });
    if (it == joint_history_.end() || it->stamp != msg->header.stamp)
      joint_history_.insert(it, JointSample{msg->header.stamp, q});
    else it->position = q;
    trimHistory(joint_history_, joint_history_.back().stamp,
        [](const JointSample& sample) { return sample.stamp; });
    if (!joints_received_ || msg->header.stamp >= joints_stamp_) {
      arm_ = q;
      joints_stamp_ = msg->header.stamp;
      joints_received_ = true;
    }
  }

  void goalCallback(const Pose::ConstPtr& msg) {
    if (msg->header.frame_id != "world" || msg->header.stamp.isZero()) {
      ROS_WARN("Rejecting goal: require a stamped world-frame PoseStamped");
      return;
    }
    const auto& p = msg->pose.position;
    const double yaw = tf2::getYaw(msg->pose.orientation);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(yaw)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    goal_.x = p.x; goal_.y = p.y; goal_.z = p.z; goal_.yaw = yaw;
    goal_received_ = true; ++goal_generation_;
    for (int j = 0; j < 6; ++j) goal_.arm[j] = arm_[j];
    goal_changed_reset_escape_ = true;
    astar_cv_.notify_one();
  }

  void shieldStateCallback(const std_msgs::StringConstPtr& msg) {
    std::string reason;
    double raw_clr = std::numeric_limits<double>::quiet_NaN();
    if (!go_planner_topology::parseShieldStateSummary(msg->data, reason, raw_clr)) return;
    std::lock_guard<std::mutex> lock(mutex_);
    shield_reason_ = std::move(reason);
    shield_raw_clearance_m_ = raw_clr;
    shield_state_stamp_ = ros::Time::now();
    have_shield_state_ = true;
  }

  void dynamicObstacleCallback(const go_planner_msgs::DynamicObstacleArrayConstPtr& msg) {
    if (msg->header.frame_id != "world" || msg->header.stamp.isZero()) return;
    const ros::Time now=ros::Time::now();
    const double age=(now-msg->header.stamp).toSec();
    if(age<-.01||age>.25)return;
    std::vector<go_planner_mppi::DynamicEllipse> tracks;
    tracks.reserve(msg->obstacles.size());
    for(const auto& obstacle:msg->obstacles){
      if(obstacle.confidence<=0.0||obstacle.radii.x<=0.0||obstacle.radii.y<=0.0||
          obstacle.radii.z<=0.0)continue;
      const double valid_for=obstacle.prediction_valid_for.toSec();
      if(valid_for<=0.0)continue;
      go_planner_mppi::DynamicEllipse track;
      track.x=obstacle.center.x+obstacle.velocity.x*age;
      track.y=obstacle.center.y+obstacle.velocity.y*age;
      track.z=obstacle.center.z+obstacle.velocity.z*age;
      track.vx=obstacle.velocity.x;track.vy=obstacle.velocity.y;
      track.radius_x=obstacle.radii.x;
      track.radius_y=obstacle.radii.y;
      track.half_height=obstacle.radii.z;
      track.valid_for=static_cast<float>(std::max(0.0,valid_for-age));
      tracks.push_back(track);
    }
    std::lock_guard<std::mutex> lock(mutex_);
    dynamic_obstacles_=std::move(tracks);
    dynamic_stamp_=now;
  }

  void cloudCallback(const Cloud::ConstPtr& cloud, const Pose::ConstPtr& lidar_pose) {
    if (cloud->header.frame_id != "world" || lidar_pose->header.frame_id != "world") {
      ROS_WARN_THROTTLE(2.0, "Rejecting scan/pose pair: both frame_ids must be world");
      return;
    }
    const double dt = std::abs((cloud->header.stamp - lidar_pose->header.stamp).toSec());
    if (!std::isfinite(dt) || dt > 0.005 || cloud->header.stamp.isZero()) return;

    nav_msgs::Odometry odom;
    std::array<double, 6> arm;
    ros::Time latest_odom_stamp, joints_stamp, dynamic_stamp;
    bool joints_received, self_state_synchronized;
    std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!odom_received_) return;
      latest_odom_stamp = odom_.header.stamp;
      self_state_synchronized = interpolateOdomAt(odom_history_, cloud->header.stamp, odom) &&
          interpolateJointsAt(joint_history_, cloud->header.stamp, arm);
      if (!self_state_synchronized) {
        odom = odom_;
        arm = arm_;
      }
      joints_stamp = joints_stamp_;
      joints_received = joints_received_;
      dynamic_obstacles = dynamic_obstacles_;
      dynamic_stamp = dynamic_stamp_;
    }
    const double now = ros::Time::now().toSec();
    if (!self_state_synchronized || now-cloud->header.stamp.toSec() < -.01 ||
        now-cloud->header.stamp.toSec() > .20) return;
    if (now - latest_odom_stamp.toSec() > kStateFreshnessS ||
        latest_odom_stamp.toSec() - now > 0.01) return;
    self_state_synchronized = self_state_synchronized && joints_received;

    constexpr double res = 0.05;
    const int desired_x = static_cast<int>(std::floor(odom.pose.pose.position.x / res)) - kNx / 2;
    const int desired_y = static_cast<int>(std::floor(odom.pose.pose.position.y / res)) - kNy / 2;
    const int desired_z = static_cast<int>(std::floor((odom.pose.pose.position.z - kWindowBottomOffsetM) / res));
    std::lock_guard<std::mutex> map_lock(map_mutex_);
    if (!map_initialized_) {
      world_origin_voxel_ = {{desired_x, desired_y, desired_z}};
      map_initialized_ = true;
    } else {
      const int dx = desired_x - world_origin_voxel_[0];
      const int dy = desired_y - world_origin_voxel_[1];
      const int dz = desired_z - world_origin_voxel_[2];
      if (dx || dy || dz) {
        map_.slide(dx, dy, dz);
        support_layer_.slide(dx, dy);
        world_origin_voxel_[0] = desired_x;
        world_origin_voxel_[1] = desired_y;
        world_origin_voxel_[2] = desired_z;
        ++slide_epoch_;
      }
    }

    const double sx = (lidar_pose->pose.position.x - world_origin_voxel_[0] * res) / res;
    const double sy = (lidar_pose->pose.position.y - world_origin_voxel_[1] * res) / res;
    const double sz = (lidar_pose->pose.position.z - world_origin_voxel_[2] * res) / res;
    std::vector<std::uint8_t> self_mask(static_cast<std::size_t>(kNx) * kNy * kNz, 0);
    if (self_state_synchronized) {
      const auto self_spheres = currentSelfSpheres(odom, arm);
      rasterizeSelfMask(self_spheres, world_origin_voxel_, res, self_mask);
    }
    const double ground = odom.pose.pose.position.z - base_height_m_;
    const double dynamic_min_z = ground + 0.12;
    struct WorldAabb { double min_x, max_x, min_y, max_y, min_z, max_z; };
    std::vector<WorldAabb> dynamic_aabbs;
    std::vector<go_planner_perception::VoxelBox> dynamic_voxel_boxes;
    if (!dynamic_obstacles.empty() && !dynamic_stamp.isZero()) {
      const double dt_dyn = (cloud->header.stamp - dynamic_stamp).toSec();
      if (std::isfinite(dt_dyn) && std::fabs(dt_dyn) <= 0.30) {
        const double ox = world_origin_voxel_[0] * res;
        const double oy = world_origin_voxel_[1] * res;
        const double oz = world_origin_voxel_[2] * res;
        for (const auto& obs : dynamic_obstacles) {
          const double cx = obs.x + obs.vx * dt_dyn;
          const double cy = obs.y + obs.vy * dt_dyn;
          const double cz = obs.z;
          const double rx = obs.radius_x + 0.08;
          const double ry = obs.radius_y + 0.08;
          const double hz = obs.half_height + 0.08;
          const double min_z = std::max(dynamic_min_z, cz - hz);
          const double max_z = cz + hz;
          if (max_z <= min_z) continue;
          dynamic_aabbs.push_back({cx - rx, cx + rx, cy - ry, cy + ry, min_z, max_z});
          // Sweep back 0.6 s to clear residual ghost voxels written during
          // tracker confirmation latency, strictly above ground/stairs.
          const double wake_x = cx - obs.vx * 0.60;
          const double wake_y = cy - obs.vy * 0.60;
          const double wmin_x = std::min(cx, wake_x) - rx;
          const double wmax_x = std::max(cx, wake_x) + rx;
          const double wmin_y = std::min(cy, wake_y) - ry;
          const double wmax_y = std::max(cy, wake_y) + ry;
          const int bmin_x = std::max(0, static_cast<int>(std::floor((wmin_x - ox) / res)));
          const int bmax_x = std::min(kNx - 1, static_cast<int>(std::floor((wmax_x - ox) / res)));
          const int bmin_y = std::max(0, static_cast<int>(std::floor((wmin_y - oy) / res)));
          const int bmax_y = std::min(kNy - 1, static_cast<int>(std::floor((wmax_y - oy) / res)));
          const int bmin_z = std::max(0, static_cast<int>(std::ceil((min_z - oz) / res)));
          const int bmax_z = std::min(kNz - 1, static_cast<int>(std::floor((max_z - oz) / res)));
          if (bmin_x <= bmax_x && bmin_y <= bmax_y && bmin_z <= bmax_z)
            dynamic_voxel_boxes.push_back({bmin_x, bmin_y, bmin_z, bmax_x, bmax_y, bmax_z});
        }
      }
    }
    const auto inDynamicAabb = [&](double wx, double wy, double wz) {
      if (wz <= dynamic_min_z) return false;
      for (const auto& b : dynamic_aabbs) {
        if (wx >= b.min_x && wx <= b.max_x && wy >= b.min_y && wy <= b.max_y &&
            wz >= b.min_z && wz <= b.max_z) return true;
      }
      return false;
    };
    const auto self_mask_cells = static_cast<std::size_t>(std::count(self_mask.begin(), self_mask.end(), 1));
    std::vector<go_planner_perception::RayObservation> rays;
    rays.reserve(static_cast<std::size_t>(cloud->width) * cloud->height);
    std::vector<WorldReturn> returns;
    returns.reserve(static_cast<std::size_t>(cloud->width) * cloud->height);
    try {
      sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x"), y(*cloud, "y"), z(*cloud, "z");
      const int max_points = static_cast<int>(cloud->width * cloud->height);
      for (int i = 0; i < max_points; ++i, ++x, ++y, ++z) {
        if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
        const double range = std::hypot(std::hypot(*x - lidar_pose->pose.position.x,
            *y - lidar_pose->pose.position.y), *z - lidar_pose->pose.position.z);
        if (range < 0.10 || range > 30.0) continue;
        const float ex = static_cast<float>((*x - world_origin_voxel_[0] * res) / res);
        const float ey = static_cast<float>((*y - world_origin_voxel_[1] * res) / res);
        const float ez = static_cast<float>((*z - world_origin_voxel_[2] * res) / res);
        if (ex < 0 || ey < 0 || ez < 0 || ex >= kNx || ey >= kNy || ez >= kNz) continue;
        const int ix = static_cast<int>(std::floor(ex));
        const int iy = static_cast<int>(std::floor(ey));
        const int iz = static_cast<int>(std::floor(ez));
        const auto endpoint = (static_cast<std::size_t>(iz) * kNy + iy) * kNx + ix;
        const bool self_return = filter_self_returns_in_map_ && self_state_synchronized && self_mask[endpoint] != 0;
        const bool dynamic_return = inDynamicAabb(*x, *y, *z);
        rays.push_back({static_cast<float>(sx), static_cast<float>(sy), static_cast<float>(sz),
            ex, ey, ez, self_return, dynamic_return});
        returns.push_back({*x, *y, *z, self_return || dynamic_return});
      }
    } catch (const std::runtime_error& e) {
      ROS_WARN_THROTTLE(2.0, "Rejecting registered cloud without float x/y/z fields: %s", e.what());
      return;
    }
    if (rays.empty()) return;
    // Accumulate one robust low-ground return per XY cell from this scan;
    // the support layer itself persists until the matching 3D window slides.
    struct CellHit { float z; unsigned count; };
    std::vector<CellHit> floor_hits(static_cast<std::size_t>(kNx)*kNy,
        {std::numeric_limits<float>::infinity(),0});
    for (const auto& point : returns) {
      // Allow up to ground + 0.70 m so all 8 ascent stair treads (+0.48 m) and the
      // upper platform edge retain valid support_z from lower/mid stairs instead of
      // falling back to foot height and projecting as a false 2D wall.
      if (point.self || point.z < ground - .12 || point.z > ground + .70) continue;
      const int ix=static_cast<int>(std::floor((point.x-world_origin_voxel_[0]*res)/res));
      const int iy=static_cast<int>(std::floor((point.y-world_origin_voxel_[1]*res)/res));
      if(ix<0||iy<0||ix>=kNx||iy>=kNy)continue;
      auto& hit=floor_hits[static_cast<std::size_t>(iy)*kNx+ix];
      hit.z=std::min(hit.z,point.z);++hit.count;
    }
    for(int y=0;y<kNy;++y)for(int x=0;x<kNx;++x){
      const auto& hit=floor_hits[static_cast<std::size_t>(y)*kNx+x];
      if(hit.count)support_layer_.observe(x,y,hit.z,hit.count);
    }
    const float local_base_x=static_cast<float>(odom.pose.pose.position.x-world_origin_voxel_[0]*res);
    const float local_base_y=static_cast<float>(odom.pose.pose.position.y-world_origin_voxel_[1]*res);
    const float stance_ground=static_cast<float>(odom.pose.pose.position.z-base_height_m_);
    support_layer_.seedDualCylinderFootprint(local_base_x,local_base_y,
        static_cast<float>(tf2::getYaw(odom.pose.pose.orientation)),stance_ground);
    map_.begin_batch_update();
    map_.set_self_mask(self_mask);
    map_.integrate_rays(rays);
    if (!dynamic_voxel_boxes.empty()) map_.clear_dynamic_boxes(dynamic_voxel_boxes);
    const double oz = world_origin_voxel_[2] * res;
    const int fov_min_z = std::max(0, static_cast<int>(std::ceil((ground + 0.18 - oz) / res)));
    const int fov_max_z = std::min(kNz - 1, static_cast<int>(std::floor((ground + 2.05 - oz) / res)));
    if (fov_min_z < fov_max_z) map_.extend_fov_clipped_columns(fov_min_z, fov_max_z);
    map_.rebuild_esdf(filter_self_returns_in_map_);
    go_planner_mppi::GridSnapshot snapshot;
    snapshot.nx = kNx; snapshot.ny = kNy; snapshot.nz = kNz; snapshot.resolution = res;
    snapshot.origin_x = world_origin_voxel_[0] * res;
    snapshot.origin_y = world_origin_voxel_[1] * res;
    snapshot.origin_z = world_origin_voxel_[2] * res;
    snapshot.map_version = ++map_version_;
    // Zero 3D GPU->CPU readback on normal frames: MPPI borrows L1 device pointers directly.
    snapshot.support_roll.assign(static_cast<std::size_t>(kNx)*kNy,0.f);
    snapshot.support_pitch.assign(static_cast<std::size_t>(kNx)*kNy,0.f);
    snapshot.stair.assign(static_cast<std::size_t>(kNx)*kNy,0);
    support_layer_.materialize(snapshot.support_z,snapshot.support_valid,
        snapshot.support_measured,snapshot.support_stance,snapshot.support_interpolated);
    std::vector<std::uint8_t> wall_above_2d;
    map_.compute_wall_above_2d(snapshot.support_z, snapshot.support_valid,
        snapshot.origin_z, wall_above_2d);
    std::vector<std::uint8_t> near_stair;
    double local_mean_slope_rad = 0.0;
    bool local_continuous_stairs = false;
    deriveTerrainSupport(snapshot, wall_above_2d, odom.pose.pose.position.x,
        odom.pose.pose.position.y, near_stair, local_mean_slope_rad, local_continuous_stairs);
    map_.set_support(snapshot.support_z, snapshot.support_roll, snapshot.support_pitch,
        snapshot.support_valid, snapshot.stair);
    std::vector<std::uint8_t> observed_2d, occupied_2d;
    map_.project_2d_layer(near_stair, static_cast<float>(ground), snapshot.origin_z,
        observed_2d, occupied_2d);
    snapshot.device_observed=map_.device_observed();
    snapshot.device_esdf_cm=map_.device_esdf_cm();
    snapshot.device_self_mask=map_.device_self_mask();
    snapshot.device_support_valid=map_.device_support_valid();
    snapshot.device_stair=map_.device_stair();
    snapshot.device_support_z=map_.device_support_z();
    snapshot.device_support_roll=map_.device_support_roll();
    snapshot.device_support_pitch=map_.device_support_pitch();
    latest_snapshot_ = std::move(snapshot);
    latest_occupied_2d_ = occupied_2d;
    latest_local_slope_rad_ = local_mean_slope_rad;
    latest_local_continuous_stairs_ = local_continuous_stairs;
    snapshot_received_ = true;
    last_cloud_stamp_ = cloud->header.stamp;
    last_ray_count_ = rays.size();
    {
      std::vector<std::array<float, 3>> overhead_pts;
      const float z_lo = static_cast<float>(odom.pose.pose.position.z + 0.45);
      const float z_hi = static_cast<float>(odom.pose.pose.position.z + 2.05);
      const float ox_r = static_cast<float>(odom.pose.pose.position.x);
      const float oy_r = static_cast<float>(odom.pose.pose.position.y);
      const bool have_occ2d = (occupied_2d.size() == static_cast<std::size_t>(kNx) * kNy);
      for (const auto& ret : returns) {
        if (ret.self) continue;
        if (ret.z < z_lo || ret.z > z_hi) continue;
        const float dx = ret.x - ox_r, dy = ret.y - oy_r;
        if (dx * dx + dy * dy > 9.0f) continue;
        // Distinguish overhanging low beams/TVs (open floor beneath -> occupied_2d == 0)
        // from full-height vertical corridor walls (occupied_2d == 1 in 3x3 neighborhood)
        // so the 0.85 m overhead check catches 0.95-1.15 m beams without falsely blocking
        // vertical rod lift inside open-overhead 1.08 m S-bends or 1.05 m gates.
        bool is_vertical_wall = false;
        if (have_occ2d) {
          const int gx = static_cast<int>(std::floor((ret.x - latest_snapshot_.origin_x) / res));
          const int gy = static_cast<int>(std::floor((ret.y - latest_snapshot_.origin_y) / res));
          if (gx >= 0 && gy >= 0 && gx < kNx && gy < kNy) {
            for (int oy = -1; oy <= 1 && !is_vertical_wall; ++oy) {
              const int ny = gy + oy;
              if (ny < 0 || ny >= kNy) continue;
              for (int ox = -1; ox <= 1; ++ox) {
                const int nx = gx + ox;
                if (nx < 0 || nx >= kNx) continue;
                if (occupied_2d[static_cast<std::size_t>(ny) * kNx + nx]) {
                  is_vertical_wall = true;
                  break;
                }
              }
            }
          }
        }
        if (is_vertical_wall) continue;
        overhead_pts.push_back({{ret.x, ret.y, ret.z}});
      }
      recent_overhead_scans_.push_back(std::move(overhead_pts));
      if (recent_overhead_scans_.size() > 25) recent_overhead_scans_.pop_front();
    }
    latest_scan_returns_ = std::move(returns);
    {
      std::lock_guard<std::mutex> astar_lock(astar_input_mutex_);
      astar_input_.nx = kNx;
      astar_input_.ny = kNy;
      astar_input_.resolution = res;
      astar_input_.origin_x = latest_snapshot_.origin_x;
      astar_input_.origin_y = latest_snapshot_.origin_y;
      astar_input_.map_version = latest_snapshot_.map_version;
      astar_input_.stamp = cloud->header.stamp;
      astar_input_.observed_2d = std::move(observed_2d);
      astar_input_.occupied_2d = std::move(occupied_2d);
      astar_input_.support_z = latest_snapshot_.support_z;
      astar_input_.support_valid = latest_snapshot_.support_valid;
      astar_input_.support_measured = latest_snapshot_.support_measured;
      astar_input_.stair = latest_snapshot_.stair;
      astar_input_.valid = true;
    }
    astar_cv_.notify_one();
    ROS_INFO_THROTTLE(2.0, "scan-time self model: synchronized=%s, mask_voxels=%zu, scan age=%.1f ms",
        self_state_synchronized ? "true" : "false", self_mask_cells,
        1000.0 * (ros::Time::now() - cloud->header.stamp).toSec());
  }

  void astarLoop() {
    const auto period = std::chrono::milliseconds(
        static_cast<int>(std::round(1000.0 / std::max(2.0, astar_hz_))));
    // Thread-private persistent 50 m x 50 m @ 0.10 m global 2.5D memory map:
    // consumes astar_input_ snapshots with zero map_mutex_ contention.
    go_planner_topology::Global2p5dMap global_map;
    std::uint64_t last_fused_version = 0;
    while (!stop_astar_thread_.load(std::memory_order_relaxed) && ros::ok()) {
      const auto iter_start = std::chrono::steady_clock::now();
      AstarInput input;
      {
        std::lock_guard<std::mutex> lock(astar_input_mutex_);
        if (astar_input_.valid) input = astar_input_;
      }
      if (input.valid && input.map_version != last_fused_version) {
        global_map.fuseLocalGrid(
            input.nx, input.ny, input.resolution, input.origin_x, input.origin_y,
            input.observed_2d, input.occupied_2d, input.support_z,
            input.support_valid, input.support_measured, input.stair);
        last_fused_version = input.map_version;
      }
      std::vector<PendingTabu> new_tabus;
      {
        std::lock_guard<std::mutex> tlock(tabu_mutex_);
        if (!pending_tabu_.empty()) new_tabus.swap(pending_tabu_);
      }
      for (const auto& t : new_tabus) {
        global_map.addTabu(t.x, t.y, t.radius, t.ttl, t.now_s, t.penalty);
      }
      nav_msgs::Odometry odom;
      go_planner_mppi::Goal goal;
      std::uint64_t generation = 0;
      bool ready = false;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (odom_received_ && goal_received_) {
          odom = odom_;
          goal = goal_;
          generation = goal_generation_;
          ready = true;
        }
      }
      if (global_map.initialized() && ready) {
        const double start_x = odom.pose.pose.position.x;
        const double start_y = odom.pose.pose.position.y;
        const double fallback_z = odom.pose.pose.position.z - base_height_m_;
        const ros::Time now = ros::Time::now();
        const auto gres = global_map.plan(
            start_x, start_y, goal.x, goal.y, fallback_z, now.toSec(), astar_budget_ms_);
        GuideSnapshot out;
        out.map_version = last_fused_version;
        out.goal_generation = generation;
        out.stamp = now;
        out.result.success = gres.success;
        out.result.timed_out = gres.timed_out;
        out.result.status = gres.status;
        out.result.cost = gres.cost;
        out.result.compute_ms = gres.compute_ms;
        out.result.expanded_nodes = gres.expanded_nodes;
        out.world_path = std::move(gres.world_path);
        out.projected = !out.world_path.empty() &&
            std::hypot(out.world_path.back()[0] - goal.x, out.world_path.back()[1] - goal.y) > 0.25;
        out.local_clearance_2d_m = global_map.queryClearanceM(start_x, start_y);
        out.w_ahead_m = out.local_clearance_2d_m;
        if (!out.world_path.empty()) {
          const auto la = global_map.extractSafeLookahead(
              out.world_path, start_x, start_y, generation, 0.28f);
          out.has_safe_lookahead = la.valid;
          out.lookahead_x = la.x;
          out.lookahead_y = la.y;
          out.lookahead_z = la.z;
          out.tangent_yaw = la.tangent_yaw;
          out.reached_path_end = la.reached_path_end;
          out.path_sharp_turn = la.path_sharp_turn;
          if (la.valid) {
            out.local_clearance_2d_m = std::min(out.local_clearance_2d_m, la.local_clearance_2d_m);
            out.w_ahead_m = la.w_ahead_m;
          }
        }
        out.has_goal_support_z = global_map.querySupportZ(goal.x, goal.y, out.goal_support_z);
        out.valid = true;
        {
          std::lock_guard<std::mutex> glock(guide_mutex_);
          latest_guide_ = std::move(out);
        }
      }
      const auto elapsed = std::chrono::steady_clock::now() - iter_start;
      if (elapsed < period) {
        std::unique_lock<std::mutex> cv_lock(astar_cv_mutex_);
        astar_cv_.wait_for(cv_lock, period - elapsed,
            [this]() { return stop_astar_thread_.load(std::memory_order_relaxed); });
      }
    }
  }

  void solveCallback(const ros::TimerEvent&) {
    std::unique_lock<std::mutex> solve_lock(solve_mutex_, std::try_to_lock);
    if (!solve_lock.owns_lock()) return;
    go_planner_mppi::Goal goal;
    nav_msgs::Odometry odom;
    std::array<double, 6> arm;
    ros::Time joints_stamp;
    std::uint64_t generation;
    std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles;
    bool dynamic_stale=false;
    std::string shield_reason;
    double shield_raw_clearance_m = std::numeric_limits<double>::quiet_NaN();
    ros::Time shield_state_stamp;
    bool have_shield_state = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!odom_received_ || !joints_received_ || !goal_received_) {
        publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "waiting_for_odom_joint_state_or_goal");
        return;
      }
      odom = odom_; arm = arm_; joints_stamp = joints_stamp_;
      goal = goal_; generation = goal_generation_;
      dynamic_obstacles = dynamic_obstacles_;
      shield_reason = shield_reason_;
      shield_raw_clearance_m = shield_raw_clearance_m_;
      shield_state_stamp = shield_state_stamp_;
      have_shield_state = have_shield_state_;
      const double dynamic_age=(ros::Time::now()-dynamic_stamp_).toSec();
      dynamic_stale=!dynamic_obstacles.empty()&&(dynamic_age<-.01||dynamic_age>.25);
      const double ground_est = odom.pose.pose.position.z - base_height_m_;
      for(auto& track:dynamic_obstacles){
        track.x+=track.vx*dynamic_age;track.y+=track.vy*dynamic_age;
        // Downward-pitched LiDAR (+7 deg upper FOV) clips tall moving obstacles
        // at close range. Model confirmed moving ground obstacles as full-height
        // columns for MPPI avoidance so the arm cannot lift into the unseen top.
        const double col_lo = std::min(static_cast<double>(track.z - track.half_height), ground_est);
        const double col_hi = std::max(static_cast<double>(track.z + track.half_height), ground_est + 1.70);
        track.z = static_cast<float>(0.5 * (col_lo + col_hi));
        track.half_height = static_cast<float>(0.5 * (col_hi - col_lo));
      }
    }
    if(dynamic_stale){publishState(go_planner_msgs::PlannerState::HEALTH_STOP,
        "stale_dynamic_track_prediction");return;}
    const ros::Time now = ros::Time::now();
    if ((now - odom.header.stamp).toSec() < -.01 || (now-joints_stamp).toSec() < -.01 ||
        (now - odom.header.stamp).toSec() > kStateFreshnessS ||
        (now - joints_stamp).toSec() > kJointFreshnessS) {
      publishState(go_planner_msgs::PlannerState::HEALTH_STOP, "stale_state_or_map_snapshot");
      return;
    }
    // Keep the goal's carrying posture reference across replans.
    go_planner_common::WholeBodyState start;
    start.x = odom.pose.pose.position.x; start.y = odom.pose.pose.position.y;
    start.support_z = odom.pose.pose.position.z - base_height_m_;
    start.yaw = tf2::getYaw(odom.pose.pose.orientation);
    tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
    double unused_yaw; tf2::Matrix3x3(orientation).getRPY(start.roll,start.pitch,unused_yaw);
    start.arm = arm;

    // Fetch latest async 5-8 Hz A* guide + safe lookahead snapshot (invalid if stale > 0.5 s or superseded goal).
    go_planner_mppi::Goal solver_goal = goal;
    std::vector<std::array<double, 3>> guide_world_path;
    go_planner_topology::AstarResult guide_result;
    bool guide_projected = false;
    bool has_safe_lookahead = false;
    double safe_la_x = 0.0, safe_la_y = 0.0, safe_la_z = 0.0, safe_la_yaw = 0.0;
    bool safe_la_reached_end = false, safe_la_sharp_turn = false;
    bool guide_has_goal_support_z = false;
    double guide_goal_support_z = 0.0;
    double guide_local_clearance_2d_m = 2.55;
    double guide_w_ahead_m = 2.55;
    {
      std::lock_guard<std::mutex> glock(guide_mutex_);
      if (latest_guide_.valid && latest_guide_.goal_generation == generation &&
          (now - latest_guide_.stamp).toSec() >= -0.05 &&
          (now - latest_guide_.stamp).toSec() <= kGuideMaxAgeS) {
        guide_result = latest_guide_.result;
        guide_world_path = latest_guide_.world_path;
        guide_projected = latest_guide_.projected;
        has_safe_lookahead = latest_guide_.has_safe_lookahead;
        safe_la_x = latest_guide_.lookahead_x;
        safe_la_y = latest_guide_.lookahead_y;
        safe_la_z = latest_guide_.lookahead_z;
        safe_la_yaw = latest_guide_.tangent_yaw;
        safe_la_reached_end = latest_guide_.reached_path_end;
        safe_la_sharp_turn = latest_guide_.path_sharp_turn;
        guide_has_goal_support_z = latest_guide_.has_goal_support_z;
        guide_goal_support_z = latest_guide_.goal_support_z;
        guide_local_clearance_2d_m = latest_guide_.local_clearance_2d_m;
        guide_w_ahead_m = latest_guide_.w_ahead_m;
      }
    }
    const bool in_narrow_corridor =
        (guide_local_clearance_2d_m < go_planner_topology::kNarrowCorridorAheadThresholdM);
    const bool narrow_ahead = go_planner_topology::isNarrowCorridorAhead(
        guide_w_ahead_m, guide_local_clearance_2d_m);
    const double dist_to_final_goal = std::hypot(goal.x - start.x, goal.y - start.y);
    const bool using_safe_lookahead = has_safe_lookahead && (!safe_la_reached_end || guide_projected);
    if (using_safe_lookahead) {
      solver_goal.x = safe_la_x;
      solver_goal.y = safe_la_y;
      solver_goal.z = safe_la_z;
      if (dist_to_final_goal >= 0.35) {
        solver_goal.yaw = safe_la_yaw;
      }
    } else if (dist_to_final_goal >= 0.35) {
      solver_goal.yaw = std::atan2(solver_goal.y - start.y, solver_goal.x - start.x);
    }

    // Hold map_mutex_ only for lightweight snapshot validation + GPU MPPI solve (zero 3D copy).
    std::unique_lock<std::mutex> gpu_snapshot_lock(map_mutex_);
    if (!snapshot_received_) {
      gpu_snapshot_lock.unlock();
      publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "waiting_for_synchronized_scan");
      return;
    }
    const ros::Time cloud_stamp = last_cloud_stamp_;
    if ((now - cloud_stamp).toSec() < -.01 || (now - cloud_stamp).toSec() > kCloudFreshnessS) {
      gpu_snapshot_lock.unlock();
      publishState(go_planner_msgs::PlannerState::HEALTH_STOP, "stale_state_or_map_snapshot");
      return;
    }
    const auto& snapshot = latest_snapshot_;
    // Always resolve solver_goal.z from local/global support elevation whenever not using
    // an intermediate lookahead (covers both empty guide and short-range < 1.40 m end goals,
    // preventing RViz 2D Nav Goal default z = 0.0 from corrupting terminal height cost).
    if (!using_safe_lookahead) {
      bool local_has_z = false;
      double local_z = 0.0;
      const int gx = static_cast<int>(std::floor((solver_goal.x - snapshot.origin_x) / snapshot.resolution));
      const int gy = static_cast<int>(std::floor((solver_goal.y - snapshot.origin_y) / snapshot.resolution));
      if (gx >= 0 && gy >= 0 && gx < snapshot.nx && gy < snapshot.ny) {
        const auto gid = static_cast<std::size_t>(gy) * snapshot.nx + gx;
        if (gid < snapshot.support_valid.size() && snapshot.support_valid[gid] &&
            gid < snapshot.support_z.size() && std::isfinite(snapshot.support_z[gid])) {
          local_z = snapshot.support_z[gid];
          local_has_z = true;
        } else {
          double z_sum = 0.0;
          int z_cnt = 0;
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              const int nx = gx + dx, ny = gy + dy;
              if (nx < 0 || ny < 0 || nx >= snapshot.nx || ny >= snapshot.ny) continue;
              const auto nid = static_cast<std::size_t>(ny) * snapshot.nx + nx;
              if (nid < snapshot.support_valid.size() && snapshot.support_valid[nid] &&
                  nid < snapshot.support_z.size() && std::isfinite(snapshot.support_z[nid])) {
                z_sum += snapshot.support_z[nid];
                ++z_cnt;
              }
            }
          }
          if (z_cnt > 0) {
            local_z = z_sum / static_cast<double>(z_cnt);
            local_has_z = true;
          }
        }
      }
      solver_goal.z = go_planner_topology::Global2p5dMap::resolveGoalSupportZ(
          local_has_z, local_z, guide_has_goal_support_z, guide_goal_support_z, start.support_z);
    }
    const std::size_t ray_count = last_ray_count_;
    const auto terrain_mode = terrain_fsm_.update(
        now.toSec(), latest_local_slope_rad_, latest_local_continuous_stairs_);
    bool force_replan_requested = false, goal_changed = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      force_replan_requested = force_replan_reset_warm_start_;
      force_replan_reset_warm_start_ = false;
      goal_changed = goal_changed_reset_escape_;
      goal_changed_reset_escape_ = false;
    }
    bool force_replan_reset = false;
    if (force_replan_requested &&
        go_planner_topology::shouldResetWarmStartForForceReplan(
            now.toSec(), last_force_replan_warm_reset_.toSec(),
            !last_force_replan_warm_reset_.isZero(), 0.50)) {
      force_replan_reset = true;
      last_force_replan_warm_reset_ = now;
    }
    const double shield_age_s =
        have_shield_state ? (now - shield_state_stamp).toSec() : std::numeric_limits<double>::infinity();
    const bool shield_fresh =
        have_shield_state && shield_age_s >= -0.05 && shield_age_s <= 0.30;
    const bool shield_hard_stop_below_3cm =
        shield_fresh &&
        go_planner_topology::isShieldHardStopBelowClearance(shield_reason, shield_raw_clearance_m);
    if (goal_changed) {
      escape_fsm_.reset();
      escape_backtrack_waypoints_.clear();
      escape_waypoint_index_ = 0;
      stall_since_ = ros::Time(0);
      progress_watchdog_.reset();
      goal_received_time_ = now;
      escape_phase_since_ = ros::Time(0);
      in_place_stall_since_ = ros::Time(0);
      in_place_pullback_latched_ = false;
      in_place_pullback_bonus_used_ = false;
      in_place_pullback_since_ = ros::Time(0);
      last_force_replan_warm_reset_ = ros::Time(0);
      consecutive_mppi_failures_ = 0;
      last_predicted_clearance_ = 0.0;
      has_last_clearance_ = false;
      has_warm_solver_goal_ = false;
      vert_in_low_long_active_ = false;
      overhead_clear_since_ = ros::Time(0);
      sharp_sbend_since_ = ros::Time(0);
      backtrack_budget_.reset();
      low_ceiling_debounce_.reset();
    }
    backtrack_budget_.onNewGoal(generation);
    // Maintain safe visited pose history ONLY during normal IDLE travel (>= 0.12 m spacing)
    // so BACKTRACK and COMPACT_TURN trajectories never pollute history and cause ping-pong loops.
    const bool has_hist = !pose_history_.empty();
    if (go_planner_topology::shouldRecordPoseHistory(
            escape_fsm_.state(), has_hist, start.x, start.y,
            has_hist ? pose_history_.back()[0] : 0.0,
            has_hist ? pose_history_.back()[1] : 0.0, 0.12)) {
      pose_history_.push_back({{start.x, start.y, start.yaw}});
      if (pose_history_.size() > 160) pose_history_.pop_front();
    }
    const double dist_to_user_goal = std::hypot(goal.x - start.x, goal.y - start.y);
    if (!dynamic_obstacles.empty()) last_dynamic_seen_ = now;
    const bool recent_dynamic = !last_dynamic_seen_.isZero() && (now - last_dynamic_seen_).toSec() < 1.2;
    bool dynamic_blocking_ahead = false;
    for (const auto& obs : dynamic_obstacles) {
      if (std::hypot(obs.x - start.x, obs.y - start.y) <= 3.5) {
        dynamic_blocking_ahead = true;
        break;
      }
    }
    const bool dynamic_freeze = dynamic_blocking_ahead || recent_dynamic;

    // Continuous yaw-aligned XZ sagittal two-zone asymmetric forward OBB overhead ceiling height:
    //   - Near-body zone: x_local in [-0.85, +0.65] m, |y_local| <= 0.32 m (>= 3 cluster pts)
    //     keeps side walls and workbench edges out of the sagittal lift corridor.
    //   - Far-forward lookahead: x_local in [+0.65, +1.55] m, |y_local| <= 0.72 m (>= 5 cluster pts)
    //     reaches outside the +45 deg Mid-360 central blind cone so real low beams/lintels are
    //     detected ~1.2 m early without single-point clutter false triggers.
    //   - LowCeilingDebounce requires >= 2 consecutive frames to enter LOW (<= 1.25 m).
    double raw_z_ceil_m = std::numeric_limits<double>::infinity();
    const double z_base = odom.pose.pose.position.z;
    for (const auto& scan_pts : recent_overhead_scans_) {
      raw_z_ceil_m = std::min(raw_z_ceil_m, go_planner_topology::overheadCeilingHeightM(
          start.x, start.y, z_base, base_height_m_, start.yaw, scan_pts, -0.85, 0.65, 0.32, 3));
      raw_z_ceil_m = std::min(raw_z_ceil_m, go_planner_topology::overheadCeilingHeightM(
          start.x, start.y, z_base, base_height_m_, start.yaw, scan_pts, 0.65, 1.55, 0.72, 5));
    }
    const double z_ceil_m = low_ceiling_debounce_.filter(raw_z_ceil_m);
    const auto ceiling_regime = go_planner_topology::classifyCeilingRegime(z_ceil_m);
    const bool overhead_clear = (ceiling_regime == go_planner_topology::CeilingRegime::OPEN);
    const bool mid_ceiling_zone = (ceiling_regime == go_planner_topology::CeilingRegime::MID);
    // Compute exact current highest payload/arm point above local floor to detect mandatory
    // ceiling-height lowering (rod_z_max > z_ceil_m - 0.15 m) vs safe obstacle micro-adjustment.
    double rod_z_max_above_floor = base_height_m_;
    {
      const double z_floor = z_base - base_height_m_;
      const auto base_tf = go_planner_common::from_xyz_rpy(
          start.x, start.y, z_base, start.roll, start.pitch, start.yaw);
      double q_cur[6];
      for (int j = 0; j < 6; ++j) q_cur[j] = start.arm[j];
      go_planner_common::Transform3d links[7];
      go_planner_common::piper_fk_from_base(q_cur, links);
      for (int i = 0; i < 7; ++i) {
        const auto wl = go_planner_common::multiply(base_tf, links[i]);
        rod_z_max_above_floor = std::max(rod_z_max_above_floor, wl.v[11] - z_floor);
      }
      const auto mount_tf = go_planner_common::from_xyz_rpy(
          payload_mount_.xyz[0], payload_mount_.xyz[1], payload_mount_.xyz[2],
          payload_mount_.rpy[0], payload_mount_.rpy[1], payload_mount_.rpy[2]);
      const auto payload_tf = go_planner_common::multiply(
          go_planner_common::multiply(base_tf, links[6]), mount_tf);
      for (const auto& pt : payload_points_) {
        const double wz = payload_tf.v[8] * pt.xyz[0] + payload_tf.v[9] * pt.xyz[1] +
                          payload_tf.v[10] * pt.xyz[2] + payload_tf.v[11];
        rod_z_max_above_floor = std::max(rod_z_max_above_floor, (wz + pt.radius) - z_floor);
      }
    }
    // Legacy task15 vertical posture (max |y|=0.095 m, z_top=1.82 m, self=+0.078 m),
    // homotopic XZ sagittal-plane posture family, and mid-height centered posture (rod_z ~ 1.18 m).
    constexpr std::array<double, 6> kVertPosArm{{-0.0870, 1.4143, -1.7817, 0.3970, 0.4873, 1.2160}};
    constexpr std::array<double, 6> kHomotopicLowArm{{
        go_planner_common::kHomotopicLowLongArm[0], go_planner_common::kHomotopicLowLongArm[1],
        go_planner_common::kHomotopicLowLongArm[2], go_planner_common::kHomotopicLowLongArm[3],
        go_planner_common::kHomotopicLowLongArm[4], go_planner_common::kHomotopicLowLongArm[5]}};
    constexpr std::array<double, 6> kHomotopicVertArm{{
        go_planner_common::kHomotopicVertArm[0], go_planner_common::kHomotopicVertArm[1],
        go_planner_common::kHomotopicVertArm[2], go_planner_common::kHomotopicVertArm[3],
        go_planner_common::kHomotopicVertArm[4], go_planner_common::kHomotopicVertArm[5]}};
    constexpr std::array<double, 6> kMidHeightArm{{
        go_planner_common::kMidHeightCenteredArm[0], go_planner_common::kMidHeightCenteredArm[1],
        go_planner_common::kMidHeightCenteredArm[2], go_planner_common::kMidHeightCenteredArm[3],
        go_planner_common::kMidHeightCenteredArm[4], go_planner_common::kMidHeightCenteredArm[5]}};
    constexpr std::array<double, 6> kNeutralVertArm{{
        go_planner_common::kNeutralVertArm[0], go_planner_common::kNeutralVertArm[1],
        go_planner_common::kNeutralVertArm[2], go_planner_common::kNeutralVertArm[3],
        go_planner_common::kNeutralVertArm[4], go_planner_common::kNeutralVertArm[5]}};
    constexpr std::array<double, 6> kLowRightArm{{
        go_planner_common::kLowRightMirrorArm[0], go_planner_common::kLowRightMirrorArm[1],
        go_planner_common::kLowRightMirrorArm[2], go_planner_common::kLowRightMirrorArm[3],
        go_planner_common::kLowRightMirrorArm[4], go_planner_common::kLowRightMirrorArm[5]}};
    constexpr std::array<double, 6> kLowLeftArm{{
        go_planner_common::kLowLeftMirrorArm[0], go_planner_common::kLowLeftMirrorArm[1],
        go_planner_common::kLowLeftMirrorArm[2], go_planner_common::kLowLeftMirrorArm[3],
        go_planner_common::kLowLeftMirrorArm[4], go_planner_common::kLowLeftMirrorArm[5]}};
    // In neutral-seed mode, choose left vs right low-duck mirror dynamically from local scan
    // left/right openness (zero default right bias) ONLY outside LOW regime, then latch while
    // ducking under a low beam so q1/q4/q6 never flip-flop +/-3 rad mid-passage.
    if (parameters_.use_neutral_arm_seed) {
      if (ceiling_regime != go_planner_topology::CeilingRegime::LOW) {
        low_duck_side_latched_ = false;
      }
      if (!low_duck_side_latched_) {
        const double cy = std::cos(start.yaw), sy = std::sin(start.yaw);
        const double z_floor = z_base - base_height_m_;
        double left_min = 1.20, right_min = 1.20;
        for (const auto& scan_pts : recent_overhead_scans_) {
          for (const auto& pt : scan_pts) {
            const double pz_rel = pt[2] - z_floor;
            if (pz_rel < 0.35 || pz_rel > 1.35) continue;
            const double dx = pt[0] - start.x, dy = pt[1] - start.y;
            const double xl = cy * dx + sy * dy;
            const double yl = -sy * dx + cy * dy;
            if (xl < -0.50 || xl > 1.50) continue;
            if (yl > 0.15 && yl < left_min) left_min = yl;
            if (yl < -0.15 && (-yl) < right_min) right_min = -yl;
          }
        }
        if (right_min + 0.12 < left_min) low_duck_prefer_left_ = true;
        else if (left_min + 0.12 < right_min) low_duck_prefer_left_ = false;
        else low_duck_prefer_left_ = (start.arm[0] >= 0.0);
        if (ceiling_regime == go_planner_topology::CeilingRegime::LOW) {
          low_duck_side_latched_ = true;
        }
      }
    }
    const std::array<double, 6>& active_low_arm =
        parameters_.use_neutral_arm_seed
            ? (low_duck_prefer_left_ ? kLowLeftArm : kLowRightArm)
            : kHomotopicLowArm;

    // Continuous heading target & error against visibility-checked safe lookahead.
    double fov_target_yaw = solver_goal.yaw;
    double yaw_err_abs = 0.0;
    if (dist_to_user_goal > 0.35 &&
        escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
      const double gdx = solver_goal.x - start.x, gdy = solver_goal.y - start.y;
      const double gdist = std::hypot(gdx, gdy);
      if (using_safe_lookahead) {
        if (gdist <= 0.25 && safe_la_sharp_turn) {
          fov_target_yaw = safe_la_yaw;
        } else if (gdist > 0.10) {
          const double bearing = std::atan2(gdy, gdx);
          fov_target_yaw = safe_la_sharp_turn
              ? std::remainder(bearing + 0.30 * std::remainder(safe_la_yaw - bearing, 2.0 * M_PI), 2.0 * M_PI)
              : bearing;
        } else {
          fov_target_yaw = safe_la_yaw;
        }
      } else if (gdist > 0.10) {
        fov_target_yaw = std::atan2(gdy, gdx);
      }
      yaw_err_abs = std::fabs(std::remainder(fov_target_yaw - start.yaw, 2.0 * M_PI));
    }
    const bool on_stairs_mode = (terrain_mode == go_planner_topology::TerrainMode::STAIR);
    const bool large_heading_turn =
        (dist_to_user_goal > 0.35 &&
         escape_fsm_.state() == go_planner_topology::EscapeState::IDLE &&
         yaw_err_abs > 0.70);
    const bool use_low_long_mode = prefer_low_longitudinal_narrow_ && !on_stairs_mode;
    // Scan A* guide 0.30..1.60 m ahead for upcoming sharp narrow bends to trigger pre-emptive lift.
    const double ahead_turn_angle_rad = go_planner_topology::computeAheadTurnAngleRad(
        guide_world_path, start.x, start.y, start.yaw, 0.30, 1.60);
    // Debounce overhead_clear and sharp narrow-corridor turn in low-longitudinal mode; preserve
    // vert_in_low_long_active_ across IN_PLACE_ADJUST / BACKTRACK / COMPACT_TURN until exiting bend.
    if (overhead_clear) {
      if (overhead_clear_since_.isZero()) overhead_clear_since_ = now;
    } else {
      overhead_clear_since_ = ros::Time(0);
      vert_in_low_long_active_ = false;
    }
    const bool overhead_clear_sustained =
        overhead_clear && !overhead_clear_since_.isZero() &&
        (now - overhead_clear_since_).toSec() >= 0.40;
    const bool in_tight_sbend = (guide_local_clearance_2d_m < 0.60);
    const bool narrow_turn_ahead =
        go_planner_topology::isNarrowCorridorAhead(
            guide_w_ahead_m, guide_local_clearance_2d_m, 0.65) &&
        (ahead_turn_angle_rad > 0.70);
    const bool forward_blocked_tight = (consecutive_mppi_failures_ >= 3);
    const bool sharp_sbend_enter_cond =
        use_low_long_mode && overhead_clear_sustained &&
        dist_to_user_goal > 0.35 &&
        (narrow_turn_ahead ||
         (in_tight_sbend && (yaw_err_abs > 0.55 || forward_blocked_tight)));
    if (sharp_sbend_enter_cond) {
      if (sharp_sbend_since_.isZero()) sharp_sbend_since_ = now;
      const double lift_debounce_s = narrow_turn_ahead ? 0.15 : 0.25;
      if ((now - sharp_sbend_since_).toSec() >= lift_debounce_s) {
        vert_in_low_long_active_ = true;
      }
    } else {
      sharp_sbend_since_ = ros::Time(0);
      if (!use_low_long_mode || !overhead_clear || dist_to_user_goal <= 0.35 ||
          (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE &&
           yaw_err_abs < 0.35 && ahead_turn_angle_rad < 0.45 &&
           guide_local_clearance_2d_m >= 0.65)) {
        vert_in_low_long_active_ = false;
      }
    }
    const bool allow_vert_in_low_long = vert_in_low_long_active_;
    const bool want_mid_height_idle = parameters_.use_neutral_arm_seed
        ? (use_low_long_mode && !allow_vert_in_low_long &&
           ceiling_regime != go_planner_topology::CeilingRegime::LOW)
        : (use_low_long_mode && mid_ceiling_zone);
    const bool want_low_long_idle =
        use_low_long_mode && !allow_vert_in_low_long && !want_mid_height_idle;
    const bool want_vertical_idle =
        !on_stairs_mode && overhead_clear &&
        (allow_vert_in_low_long || (!use_low_long_mode && (narrow_ahead || large_heading_turn)));
    const bool want_compact_idle = want_vertical_idle || want_mid_height_idle || want_low_long_idle;
    const std::array<double, 6>& active_vert_arm = use_low_long_mode
        ? (parameters_.use_neutral_arm_seed ? kNeutralVertArm : kHomotopicVertArm)
        : kVertPosArm;
    const std::array<double, 6>& ceiling_default_arm =
        want_mid_height_idle ? kMidHeightArm : active_low_arm;
    const std::array<double, 6>& compact_idle_arm =
        want_vertical_idle ? active_vert_arm : ceiling_default_arm;
    double max_arm_err_vert = 0.0;
    for (int j = 0; j < 6; ++j) {
      max_arm_err_vert = std::max(max_arm_err_vert, std::fabs(start.arm[j] - compact_idle_arm[j]));
    }
    // Effective clearance combines 3D ESDF and fresh 50 Hz raw-cloud shield clearance
    // (<= 0.30 s) so planner/FSM immediately sees < 3 cm shield hard stops.
    double effective_clearance_m = has_last_clearance_
        ? last_predicted_clearance_
        : (guide_local_clearance_2d_m >= 0.45 ? 0.25 : 0.08);
    if (shield_fresh && std::isfinite(shield_raw_clearance_m)) {
      effective_clearance_m = std::min(effective_clearance_m, shield_raw_clearance_m);
    }
    double low_arm_max_err = 0.0;
    for (int j = 0; j < 6; ++j) {
      low_arm_max_err = std::max(low_arm_max_err, std::fabs(start.arm[j] - active_low_arm[j]));
    }
    // Only trigger mandatory overhead lowering throttle when the rod exceeds z_ceil_m - 0.08 m
    // AND has NOT already converged to the safe low flat posture (< 0.25 rad, clearance >= 0.03 m).
    const bool ceiling_height_exceeded =
        go_planner_topology::shouldThrottleForCeilingHeight(
            z_ceil_m, rod_z_max_above_floor, low_arm_max_err, effective_clearance_m, 0.08);
    // Initial foyer fold detection (tracks until initial lateral START_ARM converges <= 0.35 rad).
    const bool initial_low_long_stow =
        want_low_long_idle && (max_arm_err_vert > 0.35) &&
        (pose_history_.size() <= 1 ||
         (!goal_received_time_.isZero() && (now - goal_received_time_).toSec() < 12.0));
    const bool stowing_toward_vert =
        (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE &&
         want_compact_idle && max_arm_err_vert > 0.25);
    const double vx_heading_scale_idle = (dist_to_user_goal > 0.35)
        ? go_planner_topology::continuousHeadingVxScale(yaw_err_abs)
        : 1.0;
    double arm_base_scale_idle =
        go_planner_topology::armConvergenceBaseScale(want_compact_idle, max_arm_err_vert);
    if (initial_low_long_stow) {
      // Unfreeze open-space startup while preventing charging forward before shoulder yaw q1
      // enters the XZ sagittal plane (transverse rod sweeps +/-0.75 m when |dq1| > 0.35 rad).
      if (std::fabs(start.arm[0] - compact_idle_arm[0]) > 0.35 && effective_clearance_m >= 0.03) {
        arm_base_scale_idle = std::clamp(arm_base_scale_idle, 0.25, 0.25);
      } else if (effective_clearance_m > 0.12 && !(narrow_ahead && max_arm_err_vert > 0.75)) {
        arm_base_scale_idle = std::max(arm_base_scale_idle, 0.55);
      } else if (effective_clearance_m < 0.03) {
        arm_base_scale_idle = std::min(arm_base_scale_idle, 0.05);
      } else {
        arm_base_scale_idle = std::clamp(
            arm_base_scale_idle, 0.35, (effective_clearance_m < 0.08) ? 0.35 : 0.55);
      }
    } else if (ceiling_height_exceeded) {
      // Rod/arm currently exceeds the detected overhead ceiling envelope ahead:
      // throttle forward travel so mandatory arm lowering completes BEFORE reaching
      // the low beam/lintel, while staying >= 0.06 m/s to avoid slow-crawl watchdog cycling.
      arm_base_scale_idle = go_planner_topology::ceilingTransitionBaseScale(
          arm_base_scale_idle, parameters_.max_vx, 0.06);
    } else if (want_low_long_idle || want_mid_height_idle) {
      // Never choke max_vx into the 0.007 m/s stiction deadband during MID-ceiling 3D obstacle
      // clearance (where MPPI intentionally deviates > 0.45 rad from kMidHeightArm) or LOW travel.
      arm_base_scale_idle = go_planner_topology::idleMidLowArmBaseScale(
          want_mid_height_idle, effective_clearance_m, max_arm_err_vert);
    } else if (allow_vert_in_low_long && effective_clearance_m > 0.12 &&
               std::fabs(start.arm[0] - compact_idle_arm[0]) <= 0.35) {
      // Smooth move-while-lifting once shoulder yaw q1 is inside the XZ sagittal plane
      // (avoid driving forward while the initial transverse rod still sweeps +/-0.75 m).
      arm_base_scale_idle = std::max(arm_base_scale_idle, 0.55);
    }
    const bool in_goal_startup_grace =
        !goal_received_time_.isZero() &&
        (now - goal_received_time_).toSec() < go_planner_topology::kGoalStartupGraceS;

    if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
      backtrack_budget_.observeIdleProgress(start.x, start.y, goal.x, goal.y);
    }
    // Track static dead-end stall AND whole-body net-progress watchdog
    // (protected by 2.5 s new-goal startup grace and dynamic obstacle freeze).
    const auto beginEscapeFromIdle = [&](bool route_failed, bool wb_blocked) {
      const auto next_state = escape_fsm_.trigger(route_failed, wb_blocked, use_low_long_mode);
      if (next_state == go_planner_topology::EscapeState::IN_PLACE_ADJUST) {
        escape_phase_since_ = now;
        in_place_anchor_xy_ = {{start.x, start.y}};
        in_place_stall_anchor_xy_ = {{start.x, start.y}};
        in_place_stall_since_ = now;
        in_place_pullback_latched_ = false;
        in_place_pullback_bonus_used_ = false;
        in_place_pullback_since_ = ros::Time(0);
        in_place_target_yaw_ = has_safe_lookahead ? safe_la_yaw : fov_target_yaw;
        warm_start_valid_ = false;
      }
    };
    if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE &&
        dist_to_user_goal > 0.35 && !in_goal_startup_grace) {
      const bool on_stairs = (terrain_mode == go_planner_topology::TerrainMode::STAIR);
      if (!dynamic_freeze) {
        const bool astar_blocked =
            (guide_result.status == go_planner_topology::AstarStatus::NO_PATH ||
             (guide_result.status == go_planner_topology::AstarStatus::TIMEOUT && dist_to_user_goal <= 3.0));
        const bool blocked_now = on_stairs ? (consecutive_mppi_failures_ >= 8)
                                           : (astar_blocked || consecutive_mppi_failures_ >= 6);
        if (blocked_now) {
          if (stall_since_.isZero()) {
            stall_since_ = now;
            stall_anchor_xy_ = {{start.x, start.y}};
          } else {
            const double moved = std::hypot(start.x - stall_anchor_xy_[0], start.y - stall_anchor_xy_[1]);
            if (moved >= 0.06) {
              stall_since_ = now;
              stall_anchor_xy_ = {{start.x, start.y}};
            } else if ((now - stall_since_).toSec() >= (on_stairs ? 2.5 : 1.2)) {
              beginEscapeFromIdle(astar_blocked, consecutive_mppi_failures_ >= 6);
            }
          }
        } else {
          stall_since_ = ros::Time(0);
        }
      } else {
        stall_since_ = ros::Time(0);
      }
      if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
        const bool initial_start_stow_grace =
            initial_low_long_stow && pose_history_.size() <= 1 &&
            (goal_received_time_.isZero() || (now - goal_received_time_).toSec() < 20.0);
        if (initial_start_stow_grace) {
          // Do not trip stall watchdog or enqueue start-pose Tabu while executing initial lengthwise fold.
          progress_watchdog_.reset();
        } else {
          go_planner_topology::WholeBodyWatchdogInput w_in;
          w_in.now_s = now.toSec();
          w_in.x = start.x;
          w_in.y = start.y;
          w_in.yaw = start.yaw;
          w_in.stowing_arm = stowing_toward_vert;
          w_in.arm_max_err_rad = max_arm_err_vert;
          // Match the 50 Hz safety shield's physical arm velocity cap (0.80 rad/s) so
          // dynamicStowTimeoutS T_max reflects real stow duration instead of premature ~1.1 s trips.
          w_in.max_arm_vel_rad_s = limits_.velocity[0];
          w_in.on_stairs = on_stairs;
          w_in.dynamic_blocking = dynamic_freeze;
          w_in.speed_scale = vx_heading_scale_idle * arm_base_scale_idle;
          w_in.in_startup_grace = in_goal_startup_grace;
          if (progress_watchdog_.update(w_in)) {
            beginEscapeFromIdle(true, true);
            progress_watchdog_.reset();
          }
        }
      }
    } else if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
      stall_since_ = ros::Time(0);
      progress_watchdog_.reset();
    }
    // Evaluate open-space width at a candidate historic point using 2D occupied projection (40 KB).
    const auto isOpenTurnZone = [&](double wx, double wy) -> bool {
      const int cx = static_cast<int>(std::floor((wx - snapshot.origin_x) / snapshot.resolution));
      const int cy = static_cast<int>(std::floor((wy - snapshot.origin_y) / snapshot.resolution));
      const int rad = static_cast<int>(std::ceil(0.75 / snapshot.resolution));
      if (cx - rad < 0 || cy - rad < 0 || cx + rad >= snapshot.nx || cy + rad >= snapshot.ny) return false;
      if (latest_occupied_2d_.size() != static_cast<std::size_t>(snapshot.nx) * snapshot.ny) return false;
      for (int dy = -rad; dy <= rad; ++dy) for (int dx = -rad; dx <= rad; ++dx) {
        if (dx * dx + dy * dy > rad * rad) continue;
        if (latest_occupied_2d_[static_cast<std::size_t>(cy + dy) * snapshot.nx + (cx + dx)]) return false;
      }
      return true;
    };
    const auto chooseLookaheadBearingYaw = [&]() -> double {
      if (has_safe_lookahead) {
        const double ldx = safe_la_x - start.x, ldy = safe_la_y - start.y;
        return (std::hypot(ldx, ldy) > 0.15) ? std::atan2(ldy, ldx) : safe_la_yaw;
      }
      return fov_target_yaw;
    };
    const auto chooseCompactTurnYaw = [&]() -> double {
      if (has_safe_lookahead) {
        const double cand_yaw = chooseLookaheadBearingYaw();
        // In low-longitudinal obstacle courses, always align toward the global A* lookahead
        // bearing (e.g., doorway/S-bend centerline) rather than spinning 180 deg backwards
        // when the route continues forward. Keep >= 0.90 rad dead-end U-turn rule for task15.
        if (use_low_long_mode ||
            std::fabs(std::remainder(cand_yaw - start.yaw, 2.0 * M_PI)) >= 0.90) {
          return cand_yaw;
        }
      }
      return std::remainder(start.yaw + M_PI, 2.0 * M_PI);
    };
    // Priority 1 recovery: in-place whole-body posture & heading adjustment (max_reverse_vx = 0.0,
    // 4.5 s timeout). Only escalates to short hard-capped BACKTRACK if in-place recovery times out.
    // Bias gently toward upright homotopic posture ONLY when overhead is clear AND a real turn or
    // repeated forward block requires it; straight doorway alignments keep the low sagittal prior.
    double in_place_stalled_s = 0.0;
    if (escape_fsm_.state() == go_planner_topology::EscapeState::IN_PLACE_ADJUST) {
      if (in_place_stall_since_.isZero()) {
        in_place_stall_since_ = now;
        in_place_stall_anchor_xy_ = {{start.x, start.y}};
      } else if (std::hypot(start.x - in_place_stall_anchor_xy_[0],
                            start.y - in_place_stall_anchor_xy_[1]) >= 0.04) {
        in_place_stall_since_ = now;
        in_place_stall_anchor_xy_ = {{start.x, start.y}};
      }
      in_place_stalled_s = std::max(0.0, (now - in_place_stall_since_).toSec());
      if (has_safe_lookahead) {
        in_place_target_yaw_ = chooseLookaheadBearingYaw();
      }
      const double in_place_yaw_err =
          std::fabs(std::remainder(in_place_target_yaw_ - start.yaw, 2.0 * M_PI));
      const bool need_vert_in_place =
          overhead_clear &&
          (vert_in_low_long_active_ || in_place_yaw_err > 0.55 || consecutive_mppi_failures_ >= 3);
      const std::array<double, 6>& target_arm =
          need_vert_in_place ? active_vert_arm
                             : ((mid_ceiling_zone ||
                                 (parameters_.use_neutral_arm_seed &&
                                  ceiling_regime != go_planner_topology::CeilingRegime::LOW))
                                    ? kMidHeightArm
                                    : active_low_arm);
      const double in_place_elapsed =
          escape_phase_since_.isZero() ? 0.0 : (now - escape_phase_since_).toSec();
      const double disp_x = start.x - in_place_anchor_xy_[0];
      const double disp_y = start.y - in_place_anchor_xy_[1];
      const double forward_disp = std::cos(start.yaw) * disp_x + std::sin(start.yaw) * disp_y;
      const bool recovered_forward = (forward_disp >= 0.12);
      if (recovered_forward) {
        if (need_vert_in_place && use_low_long_mode) {
          vert_in_low_long_active_ = true;
        }
        escape_fsm_.in_place_resolved(true);
        stall_since_ = ros::Time(0);
        progress_watchdog_.reset();
        escape_phase_since_ = ros::Time(0);
        warm_start_valid_ = false;
      } else if (in_place_elapsed >= 4.5) {
        if (backtrack_budget_.canBacktrack()) {
          escape_fsm_.in_place_resolved(false);  // -> FIND_BACKTRACK
        } else {
          // Cross-round cumulative backtrack cap (0.80 m) or max no-progress attempts reached:
          // do NOT cascade further back or loop on zero-displacement retries.
          if (!dynamic_freeze && !(use_low_long_mode && pose_history_.size() <= 1)) {
            {
              std::lock_guard<std::mutex> tlock(tabu_mutex_);
              pending_tabu_.push_back({start.x, start.y, 0.55, 30.0, now.toSec(), 4.0f});
            }
            astar_cv_.notify_one();
            ROS_INFO("[PlannerTabu] backtrack budget exhausted (%.2f/%.2f m, attempts=%d/%d); soft tabu at (%.2f, %.2f)",
                     backtrack_budget_.cumulative_used_m, backtrack_budget_.max_cumulative_m,
                     backtrack_budget_.consecutive_no_progress_attempts,
                     backtrack_budget_.max_no_progress_attempts,
                     start.x, start.y);
          }
          escape_fsm_.reset();
          stall_since_ = ros::Time(0);
          progress_watchdog_.reset();
          escape_phase_since_ = ros::Time(0);
          warm_start_valid_ = false;
        }
      } else {
        solver_goal.yaw = in_place_target_yaw_;
        solver_goal.arm = target_arm;
      }
    }
    if (escape_fsm_.state() == go_planner_topology::EscapeState::FIND_BACKTRACK) {
      // Mark stalled location as Tabu (first trigger: radius 0.60 m, penalty 4.0, TTL 45 s;
      // shrunk over 60 s window on repeats) so a single escape never seals a 1.05 m narrow gate.
      if (!dynamic_freeze && !(use_low_long_mode && pose_history_.size() <= 1)) {
        {
          std::lock_guard<std::mutex> tlock(tabu_mutex_);
          pending_tabu_.push_back({start.x, start.y, 0.60, 45.0, now.toSec(), 4.0f});
        }
        astar_cv_.notify_one();
        ROS_INFO("[PlannerTabu] enqueue tabu at (%.2f, %.2f) r=0.60 p=4.0 ttl=45.0 pose_hist=%zu",
                 start.x, start.y, pose_history_.size());
      }
      escape_backtrack_waypoints_.clear();
      escape_waypoint_index_ = 0;
      backtrack_start_xy_ = {{start.x, start.y}};
      backtrack_budget_.markBacktrackAnchor(start.x, start.y);
      const double round_limit_m = use_low_long_mode
          ? backtrack_budget_.remainingForNextRound()
          : 2.2;
      backtrack_round_limit_m_ = round_limit_m;
      double accumulated = 0.0;
      bool found_anchor = false;
      if (!use_low_long_mode || backtrack_budget_.canBacktrack()) {
        for (int i = static_cast<int>(pose_history_.size()) - 1; i >= 0; --i) {
          if (!escape_backtrack_waypoints_.empty()) {
            accumulated += std::hypot(pose_history_[i][0] - escape_backtrack_waypoints_.back()[0],
                                      pose_history_[i][1] - escape_backtrack_waypoints_.back()[1]);
          }
          escape_backtrack_waypoints_.push_back(pose_history_[i]);
          if (!use_low_long_mode && accumulated >= 0.75 &&
              isOpenTurnZone(pose_history_[i][0], pose_history_[i][1])) {
            found_anchor = true;
            break;
          }
          if (accumulated >= round_limit_m) {
            found_anchor = true;
            break;
          }
        }
        const double min_accum = use_low_long_mode ? 0.10 : 0.30;
        if (!found_anchor && escape_backtrack_waypoints_.size() >= 2 && accumulated >= min_accum) {
          found_anchor = true;
        }
      }
      // Preserve current safe arm posture on BACKTRACK entry; only bias to low sagittal pose
      // under a very low ceiling (z_ceil_m <= 1.25 m), or mid-height under a mid ceiling.
      if (use_low_long_mode && ceiling_regime == go_planner_topology::CeilingRegime::LOW) {
        escape_backtrack_arm_ = active_low_arm;
      } else if (use_low_long_mode && (mid_ceiling_zone || parameters_.use_neutral_arm_seed)) {
        escape_backtrack_arm_ = kMidHeightArm;
      } else {
        escape_backtrack_arm_ = start.arm;
      }
      escape_turn_yaw_ = chooseCompactTurnYaw();
      escape_phase_since_ = now;
      escape_fsm_.direction_found(found_anchor);
      if (escape_fsm_.state() == go_planner_topology::EscapeState::FAILED) {
        escape_fsm_.reset();
        progress_watchdog_.reset();
      }
      warm_start_valid_ = false;
    }
    bool backtrack_target_behind = true;
    if (escape_fsm_.state() == go_planner_topology::EscapeState::BACKTRACK) {
      while (escape_waypoint_index_ + 1 < escape_backtrack_waypoints_.size()) {
        const auto& wp = escape_backtrack_waypoints_[escape_waypoint_index_];
        if (std::hypot(start.x - wp[0], start.y - wp[1]) <= (use_low_long_mode ? 0.18 : 0.40)) {
          ++escape_waypoint_index_;
        } else {
          break;
        }
      }
      const auto& target_wp = escape_backtrack_waypoints_[escape_waypoint_index_];
      const double wp_dx = target_wp[0] - start.x, wp_dy = target_wp[1] - start.y;
      const double wp_dot = std::cos(start.yaw) * wp_dx + std::sin(start.yaw) * wp_dy;
      backtrack_target_behind = (wp_dot <= 0.15);
      const double bt_timeout_s = use_low_long_mode ? 4.0 : 12.0;
      const bool backtrack_timeout =
          !escape_phase_since_.isZero() && (now - escape_phase_since_).toSec() >= bt_timeout_s;
      const double retreated_m =
          std::hypot(start.x - backtrack_start_xy_[0], start.y - backtrack_start_xy_[1]);
      const bool backtrack_dist_capped =
          use_low_long_mode && (retreated_m >= backtrack_round_limit_m_);
      const double wp_reach_tol = use_low_long_mode ? 0.15 : 0.22;
      if (backtrack_timeout || backtrack_dist_capped ||
          (escape_waypoint_index_ + 1 >= escape_backtrack_waypoints_.size() &&
           std::hypot(start.x - target_wp[0], start.y - target_wp[1]) <= wp_reach_tol)) {
        if (use_low_long_mode) {
          backtrack_budget_.recordBacktrackResult(
              retreated_m, backtrack_timeout, backtrack_start_xy_[0], backtrack_start_xy_[1]);
        }
        // Trim already-consumed tail points from pose_history_ so future escapes never
        // re-pull the robot repeatedly back toward beam_10 over retreated ground.
        go_planner_topology::trimConsumedPoseHistory(pose_history_, escape_waypoint_index_);
        escape_turn_yaw_ = chooseCompactTurnYaw();
        escape_fsm_.backtrack_done(true);
        escape_phase_since_ = now;
        warm_start_valid_ = false;
      } else {
        solver_goal.x = target_wp[0];
        solver_goal.y = target_wp[1];
        solver_goal.yaw = backtrack_target_behind
            ? start.yaw
            : std::atan2(wp_dy, wp_dx);
        solver_goal.arm = escape_backtrack_arm_;
      }
    }
    if (escape_fsm_.state() == go_planner_topology::EscapeState::COMPACT_TURN) {
      double rem = std::remainder(escape_turn_yaw_ - start.yaw, 2.0 * M_PI);
      const double turn_elapsed_s =
          escape_phase_since_.isZero() ? 0.0 : (now - escape_phase_since_).toSec();
      const bool turn_timeout = !escape_phase_since_.isZero() && turn_elapsed_s >= 10.0;
      if (turn_timeout || (turn_elapsed_s >= 0.10 && std::fabs(rem) <= 0.35)) {
        escape_fsm_.posture_compact(true);
        escape_fsm_.reset();
        stall_since_ = ros::Time(0);
        progress_watchdog_.reset();
        escape_phase_since_ = ros::Time(0);
        warm_start_valid_ = false;
      } else {
        // Turn consistently CCW near +/-pi to prevent sign flip-flop oscillation.
        if (std::fabs(rem) > 2.7) rem = 2.7;
        solver_goal.x = start.x;
        solver_goal.y = start.y;
        solver_goal.yaw = std::remainder(start.yaw + std::clamp(rem, -1.2, 1.2), 2.0 * M_PI);
        // Preserve vertical intent during COMPACT_TURN when open overhead; under mid ceiling
        // use kMidHeightArm (rod_z ~ 1.18 m) instead of forcing 0.775 m low lock.
        const bool compact_allow_vert =
            overhead_clear && (!use_low_long_mode || vert_in_low_long_active_ ||
                               (in_narrow_corridor && (std::fabs(rem) > 0.55 || consecutive_mppi_failures_ >= 3)));
        solver_goal.arm = compact_allow_vert
            ? active_vert_arm
            : (use_low_long_mode
                   ? ((mid_ceiling_zone ||
                       (parameters_.use_neutral_arm_seed &&
                        ceiling_regime != go_planner_topology::CeilingRegime::LOW))
                          ? kMidHeightArm
                          : active_low_arm)
                   : escape_backtrack_arm_);
      }
    }
    // Edge-triggered state transition logs (only emitted on change, zero spam).
    if (escape_fsm_.state() != prev_logged_escape_state_) {
      ROS_INFO("[PlannerFSM] escape_state %d -> %d at (%.2f, %.2f) yaw=%.2f overhead_clear=%d z_ceil=%.2f ahead_turn=%.2f vert_mem=%d w_ahead=%.2f pose_hist=%zu",
               static_cast<int>(prev_logged_escape_state_), static_cast<int>(escape_fsm_.state()),
               start.x, start.y, start.yaw, overhead_clear ? 1 : 0,
               std::isfinite(z_ceil_m) ? z_ceil_m : 9.99, ahead_turn_angle_rad,
               vert_in_low_long_active_ ? 1 : 0, guide_w_ahead_m, pose_history_.size());
      prev_logged_escape_state_ = escape_fsm_.state();
    }
    const bool cur_turn_flag = large_heading_turn;
    if (cur_turn_flag != prev_logged_large_turn_) {
      ROS_INFO("[PlannerTurn] large_turn=%d yaw_err=%.2f rad vx_scale=%.2f arm_scale=%.2f want_vert=%d overhead_clear=%d w_ahead=%.2f",
               cur_turn_flag ? 1 : 0, yaw_err_abs,
               go_planner_topology::continuousHeadingVxScale(yaw_err_abs),
               go_planner_topology::armConvergenceBaseScale(want_vertical_idle, max_arm_err_vert),
               want_vertical_idle ? 1 : 0, overhead_clear ? 1 : 0, guide_w_ahead_m);
      prev_logged_large_turn_ = cur_turn_flag;
    }

    // Apply continuous heading & pre-emptive vertical arm posture guidance in IDLE
    // BEFORE warm-start jump validation.
    if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
      if (yaw_err_abs > 1.05) {
        solver_goal.yaw = fov_target_yaw;
      }
      if (want_compact_idle) {
        solver_goal.arm = compact_idle_arm;
      }
    }
    go_planner_mppi::WarmStart warm_start;
    const bool solver_goal_jumped = go_planner_topology::shouldResetWarmStartForSubgoalJump(
        false, has_warm_solver_goal_,
        solver_goal.x, solver_goal.y, warm_solver_goal_.x, warm_solver_goal_.y, 0.65);
    if (warm_start_valid_ && !force_replan_reset && !solver_goal_jumped &&
        warm_goal_generation_ == generation &&
        std::hypot(goal.x - warm_goal_.x, goal.y - warm_goal_.y) <= 0.30 &&
        !warm_controls_.empty() && !warm_states_.empty()) {
      const double elapsed_s = (now - warm_stamp_).toSec();
      const bool have_times = (warm_times_.size() == warm_states_.size() && !warm_times_.empty());
      const double horizon_s = have_times ? static_cast<double>(warm_times_.back())
                                          : (parameters_.dt * go_planner_mppi::kHorizonSteps);
      if (elapsed_s >= 0.0 && elapsed_s < horizon_s) {
        double pred_x = start.x, pred_y = start.y;
        if (have_times) {
          if (elapsed_s <= warm_times_.front()) {
            const double alpha = (warm_times_.front() > 1e-6f) ? (elapsed_s / warm_times_.front()) : 0.0;
            pred_x = warm_start_origin_.x + alpha * (warm_states_.front().x - warm_start_origin_.x);
            pred_y = warm_start_origin_.y + alpha * (warm_states_.front().y - warm_start_origin_.y);
          } else {
            std::size_t idx1 = 1;
            while (idx1 + 1 < warm_times_.size() && warm_times_[idx1] < elapsed_s) ++idx1;
            const std::size_t idx0 = idx1 - 1;
            const double span = std::max(1e-6, static_cast<double>(warm_times_[idx1] - warm_times_[idx0]));
            const double alpha = std::clamp((elapsed_s - warm_times_[idx0]) / span, 0.0, 1.0);
            pred_x = warm_states_[idx0].x + alpha * (warm_states_[idx1].x - warm_states_[idx0].x);
            pred_y = warm_states_[idx0].y + alpha * (warm_states_[idx1].y - warm_states_[idx0].y);
          }
        } else {
          const double u = elapsed_s / parameters_.dt;
          if (u <= 1.0) {
            pred_x = warm_start_origin_.x + u * (warm_states_.front().x - warm_start_origin_.x);
            pred_y = warm_start_origin_.y + u * (warm_states_.front().y - warm_start_origin_.y);
          } else {
            const std::size_t idx0 = std::min<std::size_t>(static_cast<std::size_t>(u) - 1, warm_states_.size() - 1);
            const std::size_t idx1 = std::min(idx0 + 1, warm_states_.size() - 1);
            const double alpha = std::clamp(u - 1.0 - static_cast<double>(idx0), 0.0, 1.0);
            pred_x = warm_states_[idx0].x + alpha * (warm_states_[idx1].x - warm_states_[idx0].x);
            pred_y = warm_states_[idx0].y + alpha * (warm_states_[idx1].y - warm_states_[idx0].y);
          }
        }
        if (std::hypot(start.x - pred_x, start.y - pred_y) <= 0.15) {
          warm_start.valid = true;
          warm_start.elapsed_s = elapsed_s;
          warm_start.controls = warm_controls_;
        }
      }
    }
    if (!warm_start.valid) {
      warm_start_valid_ = false;
      has_warm_solver_goal_ = false;
    }
    auto solve_params = parameters_;
    solve_params.seed = base_seed_ + (++solve_seq_);
    // Non-holonomic wheeled base: forbid lateral vy sampling and strongly penalize vy.
    solve_params.control_noise[1] = 0.0f;
    solve_params.w_vy = std::max(solve_params.w_vy, 10.0f);
    // FOV safety: forbid blind reversing in normal IDLE navigation without dynamic threats.
    solve_params.max_reverse_vx = 0.0f;
    solve_params.enable_reverse_prior = false;
    // Adaptive arm noise: keep the arm steady in open flat space, and restore
    // full 1.0x exploration noise whenever pre-emptive narrow-corridor stowing,
    // mid-height ceiling adaptation, large-angle turning, close obstacles, or dynamics are active.
    if (has_last_clearance_ && last_predicted_clearance_ > 0.25 &&
        !narrow_ahead && !large_heading_turn && !initial_low_long_stow &&
        !want_mid_height_idle && !allow_vert_in_low_long &&
        dynamic_obstacles.empty() &&
        escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
      for (int j = 3; j < go_planner_mppi::kControlDim; ++j) {
        solve_params.control_noise[j] *= 0.35f;
      }
    }
    // Allow emergency reverse up to -0.30 m/s and stabilize heavy rod when dynamic obstacles appear.
    if (!dynamic_obstacles.empty()) {
      solve_params.max_reverse_vx = 0.30f;
      solve_params.enable_reverse_prior = true;
      solve_params.w_arm_vel = std::max(solve_params.w_arm_vel, 0.55f);
    }
    const float adaptive_arm_w = static_cast<float>(
        go_planner_topology::clearanceAdaptiveArmWeight(
            effective_clearance_m,
            escape_fsm_.state() == go_planner_topology::EscapeState::IN_PLACE_ADJUST,
            ceiling_height_exceeded));
    // Continuous whole-body turning & arm-convergence coordination in IDLE (no binary max_vx=0 lock).
    if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
      solve_params.max_vx = static_cast<float>(
          parameters_.max_vx * vx_heading_scale_idle * arm_base_scale_idle);
      // Keep full base turning authority (parameters_.max_wz = 0.50 rad/s) during arm folding
      // so steering never collapses into wheel-leg turning stiction.
      solve_params.max_wz = parameters_.max_wz;
      if (dist_to_user_goal > 0.35 && yaw_err_abs > 0.52) {
        const double turn_blend = std::clamp((yaw_err_abs - 0.52) / 1.05, 0.0, 1.0);
        solve_params.goal_yaw_weight = static_cast<float>(
            parameters_.goal_yaw_weight + turn_blend * (5.0 - parameters_.goal_yaw_weight));
      }
      if (want_compact_idle) {
        if (use_low_long_mode) {
          // Clearance-adaptive arm regularization: open space (clearance >= 0.15 m) stays in
          // [1.5, 2.3], tight obstacle zones (< 0.15 m) decay into [0.2, 0.5] so arm_goal_cost
          // never overrides 3D ESDF soft_clearance_cost (~1.41) around workbenches or pedestals.
          // When rod height exceeds z_ceil_m - 0.15 m, adaptive_arm_w retains 3.5 pull for rapid
          // mandatory lowering; when holding vertical inside open-sky bends, retain ~1.2.
          if (allow_vert_in_low_long && !ceiling_height_exceeded) {
            solve_params.arm_goal_weight = std::max(adaptive_arm_w, 1.20f);
          } else if (parameters_.use_neutral_arm_seed && !ceiling_height_exceeded) {
            // In ESDF-openness + comfort mode, keep arm_goal_weight gentle so local 3D ESDF
            // openness guidance steers smoothly around obstacles without rigid-seed tug-of-war.
            solve_params.arm_goal_weight = std::min(adaptive_arm_w, 0.85f);
          } else {
            solve_params.arm_goal_weight = adaptive_arm_w;
          }
          if (initial_low_long_stow || allow_vert_in_low_long || want_mid_height_idle ||
              ceiling_height_exceeded || effective_clearance_m < 0.15) {
            const float arm_noise_floor =
                (parameters_.use_neutral_arm_seed && !ceiling_height_exceeded) ? 0.30f : 0.42f;
            for (int j = 3; j < go_planner_mppi::kControlDim; ++j) {
              solve_params.control_noise[j] = std::max(solve_params.control_noise[j], arm_noise_floor);
            }
          }
          if (ceiling_height_exceeded) {
            // Terminal arm_goal_weight must stand out against MPPI temperature=8.0 so
            // mandatory lowering ahead of 0.95-1.05 m beams finishes briskly before arrival.
            solve_params.arm_goal_weight = std::max(solve_params.arm_goal_weight, 14.0f);
            solve_params.smoothness_weight = std::min(solve_params.smoothness_weight, 0.25f);
            solve_params.w_arm_vel = parameters_.use_neutral_arm_seed
                ? std::min(solve_params.w_arm_vel, 0.18f)
                : std::min(solve_params.w_arm_vel, 0.05f);
            if (parameters_.w_arm_comfort > 0.f) {
              // Yield comfort regression during mandatory low-beam ducking.
              solve_params.w_arm_comfort *= 0.20f;
            }
            if (parameters_.w_arm_accel > 0.f) {
              solve_params.w_arm_accel *= 0.50f;
            }
          }
          if (initial_low_long_stow && effective_clearance_m > 0.12) {
            solve_params.arm_goal_weight = std::max(solve_params.arm_goal_weight, 2.5f);
            solve_params.w_arm_vel = std::min(solve_params.w_arm_vel, 0.05f);
          }
        } else {
          solve_params.arm_goal_weight = std::max(
              solve_params.arm_goal_weight, large_heading_turn ? 0.65f : 0.60f);
        }
      }
    }
    // Drive MPPI cost weights from TerrainFsm (MODE_STAIR: longitudinal-first + 2.5x COM stability).
    if (terrain_mode == go_planner_topology::TerrainMode::STAIR) {
      solve_params.w_vy = std::max(solve_params.w_vy, 10.0f);
      solve_params.w_wz = 0.60f;
      solve_params.w_vx = 0.005f;
      solve_params.smoothness_weight = 0.05f;
      solve_params.max_vy = std::min(solve_params.max_vy, 0.0f);
      solve_params.w_com_hinge = parameters_.w_com_hinge * 2.5f;
      solve_params.arm_goal_weight = std::max(solve_params.arm_goal_weight, 0.20f);
    }
    // Drive MPPI behavior from DeadendEscapeFsm with clearance-adaptive arm weights so MPPI + 3D ESDF
    // freely optimizes collision-free 3D elevation/tilt over workbenches and pedestals.
    if (escape_fsm_.state() == go_planner_topology::EscapeState::IN_PLACE_ADJUST) {
      double adjust_clearance_m = effective_clearance_m;
      if (consecutive_mppi_failures_ >= 1) {
        adjust_clearance_m = std::min(adjust_clearance_m, last_predicted_clearance_);
      }
      const double pullback_dist = in_place_pullback_latched_
          ? std::hypot(start.x - in_place_pullback_anchor_xy_[0],
                       start.y - in_place_pullback_anchor_xy_[1])
          : 0.0;
      const double pullback_elapsed = (in_place_pullback_latched_ && !in_place_pullback_since_.isZero())
          ? std::max(0.0, (now - in_place_pullback_since_).toSec())
          : 0.0;
      const bool next_pullback_latched = go_planner_topology::updateInPlacePullbackLatch(
          in_place_pullback_latched_, use_low_long_mode, consecutive_mppi_failures_,
          adjust_clearance_m, shield_hard_stop_below_3cm, in_place_stalled_s,
          pullback_dist, pullback_elapsed);
      if (next_pullback_latched && !in_place_pullback_latched_) {
        in_place_pullback_anchor_xy_ = {{start.x, start.y}};
        in_place_pullback_since_ = now;
      } else if (!next_pullback_latched && in_place_pullback_latched_) {
        in_place_pullback_since_ = ros::Time(0);
        // Grant one fresh 4.5 s turn window after completing reverse pull-back so the robot
        // can actually align toward in_place_target_yaw_ instead of immediately escalating.
        if (!in_place_pullback_bonus_used_) {
          escape_phase_since_ = now;
          in_place_anchor_xy_ = {{start.x, start.y}};
          in_place_pullback_bonus_used_ = true;
        }
      } else if (!next_pullback_latched) {
        in_place_pullback_since_ = ros::Time(0);
      }
      in_place_pullback_latched_ = next_pullback_latched;
      const auto directive = go_planner_topology::buildInPlaceAdjustDirective(
          use_low_long_mode, consecutive_mppi_failures_, adjust_clearance_m,
          shield_hard_stop_below_3cm, in_place_stalled_s, parameters_.max_vx,
          start.x, start.y, start.yaw, solver_goal.x, solver_goal.y, solver_goal.yaw,
          0.30, in_place_pullback_latched_);
      solve_params.prefer_reverse = directive.prefer_reverse;
      solve_params.enable_reverse_prior = directive.enable_reverse_prior;
      solve_params.max_reverse_vx = std::max(solve_params.max_reverse_vx, directive.max_reverse_vx);
      solve_params.max_vx = directive.max_vx;
      solver_goal.x = directive.goal_x;
      solver_goal.y = directive.goal_y;
      solver_goal.yaw = directive.goal_yaw;
      if (directive.reverse_pullback_active && warm_start.valid &&
          !warm_start.controls.empty() && warm_start.controls[0][0] > 1e-4f) {
        // Discard stale forward warm-start immediately so cold-start seeds reverse pull-back.
        warm_start.valid = false;
      }
      solve_params.max_wz = std::max(solve_params.max_wz, parameters_.max_wz);
      solve_params.goal_yaw_weight = directive.goal_yaw_weight;
      solve_params.arm_goal_weight = use_low_long_mode
          ? ((overhead_clear && vert_in_low_long_active_) ? 1.0f : adaptive_arm_w)
          : 3.0f;
      for (int j = 3; j < go_planner_mppi::kControlDim; ++j) {
        solve_params.control_noise[j] = std::max(solve_params.control_noise[j], 0.38f);
      }
    } else if (escape_fsm_.state() == go_planner_topology::EscapeState::BACKTRACK) {
      in_place_pullback_latched_ = false;
      in_place_pullback_since_ = ros::Time(0);
      solve_params.prefer_reverse = backtrack_target_behind;
      solve_params.enable_reverse_prior = backtrack_target_behind;
      solve_params.max_reverse_vx = use_low_long_mode
          ? 0.10f
          : std::max(solve_params.max_reverse_vx, 0.20f);
      solve_params.w_wz = 0.5f;
      solve_params.goal_yaw_weight = 1.0f;
      solve_params.arm_goal_weight = use_low_long_mode ? adaptive_arm_w : 2.5f;
    } else if (escape_fsm_.state() == go_planner_topology::EscapeState::COMPACT_TURN) {
      in_place_pullback_latched_ = false;
      in_place_pullback_since_ = ros::Time(0);
      if (use_low_long_mode) {
        solve_params.prefer_reverse = false;
        solve_params.enable_reverse_prior = false;
        solve_params.max_reverse_vx = 0.0f;
      } else {
        solve_params.prefer_reverse = true;
        solve_params.enable_reverse_prior = true;
        solve_params.max_reverse_vx = std::max(solve_params.max_reverse_vx, 0.20f);
      }
      solve_params.goal_yaw_weight = 6.0f;
      solve_params.arm_goal_weight = use_low_long_mode ? adaptive_arm_w : 1.0f;
      solve_params.max_wz = std::max(solve_params.max_wz, parameters_.max_wz);
    } else {
      in_place_pullback_latched_ = false;
      in_place_pullback_since_ = ros::Time(0);
    }
    // Pass previous cycle's arm velocity for continuous step-0 acceleration smoothing.
    if (solve_params.w_arm_accel > 0.f && warm_start_valid_ && !warm_controls_.empty()) {
      for (int j = 0; j < 6; ++j) {
        solve_params.prev_arm_vel[j] = warm_controls_[0][3 + j];
      }
    } else {
      solve_params.prev_arm_vel.fill(0.f);
    }
    const std::string guide_diagnostic =
        " astar_status=" + std::string(go_planner_topology::astar_status_name(guide_result.status)) +
        " astar_ms=" + std::to_string(guide_result.compute_ms) +
        " astar_expanded=" + std::to_string(guide_result.expanded_nodes);
    go_planner_mppi::Candidate candidate;
    const std::uint64_t snap_version = snapshot.map_version;
    try {
      candidate = solver_.solve(start, solver_goal, snapshot, payload_points_, dynamic_obstacles,
          limits_, solve_params, payload_mount_, warm_start);
    } catch (const std::exception& e) {
      gpu_snapshot_lock.unlock();
      ROS_ERROR_THROTTLE(2.0, "MPPI candidate generation failed: %s", e.what());
      publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "candidate_compute_error");
      return;
    }
    if (!candidate.valid || candidate.states.empty() || candidate.map_version != snap_version) {
      warm_start_valid_ = false;
      last_predicted_clearance_ = 0.0;
      has_last_clearance_ = false;
      ++consecutive_mppi_failures_;
      GeometryProbe probe;
      // On-demand 3D diagnostic readback only on failure (throttled), zero D2H on normal frames.
      if (last_failure_probe_stamp_.isZero() || (now - last_failure_probe_stamp_).toSec() >= 1.5) {
        last_failure_probe_stamp_ = now;
        const auto host_obs = map_.observed();
        const auto host_esdf = map_.esdf_cm();
        const auto host_self = map_.self_mask();
        probe = probeCurrentGeometryFromBuffers(snapshot, host_obs, host_esdf, host_self, odom, arm);
      }
      const auto support_cells=static_cast<std::size_t>(std::count(snapshot.support_valid.begin(),
          snapshot.support_valid.end(),1));
      const auto support_measured=static_cast<std::size_t>(std::count(snapshot.support_measured.begin(),
          snapshot.support_measured.end(),1));
      const auto support_stance=static_cast<std::size_t>(std::count(snapshot.support_stance.begin(),
          snapshot.support_stance.end(),1));
      const auto support_interpolated=static_cast<std::size_t>(std::count(snapshot.support_interpolated.begin(),
          snapshot.support_interpolated.end(),1));
      gpu_snapshot_lock.unlock();
      publishMarkers(candidate, goal, dynamic_obstacles, guide_world_path, now);
      const std::string reason = "no_candidate_passed_discrete_observed_clearance_check: map=" +
          std::to_string(snap_version) + " rays=" + std::to_string(ray_count) +
          " support(valid/measured/stance/local_interp)=" + std::to_string(support_cells) + "/"+
          std::to_string(support_measured)+"/"+std::to_string(support_stance)+"/"+
          std::to_string(support_interpolated) +
          " astar_guide_cells=" + std::to_string(guide_world_path.size()) + guide_diagnostic +
          " start_unknown(base/arm/payload)=" + std::to_string(probe.unknown[0]) + "/" +
          std::to_string(probe.unknown[1]) + "/" + std::to_string(probe.unknown[2]) +
          " self_masked(base/arm/payload)=" + std::to_string(probe.self_masked[0]) + "/" +
          std::to_string(probe.self_masked[1]) + "/" + std::to_string(probe.self_masked[2]) +
          " start_below_3cm(base/arm/payload)=" + std::to_string(probe.unsafe[0]) + "/" +
          std::to_string(probe.unsafe[1]) + "/" + std::to_string(probe.unsafe[2]) +
          " rejected_samples(unknown/no_support/below_clearance/self_collision/other)=" +
          std::to_string(candidate.failure_unknown_samples) + "/" +
          std::to_string(candidate.failure_no_support_samples) + "/" +
          std::to_string(candidate.failure_below_clearance_samples) + "/" +
          std::to_string(candidate.failure_self_collision_samples) + "/" +
          std::to_string(candidate.failure_other_samples) +
          " best_rejected(sample/step/geometry/reason)=" +
          std::to_string(candidate.first_failure_sample) + "/" +
          std::to_string(candidate.first_failure_step) + "/" +
          std::to_string(candidate.first_failure_geometry) + "/" +
          std::to_string(candidate.first_failure_reason);
      publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, reason, snap_version);
      ROS_WARN_THROTTLE(2.0, "%s", reason.c_str());
      return;
    }
    gpu_snapshot_lock.unlock();
    publishMarkers(candidate, goal, dynamic_obstacles, guide_world_path, now);
    consecutive_mppi_failures_ = 0;
    last_predicted_clearance_ = candidate.predicted_clearance;
    has_last_clearance_ = true;
    warm_controls_ = candidate.controls;
    warm_states_ = candidate.states;
    warm_times_ = candidate.step_times;
    warm_start_origin_ = start;
    warm_stamp_ = now;
    warm_goal_ = goal;
    warm_solver_goal_ = solver_goal;
    has_warm_solver_goal_ = true;
    warm_goal_generation_ = generation;
    warm_start_valid_ = true;
    go_planner_msgs::WholeBodyTraj msg;
    msg.header.stamp = now; msg.header.frame_id = "world";
    msg.trajectory_id = ++candidate_id_; msg.goal_generation = generation;
    msg.snapshot_version = candidate.map_version;
    msg.horizon_steps = candidate.states.size();
    msg.dt = ros::Duration(candidate.step_dts.empty() ? parameters_.dt : candidate.step_dts.front());
    msg.points.resize(candidate.states.size());
    for (std::size_t i = 0; i < candidate.states.size(); ++i) {
      auto& p = msg.points[i]; const auto& s = candidate.states[i]; const auto& u = candidate.controls[i];
      p.x = s.x; p.y = s.y; p.yaw = s.yaw; p.hz = s.support_z;
      for (int j = 0; j < 6; ++j) p.q[j] = s.arm[j];
      p.vx = u[0]; p.vy = u[1]; p.wz = u[2];
      p.dhz = 0.0;
      for (int j = 0; j < 6; ++j) p.dq[j] = u[3 + j];
      p.time_from_start = (i < candidate.step_times.size())
          ? static_cast<double>(candidate.step_times[i])
          : (parameters_.dt * static_cast<double>(i + 1));
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (goal_generation_ != generation) {
        publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
            "discarded_candidate_for_superseded_goal", snap_version);
        return;
      }
      candidate_pub_.publish(msg);
      if (publish_clearance_checked_) checked_pub_.publish(msg);
    }
    publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
        std::string(publish_clearance_checked_ ? "discrete_clearance_candidate_experimental_control" :
        "candidate_published_unverified_no_execution_authority") +
        " astar_guide_cells=" + std::to_string(guide_world_path.size()) + guide_diagnostic +
        " clearance_m=" + std::to_string(candidate.predicted_clearance) +
        " unknown_fraction=" + std::to_string(candidate.unknown_fraction) +
        " unknown_risk_cost=" + std::to_string(candidate.unknown_risk_cost) +
        " unknown_speed_limited=" + std::to_string(candidate.unknown_speed_limited) +
        " nominal_valid=" + std::to_string(candidate.nominal_valid) +
        " nominal_failure_reason=" + std::to_string(candidate.nominal_first_failure_reason) +
        " nominal_failure_step=" + std::to_string(candidate.nominal_first_failure_step) +
        " nominal_failure_geometry=" + std::to_string(candidate.nominal_first_failure_geometry) +
        " rejected_no_support=" + std::to_string(candidate.failure_no_support_samples) +
        " rejected_clearance=" + std::to_string(candidate.failure_below_clearance_samples) +
        " rejected_self_collision=" + std::to_string(candidate.failure_self_collision_samples) +
        " warm_start=" + std::to_string(warm_start.valid) +
        " terrain=" + std::string(terrain_mode == go_planner_topology::TerrainMode::STAIR ? "STAIR" : "FLAT") +
        " escape=" + std::to_string(static_cast<int>(escape_fsm_.state())) +
        " seed=" + std::to_string(solve_params.seed) +
        " compute_ms=" + std::to_string(candidate.compute_ms), candidate.map_version);
    ROS_INFO_THROTTLE(2.0, "Unverified candidate %llu: %zu states, %.1f ms, clearance %.3f m, %zu rays",
        static_cast<unsigned long long>(msg.trajectory_id), msg.points.size(), candidate.compute_ms,
        candidate.predicted_clearance, ray_count);
  }

  void deriveTerrainSupport(go_planner_mppi::GridSnapshot& snapshot,
      const std::vector<std::uint8_t>& wall_above_2d,
      double start_x, double start_y,
      std::vector<std::uint8_t>& near_stair,
      double& local_mean_slope_rad, bool& local_continuous_stairs) const {
    local_mean_slope_rad = 0.0;
    local_continuous_stairs = false;
    const auto nxy=static_cast<std::size_t>(snapshot.nx)*snapshot.ny;
    near_stair.assign(nxy, 0);
    if(nxy==0||snapshot.support_z.size()!=nxy||snapshot.support_valid.size()!=nxy)return;
    snapshot.support_roll.assign(nxy,0.f);snapshot.support_pitch.assign(nxy,0.f);
    const auto& support_measured=snapshot.support_measured.empty()?
        snapshot.support_valid:snapshot.support_measured;
    double slope_sum = 0.0;
    std::size_t slope_count = 0;
    for(int y=0;y<snapshot.ny;++y)for(int x=0;x<snapshot.nx;++x){
      const auto id=static_cast<std::size_t>(y)*snapshot.nx+x;
      if(!support_measured[id])continue;
      float gx=0.f,gy=0.f;int nx=0,ny=0;
      if(x>0){const auto j=id-1;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.04f){gx+=(snapshot.support_z[id]-snapshot.support_z[j])/snapshot.resolution;++nx;}}
      if(x+1<snapshot.nx){const auto j=id+1;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.04f){gx+=(snapshot.support_z[j]-snapshot.support_z[id])/snapshot.resolution;++nx;}}
      if(y>0){const auto j=id-snapshot.nx;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.04f){gy+=(snapshot.support_z[id]-snapshot.support_z[j])/snapshot.resolution;++ny;}}
      if(y+1<snapshot.ny){const auto j=id+snapshot.nx;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.04f){gy+=(snapshot.support_z[j]-snapshot.support_z[id])/snapshot.resolution;++ny;}}
      if(nx)gx/=nx;if(ny)gy/=ny;
      snapshot.support_pitch[id]=-std::atan(gx);
      snapshot.support_roll[id]=std::atan(gy);
      const float slope=std::atan(std::hypot(gx,gy));
      if(!go_planner_perception::valid_support_sample({snapshot.support_z[id],slope,true},.45f))
        snapshot.support_valid[id]=0;
      else{
        const double wx=snapshot.origin_x+(x+.5)*snapshot.resolution;
        const double wy=snapshot.origin_y+(y+.5)*snapshot.resolution;
        if(std::hypot(wx-start_x,wy-start_y)<=.60){slope_sum+=slope;++slope_count;}
      }
    }
    if(slope_count>0)local_mean_slope_rad=slope_sum/static_cast<double>(slope_count);
    std::size_t local_stair_cells = 0;
    double local_stair_slope_max = 0.0;
    float local_stair_z_min = 1e9f, local_stair_z_max = -1e9f;
    for(int y=0;y<snapshot.ny;++y)for(int x=0;x<snapshot.nx;++x){
      for(const auto direction:std::array<std::array<int,2>,2>{{{{1,0}},{{0,1}}}}){
        const int x0=x-direction[0],y0=y-direction[1];
        const int x1=x+direction[0],y1=y+direction[1];
        const int x2=x+2*direction[0],y2=y+2*direction[1];
        if(x0<0||y0<0||x2>=snapshot.nx||y2>=snapshot.ny)continue;
        const auto i0=static_cast<std::size_t>(y0)*snapshot.nx+x0;
        const auto i1=static_cast<std::size_t>(y)*snapshot.nx+x;
        const auto i2=static_cast<std::size_t>(y1)*snapshot.nx+x1;
        const auto i3=static_cast<std::size_t>(y2)*snapshot.nx+x2;
        if(!snapshot.support_valid[i0]||!snapshot.support_valid[i1]||
            !snapshot.support_valid[i2]||!snapshot.support_valid[i3])continue;
        const float tread_a=std::fabs(snapshot.support_z[i1]-snapshot.support_z[i0]);
        const float rise=std::fabs(snapshot.support_z[i2]-snapshot.support_z[i1]);
        const float tread_b=std::fabs(snapshot.support_z[i3]-snapshot.support_z[i2]);
        if(tread_a<=.03f&&tread_b<=.03f&&rise>=.04f&&rise<=.18f){
          // A real stair tread has open air above it (GPU-computed 2D wall_above check).
          if(wall_above_2d.size()==nxy&&wall_above_2d[i2])continue;
          snapshot.stair[i1]=1;snapshot.stair[i2]=1;
          const double wx=snapshot.origin_x+(x+.5)*snapshot.resolution;
          const double wy=snapshot.origin_y+(y+.5)*snapshot.resolution;
          if(std::hypot(wx-start_x,wy-start_y)<=1.5){
            ++local_stair_cells;
            local_stair_z_min = std::min(local_stair_z_min, std::min(snapshot.support_z[i1], snapshot.support_z[i2]));
            local_stair_z_max = std::max(local_stair_z_max, std::max(snapshot.support_z[i1], snapshot.support_z[i2]));
            local_stair_slope_max = std::max(local_stair_slope_max, std::atan2(static_cast<double>(rise), 0.25));
          }
        }
      }
    }
    const float local_stair_z_span = (local_stair_cells > 0) ? (local_stair_z_max - local_stair_z_min) : 0.0f;
    local_continuous_stairs = (local_stair_cells >= 25 && local_stair_z_span >= 0.10f);
    if (local_continuous_stairs) {
      local_mean_slope_rad = std::max(local_mean_slope_rad, local_stair_slope_max);
      const int dilate = 5;  // 0.25 m around stair risers
      for (int y = 0; y < snapshot.ny; ++y) for (int x = 0; x < snapshot.nx; ++x) {
        if (!snapshot.stair[static_cast<std::size_t>(y) * snapshot.nx + x]) continue;
        for (int dy = -dilate; dy <= dilate; ++dy) {
          const int yy = y + dy;
          if (yy < 0 || yy >= snapshot.ny) continue;
          for (int dx = -dilate; dx <= dilate; ++dx) {
            const int xx = x + dx;
            if (xx < 0 || xx >= snapshot.nx) continue;
            const auto nid = static_cast<std::size_t>(yy) * snapshot.nx + xx;
            if (snapshot.support_valid[nid]) near_stair[nid] = 1;
          }
        }
      }
      const auto raw_z = snapshot.support_z;
      const int r_fit = 4;  // +/-0.20 m wheelbase footprint
      for (int y = 0; y < snapshot.ny; ++y) for (int x = 0; x < snapshot.nx; ++x) {
        const auto id = static_cast<std::size_t>(y) * snapshot.nx + x;
        if (!near_stair[id] || !snapshot.support_valid[id]) continue;
        const float z_center = raw_z[id];
        double s1 = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0, sz = 0, sxz = 0, syz = 0;
        for (int dy = -r_fit; dy <= r_fit; ++dy) {
          const int yy = y + dy;
          if (yy < 0 || yy >= snapshot.ny) continue;
          for (int dx = -r_fit; dx <= r_fit; ++dx) {
            const int xx = x + dx;
            if (xx < 0 || xx >= snapshot.nx) continue;
            const auto nid = static_cast<std::size_t>(yy) * snapshot.nx + xx;
            if (!snapshot.support_valid[nid]) continue;
            const float z = raw_z[nid];
            if (std::fabs(z - z_center) > 0.25f) continue;
            const double px = dx * snapshot.resolution;
            const double py = dy * snapshot.resolution;
            s1 += 1.0; sx += px; sy += py; sxx += px * px; sxy += px * py; syy += py * py;
            sz += z; sxz += px * z; syz += py * z;
          }
        }
        if (s1 < 10.0) continue;
        const double a00 = s1,  a01 = sx,  a02 = sy;
        const double a11 = sxx, a12 = sxy, a22 = syy;
        const double det = a00 * (a11 * a22 - a12 * a12)
                         - a01 * (a01 * a22 - a12 * a02)
                         + a02 * (a01 * a12 - a11 * a02);
        if (std::fabs(det) < 1e-9) continue;
        const double z0 = (sz * (a11 * a22 - a12 * a12)
                         - a01 * (sxz * a22 - a12 * syz)
                         + a02 * (sxz * a12 - a11 * syz)) / det;
        const double gx = (a00 * (sxz * a22 - a12 * syz)
                         - sz * (a01 * a22 - a12 * a02)
                         + a02 * (a01 * syz - sxz * a02)) / det;
        const double gy = (a00 * (a11 * syz - sxz * a12)
                         - a01 * (a01 * syz - sxz * a02)
                         + sz * (a01 * a12 - a11 * a02)) / det;
        const float slope = static_cast<float>(std::atan(std::hypot(gx, gy)));
        if (std::isfinite(z0) && std::isfinite(slope) && slope <= 0.45f) {
          snapshot.support_z[id] = static_cast<float>(z0);
          snapshot.support_pitch[id] = static_cast<float>(-std::atan(gx));
          snapshot.support_roll[id] = static_cast<float>(std::atan(gy));
        }
      }
    }
  }

  void publishMarkers(const go_planner_mppi::Candidate& candidate,
      const go_planner_mppi::Goal& goal,
      const std::vector<go_planner_mppi::DynamicEllipse>& obstacles,
      const std::vector<std::array<double, 3>>& guide_world_path,
      const ros::Time& stamp) {
    visualization_msgs::MarkerArray array;
    visualization_msgs::Marker line;
    line.header.frame_id="world";line.header.stamp=stamp;line.ns="unverified_candidate";
    line.id=0;line.type=visualization_msgs::Marker::LINE_STRIP;
    line.pose.orientation.w=1.;line.scale.x=.025;line.color.r=.1;line.color.g=.65;line.color.b=1.;line.color.a=.9;
    line.lifetime=ros::Duration(.6);
    for(const auto& state:candidate.states){geometry_msgs::Point p;p.x=state.x;p.y=state.y;p.z=state.support_z+base_height_m_;
      line.points.push_back(p);}
    if (line.points.size() < 2) {
      line.points.clear();
      line.action = visualization_msgs::Marker::DELETE;
    } else {
      line.action = visualization_msgs::Marker::ADD;
    }
    array.markers.push_back(line);
    visualization_msgs::Marker goal_marker;
    goal_marker.header.frame_id="world";goal_marker.header.stamp=stamp;goal_marker.ns="goal_3d";
    goal_marker.id=1;goal_marker.type=visualization_msgs::Marker::SPHERE;goal_marker.action=visualization_msgs::Marker::ADD;
    goal_marker.pose.position.x=goal.x;goal_marker.pose.position.y=goal.y;goal_marker.pose.position.z=goal.z;
    goal_marker.pose.orientation.w=1.;goal_marker.scale.x=goal_marker.scale.y=goal_marker.scale.z=.15;
    goal_marker.color.r=1.;goal_marker.color.g=.2;goal_marker.color.a=.9;goal_marker.lifetime=ros::Duration(.6);
    array.markers.push_back(goal_marker);
    visualization_msgs::Marker guide;guide.header.frame_id="world";guide.header.stamp=stamp;
    guide.ns="support_astar_advisory_unverified";guide.id=2;guide.type=visualization_msgs::Marker::LINE_STRIP;
    guide.pose.orientation.w=1.;guide.scale.x=.035;
    guide.color.r=1.;guide.color.g=.65;guide.color.b=.05;guide.color.a=.9;guide.lifetime=ros::Duration(.6);
    for(const auto& p:guide_world_path){
      geometry_msgs::Point point;point.x=p[0];point.y=p[1];point.z=p[2]+.03;
      guide.points.push_back(point);}
    if (guide.points.size() < 2) {
      guide.points.clear();
      guide.action = visualization_msgs::Marker::DELETE;
    } else {
      guide.action = visualization_msgs::Marker::ADD;
    }
    array.markers.push_back(guide);
    for(std::size_t i=0;i<obstacles.size();++i){const auto& obstacle=obstacles[i];
      visualization_msgs::Marker marker;marker.header.frame_id="world";marker.header.stamp=stamp;
      marker.ns="tracked_dynamic_obstacles";marker.id=100+static_cast<int>(i);
      marker.type=visualization_msgs::Marker::SPHERE;marker.action=visualization_msgs::Marker::ADD;
      marker.pose.position.x=obstacle.x;marker.pose.position.y=obstacle.y;marker.pose.position.z=obstacle.z;
      marker.pose.orientation.w=1.;marker.scale.x=2.*obstacle.radius_x;marker.scale.y=2.*obstacle.radius_y;
      marker.scale.z=2.*obstacle.half_height;marker.color.r=1.;marker.color.g=.45;marker.color.a=.45;
      marker.lifetime=ros::Duration(.6);array.markers.push_back(marker);
    }
    marker_pub_.publish(array);
  }

  struct GeometryProbe {
    std::array<std::size_t, 3> unknown{{0, 0, 0}};
    std::array<std::size_t, 3> self_masked{{0, 0, 0}};
    std::array<std::size_t, 3> unsafe{{0, 0, 0}};
  };

  GeometryProbe probeCurrentGeometryFromBuffers(const go_planner_mppi::GridSnapshot& snapshot,
      const std::vector<std::uint8_t>& observed, const std::vector<std::uint8_t>& esdf_cm,
      const std::vector<std::uint8_t>& self_mask,
      const nav_msgs::Odometry& odom, const std::array<double, 6>& arm) const {
    GeometryProbe result;
    const auto n = static_cast<std::size_t>(snapshot.nx) * snapshot.ny * snapshot.nz;
    if (observed.size() != n || esdf_cm.size() != n) return result;
    const double x = odom.pose.pose.position.x, y = odom.pose.pose.position.y;
    const double z = odom.pose.pose.position.z;
    const double yaw = tf2::getYaw(odom.pose.pose.orientation);
    tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
    double roll, pitch, unused_yaw; tf2::Matrix3x3(orientation).getRPY(roll,pitch,unused_yaw);
    const auto base = go_planner_common::from_xyz_rpy(x, y, z, roll, pitch, yaw);
    const auto inspect = [&](const go_planner_common::Transform3d& tf,
        double lx, double ly, double lz, double radius, std::size_t group) {
      const double wx = tf.v[0] * lx + tf.v[1] * ly + tf.v[2] * lz + tf.v[3];
      const double wy = tf.v[4] * lx + tf.v[5] * ly + tf.v[6] * lz + tf.v[7];
      const double wz = tf.v[8] * lx + tf.v[9] * ly + tf.v[10] * lz + tf.v[11];
      const int ix = static_cast<int>(std::floor((wx - snapshot.origin_x) / snapshot.resolution));
      const int iy = static_cast<int>(std::floor((wy - snapshot.origin_y) / snapshot.resolution));
      const int iz = static_cast<int>(std::floor((wz - snapshot.origin_z) / snapshot.resolution));
      if (ix < 0 || iy < 0 || iz < 0 || ix >= snapshot.nx || iy >= snapshot.ny || iz >= snapshot.nz) {
        ++result.unknown[group]; return;
      }
      const auto index = (static_cast<std::size_t>(iz) * snapshot.ny + iy) * snapshot.nx + ix;
      if (!observed[index]) {
        const bool self = self_mask.size() == observed.size() && self_mask[index] != 0;
        if (self) ++result.self_masked[group]; else ++result.unknown[group];
        if (!self) return;
      }
      const double clearance = esdf_cm[index] * 0.01 - radius;
      if (clearance < parameters_.min_clearance) ++result.unsafe[group];
    };
    for (int i = 0; i < 3; ++i) inspect(base, (i - 1) * 0.22, 0.0, 0.0, 0.26, 0);
    double q[6]; for (int i = 0; i < 6; ++i) q[i] = arm[i];
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q, links);
    constexpr double radii[7] = {0.095, 0.060, 0.060, 0.055, 0.050, 0.045, 0.040};
    for (int i = 0; i < 7; ++i) {
      const auto world_link = go_planner_common::multiply(base, links[i]);
      inspect(world_link, 0.0, 0.0, 0.0, radii[i], 1);
    }
    const auto mount = go_planner_common::from_xyz_rpy(payload_mount_.xyz[0], payload_mount_.xyz[1],
        payload_mount_.xyz[2], payload_mount_.rpy[0], payload_mount_.rpy[1], payload_mount_.rpy[2]);
    const auto payload_tf = go_planner_common::multiply(
        go_planner_common::multiply(base, links[6]), mount);
    for (const auto& point : payload_points_)
      inspect(payload_tf, point.xyz[0], point.xyz[1], point.xyz[2], point.radius, 2);
    return result;
  }

  void publishState(std::uint8_t health, const std::string& reason, std::uint64_t version = 0) {
    go_planner_msgs::PlannerState msg;
    msg.header.stamp = ros::Time::now(); msg.header.frame_id = "world";
    msg.terrain_mode = terrain_fsm_.mode() == go_planner_topology::TerrainMode::STAIR ?
        go_planner_msgs::PlannerState::TERRAIN_STAIR : go_planner_msgs::PlannerState::TERRAIN_FLAT;
    switch (escape_fsm_.state()) {
      case go_planner_topology::EscapeState::FIND_BACKTRACK:
      case go_planner_topology::EscapeState::BACKTRACK:
        msg.escape_state = go_planner_msgs::PlannerState::ESCAPE_BACKTRACK; break;
      case go_planner_topology::EscapeState::IN_PLACE_ADJUST:
      case go_planner_topology::EscapeState::COMPACT_TURN:
        msg.escape_state = go_planner_msgs::PlannerState::ESCAPE_COMPACT_TURN; break;
      default:
        msg.escape_state = go_planner_msgs::PlannerState::ESCAPE_NONE; break;
    }
    msg.health_state = health; msg.reason = reason;
    msg.snapshot_version = version;
    msg.force_replan = last_force_replan_flag_.load(std::memory_order_relaxed);
    state_pub_.publish(msg);
  }

  ros::NodeHandle nh_, private_nh_;
  message_filters::Subscriber<Cloud> cloud_sub_;
  message_filters::Subscriber<Pose> lidar_pose_sub_;
  message_filters::Synchronizer<SyncPolicy> synchronizer_;
  ros::Subscriber odom_sub_, joints_sub_, goal_sub_, dynamic_sub_, replan_sub_, shield_state_sub_;
  ros::SteadyTime last_event_replan_;
  ros::Publisher candidate_pub_, checked_pub_, state_pub_, marker_pub_;
  bool publish_clearance_checked_{false};
  bool filter_self_returns_in_map_{true};
  std::uint32_t base_seed_{1}, solve_seq_{0};
  double base_height_m_{0.3921332061704855};
  bool prefer_low_longitudinal_narrow_{false};
  struct AstarInput {
    int nx{0}, ny{0};
    float resolution{0.05f};
    float origin_x{0.f}, origin_y{0.f};
    std::uint64_t map_version{0};
    ros::Time stamp;
    std::vector<std::uint8_t> observed_2d, occupied_2d;
    std::vector<float> support_z;
    std::vector<std::uint8_t> support_valid, support_measured, stair;
    bool valid{false};
  };
  struct GuideSnapshot {
    std::vector<std::array<double, 3>> world_path;
    go_planner_topology::AstarResult result;
    std::uint64_t map_version{0}, goal_generation{0};
    ros::Time stamp;
    bool valid{false};
    bool projected{false};
    bool has_safe_lookahead{false};
    double lookahead_x{0.0}, lookahead_y{0.0}, lookahead_z{0.0};
    double tangent_yaw{0.0};
    bool reached_path_end{false};
    bool path_sharp_turn{false};
    bool has_goal_support_z{false};
    double goal_support_z{0.0};
    double local_clearance_2d_m{2.55};
    double w_ahead_m{2.55};
  };

  struct PendingTabu {
    double x{0.0}, y{0.0}, radius{0.8}, ttl{45.0}, now_s{0.0};
    float penalty{8.0f};
  };

  double astar_budget_ms_{35.}, astar_hz_{7.0};
  ros::Timer timer_;
  std::thread astar_thread_;
  std::atomic<bool> stop_astar_thread_{false};
  std::mutex astar_input_mutex_, guide_mutex_, astar_cv_mutex_, tabu_mutex_;
  std::condition_variable astar_cv_;
  AstarInput astar_input_;
  GuideSnapshot latest_guide_;
  std::vector<PendingTabu> pending_tabu_;
  std::vector<std::uint8_t> latest_occupied_2d_;
  double latest_local_slope_rad_{0.0};
  bool latest_local_continuous_stairs_{false};
  ros::Time last_failure_probe_stamp_;
  go_planner_perception::GpuCircularMap map_;
  go_planner_perception::ElevationStairLayer support_layer_;
  go_planner_topology::TerrainFsm terrain_fsm_;
  go_planner_topology::DeadendEscapeFsm escape_fsm_;
  go_planner_mppi::SplineDialMppi solver_;
  go_planner_mppi::Parameters parameters_;
  go_planner_mppi::Limits limits_;
  go_planner_mppi::PayloadMount payload_mount_;
  std::vector<go_planner_common::PayloadSurfacePoint> payload_points_;
  std::vector<WorldReturn> latest_scan_returns_;
  std::deque<std::vector<std::array<float, 3>>> recent_overhead_scans_;
  go_planner_topology::WholeBodyProgressWatchdog progress_watchdog_;
  go_planner_topology::LowCeilingDebounce low_ceiling_debounce_;
  std::array<double, 6> escape_backtrack_arm_{{0.0, 0.7, -1.0, 0.0, 0.0, 0.0}};
  go_planner_topology::EscapeState prev_logged_escape_state_{go_planner_topology::EscapeState::IDLE};
  bool prev_logged_large_turn_{false};
  std::mutex mutex_, map_mutex_, solve_mutex_;
  nav_msgs::Odometry odom_;
  std::deque<nav_msgs::Odometry> odom_history_;
  std::deque<JointSample> joint_history_;
  std::array<double, 6> arm_{};
  std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles_;
  go_planner_mppi::Goal goal_;
  bool odom_received_{false}, joints_received_{false}, goal_received_{false};
  bool map_initialized_{false}, snapshot_received_{false};
  bool force_replan_reset_warm_start_{false};
  bool goal_changed_reset_escape_{false};
  std::atomic<bool> last_force_replan_flag_{false};
  bool warm_start_valid_{false};
  double last_predicted_clearance_{0.0};
  bool has_last_clearance_{false};
  std::vector<std::array<float, go_planner_mppi::kControlDim>> warm_controls_;
  std::vector<go_planner_common::WholeBodyState> warm_states_;
  std::vector<float> warm_times_;
  go_planner_common::WholeBodyState warm_start_origin_;
  go_planner_mppi::Goal warm_goal_;
  go_planner_mppi::Goal warm_solver_goal_;
  bool has_warm_solver_goal_{false};
  ros::Time warm_stamp_, stall_since_, watchdog_since_, escape_phase_since_, last_dynamic_seen_, goal_received_time_;
  ros::Time in_place_stall_since_, in_place_pullback_since_, last_force_replan_warm_reset_, shield_state_stamp_;
  ros::Time overhead_clear_since_, sharp_sbend_since_;
  bool vert_in_low_long_active_{false};
  bool low_duck_prefer_left_{true};
  bool low_duck_side_latched_{false};
  std::string shield_reason_;
  double shield_raw_clearance_m_{std::numeric_limits<double>::quiet_NaN()};
  bool have_shield_state_{false};
  go_planner_topology::BacktrackBudget backtrack_budget_;
  std::array<double, 2> in_place_anchor_xy_{{0.0, 0.0}};
  std::array<double, 2> in_place_stall_anchor_xy_{{0.0, 0.0}};
  std::array<double, 2> in_place_pullback_anchor_xy_{{0.0, 0.0}};
  bool in_place_pullback_latched_{false}, in_place_pullback_bonus_used_{false};
  double in_place_target_yaw_{0.0};
  std::array<double, 2> backtrack_start_xy_{{0.0, 0.0}};
  double backtrack_round_limit_m_{0.45};
  std::array<double, 2> stall_anchor_xy_{{0.0, 0.0}};
  std::array<double, 2> watchdog_anchor_xy_{{0.0, 0.0}};
  double watchdog_anchor_yaw_{0.0};
  bool in_place_turn_active_{false};
  std::deque<std::array<double, 3>> pose_history_;
  std::vector<std::array<double, 3>> escape_backtrack_waypoints_;
  std::size_t escape_waypoint_index_{0};
  double escape_turn_yaw_{0.0};
  double escape_compact_q1_{1.50};
  std::uint64_t warm_goal_generation_{0};
  std::uint32_t consecutive_mppi_failures_{0};
  ros::Time joints_stamp_, last_cloud_stamp_, dynamic_stamp_;
  go_planner_mppi::GridSnapshot latest_snapshot_;
  std::array<int, 3> world_origin_voxel_{{0, 0, 0}};
  std::uint64_t map_version_{0}, slide_epoch_{0}, goal_generation_{0}, candidate_id_{0};
  std::size_t last_ray_count_{0}, observed_voxels_{0};
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "unverified_candidate_node");
  try {
    CandidateNode node;
    ros::AsyncSpinner spinner(3);
    spinner.start();
    ros::waitForShutdown();
  } catch (const std::exception& e) {
    ROS_FATAL("Candidate node startup failed: %s", e.what());
    return 2;
  }
  return 0;
}
