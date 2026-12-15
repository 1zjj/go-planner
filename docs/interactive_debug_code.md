# Interactive RViz Debug Core Source Snapshot
- **Workspace**: `/home/roy/go_planner`
- **Files included**: 7
- **Mode**: Read-only snapshot (no source files modified)

## Table of Contents
1. `src/go_planner_runtime/src/unverified_candidate_node.cpp` (1474 lines)
2. `src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh` (138 lines)
3. `src/go_planner_mppi/src/spline_dial_mppi.cu` (867 lines)
4. `src/go_planner_control/src/safety_shield_node.cpp` (246 lines)
5. `src/go_planner_topology/include/go_planner_topology/projected_astar.hpp` (169 lines)
6. `src/go_planner_bringup/launch/task15_interactive_rviz.launch` (49 lines)
7. `src/go_planner_sim_assets/launch/task15_closed_loop_test.launch` (46 lines)

---

## 1. `src/go_planner_runtime/src/unverified_candidate_node.cpp` (1474 lines)

```cpp
   1: #include <algorithm>
   2: #include <array>
   3: #include <atomic>
   4: #include <chrono>
   5: #include <cmath>
   6: #include <condition_variable>
   7: #include <cstdint>
   8: #include <deque>
   9: #include <limits>
  10: #include <memory>
  11: #include <mutex>
  12: #include <stdexcept>
  13: #include <string>
  14: #include <thread>
  15: #include <vector>
  16: 
  17: #include <geometry_msgs/PoseStamped.h>
  18: #include <message_filters/sync_policies/approximate_time.h>
  19: #include <message_filters/subscriber.h>
  20: #include <nav_msgs/Odometry.h>
  21: #include <ros/ros.h>
  22: #include <sensor_msgs/JointState.h>
  23: #include <sensor_msgs/PointCloud2.h>
  24: #include <sensor_msgs/point_cloud2_iterator.h>
  25: #include <std_msgs/Bool.h>
  26: #include <visualization_msgs/Marker.h>
  27: #include <visualization_msgs/MarkerArray.h>
  28: #include <tf2/utils.h>
  29: #include <tf2/LinearMath/Quaternion.h>
  30: #include <tf2/LinearMath/Matrix3x3.h>
  31: #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
  32: 
  33: #include <go_planner_common/payload_sampler.hpp>
  34: #include <go_planner_common/robot_kinematics.cuh>
  35: #include <go_planner_common/types.hpp>
  36: #include <go_planner_msgs/PlannerState.h>
  37: #include <go_planner_msgs/DynamicObstacleArray.h>
  38: #include <go_planner_msgs/WholeBodyTraj.h>
  39: #include <go_planner_perception/gpu_circular_map.cuh>
  40: #include <go_planner_perception/elevation_stair_layer.cuh>
  41: #include <go_planner_mppi/spline_dial_mppi.cuh>
  42: #include <go_planner_topology/deadend_escape_fsm.hpp>
  43: #include <go_planner_topology/projected_astar.hpp>
  44: #include <go_planner_topology/terrain_fsm.hpp>
  45: 
  46: namespace {
  47: using Cloud = sensor_msgs::PointCloud2;
  48: using Pose = geometry_msgs::PoseStamped;
  49: using SyncPolicy = message_filters::sync_policies::ApproximateTime<Cloud, Pose>;
  50: 
  51: struct SelfSphere { double x, y, z, radius; };
  52: struct JointSample { ros::Time stamp; std::array<double, 6> position; };
  53: struct WorldReturn { float x, y, z; bool self; };
  54: 
  55: void transformPoint(const go_planner_common::Transform3d& tf,
  56:     double x, double y, double z, double& wx, double& wy, double& wz) {
  57:   wx = tf.v[0] * x + tf.v[1] * y + tf.v[2] * z + tf.v[3];
  58:   wy = tf.v[4] * x + tf.v[5] * y + tf.v[6] * z + tf.v[7];
  59:   wz = tf.v[8] * x + tf.v[9] * y + tf.v[10] * z + tf.v[11];
  60: }
  61: 
  62: class CandidateNode {
  63:  public:
  64:   CandidateNode() : nh_(), private_nh_("~"),
  65:       cloud_sub_(nh_, "/cloud_registered", 2),
  66:       lidar_pose_sub_(nh_, "/lio/lidar_pose", 2),
  67:       synchronizer_(SyncPolicy(4), cloud_sub_, lidar_pose_sub_),
  68:       map_(kNx, kNy, kNz, 0.05f), support_layer_(kNx, kNy, 0.05f) {
  69:     synchronizer_.setMaxIntervalDuration(ros::Duration(
  70:         private_nh_.param("cloud_pose_tolerance_s", 0.005)));
  71:     synchronizer_.registerCallback(boost::bind(&CandidateNode::cloudCallback,
  72:         this, boost::placeholders::_1, boost::placeholders::_2));
  73:     odom_sub_ = nh_.subscribe("/lio/odom", 5, &CandidateNode::odomCallback, this);
  74:     joints_sub_ = nh_.subscribe("/joint_states", 5, &CandidateNode::jointCallback, this);
  75:     goal_sub_ = nh_.subscribe("/planning/goal_3d", 2, &CandidateNode::goalCallback, this);
  76:     dynamic_sub_ = nh_.subscribe("/planning/dynamic_obstacles", 5,
  77:         &CandidateNode::dynamicObstacleCallback, this);
  78:     replan_sub_ = nh_.subscribe<std_msgs::Bool>("/planning/FORCE_REPLAN", 1,
  79:         [this](const std_msgs::BoolConstPtr& msg) {
  80:           last_force_replan_flag_.store(msg->data, std::memory_order_relaxed);
  81:           if(msg->data){
  82:             {
  83:               std::lock_guard<std::mutex> lock(mutex_);
  84:               force_replan_reset_warm_start_=true;
  85:             }
  86:             const auto now=ros::SteadyTime::now();
  87:             if((now-last_event_replan_).toSec()>=.10){
  88:               last_event_replan_=now;solveCallback(ros::TimerEvent{});
  89:             }
  90:           }
  91:         });
  92:     candidate_pub_ = nh_.advertise<go_planner_msgs::WholeBodyTraj>(
  93:         "/planning/candidates/unverified", 1);
  94:     publish_clearance_checked_ = private_nh_.param("publish_clearance_checked", false);
  95:     if (publish_clearance_checked_) checked_pub_ = nh_.advertise<go_planner_msgs::WholeBodyTraj>(
  96:         "/planning/candidates/clearance_checked", 1);
  97:     marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>("/planning/markers", 2);
  98:     state_pub_ = nh_.advertise<go_planner_msgs::PlannerState>("/planning/state", 1, true);
  99: 
 100:     const std::string payload_file = private_nh_.param<std::string>("payload_yaml", "");
 101:     const std::string payload_name = private_nh_.param<std::string>("payload_name", "long_rod_1500");
 102:     if (payload_file.empty()) throw std::runtime_error("~payload_yaml must name the payload YAML");
 103:     const auto payload = go_planner_common::load_payload_yaml(payload_file, payload_name);
 104:     payload_mount_.xyz = payload.mount_xyz;
 105:     payload_mount_.rpy = payload.mount_rpy;
 106:     payload_points_ = go_planner_common::sample_payload_surface(payload, 96, 0.035);
 107: 
 108:     parameters_.samples = private_nh_.param("samples", 512);
 109:     parameters_.iterations = private_nh_.param("iterations", 3);
 110:     parameters_.max_vx = private_nh_.param("max_vx", 0.30f);
 111:     parameters_.max_vy = private_nh_.param("max_vy", 0.12f);
 112:     parameters_.max_wz = private_nh_.param("max_wz", 0.5f);
 113:     parameters_.min_clearance = private_nh_.param("candidate_clearance_m", 0.03f);
 114:     if(!std::isfinite(parameters_.min_clearance)||parameters_.min_clearance<.03f)
 115:       throw std::invalid_argument("candidate_clearance_m must be >= 0.03 m");
 116:     parameters_.soft_clearance_m = private_nh_.param("soft_clearance_m", 0.22f);
 117:     parameters_.w_soft_clearance = private_nh_.param("w_soft_clearance", 80.f);
 118:     parameters_.min_self_clearance = private_nh_.param("min_self_clearance_m", 0.02f);
 119:     parameters_.goal_position_weight = private_nh_.param("goal_position_weight", 12.f);
 120:     parameters_.arm_goal_weight = private_nh_.param("arm_goal_weight", 0.05f);
 121:     base_seed_ = static_cast<std::uint32_t>(std::max(1, private_nh_.param("seed", 1)));
 122:     parameters_.seed = base_seed_;
 123:     filter_self_returns_in_map_ = private_nh_.param("filter_self_returns_in_map", true);
 124:     const double max_arm_vel = std::clamp(private_nh_.param("max_arm_velocity", 0.75), 0.1, 1.45);
 125:     limits_.velocity.fill(max_arm_vel);
 126:     // Copied URDF's fixed wheel/leg stance: Robot.nominal_h, not world Z.
 127:     base_height_m_ = private_nh_.param("base_height_m", 0.3921332061704855);
 128:     parameters_.base_height_m = base_height_m_;
 129:     parameters_.w_unknown = private_nh_.param("w_unknown", 4.f);
 130:     parameters_.unknown_fraction_speed_limit = private_nh_.param("unknown_fraction_speed_limit", .10f);
 131:     parameters_.unknown_max_speed_m_s = private_nh_.param("unknown_max_speed_m_s", .25f);
 132:     astar_budget_ms_ = private_nh_.param("astar_budget_ms", 20.);
 133:     if(!std::isfinite(astar_budget_ms_)||astar_budget_ms_<=0.||astar_budget_ms_>50.)
 134:       throw std::invalid_argument("online astar_budget_ms must be in (0, 50]");
 135:     const double hz = private_nh_.param("candidate_hz", 30.0);
 136:     astar_hz_ = std::clamp(private_nh_.param("astar_hz", 7.0), 2.0, 15.0);
 137:     astar_thread_ = std::thread(&CandidateNode::astarLoop, this);
 138:     timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(0.2, hz)),
 139:         &CandidateNode::solveCallback, this);
 140:     ROS_WARN("MPPI started: discrete experimental control output=%s; candidate_hz=%.1f, astar_hz=%.1f, grid=%dx%dx%d; no continuous certificate",
 141:         publish_clearance_checked_ ? "enabled" : "disabled", hz, astar_hz_, kNx, kNy, kNz);
 142:     publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
 143:         "candidate_only_no_continuous_certifier_or_executor");
 144:   }
 145: 
 146:   ~CandidateNode() {
 147:     stop_astar_thread_.store(true, std::memory_order_relaxed);
 148:     astar_cv_.notify_all();
 149:     if (astar_thread_.joinable()) astar_thread_.join();
 150:   }
 151: 
 152:  private:
 153:   static constexpr int kNx = 200, kNy = 200, kNz = 80;
 154:   static constexpr double kWindowBottomOffsetM = 0.9;
 155:   static constexpr double kGuideMaxAgeS = 0.5;
 156:   static constexpr double kJointFreshnessS = 0.05;
 157:   static constexpr double kStateFreshnessS = 0.15;
 158:   static constexpr double kStateBracketMaxS = 0.025;
 159:   static constexpr double kStateHistoryS = 3.0;
 160: 
 161:   static bool interpolateOdomAt(const std::deque<nav_msgs::Odometry>& history,
 162:       const ros::Time& stamp, nav_msgs::Odometry& output) {
 163:     if (history.empty() || stamp.isZero()) return false;
 164:     const auto upper = std::lower_bound(history.begin(), history.end(), stamp,
 165:         [](const nav_msgs::Odometry& sample, const ros::Time& t) {
 166:           return sample.header.stamp < t;
 167:         });
 168:     if (upper != history.end() && upper->header.stamp == stamp) {
 169:       output = *upper;
 170:       return true;
 171:     }
 172:     if (upper == history.begin() || upper == history.end()) return false;
 173:     const auto lower = std::prev(upper);
 174:     const double span = (upper->header.stamp - lower->header.stamp).toSec();
 175:     if (!(span > 0.0) || span > kStateBracketMaxS) return false;
 176:     const double alpha = (stamp - lower->header.stamp).toSec() / span;
 177:     output = *lower;
 178:     output.header.stamp = stamp;
 179:     output.pose.pose.position.x += alpha * (upper->pose.pose.position.x - lower->pose.pose.position.x);
 180:     output.pose.pose.position.y += alpha * (upper->pose.pose.position.y - lower->pose.pose.position.y);
 181:     output.pose.pose.position.z += alpha * (upper->pose.pose.position.z - lower->pose.pose.position.z);
 182:     tf2::Quaternion qa, qb;
 183:     tf2::fromMsg(lower->pose.pose.orientation, qa);
 184:     tf2::fromMsg(upper->pose.pose.orientation, qb);
 185:     if (qa.length2() < 1e-12 || qb.length2() < 1e-12) return false;
 186:     qa.normalize(); qb.normalize();
 187:     output.pose.pose.orientation = tf2::toMsg(qa.slerp(qb, alpha).normalized());
 188:     return true;
 189:   }
 190: 
 191:   static bool interpolateJointsAt(const std::deque<JointSample>& history,
 192:       const ros::Time& stamp, std::array<double, 6>& output) {
 193:     if (history.empty() || stamp.isZero()) return false;
 194:     const auto upper = std::lower_bound(history.begin(), history.end(), stamp,
 195:         [](const JointSample& sample, const ros::Time& t) { return sample.stamp < t; });
 196:     if (upper != history.end() && upper->stamp == stamp) {
 197:       output = upper->position;
 198:       return true;
 199:     }
 200:     if (upper == history.begin() || upper == history.end()) return false;
 201:     const auto lower = std::prev(upper);
 202:     const double span = (upper->stamp - lower->stamp).toSec();
 203:     if (!(span > 0.0) || span > kStateBracketMaxS) return false;
 204:     const double alpha = (stamp - lower->stamp).toSec() / span;
 205:     for (int i = 0; i < 6; ++i) {
 206:       const double delta = std::atan2(std::sin(upper->position[i] - lower->position[i]),
 207:           std::cos(upper->position[i] - lower->position[i]));
 208:       output[i] = lower->position[i] + alpha * delta;
 209:     }
 210:     return true;
 211:   }
 212: 
 213:   template <typename Sample, typename Stamp>
 214:   static void trimHistory(std::deque<Sample>& history, const ros::Time& newest, Stamp stamp_of) {
 215:     while (!history.empty() && (newest - stamp_of(history.front())).toSec() > kStateHistoryS)
 216:       history.pop_front();
 217:     while (history.size() > 512) history.pop_front();
 218:   }
 219: 
 220:   std::vector<SelfSphere> currentSelfSpheres(const nav_msgs::Odometry& odom,
 221:       const std::array<double, 6>& arm) const {
 222:     std::vector<SelfSphere> spheres;
 223:     spheres.reserve(3 + 7 + payload_points_.size());
 224:     const double x = odom.pose.pose.position.x, y = odom.pose.pose.position.y;
 225:     const double z = odom.pose.pose.position.z;
 226:     const double yaw = tf2::getYaw(odom.pose.pose.orientation);
 227:     tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
 228:     double roll, pitch, unused_yaw; tf2::Matrix3x3(orientation).getRPY(roll,pitch,unused_yaw);
 229:     const auto base = go_planner_common::from_xyz_rpy(x, y, z, roll, pitch, yaw);
 230:     // Reuse the current MPPI base proxy. The copied URDF has a rectangular
 231:     // base collision, not a verified dual-cylinder model.
 232:     for (int i = 0; i < 3; ++i) {
 233:       double wx, wy, wz;
 234:       transformPoint(base, (i - 1) * 0.22, 0.0, 0.0, wx, wy, wz);
 235:       spheres.push_back({wx, wy, wz, 0.26});
 236:     }
 237:     double q[6]; for (int i = 0; i < 6; ++i) q[i] = arm[i];
 238:     go_planner_common::Transform3d links[7];
 239:     go_planner_common::piper_fk_from_base(q, links);
 240:     constexpr double radii[7] = {0.095, 0.060, 0.060, 0.055, 0.050, 0.045, 0.040};
 241:     for (int i = 0; i < 7; ++i) {
 242:       const auto world_link = go_planner_common::multiply(base, links[i]);
 243:       spheres.push_back({world_link.v[3], world_link.v[7], world_link.v[11], radii[i]});
 244:     }
 245:     const auto mount = go_planner_common::from_xyz_rpy(payload_mount_.xyz[0],
 246:         payload_mount_.xyz[1], payload_mount_.xyz[2], payload_mount_.rpy[0],
 247:         payload_mount_.rpy[1], payload_mount_.rpy[2]);
 248:     const auto payload_tf = go_planner_common::multiply(
 249:         go_planner_common::multiply(base, links[6]), mount);
 250:     for (const auto& point : payload_points_) {
 251:       double wx, wy, wz;
 252:       transformPoint(payload_tf, point.xyz[0], point.xyz[1], point.xyz[2], wx, wy, wz);
 253:       spheres.push_back({wx, wy, wz, point.radius});
 254:     }
 255:     return spheres;
 256:   }
 257: 
 258:   static void rasterizeSelfMask(const std::vector<SelfSphere>& spheres,
 259:       const std::array<int, 3>& origin_voxel, double resolution,
 260:       std::vector<std::uint8_t>& mask) {
 261:     const double ox = origin_voxel[0] * resolution;
 262:     const double oy = origin_voxel[1] * resolution;
 263:     const double oz = origin_voxel[2] * resolution;
 264:     for (const auto& sphere : spheres) {
 265:       const int min_x = std::max(0, static_cast<int>(std::floor((sphere.x-sphere.radius-ox)/resolution)));
 266:       const int max_x = std::min(kNx-1, static_cast<int>(std::floor((sphere.x+sphere.radius-ox)/resolution)));
 267:       const int min_y = std::max(0, static_cast<int>(std::floor((sphere.y-sphere.radius-oy)/resolution)));
 268:       const int max_y = std::min(kNy-1, static_cast<int>(std::floor((sphere.y+sphere.radius-oy)/resolution)));
 269:       const int min_z = std::max(0, static_cast<int>(std::floor((sphere.z-sphere.radius-oz)/resolution)));
 270:       const int max_z = std::min(kNz-1, static_cast<int>(std::floor((sphere.z+sphere.radius-oz)/resolution)));
 271:       const double r2 = sphere.radius * sphere.radius;
 272:       for (int iz=min_z; iz<=max_z; ++iz) for (int iy=min_y; iy<=max_y; ++iy)
 273:         for (int ix=min_x; ix<=max_x; ++ix) {
 274:           const double half=0.5*resolution;
 275:           const double dx=std::max(0.0,std::fabs(ox+(ix+.5)*resolution-sphere.x)-half);
 276:           const double dy=std::max(0.0,std::fabs(oy+(iy+.5)*resolution-sphere.y)-half);
 277:           const double dz=std::max(0.0,std::fabs(oz+(iz+.5)*resolution-sphere.z)-half);
 278:           if (dx*dx+dy*dy+dz*dz<=r2)
 279:             mask[(static_cast<std::size_t>(iz)*kNy+iy)*kNx+ix]=1;
 280:         }
 281:     }
 282:   }
 283: 
 284:   void odomCallback(const nav_msgs::OdometryConstPtr& msg) {
 285:     const auto& q=msg->pose.pose.orientation;
 286:     const double qnorm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
 287:     const double age=(ros::Time::now()-msg->header.stamp).toSec();
 288:     if (msg->header.frame_id != "world" || msg->child_frame_id != "base" || msg->header.stamp.isZero() ||
 289:         age<-.01||age>kStateFreshnessS||!std::isfinite(qnorm)||std::fabs(qnorm-1.)>.05||
 290:         !std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
 291:         !std::isfinite(msg->pose.pose.position.z)) {
 292:       ROS_WARN_THROTTLE(2.0, "Rejecting odometry with wrong frame or non-finite position");
 293:       return;
 294:     }
 295:     std::lock_guard<std::mutex> lock(mutex_);
 296:     if (!odom_history_.empty() && msg->header.stamp + ros::Duration(1.0) < odom_history_.back().header.stamp)
 297:       odom_history_.clear();
 298:     const auto it = std::lower_bound(odom_history_.begin(), odom_history_.end(), msg->header.stamp,
 299:         [](const nav_msgs::Odometry& sample, const ros::Time& t) { return sample.header.stamp < t; });
 300:     if (it == odom_history_.end() || it->header.stamp != msg->header.stamp)
 301:       odom_history_.insert(it, *msg);
 302:     else *it = *msg;
 303:     trimHistory(odom_history_, odom_history_.back().header.stamp,
 304:         [](const nav_msgs::Odometry& sample) { return sample.header.stamp; });
 305:     if (!odom_received_ || msg->header.stamp >= odom_.header.stamp) {
 306:       odom_ = *msg;
 307:       odom_received_ = true;
 308:     }
 309:   }
 310: 
 311:   void jointCallback(const sensor_msgs::JointStateConstPtr& msg) {
 312:     const double age=(ros::Time::now()-msg->header.stamp).toSec();
 313:     if(age<-.01||age>kJointFreshnessS)return;
 314:     if (msg->name.size() != msg->position.size()) return;
 315:     std::array<double, 6> q{};
 316:     for (int j = 0; j < 6; ++j) {
 317:       const std::string wanted = "piper_joint" + std::to_string(j + 1);
 318:       const auto it = std::find(msg->name.begin(), msg->name.end(), wanted);
 319:       if (it == msg->name.end()) return;
 320:       const auto index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
 321:       q[j] = msg->position[index];
 322:       if (!std::isfinite(q[j])) return;
 323:     }
 324:     if (msg->header.stamp.isZero()) return;
 325:     std::lock_guard<std::mutex> lock(mutex_);
 326:     if (!joint_history_.empty() && msg->header.stamp + ros::Duration(1.0) < joint_history_.back().stamp)
 327:       joint_history_.clear();
 328:     const auto it = std::lower_bound(joint_history_.begin(), joint_history_.end(), msg->header.stamp,
 329:         [](const JointSample& sample, const ros::Time& t) { return sample.stamp < t; });
 330:     if (it == joint_history_.end() || it->stamp != msg->header.stamp)
 331:       joint_history_.insert(it, JointSample{msg->header.stamp, q});
 332:     else it->position = q;
 333:     trimHistory(joint_history_, joint_history_.back().stamp,
 334:         [](const JointSample& sample) { return sample.stamp; });
 335:     if (!joints_received_ || msg->header.stamp >= joints_stamp_) {
 336:       arm_ = q;
 337:       joints_stamp_ = msg->header.stamp;
 338:       joints_received_ = true;
 339:     }
 340:   }
 341: 
 342:   void goalCallback(const Pose::ConstPtr& msg) {
 343:     if (msg->header.frame_id != "world" || msg->header.stamp.isZero()) {
 344:       ROS_WARN("Rejecting goal: require a stamped world-frame PoseStamped");
 345:       return;
 346:     }
 347:     const auto& p = msg->pose.position;
 348:     const double yaw = tf2::getYaw(msg->pose.orientation);
 349:     if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || !std::isfinite(yaw)) return;
 350:     std::lock_guard<std::mutex> lock(mutex_);
 351:     goal_.x = p.x; goal_.y = p.y; goal_.z = p.z; goal_.yaw = yaw;
 352:     goal_received_ = true; ++goal_generation_;
 353:     for (int j = 0; j < 6; ++j) goal_.arm[j] = arm_[j];
 354:     goal_changed_reset_escape_ = true;
 355:     astar_cv_.notify_one();
 356:   }
 357: 
 358:   void dynamicObstacleCallback(const go_planner_msgs::DynamicObstacleArrayConstPtr& msg) {
 359:     if (msg->header.frame_id != "world" || msg->header.stamp.isZero()) return;
 360:     const ros::Time now=ros::Time::now();
 361:     const double age=(now-msg->header.stamp).toSec();
 362:     if(age<-.01||age>.25)return;
 363:     std::vector<go_planner_mppi::DynamicEllipse> tracks;
 364:     tracks.reserve(msg->obstacles.size());
 365:     for(const auto& obstacle:msg->obstacles){
 366:       if(obstacle.confidence<=0.0||obstacle.radii.x<=0.0||obstacle.radii.y<=0.0||
 367:           obstacle.radii.z<=0.0)continue;
 368:       const double valid_for=obstacle.prediction_valid_for.toSec();
 369:       if(valid_for<=0.0)continue;
 370:       go_planner_mppi::DynamicEllipse track;
 371:       track.x=obstacle.center.x+obstacle.velocity.x*age;
 372:       track.y=obstacle.center.y+obstacle.velocity.y*age;
 373:       track.z=obstacle.center.z+obstacle.velocity.z*age;
 374:       track.vx=obstacle.velocity.x;track.vy=obstacle.velocity.y;
 375:       track.radius_x=obstacle.radii.x;
 376:       track.radius_y=obstacle.radii.y;
 377:       track.half_height=obstacle.radii.z;
 378:       track.valid_for=static_cast<float>(std::max(0.0,valid_for-age));
 379:       tracks.push_back(track);
 380:     }
 381:     std::lock_guard<std::mutex> lock(mutex_);
 382:     dynamic_obstacles_=std::move(tracks);
 383:     dynamic_stamp_=now;
 384:   }
 385: 
 386:   void cloudCallback(const Cloud::ConstPtr& cloud, const Pose::ConstPtr& lidar_pose) {
 387:     if (cloud->header.frame_id != "world" || lidar_pose->header.frame_id != "world") {
 388:       ROS_WARN_THROTTLE(2.0, "Rejecting scan/pose pair: both frame_ids must be world");
 389:       return;
 390:     }
 391:     const double dt = std::abs((cloud->header.stamp - lidar_pose->header.stamp).toSec());
 392:     if (!std::isfinite(dt) || dt > 0.005 || cloud->header.stamp.isZero()) return;
 393: 
 394:     nav_msgs::Odometry odom;
 395:     std::array<double, 6> arm;
 396:     ros::Time latest_odom_stamp, joints_stamp, dynamic_stamp;
 397:     bool joints_received, self_state_synchronized;
 398:     std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles;
 399:     {
 400:       std::lock_guard<std::mutex> lock(mutex_);
 401:       if (!odom_received_) return;
 402:       latest_odom_stamp = odom_.header.stamp;
 403:       self_state_synchronized = interpolateOdomAt(odom_history_, cloud->header.stamp, odom) &&
 404:           interpolateJointsAt(joint_history_, cloud->header.stamp, arm);
 405:       if (!self_state_synchronized) {
 406:         odom = odom_;
 407:         arm = arm_;
 408:       }
 409:       joints_stamp = joints_stamp_;
 410:       joints_received = joints_received_;
 411:       dynamic_obstacles = dynamic_obstacles_;
 412:       dynamic_stamp = dynamic_stamp_;
 413:     }
 414:     const double now = ros::Time::now().toSec();
 415:     if (!self_state_synchronized || now-cloud->header.stamp.toSec() < -.01 ||
 416:         now-cloud->header.stamp.toSec() > .20) return;
 417:     if (now - latest_odom_stamp.toSec() > kStateFreshnessS ||
 418:         latest_odom_stamp.toSec() - now > 0.01) return;
 419:     self_state_synchronized = self_state_synchronized && joints_received;
 420: 
 421:     constexpr double res = 0.05;
 422:     const int desired_x = static_cast<int>(std::floor(odom.pose.pose.position.x / res)) - kNx / 2;
 423:     const int desired_y = static_cast<int>(std::floor(odom.pose.pose.position.y / res)) - kNy / 2;
 424:     const int desired_z = static_cast<int>(std::floor((odom.pose.pose.position.z - kWindowBottomOffsetM) / res));
 425:     std::lock_guard<std::mutex> map_lock(map_mutex_);
 426:     if (!map_initialized_) {
 427:       world_origin_voxel_ = {{desired_x, desired_y, desired_z}};
 428:       map_initialized_ = true;
 429:     } else {
 430:       const int dx = desired_x - world_origin_voxel_[0];
 431:       const int dy = desired_y - world_origin_voxel_[1];
 432:       const int dz = desired_z - world_origin_voxel_[2];
 433:       if (dx || dy || dz) {
 434:         map_.slide(dx, dy, dz);
 435:         support_layer_.slide(dx, dy);
 436:         world_origin_voxel_[0] = desired_x;
 437:         world_origin_voxel_[1] = desired_y;
 438:         world_origin_voxel_[2] = desired_z;
 439:         ++slide_epoch_;
 440:       }
 441:     }
 442: 
 443:     const double sx = (lidar_pose->pose.position.x - world_origin_voxel_[0] * res) / res;
 444:     const double sy = (lidar_pose->pose.position.y - world_origin_voxel_[1] * res) / res;
 445:     const double sz = (lidar_pose->pose.position.z - world_origin_voxel_[2] * res) / res;
 446:     std::vector<std::uint8_t> self_mask(static_cast<std::size_t>(kNx) * kNy * kNz, 0);
 447:     if (self_state_synchronized) {
 448:       const auto self_spheres = currentSelfSpheres(odom, arm);
 449:       rasterizeSelfMask(self_spheres, world_origin_voxel_, res, self_mask);
 450:     }
 451:     const double ground = odom.pose.pose.position.z - base_height_m_;
 452:     const double dynamic_min_z = ground + 0.12;
 453:     struct WorldAabb { double min_x, max_x, min_y, max_y, min_z, max_z; };
 454:     std::vector<WorldAabb> dynamic_aabbs;
 455:     std::vector<go_planner_perception::VoxelBox> dynamic_voxel_boxes;
 456:     if (!dynamic_obstacles.empty() && !dynamic_stamp.isZero()) {
 457:       const double dt_dyn = (cloud->header.stamp - dynamic_stamp).toSec();
 458:       if (std::isfinite(dt_dyn) && std::fabs(dt_dyn) <= 0.30) {
 459:         const double ox = world_origin_voxel_[0] * res;
 460:         const double oy = world_origin_voxel_[1] * res;
 461:         const double oz = world_origin_voxel_[2] * res;
 462:         for (const auto& obs : dynamic_obstacles) {
 463:           const double cx = obs.x + obs.vx * dt_dyn;
 464:           const double cy = obs.y + obs.vy * dt_dyn;
 465:           const double cz = obs.z;
 466:           const double rx = obs.radius_x + 0.08;
 467:           const double ry = obs.radius_y + 0.08;
 468:           const double hz = obs.half_height + 0.08;
 469:           const double min_z = std::max(dynamic_min_z, cz - hz);
 470:           const double max_z = cz + hz;
 471:           if (max_z <= min_z) continue;
 472:           dynamic_aabbs.push_back({cx - rx, cx + rx, cy - ry, cy + ry, min_z, max_z});
 473:           // Sweep back 0.6 s to clear residual ghost voxels written during
 474:           // tracker confirmation latency, strictly above ground/stairs.
 475:           const double wake_x = cx - obs.vx * 0.60;
 476:           const double wake_y = cy - obs.vy * 0.60;
 477:           const double wmin_x = std::min(cx, wake_x) - rx;
 478:           const double wmax_x = std::max(cx, wake_x) + rx;
 479:           const double wmin_y = std::min(cy, wake_y) - ry;
 480:           const double wmax_y = std::max(cy, wake_y) + ry;
 481:           const int bmin_x = std::max(0, static_cast<int>(std::floor((wmin_x - ox) / res)));
 482:           const int bmax_x = std::min(kNx - 1, static_cast<int>(std::floor((wmax_x - ox) / res)));
 483:           const int bmin_y = std::max(0, static_cast<int>(std::floor((wmin_y - oy) / res)));
 484:           const int bmax_y = std::min(kNy - 1, static_cast<int>(std::floor((wmax_y - oy) / res)));
 485:           const int bmin_z = std::max(0, static_cast<int>(std::ceil((min_z - oz) / res)));
 486:           const int bmax_z = std::min(kNz - 1, static_cast<int>(std::floor((max_z - oz) / res)));
 487:           if (bmin_x <= bmax_x && bmin_y <= bmax_y && bmin_z <= bmax_z)
 488:             dynamic_voxel_boxes.push_back({bmin_x, bmin_y, bmin_z, bmax_x, bmax_y, bmax_z});
 489:         }
 490:       }
 491:     }
 492:     const auto inDynamicAabb = [&](double wx, double wy, double wz) {
 493:       if (wz <= dynamic_min_z) return false;
 494:       for (const auto& b : dynamic_aabbs) {
 495:         if (wx >= b.min_x && wx <= b.max_x && wy >= b.min_y && wy <= b.max_y &&
 496:             wz >= b.min_z && wz <= b.max_z) return true;
 497:       }
 498:       return false;
 499:     };
 500:     const auto self_mask_cells = static_cast<std::size_t>(std::count(self_mask.begin(), self_mask.end(), 1));
 501:     std::vector<go_planner_perception::RayObservation> rays;
 502:     rays.reserve(static_cast<std::size_t>(cloud->width) * cloud->height);
 503:     std::vector<WorldReturn> returns;
 504:     returns.reserve(static_cast<std::size_t>(cloud->width) * cloud->height);
 505:     try {
 506:       sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x"), y(*cloud, "y"), z(*cloud, "z");
 507:       const int max_points = static_cast<int>(cloud->width * cloud->height);
 508:       for (int i = 0; i < max_points; ++i, ++x, ++y, ++z) {
 509:         if (!std::isfinite(*x) || !std::isfinite(*y) || !std::isfinite(*z)) continue;
 510:         const double range = std::hypot(std::hypot(*x - lidar_pose->pose.position.x,
 511:             *y - lidar_pose->pose.position.y), *z - lidar_pose->pose.position.z);
 512:         if (range < 0.10 || range > 30.0) continue;
 513:         const float ex = static_cast<float>((*x - world_origin_voxel_[0] * res) / res);
 514:         const float ey = static_cast<float>((*y - world_origin_voxel_[1] * res) / res);
 515:         const float ez = static_cast<float>((*z - world_origin_voxel_[2] * res) / res);
 516:         if (ex < 0 || ey < 0 || ez < 0 || ex >= kNx || ey >= kNy || ez >= kNz) continue;
 517:         const int ix = static_cast<int>(std::floor(ex));
 518:         const int iy = static_cast<int>(std::floor(ey));
 519:         const int iz = static_cast<int>(std::floor(ez));
 520:         const auto endpoint = (static_cast<std::size_t>(iz) * kNy + iy) * kNx + ix;
 521:         const bool self_return = filter_self_returns_in_map_ && self_state_synchronized && self_mask[endpoint] != 0;
 522:         const bool dynamic_return = inDynamicAabb(*x, *y, *z);
 523:         rays.push_back({static_cast<float>(sx), static_cast<float>(sy), static_cast<float>(sz),
 524:             ex, ey, ez, self_return, dynamic_return});
 525:         returns.push_back({*x, *y, *z, self_return || dynamic_return});
 526:       }
 527:     } catch (const std::runtime_error& e) {
 528:       ROS_WARN_THROTTLE(2.0, "Rejecting registered cloud without float x/y/z fields: %s", e.what());
 529:       return;
 530:     }
 531:     if (rays.empty()) return;
 532:     // Accumulate one robust low-ground return per XY cell from this scan;
 533:     // the support layer itself persists until the matching 3D window slides.
 534:     struct CellHit { float z; unsigned count; };
 535:     std::vector<CellHit> floor_hits(static_cast<std::size_t>(kNx)*kNy,
 536:         {std::numeric_limits<float>::infinity(),0});
 537:     for (const auto& point : returns) {
 538:       if (point.self || point.z < ground - .12 || point.z > ground + .24) continue;
 539:       const int ix=static_cast<int>(std::floor((point.x-world_origin_voxel_[0]*res)/res));
 540:       const int iy=static_cast<int>(std::floor((point.y-world_origin_voxel_[1]*res)/res));
 541:       if(ix<0||iy<0||ix>=kNx||iy>=kNy)continue;
 542:       auto& hit=floor_hits[static_cast<std::size_t>(iy)*kNx+ix];
 543:       hit.z=std::min(hit.z,point.z);++hit.count;
 544:     }
 545:     for(int y=0;y<kNy;++y)for(int x=0;x<kNx;++x){
 546:       const auto& hit=floor_hits[static_cast<std::size_t>(y)*kNx+x];
 547:       if(hit.count)support_layer_.observe(x,y,hit.z,hit.count);
 548:     }
 549:     const float local_base_x=static_cast<float>(odom.pose.pose.position.x-world_origin_voxel_[0]*res);
 550:     const float local_base_y=static_cast<float>(odom.pose.pose.position.y-world_origin_voxel_[1]*res);
 551:     const float stance_ground=static_cast<float>(odom.pose.pose.position.z-base_height_m_);
 552:     support_layer_.seedDualCylinderFootprint(local_base_x,local_base_y,
 553:         static_cast<float>(tf2::getYaw(odom.pose.pose.orientation)),stance_ground);
 554:     map_.begin_batch_update();
 555:     map_.set_self_mask(self_mask);
 556:     map_.integrate_rays(rays);
 557:     if (!dynamic_voxel_boxes.empty()) map_.clear_dynamic_boxes(dynamic_voxel_boxes);
 558:     const double oz = world_origin_voxel_[2] * res;
 559:     const int fov_min_z = std::max(0, static_cast<int>(std::ceil((ground + 0.18 - oz) / res)));
 560:     const int fov_max_z = std::min(kNz - 1, static_cast<int>(std::floor((ground + 1.45 - oz) / res)));
 561:     if (fov_min_z < fov_max_z) map_.extend_fov_clipped_columns(fov_min_z, fov_max_z);
 562:     map_.rebuild_esdf(filter_self_returns_in_map_);
 563:     go_planner_mppi::GridSnapshot snapshot;
 564:     snapshot.nx = kNx; snapshot.ny = kNy; snapshot.nz = kNz; snapshot.resolution = res;
 565:     snapshot.origin_x = world_origin_voxel_[0] * res;
 566:     snapshot.origin_y = world_origin_voxel_[1] * res;
 567:     snapshot.origin_z = world_origin_voxel_[2] * res;
 568:     snapshot.map_version = ++map_version_;
 569:     // Zero 3D GPU->CPU readback on normal frames: MPPI borrows L1 device pointers directly.
 570:     snapshot.support_roll.assign(static_cast<std::size_t>(kNx)*kNy,0.f);
 571:     snapshot.support_pitch.assign(static_cast<std::size_t>(kNx)*kNy,0.f);
 572:     snapshot.stair.assign(static_cast<std::size_t>(kNx)*kNy,0);
 573:     support_layer_.materialize(snapshot.support_z,snapshot.support_valid,
 574:         snapshot.support_measured,snapshot.support_stance,snapshot.support_interpolated);
 575:     std::vector<std::uint8_t> wall_above_2d;
 576:     map_.compute_wall_above_2d(snapshot.support_z, snapshot.support_valid,
 577:         snapshot.origin_z, wall_above_2d);
 578:     std::vector<std::uint8_t> near_stair;
 579:     double local_mean_slope_rad = 0.0;
 580:     bool local_continuous_stairs = false;
 581:     deriveTerrainSupport(snapshot, wall_above_2d, odom.pose.pose.position.x,
 582:         odom.pose.pose.position.y, near_stair, local_mean_slope_rad, local_continuous_stairs);
 583:     map_.set_support(snapshot.support_z, snapshot.support_roll, snapshot.support_pitch,
 584:         snapshot.support_valid, snapshot.stair);
 585:     std::vector<std::uint8_t> observed_2d, occupied_2d;
 586:     map_.project_2d_layer(near_stair, static_cast<float>(ground), snapshot.origin_z,
 587:         observed_2d, occupied_2d);
 588:     snapshot.device_observed=map_.device_observed();
 589:     snapshot.device_esdf_cm=map_.device_esdf_cm();
 590:     snapshot.device_self_mask=map_.device_self_mask();
 591:     snapshot.device_support_valid=map_.device_support_valid();
 592:     snapshot.device_stair=map_.device_stair();
 593:     snapshot.device_support_z=map_.device_support_z();
 594:     snapshot.device_support_roll=map_.device_support_roll();
 595:     snapshot.device_support_pitch=map_.device_support_pitch();
 596:     latest_snapshot_ = std::move(snapshot);
 597:     latest_occupied_2d_ = occupied_2d;
 598:     latest_local_slope_rad_ = local_mean_slope_rad;
 599:     latest_local_continuous_stairs_ = local_continuous_stairs;
 600:     snapshot_received_ = true;
 601:     last_cloud_stamp_ = cloud->header.stamp;
 602:     last_ray_count_ = rays.size();
 603:     latest_scan_returns_ = std::move(returns);
 604:     {
 605:       std::lock_guard<std::mutex> astar_lock(astar_input_mutex_);
 606:       astar_input_.nx = kNx;
 607:       astar_input_.ny = kNy;
 608:       astar_input_.resolution = res;
 609:       astar_input_.origin_x = latest_snapshot_.origin_x;
 610:       astar_input_.origin_y = latest_snapshot_.origin_y;
 611:       astar_input_.map_version = latest_snapshot_.map_version;
 612:       astar_input_.stamp = cloud->header.stamp;
 613:       astar_input_.observed_2d = std::move(observed_2d);
 614:       astar_input_.occupied_2d = std::move(occupied_2d);
 615:       astar_input_.support_z = latest_snapshot_.support_z;
 616:       astar_input_.support_valid = latest_snapshot_.support_valid;
 617:       astar_input_.support_measured = latest_snapshot_.support_measured;
 618:       astar_input_.stair = latest_snapshot_.stair;
 619:       astar_input_.valid = true;
 620:     }
 621:     astar_cv_.notify_one();
 622:     ROS_INFO_THROTTLE(2.0, "scan-time self model: synchronized=%s, mask_voxels=%zu, scan age=%.1f ms",
 623:         self_state_synchronized ? "true" : "false", self_mask_cells,
 624:         1000.0 * (ros::Time::now() - cloud->header.stamp).toSec());
 625:   }
 626: 
 627:   void astarLoop() {
 628:     const auto period = std::chrono::milliseconds(
 629:         static_cast<int>(std::round(1000.0 / std::max(2.0, astar_hz_))));
 630:     while (!stop_astar_thread_.load(std::memory_order_relaxed) && ros::ok()) {
 631:       const auto iter_start = std::chrono::steady_clock::now();
 632:       AstarInput input;
 633:       {
 634:         std::lock_guard<std::mutex> lock(astar_input_mutex_);
 635:         if (astar_input_.valid) input = astar_input_;
 636:       }
 637:       nav_msgs::Odometry odom;
 638:       go_planner_mppi::Goal goal;
 639:       std::uint64_t generation = 0;
 640:       bool ready = false;
 641:       {
 642:         std::lock_guard<std::mutex> lock(mutex_);
 643:         if (odom_received_ && goal_received_) {
 644:           odom = odom_;
 645:           goal = goal_;
 646:           generation = goal_generation_;
 647:           ready = true;
 648:         }
 649:       }
 650:       if (input.valid && ready) {
 651:         go_planner_topology::Grid2p5D grid;
 652:         const auto nxy = static_cast<std::size_t>(input.nx) * input.ny;
 653:         grid.nx = input.nx; grid.ny = input.ny; grid.resolution = input.resolution;
 654:         grid.origin_x = input.origin_x; grid.origin_y = input.origin_y;
 655:         grid.ground_z = std::move(input.support_z);
 656:         grid.observed = std::move(input.observed_2d);
 657:         grid.occupied = std::move(input.occupied_2d);
 658:         grid.stair = std::move(input.stair);
 659:         grid.support_valid = std::move(input.support_valid);
 660:         grid.terrain_blocked.assign(nxy, 0);
 661:         const auto& measured = input.support_measured.empty() ? grid.support_valid : input.support_measured;
 662:         for (std::size_t i = 0; i < nxy; ++i)
 663:           grid.terrain_blocked[i] = measured[i] && !grid.support_valid[i];
 664: 
 665:         const double start_x = odom.pose.pose.position.x;
 666:         const double start_y = odom.pose.pose.position.y;
 667:         const double start_yaw = tf2::getYaw(odom.pose.pose.orientation);
 668:         const int sx = static_cast<int>(std::floor((start_x - grid.origin_x) / grid.resolution));
 669:         const int sy = static_cast<int>(std::floor((start_y - grid.origin_y) / grid.resolution));
 670:         const int gx = static_cast<int>(std::floor((goal.x - grid.origin_x) / grid.resolution));
 671:         const int gy = static_cast<int>(std::floor((goal.y - grid.origin_y) / grid.resolution));
 672: 
 673:         GuideSnapshot out;
 674:         out.map_version = input.map_version;
 675:         out.goal_generation = generation;
 676:         out.stamp = ros::Time::now();
 677:         if (grid.valid() && std::hypot(goal.x - start_x, goal.y - start_y) <= 3.0 &&
 678:             sx >= 0 && sy >= 0 && gx >= 0 && gy >= 0 &&
 679:             sx < grid.nx && gx < grid.nx && sy < grid.ny && gy < grid.ny) {
 680:           const int syaw = (static_cast<int>(std::lround(start_yaw * 16.0 / (2.0 * M_PI))) + 16) % 16;
 681:           const int gyaw = (static_cast<int>(std::lround(goal.yaw * 16.0 / (2.0 * M_PI))) + 16) % 16;
 682:           out.result = go_planner_topology::projected_astar(
 683:               grid, {sx, sy, syaw}, {gx, gy, gyaw},
 684:               go_planner_topology::AstarBudget{0, astar_budget_ms_});
 685:           if (out.result.success) {
 686:             out.world_path.reserve(out.result.path.size());
 687:             for (const auto& p : out.result.path) {
 688:               const auto id = grid.index(p.x, p.y);
 689:               const double wx = grid.origin_x + (p.x + 0.5) * grid.resolution;
 690:               const double wy = grid.origin_y + (p.y + 0.5) * grid.resolution;
 691:               const double wz = grid.support_valid[id] ? grid.ground_z[id] : (odom.pose.pose.position.z - base_height_m_);
 692:               out.world_path.push_back({{wx, wy, wz}});
 693:             }
 694:           }
 695:           out.valid = true;
 696:         }
 697:         {
 698:           std::lock_guard<std::mutex> glock(guide_mutex_);
 699:           latest_guide_ = std::move(out);
 700:         }
 701:       }
 702:       const auto elapsed = std::chrono::steady_clock::now() - iter_start;
 703:       if (elapsed < period) {
 704:         std::unique_lock<std::mutex> cv_lock(astar_cv_mutex_);
 705:         astar_cv_.wait_for(cv_lock, period - elapsed,
 706:             [this]() { return stop_astar_thread_.load(std::memory_order_relaxed); });
 707:       }
 708:     }
 709:   }
 710: 
 711:   void solveCallback(const ros::TimerEvent&) {
 712:     std::unique_lock<std::mutex> solve_lock(solve_mutex_, std::try_to_lock);
 713:     if (!solve_lock.owns_lock()) return;
 714:     go_planner_mppi::Goal goal;
 715:     nav_msgs::Odometry odom;
 716:     std::array<double, 6> arm;
 717:     ros::Time joints_stamp;
 718:     std::uint64_t generation;
 719:     std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles;
 720:     bool dynamic_stale=false;
 721:     {
 722:       std::lock_guard<std::mutex> lock(mutex_);
 723:       if (!odom_received_ || !joints_received_ || !goal_received_) {
 724:         publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "waiting_for_odom_joint_state_or_goal");
 725:         return;
 726:       }
 727:       odom = odom_; arm = arm_; joints_stamp = joints_stamp_;
 728:       goal = goal_; generation = goal_generation_;
 729:       dynamic_obstacles = dynamic_obstacles_;
 730:       const double dynamic_age=(ros::Time::now()-dynamic_stamp_).toSec();
 731:       dynamic_stale=!dynamic_obstacles.empty()&&(dynamic_age<-.01||dynamic_age>.25);
 732:       const double ground_est = odom.pose.pose.position.z - base_height_m_;
 733:       for(auto& track:dynamic_obstacles){
 734:         track.x+=track.vx*dynamic_age;track.y+=track.vy*dynamic_age;
 735:         // Downward-pitched LiDAR (+7 deg upper FOV) clips tall moving obstacles
 736:         // at close range. Model confirmed moving ground obstacles as full-height
 737:         // columns for MPPI avoidance so the arm cannot lift into the unseen top.
 738:         const double col_lo = std::min(static_cast<double>(track.z - track.half_height), ground_est);
 739:         const double col_hi = std::max(static_cast<double>(track.z + track.half_height), ground_est + 1.70);
 740:         track.z = static_cast<float>(0.5 * (col_lo + col_hi));
 741:         track.half_height = static_cast<float>(0.5 * (col_hi - col_lo));
 742:       }
 743:     }
 744:     if(dynamic_stale){publishState(go_planner_msgs::PlannerState::HEALTH_STOP,
 745:         "stale_dynamic_track_prediction");return;}
 746:     const ros::Time now = ros::Time::now();
 747:     if ((now - odom.header.stamp).toSec() < -.01 || (now-joints_stamp).toSec() < -.01 ||
 748:         (now - odom.header.stamp).toSec() > kStateFreshnessS ||
 749:         (now - joints_stamp).toSec() > kJointFreshnessS) {
 750:       publishState(go_planner_msgs::PlannerState::HEALTH_STOP, "stale_state_or_map_snapshot");
 751:       return;
 752:     }
 753:     // Keep the goal's carrying posture reference across replans.
 754:     go_planner_common::WholeBodyState start;
 755:     start.x = odom.pose.pose.position.x; start.y = odom.pose.pose.position.y;
 756:     start.support_z = odom.pose.pose.position.z - base_height_m_;
 757:     start.yaw = tf2::getYaw(odom.pose.pose.orientation);
 758:     tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
 759:     double unused_yaw; tf2::Matrix3x3(orientation).getRPY(start.roll,start.pitch,unused_yaw);
 760:     start.arm = arm;
 761: 
 762:     // Fetch latest async 5-8 Hz A* guide snapshot (invalid if stale > 0.5 s or superseded goal).
 763:     go_planner_mppi::Goal solver_goal = goal;
 764:     std::vector<std::array<double, 3>> guide_world_path;
 765:     go_planner_topology::AstarResult guide_result;
 766:     {
 767:       std::lock_guard<std::mutex> glock(guide_mutex_);
 768:       if (latest_guide_.valid && latest_guide_.goal_generation == generation &&
 769:           (now - latest_guide_.stamp).toSec() >= -0.05 &&
 770:           (now - latest_guide_.stamp).toSec() <= kGuideMaxAgeS) {
 771:         guide_result = latest_guide_.result;
 772:         guide_world_path = latest_guide_.world_path;
 773:       }
 774:     }
 775:     if (!guide_world_path.empty()) {
 776:       // Find closest point along cached A* polyline and step 0.50 m ahead.
 777:       std::size_t best_idx = 0;
 778:       double best_d2 = std::numeric_limits<double>::infinity();
 779:       for (std::size_t i = 0; i < guide_world_path.size(); ++i) {
 780:         const double dx = guide_world_path[i][0] - start.x;
 781:         const double dy = guide_world_path[i][1] - start.y;
 782:         const double d2 = dx * dx + dy * dy;
 783:         if (d2 < best_d2) { best_d2 = d2; best_idx = i; }
 784:       }
 785:       double length = 0.0;
 786:       std::size_t guide_index = best_idx;
 787:       for (std::size_t i = best_idx + 1; i < guide_world_path.size(); ++i) {
 788:         length += std::hypot(guide_world_path[i][0] - guide_world_path[i - 1][0],
 789:                              guide_world_path[i][1] - guide_world_path[i - 1][1]);
 790:         guide_index = i;
 791:         if (length >= 0.50) break;
 792:       }
 793:       if (length > 1e-6 && guide_index + 1 < guide_world_path.size()) {
 794:         solver_goal.x = guide_world_path[guide_index][0];
 795:         solver_goal.y = guide_world_path[guide_index][1];
 796:         solver_goal.z = guide_world_path[guide_index][2];
 797:       }
 798:     }
 799: 
 800:     // Hold map_mutex_ only for lightweight snapshot validation + GPU MPPI solve (zero 3D copy).
 801:     std::unique_lock<std::mutex> gpu_snapshot_lock(map_mutex_);
 802:     if (!snapshot_received_) {
 803:       gpu_snapshot_lock.unlock();
 804:       publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "waiting_for_synchronized_scan");
 805:       return;
 806:     }
 807:     const ros::Time cloud_stamp = last_cloud_stamp_;
 808:     if ((now - cloud_stamp).toSec() < -.01 || (now - cloud_stamp).toSec() > 0.20) {
 809:       gpu_snapshot_lock.unlock();
 810:       publishState(go_planner_msgs::PlannerState::HEALTH_STOP, "stale_state_or_map_snapshot");
 811:       return;
 812:     }
 813:     const auto& snapshot = latest_snapshot_;
 814:     const std::size_t ray_count = last_ray_count_;
 815:     const auto terrain_mode = terrain_fsm_.update(
 816:         now.toSec(), latest_local_slope_rad_, latest_local_continuous_stairs_);
 817:     bool force_replan_reset = false, goal_changed = false;
 818:     {
 819:       std::lock_guard<std::mutex> lock(mutex_);
 820:       force_replan_reset = force_replan_reset_warm_start_;
 821:       force_replan_reset_warm_start_ = false;
 822:       goal_changed = goal_changed_reset_escape_;
 823:       goal_changed_reset_escape_ = false;
 824:     }
 825:     if (goal_changed) {
 826:       escape_fsm_.reset();
 827:       escape_backtrack_waypoints_.clear();
 828:       escape_waypoint_index_ = 0;
 829:       stall_since_ = ros::Time(0);
 830:       consecutive_mppi_failures_ = 0;
 831:     }
 832:     // Maintain safe visited pose history for dead-end backtrack recovery.
 833:     if (pose_history_.empty() ||
 834:         std::hypot(start.x - pose_history_.back()[0], start.y - pose_history_.back()[1]) >= 0.08) {
 835:       pose_history_.push_back({{start.x, start.y, start.yaw}});
 836:       if (pose_history_.size() > 160) pose_history_.pop_front();
 837:     }
 838:     const double dist_to_user_goal = std::hypot(goal.x - start.x, goal.y - start.y);
 839:     if (!dynamic_obstacles.empty()) last_dynamic_seen_ = now;
 840:     const bool recent_dynamic = !last_dynamic_seen_.isZero() && (now - last_dynamic_seen_).toSec() < 4.0;
 841:     // Track static dead-end stall (never confuse temporary dynamic obstacles or stair climbing with a dead-end).
 842:     if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE &&
 843:         dist_to_user_goal > 0.35 && !recent_dynamic) {
 844:       const bool on_stairs = (terrain_mode == go_planner_topology::TerrainMode::STAIR);
 845:       const bool astar_blocked =
 846:           (guide_result.status == go_planner_topology::AstarStatus::NO_PATH ||
 847:            (guide_result.status == go_planner_topology::AstarStatus::TIMEOUT && dist_to_user_goal <= 3.0));
 848:       const bool blocked_now = on_stairs ? (consecutive_mppi_failures_ >= 8)
 849:                                          : (astar_blocked || consecutive_mppi_failures_ >= 6);
 850:       if (blocked_now) {
 851:         if (stall_since_.isZero()) {
 852:           stall_since_ = now;
 853:           stall_anchor_xy_ = {{start.x, start.y}};
 854:         } else {
 855:           const double moved = std::hypot(start.x - stall_anchor_xy_[0], start.y - stall_anchor_xy_[1]);
 856:           if (moved >= 0.06) {
 857:             stall_since_ = now;
 858:             stall_anchor_xy_ = {{start.x, start.y}};
 859:           } else if ((now - stall_since_).toSec() >= (on_stairs ? 2.5 : 1.2)) {
 860:             escape_fsm_.trigger(astar_blocked, consecutive_mppi_failures_ >= 6);
 861:           }
 862:         }
 863:       } else {
 864:         stall_since_ = ros::Time(0);
 865:       }
 866:     } else if (escape_fsm_.state() == go_planner_topology::EscapeState::IDLE) {
 867:       stall_since_ = ros::Time(0);
 868:     }
 869:     // Evaluate open-space width at a candidate historic point using 2D occupied projection (40 KB).
 870:     const auto isOpenTurnZone = [&](double wx, double wy) -> bool {
 871:       const int cx = static_cast<int>(std::floor((wx - snapshot.origin_x) / snapshot.resolution));
 872:       const int cy = static_cast<int>(std::floor((wy - snapshot.origin_y) / snapshot.resolution));
 873:       const int rad = static_cast<int>(std::ceil(0.75 / snapshot.resolution));
 874:       if (cx - rad < 0 || cy - rad < 0 || cx + rad >= snapshot.nx || cy + rad >= snapshot.ny) return false;
 875:       if (latest_occupied_2d_.size() != static_cast<std::size_t>(snapshot.nx) * snapshot.ny) return false;
 876:       for (int dy = -rad; dy <= rad; ++dy) for (int dx = -rad; dx <= rad; ++dx) {
 877:         if (dx * dx + dy * dy > rad * rad) continue;
 878:         if (latest_occupied_2d_[static_cast<std::size_t>(cy + dy) * snapshot.nx + (cx + dx)]) return false;
 879:       }
 880:       return true;
 881:     };
 882:     if (escape_fsm_.state() == go_planner_topology::EscapeState::FIND_BACKTRACK) {
 883:       escape_backtrack_waypoints_.clear();
 884:       escape_waypoint_index_ = 0;
 885:       double accumulated = 0.0;
 886:       bool found_anchor = false;
 887:       for (int i = static_cast<int>(pose_history_.size()) - 1; i >= 0; --i) {
 888:         if (!escape_backtrack_waypoints_.empty()) {
 889:           accumulated += std::hypot(pose_history_[i][0] - escape_backtrack_waypoints_.back()[0],
 890:                                     pose_history_[i][1] - escape_backtrack_waypoints_.back()[1]);
 891:         }
 892:         escape_backtrack_waypoints_.push_back(pose_history_[i]);
 893:         if (accumulated >= 0.75 && isOpenTurnZone(pose_history_[i][0], pose_history_[i][1])) {
 894:           found_anchor = true;
 895:           break;
 896:         }
 897:         if (accumulated >= 2.2) {
 898:           found_anchor = true;
 899:           break;
 900:         }
 901:       }
 902:       if (!found_anchor && escape_backtrack_waypoints_.size() >= 2 && accumulated >= 0.30) {
 903:         found_anchor = true;
 904:       }
 905:       escape_turn_yaw_ = std::remainder(start.yaw + M_PI, 2.0 * M_PI);
 906:       escape_compact_q1_ = (start.arm[0] < 0.0) ? -1.50 : 1.50;
 907:       escape_fsm_.direction_found(found_anchor);
 908:       if (escape_fsm_.state() == go_planner_topology::EscapeState::FAILED) escape_fsm_.reset();
 909:       warm_start_valid_ = false;
 910:     }
 911:     const std::array<double, 6> compact_turn_arm{{escape_compact_q1_, 0.70, -1.40, -0.60, 0.15, 0.62}};
 912:     if (escape_fsm_.state() == go_planner_topology::EscapeState::BACKTRACK) {
 913:       while (escape_waypoint_index_ + 1 < escape_backtrack_waypoints_.size()) {
 914:         const auto& wp = escape_backtrack_waypoints_[escape_waypoint_index_];
 915:         if (std::hypot(start.x - wp[0], start.y - wp[1]) <= 0.40) ++escape_waypoint_index_;
 916:         else break;
 917:       }
 918:       const auto& target_wp = escape_backtrack_waypoints_[escape_waypoint_index_];
 919:       if (escape_waypoint_index_ + 1 >= escape_backtrack_waypoints_.size() &&
 920:           std::hypot(start.x - target_wp[0], start.y - target_wp[1]) <= 0.22) {
 921:         escape_fsm_.backtrack_done(true);
 922:         warm_start_valid_ = false;
 923:       } else {
 924:         solver_goal.x = target_wp[0];
 925:         solver_goal.y = target_wp[1];
 926:         solver_goal.yaw = start.yaw;
 927:         solver_goal.arm = compact_turn_arm;
 928:       }
 929:     }
 930:     if (escape_fsm_.state() == go_planner_topology::EscapeState::COMPACT_TURN) {
 931:       double rem = std::remainder(escape_turn_yaw_ - start.yaw, 2.0 * M_PI);
 932:       if (std::fabs(rem) <= 0.35) {
 933:         escape_fsm_.posture_compact(true);
 934:         escape_fsm_.reset();
 935:         stall_since_ = ros::Time(0);
 936:         warm_start_valid_ = false;
 937:       } else {
 938:         // Turn consistently CCW near +/-pi to prevent sign flip-flop oscillation.
 939:         if (std::fabs(rem) > 2.7) rem = 2.7;
 940:         solver_goal.x = start.x;
 941:         solver_goal.y = start.y;
 942:         solver_goal.yaw = std::remainder(start.yaw + std::clamp(rem, -1.2, 1.2), 2.0 * M_PI);
 943:         solver_goal.arm = compact_turn_arm;
 944:       }
 945:     }
 946:     go_planner_mppi::WarmStart warm_start;
 947:     if (warm_start_valid_ && !force_replan_reset && warm_goal_generation_ == generation &&
 948:         std::hypot(goal.x - warm_goal_.x, goal.y - warm_goal_.y) <= 0.30 &&
 949:         !warm_controls_.empty() && !warm_states_.empty()) {
 950:       const double elapsed_s = (now - warm_stamp_).toSec();
 951:       const double horizon_s = parameters_.dt * go_planner_mppi::kHorizonSteps;
 952:       if (elapsed_s >= 0.0 && elapsed_s < horizon_s) {
 953:         const double u = elapsed_s / parameters_.dt;
 954:         double pred_x = start.x, pred_y = start.y;
 955:         if (u <= 1.0) {
 956:           pred_x = warm_start_origin_.x + u * (warm_states_.front().x - warm_start_origin_.x);
 957:           pred_y = warm_start_origin_.y + u * (warm_states_.front().y - warm_start_origin_.y);
 958:         } else {
 959:           const std::size_t idx0 = std::min<std::size_t>(static_cast<std::size_t>(u) - 1, warm_states_.size() - 1);
 960:           const std::size_t idx1 = std::min(idx0 + 1, warm_states_.size() - 1);
 961:           const double alpha = std::clamp(u - 1.0 - static_cast<double>(idx0), 0.0, 1.0);
 962:           pred_x = warm_states_[idx0].x + alpha * (warm_states_[idx1].x - warm_states_[idx0].x);
 963:           pred_y = warm_states_[idx0].y + alpha * (warm_states_[idx1].y - warm_states_[idx0].y);
 964:         }
 965:         if (std::hypot(start.x - pred_x, start.y - pred_y) <= 0.15) {
 966:           warm_start.valid = true;
 967:           warm_start.elapsed_s = elapsed_s;
 968:           warm_start.controls = warm_controls_;
 969:         }
 970:       }
 971:     }
 972:     if (!warm_start.valid) warm_start_valid_ = false;
 973:     auto solve_params = parameters_;
 974:     solve_params.seed = base_seed_ + (++solve_seq_);
 975:     // Allow emergency reverse up to -0.30 m/s when near-field dynamic obstacles approach.
 976:     if (!dynamic_obstacles.empty()) {
 977:       solve_params.max_reverse_vx = 0.30f;
 978:     }
 979:     // Drive MPPI cost weights from TerrainFsm (MODE_STAIR: longitudinal-first).
 980:     if (terrain_mode == go_planner_topology::TerrainMode::STAIR) {
 981:       solve_params.w_vy = 2.5f;
 982:       solve_params.w_wz = 2.5f;
 983:       solve_params.w_vx = 0.005f;
 984:       solve_params.smoothness_weight = 0.05f;
 985:       solve_params.max_vy = std::min(solve_params.max_vy, 0.06f);
 986:     }
 987:     // Drive MPPI behavior from DeadendEscapeFsm (reverse backtrack / compact turn).
 988:     if (escape_fsm_.state() == go_planner_topology::EscapeState::BACKTRACK) {
 989:       solve_params.prefer_reverse = true;
 990:       solve_params.w_wz = 3.0f;
 991:       solve_params.goal_yaw_weight = 4.0f;
 992:       solve_params.arm_goal_weight = 0.6f;
 993:     } else if (escape_fsm_.state() == go_planner_topology::EscapeState::COMPACT_TURN) {
 994:       solve_params.prefer_reverse = true;
 995:       solve_params.goal_yaw_weight = 6.0f;
 996:       solve_params.arm_goal_weight = 1.0f;
 997:       solve_params.max_wz = std::max(solve_params.max_wz, 0.5f);
 998:     }
 999:     const std::string guide_diagnostic =
1000:         " astar_status=" + std::string(go_planner_topology::astar_status_name(guide_result.status)) +
1001:         " astar_ms=" + std::to_string(guide_result.compute_ms) +
1002:         " astar_expanded=" + std::to_string(guide_result.expanded_nodes);
1003:     go_planner_mppi::Candidate candidate;
1004:     const std::uint64_t snap_version = snapshot.map_version;
1005:     try {
1006:       candidate = solver_.solve(start, solver_goal, snapshot, payload_points_, dynamic_obstacles,
1007:           limits_, solve_params, payload_mount_, warm_start);
1008:     } catch (const std::exception& e) {
1009:       gpu_snapshot_lock.unlock();
1010:       ROS_ERROR_THROTTLE(2.0, "MPPI candidate generation failed: %s", e.what());
1011:       publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, "candidate_compute_error");
1012:       return;
1013:     }
1014:     if (!candidate.valid || candidate.states.empty() || candidate.map_version != snap_version) {
1015:       warm_start_valid_ = false;
1016:       ++consecutive_mppi_failures_;
1017:       GeometryProbe probe;
1018:       // On-demand 3D diagnostic readback only on failure (throttled), zero D2H on normal frames.
1019:       if (last_failure_probe_stamp_.isZero() || (now - last_failure_probe_stamp_).toSec() >= 1.5) {
1020:         last_failure_probe_stamp_ = now;
1021:         const auto host_obs = map_.observed();
1022:         const auto host_esdf = map_.esdf_cm();
1023:         const auto host_self = map_.self_mask();
1024:         probe = probeCurrentGeometryFromBuffers(snapshot, host_obs, host_esdf, host_self, odom, arm);
1025:       }
1026:       const auto support_cells=static_cast<std::size_t>(std::count(snapshot.support_valid.begin(),
1027:           snapshot.support_valid.end(),1));
1028:       const auto support_measured=static_cast<std::size_t>(std::count(snapshot.support_measured.begin(),
1029:           snapshot.support_measured.end(),1));
1030:       const auto support_stance=static_cast<std::size_t>(std::count(snapshot.support_stance.begin(),
1031:           snapshot.support_stance.end(),1));
1032:       const auto support_interpolated=static_cast<std::size_t>(std::count(snapshot.support_interpolated.begin(),
1033:           snapshot.support_interpolated.end(),1));
1034:       gpu_snapshot_lock.unlock();
1035:       publishMarkers(candidate, goal, dynamic_obstacles, guide_world_path, now);
1036:       const std::string reason = "no_candidate_passed_discrete_observed_clearance_check: map=" +
1037:           std::to_string(snap_version) + " rays=" + std::to_string(ray_count) +
1038:           " support(valid/measured/stance/local_interp)=" + std::to_string(support_cells) + "/"+
1039:           std::to_string(support_measured)+"/"+std::to_string(support_stance)+"/"+
1040:           std::to_string(support_interpolated) +
1041:           " astar_guide_cells=" + std::to_string(guide_world_path.size()) + guide_diagnostic +
1042:           " start_unknown(base/arm/payload)=" + std::to_string(probe.unknown[0]) + "/" +
1043:           std::to_string(probe.unknown[1]) + "/" + std::to_string(probe.unknown[2]) +
1044:           " self_masked(base/arm/payload)=" + std::to_string(probe.self_masked[0]) + "/" +
1045:           std::to_string(probe.self_masked[1]) + "/" + std::to_string(probe.self_masked[2]) +
1046:           " start_below_3cm(base/arm/payload)=" + std::to_string(probe.unsafe[0]) + "/" +
1047:           std::to_string(probe.unsafe[1]) + "/" + std::to_string(probe.unsafe[2]) +
1048:           " rejected_samples(unknown/no_support/below_clearance/self_collision/other)=" +
1049:           std::to_string(candidate.failure_unknown_samples) + "/" +
1050:           std::to_string(candidate.failure_no_support_samples) + "/" +
1051:           std::to_string(candidate.failure_below_clearance_samples) + "/" +
1052:           std::to_string(candidate.failure_self_collision_samples) + "/" +
1053:           std::to_string(candidate.failure_other_samples) +
1054:           " best_rejected(sample/step/geometry/reason)=" +
1055:           std::to_string(candidate.first_failure_sample) + "/" +
1056:           std::to_string(candidate.first_failure_step) + "/" +
1057:           std::to_string(candidate.first_failure_geometry) + "/" +
1058:           std::to_string(candidate.first_failure_reason);
1059:       publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED, reason, snap_version);
1060:       ROS_WARN_THROTTLE(2.0, "%s", reason.c_str());
1061:       return;
1062:     }
1063:     gpu_snapshot_lock.unlock();
1064:     publishMarkers(candidate, goal, dynamic_obstacles, guide_world_path, now);
1065:     consecutive_mppi_failures_ = 0;
1066:     warm_controls_ = candidate.controls;
1067:     warm_states_ = candidate.states;
1068:     warm_start_origin_ = start;
1069:     warm_stamp_ = now;
1070:     warm_goal_ = goal;
1071:     warm_goal_generation_ = generation;
1072:     warm_start_valid_ = true;
1073:     go_planner_msgs::WholeBodyTraj msg;
1074:     msg.header.stamp = now; msg.header.frame_id = "world";
1075:     msg.trajectory_id = ++candidate_id_; msg.goal_generation = generation;
1076:     msg.snapshot_version = candidate.map_version;
1077:     msg.horizon_steps = candidate.states.size(); msg.dt = ros::Duration(parameters_.dt);
1078:     msg.points.resize(candidate.states.size());
1079:     for (std::size_t i = 0; i < candidate.states.size(); ++i) {
1080:       auto& p = msg.points[i]; const auto& s = candidate.states[i]; const auto& u = candidate.controls[i];
1081:       p.x = s.x; p.y = s.y; p.yaw = s.yaw; p.hz = s.support_z;
1082:       for (int j = 0; j < 6; ++j) p.q[j] = s.arm[j];
1083:       p.vx = u[0]; p.vy = u[1]; p.wz = u[2];
1084:       p.dhz = 0.0;
1085:       for (int j = 0; j < 6; ++j) p.dq[j] = u[3 + j];
1086:     }
1087:     {
1088:       std::lock_guard<std::mutex> lock(mutex_);
1089:       if (goal_generation_ != generation) {
1090:         publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
1091:             "discarded_candidate_for_superseded_goal", snap_version);
1092:         return;
1093:       }
1094:       candidate_pub_.publish(msg);
1095:       if (publish_clearance_checked_) checked_pub_.publish(msg);
1096:     }
1097:     publishState(go_planner_msgs::PlannerState::HEALTH_DEGRADED,
1098:         std::string(publish_clearance_checked_ ? "discrete_clearance_candidate_experimental_control" :
1099:         "candidate_published_unverified_no_execution_authority") +
1100:         " astar_guide_cells=" + std::to_string(guide_world_path.size()) + guide_diagnostic +
1101:         " clearance_m=" + std::to_string(candidate.predicted_clearance) +
1102:         " unknown_fraction=" + std::to_string(candidate.unknown_fraction) +
1103:         " unknown_risk_cost=" + std::to_string(candidate.unknown_risk_cost) +
1104:         " unknown_speed_limited=" + std::to_string(candidate.unknown_speed_limited) +
1105:         " nominal_valid=" + std::to_string(candidate.nominal_valid) +
1106:         " nominal_failure_reason=" + std::to_string(candidate.nominal_first_failure_reason) +
1107:         " nominal_failure_step=" + std::to_string(candidate.nominal_first_failure_step) +
1108:         " nominal_failure_geometry=" + std::to_string(candidate.nominal_first_failure_geometry) +
1109:         " rejected_no_support=" + std::to_string(candidate.failure_no_support_samples) +
1110:         " rejected_clearance=" + std::to_string(candidate.failure_below_clearance_samples) +
1111:         " rejected_self_collision=" + std::to_string(candidate.failure_self_collision_samples) +
1112:         " warm_start=" + std::to_string(warm_start.valid) +
1113:         " terrain=" + std::string(terrain_mode == go_planner_topology::TerrainMode::STAIR ? "STAIR" : "FLAT") +
1114:         " escape=" + std::to_string(static_cast<int>(escape_fsm_.state())) +
1115:         " seed=" + std::to_string(solve_params.seed) +
1116:         " compute_ms=" + std::to_string(candidate.compute_ms), candidate.map_version);
1117:     ROS_INFO_THROTTLE(2.0, "Unverified candidate %llu: %zu states, %.1f ms, clearance %.3f m, %zu rays",
1118:         static_cast<unsigned long long>(msg.trajectory_id), msg.points.size(), candidate.compute_ms,
1119:         candidate.predicted_clearance, ray_count);
1120:   }
1121: 
1122:   void deriveTerrainSupport(go_planner_mppi::GridSnapshot& snapshot,
1123:       const std::vector<std::uint8_t>& wall_above_2d,
1124:       double start_x, double start_y,
1125:       std::vector<std::uint8_t>& near_stair,
1126:       double& local_mean_slope_rad, bool& local_continuous_stairs) const {
1127:     local_mean_slope_rad = 0.0;
1128:     local_continuous_stairs = false;
1129:     const auto nxy=static_cast<std::size_t>(snapshot.nx)*snapshot.ny;
1130:     near_stair.assign(nxy, 0);
1131:     if(nxy==0||snapshot.support_z.size()!=nxy||snapshot.support_valid.size()!=nxy)return;
1132:     snapshot.support_roll.assign(nxy,0.f);snapshot.support_pitch.assign(nxy,0.f);
1133:     const auto& support_measured=snapshot.support_measured.empty()?
1134:         snapshot.support_valid:snapshot.support_measured;
1135:     double slope_sum = 0.0;
1136:     std::size_t slope_count = 0;
1137:     for(int y=0;y<snapshot.ny;++y)for(int x=0;x<snapshot.nx;++x){
1138:       const auto id=static_cast<std::size_t>(y)*snapshot.nx+x;
1139:       if(!support_measured[id])continue;
1140:       float gx=0.f,gy=0.f;int nx=0,ny=0;
1141:       if(x>0){const auto j=id-1;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gx+=(snapshot.support_z[id]-snapshot.support_z[j])/snapshot.resolution;++nx;}}
1142:       if(x+1<snapshot.nx){const auto j=id+1;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gx+=(snapshot.support_z[j]-snapshot.support_z[id])/snapshot.resolution;++nx;}}
1143:       if(y>0){const auto j=id-snapshot.nx;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gy+=(snapshot.support_z[id]-snapshot.support_z[j])/snapshot.resolution;++ny;}}
1144:       if(y+1<snapshot.ny){const auto j=id+snapshot.nx;if(support_measured[j]&&std::fabs(snapshot.support_z[j]-snapshot.support_z[id])<=.03f){gy+=(snapshot.support_z[j]-snapshot.support_z[id])/snapshot.resolution;++ny;}}
1145:       if(nx)gx/=nx;if(ny)gy/=ny;
1146:       snapshot.support_pitch[id]=-std::atan(gx);
1147:       snapshot.support_roll[id]=std::atan(gy);
1148:       const float slope=std::atan(std::hypot(gx,gy));
1149:       if(!go_planner_perception::valid_support_sample({snapshot.support_z[id],slope,true},.45f))
1150:         snapshot.support_valid[id]=0;
1151:       else{
1152:         const double wx=snapshot.origin_x+(x+.5)*snapshot.resolution;
1153:         const double wy=snapshot.origin_y+(y+.5)*snapshot.resolution;
1154:         if(std::hypot(wx-start_x,wy-start_y)<=.60){slope_sum+=slope;++slope_count;}
1155:       }
1156:     }
1157:     if(slope_count>0)local_mean_slope_rad=slope_sum/static_cast<double>(slope_count);
1158:     std::size_t local_stair_cells = 0;
1159:     double local_stair_slope_max = 0.0;
1160:     float local_stair_z_min = 1e9f, local_stair_z_max = -1e9f;
1161:     for(int y=0;y<snapshot.ny;++y)for(int x=0;x<snapshot.nx;++x){
1162:       for(const auto direction:std::array<std::array<int,2>,2>{{{{1,0}},{{0,1}}}}){
1163:         const int x0=x-direction[0],y0=y-direction[1];
1164:         const int x1=x+direction[0],y1=y+direction[1];
1165:         const int x2=x+2*direction[0],y2=y+2*direction[1];
1166:         if(x0<0||y0<0||x2>=snapshot.nx||y2>=snapshot.ny)continue;
1167:         const auto i0=static_cast<std::size_t>(y0)*snapshot.nx+x0;
1168:         const auto i1=static_cast<std::size_t>(y)*snapshot.nx+x;
1169:         const auto i2=static_cast<std::size_t>(y1)*snapshot.nx+x1;
1170:         const auto i3=static_cast<std::size_t>(y2)*snapshot.nx+x2;
1171:         if(!snapshot.support_valid[i0]||!snapshot.support_valid[i1]||
1172:             !snapshot.support_valid[i2]||!snapshot.support_valid[i3])continue;
1173:         const float tread_a=std::fabs(snapshot.support_z[i1]-snapshot.support_z[i0]);
1174:         const float rise=std::fabs(snapshot.support_z[i2]-snapshot.support_z[i1]);
1175:         const float tread_b=std::fabs(snapshot.support_z[i3]-snapshot.support_z[i2]);
1176:         if(tread_a<=.03f&&tread_b<=.03f&&rise>=.04f&&rise<=.18f){
1177:           // A real stair tread has open air above it (GPU-computed 2D wall_above check).
1178:           if(wall_above_2d.size()==nxy&&wall_above_2d[i2])continue;
1179:           snapshot.stair[i1]=1;snapshot.stair[i2]=1;
1180:           const double wx=snapshot.origin_x+(x+.5)*snapshot.resolution;
1181:           const double wy=snapshot.origin_y+(y+.5)*snapshot.resolution;
1182:           if(std::hypot(wx-start_x,wy-start_y)<=1.5){
1183:             ++local_stair_cells;
1184:             local_stair_z_min = std::min(local_stair_z_min, std::min(snapshot.support_z[i1], snapshot.support_z[i2]));
1185:             local_stair_z_max = std::max(local_stair_z_max, std::max(snapshot.support_z[i1], snapshot.support_z[i2]));
1186:             local_stair_slope_max = std::max(local_stair_slope_max, std::atan2(static_cast<double>(rise), 0.25));
1187:           }
1188:         }
1189:       }
1190:     }
1191:     const float local_stair_z_span = (local_stair_cells > 0) ? (local_stair_z_max - local_stair_z_min) : 0.0f;
1192:     local_continuous_stairs = (local_stair_cells >= 25 && local_stair_z_span >= 0.10f);
1193:     if (local_continuous_stairs) {
1194:       local_mean_slope_rad = std::max(local_mean_slope_rad, local_stair_slope_max);
1195:       const int dilate = 5;  // 0.25 m around stair risers
1196:       for (int y = 0; y < snapshot.ny; ++y) for (int x = 0; x < snapshot.nx; ++x) {
1197:         if (!snapshot.stair[static_cast<std::size_t>(y) * snapshot.nx + x]) continue;
1198:         for (int dy = -dilate; dy <= dilate; ++dy) {
1199:           const int yy = y + dy;
1200:           if (yy < 0 || yy >= snapshot.ny) continue;
1201:           for (int dx = -dilate; dx <= dilate; ++dx) {
1202:             const int xx = x + dx;
1203:             if (xx < 0 || xx >= snapshot.nx) continue;
1204:             const auto nid = static_cast<std::size_t>(yy) * snapshot.nx + xx;
1205:             if (snapshot.support_valid[nid]) near_stair[nid] = 1;
1206:           }
1207:         }
1208:       }
1209:       const auto raw_z = snapshot.support_z;
1210:       const int r_fit = 4;  // +/-0.20 m wheelbase footprint
1211:       for (int y = 0; y < snapshot.ny; ++y) for (int x = 0; x < snapshot.nx; ++x) {
1212:         const auto id = static_cast<std::size_t>(y) * snapshot.nx + x;
1213:         if (!near_stair[id] || !snapshot.support_valid[id]) continue;
1214:         const float z_center = raw_z[id];
1215:         double s1 = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, syy = 0, sz = 0, sxz = 0, syz = 0;
1216:         for (int dy = -r_fit; dy <= r_fit; ++dy) {
1217:           const int yy = y + dy;
1218:           if (yy < 0 || yy >= snapshot.ny) continue;
1219:           for (int dx = -r_fit; dx <= r_fit; ++dx) {
1220:             const int xx = x + dx;
1221:             if (xx < 0 || xx >= snapshot.nx) continue;
1222:             const auto nid = static_cast<std::size_t>(yy) * snapshot.nx + xx;
1223:             if (!snapshot.support_valid[nid]) continue;
1224:             const float z = raw_z[nid];
1225:             if (std::fabs(z - z_center) > 0.25f) continue;
1226:             const double px = dx * snapshot.resolution;
1227:             const double py = dy * snapshot.resolution;
1228:             s1 += 1.0; sx += px; sy += py; sxx += px * px; sxy += px * py; syy += py * py;
1229:             sz += z; sxz += px * z; syz += py * z;
1230:           }
1231:         }
1232:         if (s1 < 10.0) continue;
1233:         const double a00 = s1,  a01 = sx,  a02 = sy;
1234:         const double a11 = sxx, a12 = sxy, a22 = syy;
1235:         const double det = a00 * (a11 * a22 - a12 * a12)
1236:                          - a01 * (a01 * a22 - a12 * a02)
1237:                          + a02 * (a01 * a12 - a11 * a02);
1238:         if (std::fabs(det) < 1e-9) continue;
1239:         const double z0 = (sz * (a11 * a22 - a12 * a12)
1240:                          - a01 * (sxz * a22 - a12 * syz)
1241:                          + a02 * (sxz * a12 - a11 * syz)) / det;
1242:         const double gx = (a00 * (sxz * a22 - a12 * syz)
1243:                          - sz * (a01 * a22 - a12 * a02)
1244:                          + a02 * (a01 * syz - sxz * a02)) / det;
1245:         const double gy = (a00 * (a11 * syz - sxz * a12)
1246:                          - a01 * (a01 * syz - sxz * a02)
1247:                          + sz * (a01 * a12 - a11 * a02)) / det;
1248:         const float slope = static_cast<float>(std::atan(std::hypot(gx, gy)));
1249:         if (std::isfinite(z0) && std::isfinite(slope) && slope <= 0.45f) {
1250:           snapshot.support_z[id] = static_cast<float>(z0);
1251:           snapshot.support_pitch[id] = static_cast<float>(-std::atan(gx));
1252:           snapshot.support_roll[id] = static_cast<float>(std::atan(gy));
1253:         }
1254:       }
1255:     }
1256:   }
1257: 
1258:   void publishMarkers(const go_planner_mppi::Candidate& candidate,
1259:       const go_planner_mppi::Goal& goal,
1260:       const std::vector<go_planner_mppi::DynamicEllipse>& obstacles,
1261:       const std::vector<std::array<double, 3>>& guide_world_path,
1262:       const ros::Time& stamp) {
1263:     visualization_msgs::MarkerArray array;
1264:     visualization_msgs::Marker line;
1265:     line.header.frame_id="world";line.header.stamp=stamp;line.ns="unverified_candidate";
1266:     line.id=0;line.type=visualization_msgs::Marker::LINE_STRIP;line.action=visualization_msgs::Marker::ADD;
1267:     line.pose.orientation.w=1.;line.scale.x=.025;line.color.r=.1;line.color.g=.65;line.color.b=1.;line.color.a=.9;
1268:     line.lifetime=ros::Duration(.6);
1269:     for(const auto& state:candidate.states){geometry_msgs::Point p;p.x=state.x;p.y=state.y;p.z=state.support_z+base_height_m_;
1270:       line.points.push_back(p);}
1271:     array.markers.push_back(line);
1272:     visualization_msgs::Marker goal_marker;
1273:     goal_marker.header.frame_id="world";goal_marker.header.stamp=stamp;goal_marker.ns="goal_3d";
1274:     goal_marker.id=1;goal_marker.type=visualization_msgs::Marker::SPHERE;goal_marker.action=visualization_msgs::Marker::ADD;
1275:     goal_marker.pose.position.x=goal.x;goal_marker.pose.position.y=goal.y;goal_marker.pose.position.z=goal.z;
1276:     goal_marker.pose.orientation.w=1.;goal_marker.scale.x=goal_marker.scale.y=goal_marker.scale.z=.15;
1277:     goal_marker.color.r=1.;goal_marker.color.g=.2;goal_marker.color.a=.9;goal_marker.lifetime=ros::Duration(.6);
1278:     array.markers.push_back(goal_marker);
1279:     visualization_msgs::Marker guide;guide.header.frame_id="world";guide.header.stamp=stamp;
1280:     guide.ns="support_astar_advisory_unverified";guide.id=2;guide.type=visualization_msgs::Marker::LINE_STRIP;
1281:     guide.action=visualization_msgs::Marker::ADD;guide.pose.orientation.w=1.;guide.scale.x=.035;
1282:     guide.color.r=1.;guide.color.g=.65;guide.color.b=.05;guide.color.a=.9;guide.lifetime=ros::Duration(.6);
1283:     for(const auto& p:guide_world_path){
1284:       geometry_msgs::Point point;point.x=p[0];point.y=p[1];point.z=p[2]+.03;
1285:       guide.points.push_back(point);}
1286:     array.markers.push_back(guide);
1287:     for(std::size_t i=0;i<obstacles.size();++i){const auto& obstacle=obstacles[i];
1288:       visualization_msgs::Marker marker;marker.header.frame_id="world";marker.header.stamp=stamp;
1289:       marker.ns="tracked_dynamic_obstacles";marker.id=100+static_cast<int>(i);
1290:       marker.type=visualization_msgs::Marker::SPHERE;marker.action=visualization_msgs::Marker::ADD;
1291:       marker.pose.position.x=obstacle.x;marker.pose.position.y=obstacle.y;marker.pose.position.z=obstacle.z;
1292:       marker.pose.orientation.w=1.;marker.scale.x=2.*obstacle.radius_x;marker.scale.y=2.*obstacle.radius_y;
1293:       marker.scale.z=2.*obstacle.half_height;marker.color.r=1.;marker.color.g=.45;marker.color.a=.45;
1294:       marker.lifetime=ros::Duration(.6);array.markers.push_back(marker);
1295:     }
1296:     marker_pub_.publish(array);
1297:   }
1298: 
1299:   struct GeometryProbe {
1300:     std::array<std::size_t, 3> unknown{{0, 0, 0}};
1301:     std::array<std::size_t, 3> self_masked{{0, 0, 0}};
1302:     std::array<std::size_t, 3> unsafe{{0, 0, 0}};
1303:   };
1304: 
1305:   GeometryProbe probeCurrentGeometryFromBuffers(const go_planner_mppi::GridSnapshot& snapshot,
1306:       const std::vector<std::uint8_t>& observed, const std::vector<std::uint8_t>& esdf_cm,
1307:       const std::vector<std::uint8_t>& self_mask,
1308:       const nav_msgs::Odometry& odom, const std::array<double, 6>& arm) const {
1309:     GeometryProbe result;
1310:     const auto n = static_cast<std::size_t>(snapshot.nx) * snapshot.ny * snapshot.nz;
1311:     if (observed.size() != n || esdf_cm.size() != n) return result;
1312:     const double x = odom.pose.pose.position.x, y = odom.pose.pose.position.y;
1313:     const double z = odom.pose.pose.position.z;
1314:     const double yaw = tf2::getYaw(odom.pose.pose.orientation);
1315:     tf2::Quaternion orientation; tf2::fromMsg(odom.pose.pose.orientation, orientation);
1316:     double roll, pitch, unused_yaw; tf2::Matrix3x3(orientation).getRPY(roll,pitch,unused_yaw);
1317:     const auto base = go_planner_common::from_xyz_rpy(x, y, z, roll, pitch, yaw);
1318:     const auto inspect = [&](const go_planner_common::Transform3d& tf,
1319:         double lx, double ly, double lz, double radius, std::size_t group) {
1320:       const double wx = tf.v[0] * lx + tf.v[1] * ly + tf.v[2] * lz + tf.v[3];
1321:       const double wy = tf.v[4] * lx + tf.v[5] * ly + tf.v[6] * lz + tf.v[7];
1322:       const double wz = tf.v[8] * lx + tf.v[9] * ly + tf.v[10] * lz + tf.v[11];
1323:       const int ix = static_cast<int>(std::floor((wx - snapshot.origin_x) / snapshot.resolution));
1324:       const int iy = static_cast<int>(std::floor((wy - snapshot.origin_y) / snapshot.resolution));
1325:       const int iz = static_cast<int>(std::floor((wz - snapshot.origin_z) / snapshot.resolution));
1326:       if (ix < 0 || iy < 0 || iz < 0 || ix >= snapshot.nx || iy >= snapshot.ny || iz >= snapshot.nz) {
1327:         ++result.unknown[group]; return;
1328:       }
1329:       const auto index = (static_cast<std::size_t>(iz) * snapshot.ny + iy) * snapshot.nx + ix;
1330:       if (!observed[index]) {
1331:         const bool self = self_mask.size() == observed.size() && self_mask[index] != 0;
1332:         if (self) ++result.self_masked[group]; else ++result.unknown[group];
1333:         if (!self) return;
1334:       }
1335:       const double clearance = esdf_cm[index] * 0.01 - radius;
1336:       if (clearance < parameters_.min_clearance) ++result.unsafe[group];
1337:     };
1338:     for (int i = 0; i < 3; ++i) inspect(base, (i - 1) * 0.22, 0.0, 0.0, 0.26, 0);
1339:     double q[6]; for (int i = 0; i < 6; ++i) q[i] = arm[i];
1340:     go_planner_common::Transform3d links[7];
1341:     go_planner_common::piper_fk_from_base(q, links);
1342:     constexpr double radii[7] = {0.095, 0.060, 0.060, 0.055, 0.050, 0.045, 0.040};
1343:     for (int i = 0; i < 7; ++i) {
1344:       const auto world_link = go_planner_common::multiply(base, links[i]);
1345:       inspect(world_link, 0.0, 0.0, 0.0, radii[i], 1);
1346:     }
1347:     const auto mount = go_planner_common::from_xyz_rpy(payload_mount_.xyz[0], payload_mount_.xyz[1],
1348:         payload_mount_.xyz[2], payload_mount_.rpy[0], payload_mount_.rpy[1], payload_mount_.rpy[2]);
1349:     const auto payload_tf = go_planner_common::multiply(
1350:         go_planner_common::multiply(base, links[6]), mount);
1351:     for (const auto& point : payload_points_)
1352:       inspect(payload_tf, point.xyz[0], point.xyz[1], point.xyz[2], point.radius, 2);
1353:     return result;
1354:   }
1355: 
1356:   void publishState(std::uint8_t health, const std::string& reason, std::uint64_t version = 0) {
1357:     go_planner_msgs::PlannerState msg;
1358:     msg.header.stamp = ros::Time::now(); msg.header.frame_id = "world";
1359:     msg.terrain_mode = terrain_fsm_.mode() == go_planner_topology::TerrainMode::STAIR ?
1360:         go_planner_msgs::PlannerState::TERRAIN_STAIR : go_planner_msgs::PlannerState::TERRAIN_FLAT;
1361:     switch (escape_fsm_.state()) {
1362:       case go_planner_topology::EscapeState::FIND_BACKTRACK:
1363:       case go_planner_topology::EscapeState::BACKTRACK:
1364:         msg.escape_state = go_planner_msgs::PlannerState::ESCAPE_BACKTRACK; break;
1365:       case go_planner_topology::EscapeState::COMPACT_TURN:
1366:         msg.escape_state = go_planner_msgs::PlannerState::ESCAPE_COMPACT_TURN; break;
1367:       default:
1368:         msg.escape_state = go_planner_msgs::PlannerState::ESCAPE_NONE; break;
1369:     }
1370:     msg.health_state = health; msg.reason = reason;
1371:     msg.snapshot_version = version;
1372:     msg.force_replan = last_force_replan_flag_.load(std::memory_order_relaxed);
1373:     state_pub_.publish(msg);
1374:   }
1375: 
1376:   ros::NodeHandle nh_, private_nh_;
1377:   message_filters::Subscriber<Cloud> cloud_sub_;
1378:   message_filters::Subscriber<Pose> lidar_pose_sub_;
1379:   message_filters::Synchronizer<SyncPolicy> synchronizer_;
1380:   ros::Subscriber odom_sub_, joints_sub_, goal_sub_, dynamic_sub_, replan_sub_;
1381:   ros::SteadyTime last_event_replan_;
1382:   ros::Publisher candidate_pub_, checked_pub_, state_pub_, marker_pub_;
1383:   bool publish_clearance_checked_{false};
1384:   bool filter_self_returns_in_map_{true};
1385:   std::uint32_t base_seed_{1}, solve_seq_{0};
1386:   double base_height_m_{0.3921332061704855};
1387:   struct AstarInput {
1388:     int nx{0}, ny{0};
1389:     float resolution{0.05f};
1390:     float origin_x{0.f}, origin_y{0.f};
1391:     std::uint64_t map_version{0};
1392:     ros::Time stamp;
1393:     std::vector<std::uint8_t> observed_2d, occupied_2d;
1394:     std::vector<float> support_z;
1395:     std::vector<std::uint8_t> support_valid, support_measured, stair;
1396:     bool valid{false};
1397:   };
1398:   struct GuideSnapshot {
1399:     std::vector<std::array<double, 3>> world_path;
1400:     go_planner_topology::AstarResult result;
1401:     std::uint64_t map_version{0}, goal_generation{0};
1402:     ros::Time stamp;
1403:     bool valid{false};
1404:   };
1405: 
1406:   double astar_budget_ms_{20.}, astar_hz_{7.0};
1407:   ros::Timer timer_;
1408:   std::thread astar_thread_;
1409:   std::atomic<bool> stop_astar_thread_{false};
1410:   std::mutex astar_input_mutex_, guide_mutex_, astar_cv_mutex_;
1411:   std::condition_variable astar_cv_;
1412:   AstarInput astar_input_;
1413:   GuideSnapshot latest_guide_;
1414:   std::vector<std::uint8_t> latest_occupied_2d_;
1415:   double latest_local_slope_rad_{0.0};
1416:   bool latest_local_continuous_stairs_{false};
1417:   ros::Time last_failure_probe_stamp_;
1418:   go_planner_perception::GpuCircularMap map_;
1419:   go_planner_perception::ElevationStairLayer support_layer_;
1420:   go_planner_topology::TerrainFsm terrain_fsm_;
1421:   go_planner_topology::DeadendEscapeFsm escape_fsm_;
1422:   go_planner_mppi::SplineDialMppi solver_;
1423:   go_planner_mppi::Parameters parameters_;
1424:   go_planner_mppi::Limits limits_;
1425:   go_planner_mppi::PayloadMount payload_mount_;
1426:   std::vector<go_planner_common::PayloadSurfacePoint> payload_points_;
1427:   std::vector<WorldReturn> latest_scan_returns_;
1428:   std::mutex mutex_, map_mutex_, solve_mutex_;
1429:   nav_msgs::Odometry odom_;
1430:   std::deque<nav_msgs::Odometry> odom_history_;
1431:   std::deque<JointSample> joint_history_;
1432:   std::array<double, 6> arm_{};
1433:   std::vector<go_planner_mppi::DynamicEllipse> dynamic_obstacles_;
1434:   go_planner_mppi::Goal goal_;
1435:   bool odom_received_{false}, joints_received_{false}, goal_received_{false};
1436:   bool map_initialized_{false}, snapshot_received_{false};
1437:   bool force_replan_reset_warm_start_{false};
1438:   bool goal_changed_reset_escape_{false};
1439:   std::atomic<bool> last_force_replan_flag_{false};
1440:   bool warm_start_valid_{false};
1441:   std::vector<std::array<float, go_planner_mppi::kControlDim>> warm_controls_;
1442:   std::vector<go_planner_common::WholeBodyState> warm_states_;
1443:   go_planner_common::WholeBodyState warm_start_origin_;
1444:   go_planner_mppi::Goal warm_goal_;
1445:   ros::Time warm_stamp_, stall_since_, last_dynamic_seen_;
1446:   std::array<double, 2> stall_anchor_xy_{{0.0, 0.0}};
1447:   std::deque<std::array<double, 3>> pose_history_;
1448:   std::vector<std::array<double, 3>> escape_backtrack_waypoints_;
1449:   std::size_t escape_waypoint_index_{0};
1450:   double escape_turn_yaw_{0.0};
1451:   double escape_compact_q1_{1.50};
1452:   std::uint64_t warm_goal_generation_{0};
1453:   std::uint32_t consecutive_mppi_failures_{0};
1454:   ros::Time joints_stamp_, last_cloud_stamp_, dynamic_stamp_;
1455:   go_planner_mppi::GridSnapshot latest_snapshot_;
1456:   std::array<int, 3> world_origin_voxel_{{0, 0, 0}};
1457:   std::uint64_t map_version_{0}, slide_epoch_{0}, goal_generation_{0}, candidate_id_{0};
1458:   std::size_t last_ray_count_{0}, observed_voxels_{0};
1459: };
1460: }  // namespace
1461: 
1462: int main(int argc, char** argv) {
1463:   ros::init(argc, argv, "unverified_candidate_node");
1464:   try {
1465:     CandidateNode node;
1466:     ros::AsyncSpinner spinner(3);
1467:     spinner.start();
1468:     ros::waitForShutdown();
1469:   } catch (const std::exception& e) {
1470:     ROS_FATAL("Candidate node startup failed: %s", e.what());
1471:     return 2;
1472:   }
1473:   return 0;
1474: }
```

## 2. `src/go_planner_mppi/include/go_planner_mppi/spline_dial_mppi.cuh` (138 lines)

```cpp
  1: #pragma once
  2: #include <array>
  3: #include <cstdint>
  4: #include <vector>
  5: #include "go_planner_common/types.hpp"
  6: 
  7: namespace go_planner_mppi {
  8: constexpr int kControlDim=9;
  9: constexpr int kSplineKnots=5;
 10: constexpr int kHorizonSteps=25;
 11: 
 12: struct GridSnapshot {
 13:   int nx{0},ny{0},nz{0};
 14:   float resolution{0.05f};
 15:   float origin_x{0.f},origin_y{0.f},origin_z{0.f};
 16:   std::uint64_t map_version{0};
 17:   std::vector<std::uint8_t> observed;
 18:   std::vector<std::uint8_t> esdf_cm;
 19:   // Exact current robot volume. This never mutates observed/free evidence;
 20:   // only an unknown query inside these cells may be attributed to self.
 21:   std::vector<std::uint8_t> self_mask;
 22:   // Optional XY support layer. Empty vectors mean flat/support_z from start.
 23:   // When provided, all four arrays must have nx*ny entries; unknown contact
 24:   // cells are rejected rather than bilinearly averaged across stair treads.
 25:   std::vector<float> support_z,support_roll,support_pitch;
 26:   std::vector<std::uint8_t> support_valid,stair;
 27:   // Provenance is diagnostic only: interpolated support does not modify 3D
 28:   // observed/free evidence and stance cells are not point-cloud observations.
 29:   std::vector<std::uint8_t> support_measured,support_stance,support_interpolated;
 30:   // Optional L1 GPU views. They are borrowed from the immutable map snapshot;
 31:   // the caller must keep the map's snapshot lock for the duration of solve().
 32:   const std::uint8_t* device_observed{nullptr};
 33:   const std::uint8_t* device_esdf_cm{nullptr};
 34:   const std::uint8_t* device_self_mask{nullptr};
 35:   const std::uint8_t* device_support_valid{nullptr};
 36:   const std::uint8_t* device_stair{nullptr};
 37:   const float* device_support_z{nullptr};
 38:   const float* device_support_roll{nullptr};
 39:   const float* device_support_pitch{nullptr};
 40:   bool valid() const;
 41: };
 42: 
 43: struct DynamicEllipse {
 44:   float x{0.f},y{0.f},z{0.f};
 45:   float vx{0.f},vy{0.f};
 46:   float radius_x{0.3f},radius_y{0.3f},half_height{0.5f};
 47:   float valid_for{2.0f};
 48: };
 49: 
 50: struct WarmStart {
 51:   bool valid{false};
 52:   double elapsed_s{0.0};
 53:   std::vector<std::array<float,kControlDim>> controls;
 54: };
 55: 
 56: struct Goal { double x{0.0},y{0.0},z{0.0},yaw{0.0}; std::array<double,6> arm{}; };
 57: struct PayloadMount {std::array<double,3> xyz{{0.0,0.0,0.10}};
 58:   std::array<double,3> rpy{{0.0,0.0,0.0}};};
 59: struct Limits {
 60:   std::array<double,6> lower{{-2.618,0.0,-2.967,-1.745,-1.22,-2.0944}};
 61:   std::array<double,6> upper{{2.168,3.14,0.0,1.745,1.22,2.0944}};
 62:   std::array<double,6> velocity{{3,3,3,3,3,3}};
 63: };
 64: struct Parameters {
 65:   int samples{1024};
 66:   int iterations{3};
 67:   float dt{0.08f};
 68:   float temperature{8.f};
 69:   float noise_decay{0.65f};
 70:   float control_noise[9]{0.18f,0.12f,0.35f,0.20f,0.20f,0.20f,0.18f,0.18f,0.18f};
 71:   float max_vx{0.35f},max_reverse_vx{0.20f},max_vy{0.15f},max_wz{0.8f};
 72:   // support_z is the contact/support surface, not the base_link origin.
 73:   float base_height_m{0.32f};
 74:   float min_clearance{0.03f};
 75:   // Continuous soft clearance repulsion for clearance in [min_clearance, soft_clearance_m).
 76:   float soft_clearance_m{0.22f};
 77:   float w_soft_clearance{40.f};
 78:   // Minimum payload-to-base/proximal-link surface clearance to prevent self-collision.
 79:   float min_self_clearance{0.02f};
 80:   bool enable_mixed_priors{true};
 81:   // Unknown remains unknown in the map. Its normalized trajectory exposure is
 82:   // a planning cost, never a free-space or collision-clearance certificate.
 83:   float w_unknown{4.f};
 84:   float unknown_fraction_speed_limit{0.10f};
 85:   float unknown_max_speed_m_s{0.25f};
 86:   float goal_position_weight{8.f},goal_yaw_weight{1.5f};
 87:   float arm_goal_weight{0.8f},smoothness_weight{0.15f};
 88:   // Per-axis base control weights (MODE_STAIR raises w_vy/w_wz and lowers w_vx).
 89:   float w_vx{0.02f},w_vy{0.02f},w_wz{0.02f};
 90:   // Used by DeadendEscapeFsm::BACKTRACK to reverse along history without spinning.
 91:   bool prefer_reverse{false};
 92:   std::uint32_t seed{1};
 93: };
 94: struct Candidate {
 95:   bool valid{false};
 96:   std::uint64_t map_version{0};
 97:   float total_cost{0.f};
 98:   float predicted_clearance{0.f};
 99:   float compute_ms{0.f};
100:   float rollout_kernel_ms{0.f};
101:   float update_kernel_ms{0.f};
102:   float unknown_fraction{0.f};
103:   float unknown_risk_cost{0.f};
104:   bool unknown_speed_limited{false};
105:   // Per-rollout first-failure histogram and the lowest-cost rejected sample.
106:   std::uint32_t failure_unknown_samples{0},failure_no_support_samples{0};
107:   std::uint32_t failure_below_clearance_samples{0},failure_other_samples{0};
108:   std::uint32_t failure_self_collision_samples{0};
109:   std::uint32_t first_failure_sample{0},first_failure_step{0};
110:   std::int32_t first_failure_geometry{-1};
111:   std::uint8_t first_failure_reason{0}; // 1=unknown, 2=no_support, 3=below_clearance, 4=other, 5=self_collision
112:   // The initial zero-noise nominal is the direct-progress comparator. Preserve
113:   // its result even when a later valid hovering/exploration sample is selected.
114:   bool nominal_valid{false};
115:   std::uint32_t nominal_first_failure_step{0};
116:   std::int32_t nominal_first_failure_geometry{-1};
117:   std::uint8_t nominal_first_failure_reason{0};
118:   // Control columns: body vx, body vy, yaw rate, then six arm joint rates.
119:   std::vector<std::array<float,kControlDim>> controls;
120:   std::vector<go_planner_common::WholeBodyState> states;
121: };
122: 
123: void world_gradient_to_body_roll_pitch(float gx,float gy,float yaw,float& roll,float& pitch);
124: std::array<float,kSplineKnots*kControlDim> build_shifted_nominal_knots(
125:     const std::vector<std::array<float,kControlDim>>& previous_controls,
126:     double elapsed_s,float dt,const Limits& limits,const Parameters& params);
127: 
128: class SplineDialMppi {
129:  public:
130:   Candidate solve(const go_planner_common::WholeBodyState& start,
131:       const Goal& goal,const GridSnapshot& snapshot,
132:       const std::vector<go_planner_common::PayloadSurfacePoint>& payload,
133:       const std::vector<DynamicEllipse>& obstacles,
134:       const Limits& limits=Limits{},const Parameters& params=Parameters{},
135:       const PayloadMount& payload_mount=PayloadMount{},
136:       const WarmStart& warm_start=WarmStart{}) const;
137: };
138: }  // namespace go_planner_mppi
```

## 3. `src/go_planner_mppi/src/spline_dial_mppi.cu` (867 lines)

```cpp
  1: #include "go_planner_mppi/spline_dial_mppi.cuh"
  2: #include "go_planner_common/robot_kinematics.cuh"
  3: #include <cuda_runtime.h>
  4: #include <algorithm>
  5: #include <chrono>
  6: #include <cmath>
  7: #include <limits>
  8: #include <mutex>
  9: #include <stdexcept>
 10: #include <string>
 11: 
 12: namespace go_planner_mppi {
 13: namespace {
 14: using go_planner_common::Transform3d;
 15: constexpr int kNoiseSize=kSplineKnots*kControlDim;
 16: constexpr int kMaxDynamicObstacles=64;
 17: struct DevicePoint {float x,y,z,r;};
 18: struct DeviceEllipse {float x,y,z,vx,vy,rx,ry,hz,valid_for;};
 19: struct DeviceMap {
 20:   const std::uint8_t* observed;const std::uint8_t* esdf;const std::uint8_t* self_mask;
 21:   const std::uint8_t* support_valid;const std::uint8_t* stair;
 22:   const float* support_z;const float* support_roll;const float* support_pitch;
 23:   int nx,ny,nz;float resolution,ox,oy,oz;
 24: };
 25: struct DeviceState {float x,y,yaw,z,roll,pitch,q[6];};
 26: struct DeviceGoal {float x,y,z,yaw,q[6];};
 27: struct DeviceTransform {float r[9],t[3];};
 28: struct DeviceKinematics {DeviceTransform origins[6];};
 29: struct DeviceLimits {float lower[6],upper[6],velocity[6];};
 30: struct DeviceWeights {float noise[9],dt,temp,max_vx,max_reverse_vx,max_vy,max_wz,min_clearance;
 31:   float soft_clearance_m,w_soft_clearance,min_self_clearance;
 32:   float base_height,w_unknown,unknown_fraction_limit,unknown_max_speed;
 33:   float goal_pos,goal_yaw,arm_goal,smoothness,w_vx,w_vy,w_wz,cold_vx,cold_wz;
 34:   std::uint32_t seed;std::uint8_t enable_mixed_priors,prefer_reverse;};
 35: void check(cudaError_t e,const char* where){if(e!=cudaSuccess)
 36:   throw std::runtime_error(std::string(where)+": "+cudaGetErrorString(e));}
 37: template<class T> T* allocate(std::size_t n){T* p=nullptr;check(cudaMalloc(reinterpret_cast<void**>(&p),n*sizeof(T)),"cudaMalloc");return p;}
 38: template<class T> void ensure_capacity(T*& pointer,std::size_t& capacity,std::size_t needed){
 39:   if(capacity>=needed)return;
 40:   if(pointer)check(cudaFree(pointer),"free undersized persistent buffer");
 41:   pointer=allocate<T>(needed);capacity=needed;
 42: }
 43: std::size_t cells(const GridSnapshot& m){return static_cast<std::size_t>(m.nx)*m.ny*m.nz;}
 44: 
 45: struct DeviceBest;
 46: struct DeviceFailureDiagnostics;
 47: struct PersistentWorkspace {
 48:   std::mutex mutex;
 49:   DevicePoint *payload{nullptr};DeviceEllipse *ellipses{nullptr};DeviceBest *best{nullptr};
 50:   DeviceFailureDiagnostics *diagnostics{nullptr};
 51:   std::uint32_t *first_failure{nullptr};
 52:   std::uint8_t *observed{nullptr},*esdf{nullptr},*self_mask{nullptr},*valid{nullptr},*speed_limited{nullptr};
 53:   std::uint8_t *support_valid{nullptr},*stair{nullptr};
 54:   float *noise{nullptr},*costs{nullptr},*clearance{nullptr},*nominal{nullptr},*unknown_fraction{nullptr};
 55:   float *support_z{nullptr},*support_roll{nullptr},*support_pitch{nullptr};
 56:   std::size_t payload_capacity{0},ellipse_capacity{0},sample_capacity{0};
 57:   std::size_t cell_capacity{0},xy_capacity{0},noise_capacity{0};
 58:   cudaEvent_t events[32]{};bool events_ready{false};
 59:   ~PersistentWorkspace(){
 60:     if(events_ready)for(auto event:events)cudaEventDestroy(event);
 61:     cudaFree(payload);cudaFree(ellipses);cudaFree(best);cudaFree(diagnostics);cudaFree(first_failure);
 62:     cudaFree(observed);cudaFree(esdf);cudaFree(self_mask);cudaFree(valid);cudaFree(speed_limited);cudaFree(unknown_fraction);
 63:     cudaFree(support_valid);cudaFree(stair);cudaFree(noise);cudaFree(costs);cudaFree(clearance);
 64:     cudaFree(nominal);cudaFree(support_z);cudaFree(support_roll);cudaFree(support_pitch);
 65:   }
 66:   void ensure_events(){if(events_ready)return;for(auto& event:events)
 67:     check(cudaEventCreate(&event),"create persistent MPPI event");events_ready=true;}
 68: };
 69: PersistentWorkspace& workspace(){static PersistentWorkspace instance;return instance;}
 70: 
 71: __device__ std::uint32_t mix(std::uint32_t x){x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;x^=x>>16;return x;}
 72: __device__ float uniform01(std::uint32_t x){return (mix(x)+1.f)/4294967297.f;}
 73: __device__ float normal_sample(std::uint32_t seed){
 74:   const float a=fmaxf(uniform01(seed),1.e-7f),b=uniform01(seed^0x9e3779b9u);
 75:   return sqrtf(-2.f*logf(a))*cosf(6.28318530718f*b);
 76: }
 77: __device__ float wrap_angle(float a){while(a>3.14159265f)a-=6.2831853f;while(a< -3.14159265f)a+=6.2831853f;return a;}
 78: __device__ float clampf(float v,float lo,float hi){return fminf(hi,fmaxf(lo,v));}
 79: __host__ __device__ inline void world_gradient_to_body_rp(
 80:     float gx,float gy,float yaw,float& roll,float& pitch){
 81:   const float cy=::cosf(yaw),sy=::sinf(yaw);
 82:   const float g_body_x=cy*gx+sy*gy;
 83:   const float g_body_y=-sy*gx+cy*gy;
 84:   pitch=-::atanf(g_body_x);
 85:   roll=::atanf(g_body_y);
 86: }
 87: __device__ float spline_value(const float* sample_knots,int rollout,
 88:     int step,int dim,int horizon){
 89:   const float u=(static_cast<float>(step)*(kSplineKnots-1))/(horizon-1);
 90:   const int i=min(kSplineKnots-2,static_cast<int>(u));const float t=u-i,t2=t*t,t3=t2*t;
 91:   const int i0=max(0,i-1),i1=i,i2=i+1,i3=min(kSplineKnots-1,i+2);
 92:   const auto value=[&](int k){return sample_knots[rollout*kNoiseSize+k*kControlDim+dim];};
 93:   const float p0=value(i0),p1=value(i1),p2=value(i2),p3=value(i3);
 94:   return .5f*((2.f*p1)+(-p0+p2)*t+(2.f*p0-5.f*p1+4.f*p2-p3)*t2+
 95:     (-p0+3.f*p1-3.f*p2+p3)*t3);
 96: }
 97: 
 98: __device__ float lookup_clearance(const DeviceMap& map,float x,float y,float z,float radius,bool& known){
 99:   const int ix=static_cast<int>(floorf((x-map.ox)/map.resolution));
100:   const int iy=static_cast<int>(floorf((y-map.oy)/map.resolution));
101:   const int iz=static_cast<int>(floorf((z-map.oz)/map.resolution));
102:   if(ix<0||iy<0||iz<0||ix>=map.nx||iy>=map.ny||iz>=map.nz){known=false;return -1.f;}
103:   const std::size_t id=(static_cast<std::size_t>(iz)*map.ny+iy)*map.nx+ix;
104:   // Self occupancy is not made free or observed. It is only a local semantic
105:   // exception for the exact modeled robot volume. Other in-window unknown
106:   // cells receive a separate risk cost; occupied-distance checks still apply.
107:   known=map.observed[id]!=0||(map.self_mask&&map.self_mask[id]!=0);
108:   return static_cast<float>(map.esdf[id])*.01f-radius;
109: }
110: __device__ bool query_support(const DeviceMap& map,float x,float y,float yaw,
111:     float& z,float& roll,float& pitch,float& normal_slope,bool& stair){
112:   if(!map.support_valid){normal_slope=0.f;return true;}
113:   const int ix=static_cast<int>(floorf((x-map.ox)/map.resolution));
114:   const int iy=static_cast<int>(floorf((y-map.oy)/map.resolution));
115:   if(ix<0||iy<0||ix>=map.nx||iy>=map.ny)return false;
116:   const auto id=static_cast<std::size_t>(iy)*map.nx+ix;
117:   if(!map.support_valid[id])return false;
118:   z=map.support_z[id];
119:   const float world_roll=map.support_roll[id],world_pitch=map.support_pitch[id];
120:   stair=map.stair[id]!=0;
121:   if(!isfinite(z)||!isfinite(world_roll)||!isfinite(world_pitch))return false;
122:   const float gx=-tanf(clampf(world_pitch,-1.5f,1.5f));
123:   const float gy=tanf(clampf(world_roll,-1.5f,1.5f));
124:   world_gradient_to_body_rp(gx,gy,yaw,roll,pitch);
125:   normal_slope=atanf(hypotf(gx,gy));
126:   return isfinite(roll)&&isfinite(pitch)&&isfinite(normal_slope);
127: }
128: DeviceTransform to_device_transform(const Transform3d& source){
129:   DeviceTransform out{};
130:   for(int r=0;r<3;++r){for(int c=0;c<3;++c)out.r[r*3+c]=static_cast<float>(source.v[r*4+c]);
131:     out.t[r]=static_cast<float>(source.v[r*4+3]);}
132:   return out;
133: }
134: __device__ DeviceTransform multiply_device(const DeviceTransform& a,const DeviceTransform& b){
135:   DeviceTransform c{};
136:   for(int r=0;r<3;++r)for(int k=0;k<3;++k)for(int col=0;col<3;++col)
137:     c.r[r*3+col]+=a.r[r*3+k]*b.r[k*3+col];
138:   for(int r=0;r<3;++r)c.t[r]=a.t[r]+a.r[r*3]*b.t[0]+a.r[r*3+1]*b.t[1]+a.r[r*3+2]*b.t[2];
139:   return c;
140: }
141: __device__ DeviceTransform base_transform(const DeviceState& state,float base_height){
142:   float sr,cr,sp,cp,sy,cy;sincosf(state.roll,&sr,&cr);sincosf(state.pitch,&sp,&cp);sincosf(state.yaw,&sy,&cy);
143:   DeviceTransform t{};
144:   t.r[0]=cy*cp;t.r[1]=cy*sp*sr-sy*cr;t.r[2]=cy*sp*cr+sy*sr;
145:   t.r[3]=sy*cp;t.r[4]=sy*sp*sr+cy*cr;t.r[5]=sy*sp*cr-cy*sr;
146:   t.r[6]=-sp;t.r[7]=cp*sr;t.r[8]=cp*cr;
147:   t.t[0]=state.x;t.t[1]=state.y;t.t[2]=state.z+base_height;
148:   return t;
149: }
150: __device__ void piper_fk_float(const DeviceState& state,const DeviceKinematics& model,
151:     DeviceTransform links[7]){
152:   links[0]={};links[0].r[0]=links[0].r[4]=links[0].r[8]=1.f;
153:   links[0].t[0]=.1934f;links[0].t[2]=.1038339833f;
154:   for(int i=0;i<6;++i){
155:     DeviceTransform t=multiply_device(links[i],model.origins[i]);
156:     float s,c;sincosf(state.q[i],&s,&c);
157:     DeviceTransform rz{};rz.r[0]=c;rz.r[1]=-s;rz.r[3]=s;rz.r[4]=c;rz.r[8]=1.f;
158:     links[i+1]=multiply_device(t,rz);
159:   }
160: }
161: __device__ void transform_point(const DeviceTransform& t,float x,float y,float z,
162:     float& ox,float& oy,float& oz){
163:   ox=t.r[0]*x+t.r[1]*y+t.r[2]*z+t.t[0];
164:   oy=t.r[3]*x+t.r[4]*y+t.r[5]*z+t.t[1];
165:   oz=t.r[6]*x+t.r[7]*y+t.r[8]*z+t.t[2];
166: }
167: __device__ void write_state_geometry(const DeviceState& state,const DeviceWeights& weights,
168:     const DeviceKinematics& model,const DeviceTransform& payload_mount,
169:     const DevicePoint* payload,int payload_count,float* geometry){
170:   const auto base_tf=base_transform(state,weights.base_height);
171:   int index=0;float bx,by,bz;
172:   for(int base_sample=0;base_sample<3;++base_sample){
173:     const float along=(base_sample-1)*.22f;transform_point(base_tf,along,0.f,0.f,bx,by,bz);
174:     geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=.26f;++index;}
175:   DeviceTransform links[7];piper_fk_float(state,model,links);
176:   const float link_radius[7]={.095f,.060f,.060f,.055f,.050f,.045f,.040f};
177:   DeviceTransform tool_world{};
178:   for(int i=0;i<7;++i){const auto world=multiply_device(base_tf,links[i]);
179:     if(i==6)tool_world=world;
180:     transform_point(world,0.f,0.f,0.f,bx,by,bz);
181:     geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=link_radius[i];++index;}
182:   const auto payload_tf=multiply_device(tool_world,payload_mount);
183:   for(int i=0;i<payload_count;++i){transform_point(payload_tf,payload[i].x,payload[i].y,payload[i].z,bx,by,bz);
184:     geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=payload[i].r;++index;}
185: }
186: __device__ float check_sphere(const DeviceMap& map,float x,float y,float z,float radius,
187:     const DeviceEllipse* ellipses,int ellipse_count,int step,float time,float required_clearance,
188:     bool allow_escape_start,bool& unknown,bool& safe,std::uint8_t& failure){
189:   bool known=false;float clearance=lookup_clearance(map,x,y,z,radius,known);
190:   unknown=!known;
191:   // Leaving the supplied world snapshot is not an in-window unknown risk.
192:   // No ESDF evidence exists there, so the candidate cannot be evaluated.
193:   const float static_hard_min=(allow_escape_start&&step<=3)?-.02f:required_clearance;
194:   if(x<map.ox||y<map.oy||z<map.oz||x>=map.ox+map.nx*map.resolution||
195:       y>=map.oy+map.ny*map.resolution||z>=map.oz+map.nz*map.resolution){safe=false;failure=4;}
196:   else if(clearance<static_hard_min){safe=false;failure=3;}
197:   for(int i=0;i<ellipse_count;++i){const auto& e=ellipses[i];
198:     const float extra_t=fmaxf(0.f,time-e.valid_for);
199:     const float rx=fmaxf(e.rx+fabsf(e.vx)*extra_t,1.e-3f);
200:     const float ry=fmaxf(e.ry+fabsf(e.vy)*extra_t,1.e-3f);
201:     const float rz=fmaxf(e.hz,1.e-3f);
202:     const float dx=(x-(e.x+e.vx*time))/rx;
203:     const float dy=(y-(e.y+e.vy*time))/ry;
204:     const float dz=(z-e.z)/rz;
205:     const float norm=sqrtf(dx*dx+dy*dy+dz*dz);
206:     // A conservative distance bound, exact for a spherical obstacle. The
207:     // prior inflated-ellipse overlap test both omitted the 3 cm margin and
208:     // reported only static-map clearance in Candidate.predicted_clearance.
209:     const float axis=norm>=1.f?fminf(rx,fminf(ry,rz)):fmaxf(rx,fmaxf(ry,rz));
210:     const float dynamic_clearance=axis*(norm-1.f)-radius;
211:     clearance=fminf(clearance,dynamic_clearance);
212:     // At step 0..1, if the tracker's conservative inflation halo barely clips
213:     // the immutable current pose (while static ESDF is clear and no deep
214:     // penetration exists), allow step >= 2 escape trajectories to pull clear
215:     // rather than killing all 1024 rollouts and freezing in front of the box.
216:     const float dyn_hard_min=(step<=1)?-.05f:required_clearance;
217:     if(dynamic_clearance<dyn_hard_min){safe=false;if(!failure)failure=3;}
218:   }
219:   return clearance;
220: }
221: 
222: __device__ float prior_arm_rate(float target_q,float start_q,float horizon_s,float vel_limit){
223:   const float cap=fminf(.70f,vel_limit);
224:   return clampf((target_q-start_q)/horizon_s,-cap,cap);
225: }
226: 
227: __global__ void generate_samples_kernel(const float* nominal,float* sample_knots,int samples,
228:     const DeviceState start,const DeviceGoal goal,const DeviceWeights weights,
229:     const DeviceLimits limits,int horizon,std::uint32_t seed){
230:   const int count=samples*kNoiseSize;
231:   const int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=count)return;
232:   const int sample=i/kNoiseSize,c=i%kNoiseSize,d=c%kControlDim;
233:   float lo,hi;
234:   if(d==0){lo=-weights.max_reverse_vx;hi=weights.max_vx;}
235:   else if(d==1){lo=-weights.max_vy;hi=weights.max_vy;}
236:   else if(d==2){lo=-weights.max_wz;hi=weights.max_wz;}
237:   else {lo=-limits.velocity[d-3];hi=limits.velocity[d-3];}
238:   bool has_noise=false;
239:   for(int j=0;j<kControlDim;++j)if(weights.noise[j]>0.f)has_noise=true;
240:   if(sample==0){sample_knots[i]=clampf(nominal[c],lo,hi);return;}
241:   const float z=normal_sample(seed^(sample*0x9e3779b9u)^(c*0x85ebca6bu));
242:   if(!weights.enable_mixed_priors||!has_noise||samples<16){
243:     sample_knots[i]=clampf(nominal[c]+z*weights.noise[d],lo,hi);return;
244:   }
245:   const int n_nominal=(samples*7)/10;
246:   if(sample<n_nominal){
247:     sample_knots[i]=clampf(nominal[c]+z*weights.noise[d],lo,hi);return;
248:   }
249:   const int rem=samples-n_nominal;
250:   const int n_pool_a=rem/3,n_pool_b=rem/3;
251:   const int pool_b_start=n_nominal+n_pool_a;
252:   const int pool_c_start=pool_b_start+n_pool_b;
253:   const float horizon_s=fmaxf(.1f,horizon*weights.dt);
254:   float base_u=0.f,noise_scale=1.f;
255:   if(sample<pool_b_start){
256:     // Pool A (10%): A* cruise + centered longitudinal tuck / side-swing arm priors.
257:     const int local=sample-n_nominal,variant=local%7;
258:     const bool clean=local<7;
259:     if(d==0)base_u=weights.cold_vx;
260:     else if(d==1)base_u=(variant==4)?.06f:(variant==5?-.06f:0.f);
261:     else if(d==2)base_u=weights.cold_wz;
262:     else {
263:       const int j=d-3;float target_q=goal.q[j];
264:       if(variant==0||variant==4){if(j==0)target_q=1.50f;else if(j==1)target_q=.70f;else if(j==2)target_q=-1.40f;}
265:       else if(variant==1||variant==5){if(j==0)target_q=-1.50f;else if(j==1)target_q=.70f;else if(j==2)target_q=-1.40f;}
266:       else if(variant==2){if(j==0)target_q=1.50f;}
267:       else if(variant==3){if(j==0)target_q=-1.50f;}
268:       base_u=prior_arm_rate(target_q,start.q[j],horizon_s,limits.velocity[j]);
269:     }
270:     noise_scale=clean?0.f:(d<3?.5f:1.f);
271:   }else if(sample<pool_c_start){
272:     // Pool B (10%): emergency stop (vx=vy=wz=0) + retract / arm-swing avoidance.
273:     const int local=sample-pool_b_start,variant=local%6;
274:     const bool clean=local<6;
275:     if(d<3){base_u=0.f;noise_scale=0.f;}
276:     else {
277:       const int j=d-3;float target_q=start.q[j];
278:       if(variant==1){if(j==1)target_q=.50f;else if(j==2)target_q=-1.80f;}
279:       else if(variant==2){if(j==0)target_q=1.50f;else if(j==1)target_q=.70f;else if(j==2)target_q=-1.40f;}
280:       else if(variant==3){if(j==0)target_q=-1.50f;else if(j==1)target_q=.70f;else if(j==2)target_q=-1.40f;}
281:       else if(variant==4){if(j==0)target_q=2.00f;else if(j==1)target_q=.80f;else if(j==2)target_q=-1.40f;}
282:       else if(variant==5){if(j==0)target_q=-2.00f;else if(j==1)target_q=.80f;else if(j==2)target_q=-1.40f;}
283:       base_u=prior_arm_rate(target_q,start.q[j],horizon_s,limits.velocity[j]);
284:       noise_scale=clean?0.f:1.5f;
285:     }
286:   }else{
287:     // Pool C (10%): slow/emergency reverse + retract / lateral / arm escape for oncoming obstacles.
288:     const int local=sample-pool_c_start,variant=local%6;
289:     const bool clean=local<6;
290:     if(d==0){
291:       const float rev=weights.max_reverse_vx;
292:       base_u=(variant<4)?-fminf(rev,fmaxf(.14f,.90f*rev)):-fminf(rev,fmaxf(.12f,.80f*rev));
293:     }
294:     else if(d==1)base_u=(variant==4)?.08f:(variant==5?-.08f:0.f);
295:     else if(d==2)base_u=0.f;
296:     else {
297:       const int j=d-3;float target_q=start.q[j];
298:       if(variant==0||variant==4||variant==5){if(j==1)target_q=.50f;else if(j==2)target_q=-1.80f;}
299:       else if(variant==2){if(j==0)target_q=1.50f;else if(j==1)target_q=.70f;else if(j==2)target_q=-1.40f;}
300:       else if(variant==3){if(j==0)target_q=-1.50f;else if(j==1)target_q=.70f;else if(j==2)target_q=-1.40f;}
301:       base_u=prior_arm_rate(target_q,start.q[j],horizon_s,limits.velocity[j]);
302:     }
303:     noise_scale=clean?0.f:(d<3?.5f:1.2f);
304:   }
305:   sample_knots[i]=clampf(base_u+z*weights.noise[d]*noise_scale,lo,hi);
306: }
307: 
308: struct DeviceBest {
309:   float cost,clearance,unknown_fraction;
310:   std::uint32_t valid,speed_limited;
311:   float controls[kHorizonSteps*kControlDim];
312: };
313: struct DeviceFailureDiagnostics {
314:   std::uint32_t unknown, no_support, below_clearance, other, self_collision;
315:   std::uint32_t best_sample, best_code;
316:   std::uint32_t nominal_valid,nominal_first_code;
317:   float best_cost;
318: };
319: 
320: // One block owns one candidate. Thread 0 integrates the complete 9D rollout
321: // and writes all per-step FK geometry to shared memory. Threads then check
322: // space-time samples independently and reduce once, avoiding per-step barriers.
323: // Single kernel launch per iteration: only blocks whose unknown_fraction exceeds
324: // the threshold AND whose planar speed exceeded unknown_max_speed perform an
325: // in-kernel speed-limited re-integration and full re-check.
326: __global__ void rollout_kernel(const float* sample_knots,const DeviceMap map,
327:   const DevicePoint* payload,int payload_count,const DeviceEllipse* ellipses,int ellipse_count,
328:   const DeviceState start,const DeviceGoal goal,const DeviceTransform payload_mount,
329:   const DeviceKinematics model,const DeviceLimits limits,
330:   const DeviceWeights weights,int samples,int horizon,float* costs,float* minimum_clearance,
331:   std::uint8_t* valid,std::uint32_t* first_failure,float* unknown_fraction,
332:   std::uint8_t* speed_limited){
333:   const int sample=blockIdx.x;if(sample>=samples)return;
334:   constexpr int kWarps=128/32;
335:   const int geometry_count=10+payload_count;
336:   const int total_items=(horizon+1)*geometry_count;
337:   extern __shared__ float sphere_data[];
338:   __shared__ DeviceState state;
339:   __shared__ float path_total,warp_min[kWarps],warp_penalty[kWarps],warp_soft[kWarps];
340:   __shared__ int path_bad,warp_bad[kWarps],warp_unknown[kWarps],exceeded_speed,need_recheck;
341:   for(int pass=0;pass<2;++pass){
342:     const bool limit_unknown_speed=(pass==1);
343:     if(pass==1&&!need_recheck)break;
344:     if(threadIdx.x==0){
345:       state=start;path_total=0.f;path_bad=0;exceeded_speed=0;need_recheck=0;
346:       first_failure[sample]=0xffffffffu;
347:       speed_limited[sample]=limit_unknown_speed?1:0;
348:       // State zero is the measured start. It is checked even if the first
349:       // control would move out of an initially occupied voxel.
350:       write_state_geometry(state,weights,model,payload_mount,payload,payload_count,sphere_data);
351:       float previous[9]={0.f};
352:       for(int step=0;step<horizon;++step){
353:         const float previous_x=state.x,previous_y=state.y,previous_z=state.z;
354:         float u[9];for(int d=0;d<9;++d)u[d]=spline_value(sample_knots,sample,step,d,horizon);
355:         u[0]=clampf(u[0],-weights.max_reverse_vx,weights.max_vx);u[1]=clampf(u[1],-weights.max_vy,weights.max_vy);
356:         u[2]=clampf(u[2],-weights.max_wz,weights.max_wz);
357:         const float speed=hypotf(u[0],u[1]);
358:         if(speed>weights.unknown_max_speed){
359:           exceeded_speed=1;
360:           if(limit_unknown_speed){const float scale=weights.unknown_max_speed/speed;u[0]*=scale;u[1]*=scale;}
361:         }
362:         for(int j=0;j<6;++j){u[3+j]=clampf(u[3+j],-limits.velocity[j],limits.velocity[j]);
363:           const float next=state.q[j]+u[3+j]*weights.dt;
364:           if(next<limits.lower[j]||next>limits.upper[j]){path_total+=100.f+25.f*fabsf(next-clampf(next,limits.lower[j],limits.upper[j]));path_bad=1;
365:             atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+4));}
366:           state.q[j]=clampf(next,limits.lower[j],limits.upper[j]);}
367:         const float c=cosf(state.yaw),s=sinf(state.yaw);
368:         state.x+=(c*u[0]-s*u[1])*weights.dt;state.y+=(s*u[0]+c*u[1])*weights.dt;
369:         state.yaw=wrap_angle(state.yaw+u[2]*weights.dt);
370:         float support_z=state.z,support_roll=state.roll,support_pitch=state.pitch,normal_slope=0.f;bool stair=false;
371:         if(!query_support(map,state.x,state.y,state.yaw,support_z,support_roll,support_pitch,normal_slope,stair)){
372:           path_total+=500.f;path_bad=1;
373:           atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+2));
374:         }else if(map.support_valid){
375:           const int previous_ix=static_cast<int>(floorf((previous_x-map.ox)/map.resolution));
376:           const int previous_iy=static_cast<int>(floorf((previous_y-map.oy)/map.resolution));
377:           const int current_ix=static_cast<int>(floorf((state.x-map.ox)/map.resolution));
378:           const int current_iy=static_cast<int>(floorf((state.y-map.oy)/map.resolution));
379:           const float cell_run=hypotf(static_cast<float>(current_ix-previous_ix),
380:               static_cast<float>(current_iy-previous_iy))*map.resolution;
381:           float previous_support_z=previous_z;
382:           if(previous_ix>=0&&previous_iy>=0&&previous_ix<map.nx&&previous_iy<map.ny){
383:             const auto previous_id=static_cast<std::size_t>(previous_iy)*map.nx+previous_ix;
384:             if(map.support_valid[previous_id])previous_support_z=map.support_z[previous_id];
385:           }
386:           const float terrain_rise=fabsf(support_z-previous_support_z);
387:           const float edge_slope=cell_run>1.e-6f?atan2f(terrain_rise,cell_run):0.f;
388:           if(fabsf(support_z-previous_z)>.18f||terrain_rise>.18f||
389:               edge_slope>.45f||normal_slope>.45f){path_total+=250.f;path_bad=1;
390:             atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+2));}
391:           state.z=support_z;state.roll=support_roll;state.pitch=support_pitch;
392:         }
393:         for(int d=0;d<9;++d){path_total+=weights.smoothness*(u[d]-previous[d])*(u[d]-previous[d]);previous[d]=u[d];}
394: 
395:         float* step_geometry=sphere_data+static_cast<std::size_t>(step+1)*geometry_count*4;
396:         write_state_geometry(state,weights,model,payload_mount,payload,payload_count,step_geometry);
397:         const float remaining=hypotf(goal.x-state.x,goal.y-state.y);
398:         path_total+=weights.goal_pos*remaining*remaining*weights.dt;
399:         path_total+=weights.w_vx*u[0]*u[0]+weights.w_vy*u[1]*u[1]+weights.w_wz*u[2]*u[2];
400:       }
401:     }
402:     __syncthreads();
403:     float local_min=10.f,local_penalty=0.f,local_soft=0.f;int local_bad=0,local_unknown=0;
404:     for(int flat=threadIdx.x;flat<total_items;flat+=blockDim.x){
405:       const int step=flat/geometry_count;
406:       const int i=flat-step*geometry_count;
407:       const float* step_geometry=sphere_data+static_cast<std::size_t>(step)*geometry_count*4;
408:       bool sphere_safe=true,unknown=false;std::uint8_t failure=0;const auto* p=step_geometry+i*4;
409:       const float clearance=check_sphere(map,p[0],p[1],p[2],p[3],ellipses,ellipse_count,
410:           step,step*weights.dt,weights.min_clearance,weights.prefer_reverse!=0,unknown,sphere_safe,failure);
411:       if(unknown)++local_unknown;
412:       local_min=fminf(local_min,clearance);
413:       if(clearance<weights.min_clearance){
414:         local_penalty+=80.f+300.f*(weights.min_clearance-clearance);
415:       }else if(clearance<weights.soft_clearance_m){
416:         const float margin=weights.soft_clearance_m-clearance;
417:         local_soft+=margin*margin;
418:       }
419:       // Basic payload-to-base/proximal-link self-collision check (excludes distal link5/link6).
420:       // Squared-distance gate is algebraically identical and avoids ~20M sqrtf calls per solve.
421:       if(i>=10&&weights.min_self_clearance>0.f){
422:         for(int j=0;j<8;++j){
423:           const auto* b=step_geometry+j*4;
424:           const float sdx=p[0]-b[0],sdy=p[1]-b[1],sdz=p[2]-b[2];
425:           const float rad_sum=p[3]+b[3];
426:           const float thresh=rad_sum+weights.min_self_clearance;
427:           const float d2=sdx*sdx+sdy*sdy+sdz*sdz;
428:           if(d2<thresh*thresh){
429:             const float self_dist=sqrtf(d2)-rad_sum;
430:             sphere_safe=false;
431:             local_penalty+=120.f+300.f*(weights.min_self_clearance-self_dist);
432:             if(!failure)failure=5;
433:           }
434:         }
435:       }
436:       if(!sphere_safe)++local_bad;
437:       if(failure)atomicMin(first_failure+sample,
438:           static_cast<std::uint32_t>((step*(geometry_count+1)+(i+1))*16+failure));
439:     }
440:     const int lane=threadIdx.x&31,warp=threadIdx.x>>5;
441:     for(int offset=16;offset>0;offset>>=1){
442:       local_min=fminf(local_min,__shfl_down_sync(0xffffffff,local_min,offset));
443:       local_penalty+=__shfl_down_sync(0xffffffff,local_penalty,offset);
444:       local_soft+=__shfl_down_sync(0xffffffff,local_soft,offset);
445:       local_bad+=__shfl_down_sync(0xffffffff,local_bad,offset);
446:       local_unknown+=__shfl_down_sync(0xffffffff,local_unknown,offset);
447:     }
448:     if(lane==0){warp_min[warp]=local_min;warp_penalty[warp]=local_penalty;warp_soft[warp]=local_soft;warp_bad[warp]=local_bad;warp_unknown[warp]=local_unknown;}
449:     __syncthreads();
450:     if(warp==0){
451:       float m=lane<kWarps?warp_min[lane]:10.f;
452:       float p=lane<kWarps?warp_penalty[lane]:0.f;
453:       float soft=lane<kWarps?warp_soft[lane]:0.f;
454:       int b=lane<kWarps?warp_bad[lane]:0;
455:       int unknown=lane<kWarps?warp_unknown[lane]:0;
456:       for(int offset=16;offset>0;offset>>=1){
457:         m=fminf(m,__shfl_down_sync(0xffffffff,m,offset));
458:         p+=__shfl_down_sync(0xffffffff,p,offset);soft+=__shfl_down_sync(0xffffffff,soft,offset);
459:         b+=__shfl_down_sync(0xffffffff,b,offset);
460:         unknown+=__shfl_down_sync(0xffffffff,unknown,offset);
461:       }
462:       if(lane==0){
463:         const float total_checks=static_cast<float>(total_items);
464:         const float uf=static_cast<float>(unknown)/total_checks;
465:         if(pass==0&&uf>=weights.unknown_fraction_limit){
466:           speed_limited[sample]=1;
467:           if(exceeded_speed)need_recheck=1;
468:         }
469:         if(!need_recheck){
470:           const float dx=goal.x-state.x,dy=goal.y-state.y,dyaw=wrap_angle(goal.yaw-state.yaw);
471:           const float dz=goal.z-state.z;float total=path_total+p;
472:           const float worst_margin=fmaxf(0.f,weights.soft_clearance_m-fmaxf(m,weights.min_clearance));
473:           total+=weights.w_soft_clearance*(soft/total_checks+.5f*worst_margin*worst_margin);
474:           unknown_fraction[sample]=uf;
475:           total+=weights.w_unknown*uf;
476:           total+=weights.goal_pos*(dx*dx+dy*dy+dz*dz)+weights.goal_yaw*dyaw*dyaw;
477:           for(int j=0;j<6;++j){const float dq=goal.q[j]-state.q[j];total+=weights.arm_goal*dq*dq;}
478:           costs[sample]=total;minimum_clearance[sample]=m;
479:           valid[sample]=(path_bad||b)?0:1;
480:         }
481:       }
482:     }
483:     __syncthreads();
484:   }
485: }
486: 
487: __global__ void record_initial_nominal_diagnostics(const std::uint8_t* valid,
488:     const std::uint32_t* first_failure,DeviceFailureDiagnostics* diagnostics){
489:   if(blockIdx.x||threadIdx.x)return;
490:   diagnostics->nominal_valid=valid[0];
491:   diagnostics->nominal_first_code=first_failure[0];
492: }
493: 
494: __global__ void reduce_failure_diagnostics(const float* costs,const std::uint8_t* valid,
495:     const std::uint32_t* first_failure,int samples,DeviceFailureDiagnostics* diagnostics){
496:   if(blockIdx.x||threadIdx.x)return;
497:   DeviceFailureDiagnostics out{};out.best_code=0xffffffffu;out.best_cost=INFINITY;
498:   out.nominal_valid=diagnostics->nominal_valid;
499:   out.nominal_first_code=diagnostics->nominal_first_code;
500:   for(int i=0;i<samples;++i){
501:     if(valid[i])continue;
502:     const auto code=first_failure[i];const auto reason=code&0x0fu;
503:     if(reason==1)++out.unknown;else if(reason==2)++out.no_support;
504:     else if(reason==3)++out.below_clearance;else if(reason==5)++out.self_collision;else ++out.other;
505:     if(code!=0xffffffffu&&costs[i]<out.best_cost){
506:       out.best_cost=costs[i];out.best_sample=i;out.best_code=code;
507:     }
508:   }
509:   *diagnostics=out;
510: }
511: 
512: __global__ void initialize_best_kernel(DeviceBest* best){
513:   if(blockIdx.x||threadIdx.x)return;
514:   best->cost=INFINITY;best->clearance=0.f;best->valid=0;
515:   best->unknown_fraction=0.f;best->speed_limited=0;
516:   for(int i=0;i<kHorizonSteps*kControlDim;++i)best->controls[i]=0.f;
517: }
518: 
519: __global__ void record_best_kernel(const float* sample_knots,
520:     const float* costs,const float* clearance,const std::uint8_t* valid,
521:     const float* unknown_fraction,const std::uint8_t* speed_limited,
522:     int samples,int horizon,const DeviceWeights weights,const DeviceLimits limits,
523:     DeviceBest* best){
524:   if(blockIdx.x||threadIdx.x)return;
525:   int index=-1;float cost=INFINITY;
526:   for(int i=0;i<samples;++i)if(valid[i]&&costs[i]<cost){cost=costs[i];index=i;}
527:   if(index<0||cost>=best->cost)return;
528:   best->cost=cost;best->clearance=clearance[index];best->valid=1;
529:   best->unknown_fraction=unknown_fraction[index];best->speed_limited=speed_limited[index];
530:   for(int t=0;t<horizon;++t)for(int d=0;d<9;++d){
531:     float command=spline_value(sample_knots,index,t,d,horizon);
532:     if(d==0)command=clampf(command,-weights.max_reverse_vx,weights.max_vx);
533:     else if(d==1)command=clampf(command,-weights.max_vy,weights.max_vy);
534:     else if(d==2)command=clampf(command,-weights.max_wz,weights.max_wz);
535:     else command=clampf(command,-limits.velocity[d-3],limits.velocity[d-3]);
536:     best->controls[t*9+d]=command;
537:   }
538:   if(best->speed_limited)for(int t=0;t<horizon;++t){
539:     const float speed=hypotf(best->controls[t*9],best->controls[t*9+1]);
540:     if(speed>weights.unknown_max_speed){const float scale=weights.unknown_max_speed/speed;
541:       best->controls[t*9]*=scale;best->controls[t*9+1]*=scale;}
542:   }
543: }
544: 
545: __global__ void update_nominal_kernel(float* nominal,const float* sample_knots,const float* costs,
546:     const std::uint8_t* valid,int samples,const DeviceWeights weights,const DeviceLimits limits){
547:   const int coefficient=blockIdx.x;if(coefficient>=kNoiseSize)return;
548:   constexpr int kWarps=128/32;const int lane=threadIdx.x&31,warp=threadIdx.x>>5;
549:   __shared__ float warp_min[kWarps],minimum,warp_weight[kWarps],warp_delta[kWarps];
550:   float local_min=INFINITY;
551:   for(int i=threadIdx.x;i<samples;i+=blockDim.x)if(valid[i])local_min=fminf(local_min,costs[i]);
552:   for(int offset=16;offset>0;offset>>=1)local_min=fminf(local_min,__shfl_down_sync(0xffffffff,local_min,offset));
553:   if(lane==0)warp_min[warp]=local_min;
554:   __syncthreads();
555:   if(warp==0){float value=lane<kWarps?warp_min[lane]:INFINITY;
556:     for(int offset=16;offset>0;offset>>=1)value=fminf(value,__shfl_down_sync(0xffffffff,value,offset));
557:     if(lane==0)minimum=value;}
558:   __syncthreads();
559:   if(!isfinite(minimum))return;
560:   float sum_weight=0.f,sum_delta=0.f;
561:   const float current_nom=nominal[coefficient];
562:   for(int i=threadIdx.x;i<samples;i+=blockDim.x)if(valid[i]){
563:     const float weight=expf(-fminf(80.f,(costs[i]-minimum)/weights.temp));
564:     sum_weight+=weight;sum_delta+=weight*(sample_knots[i*kNoiseSize+coefficient]-current_nom);
565:   }
566:   for(int offset=16;offset>0;offset>>=1){
567:     sum_weight+=__shfl_down_sync(0xffffffff,sum_weight,offset);
568:     sum_delta+=__shfl_down_sync(0xffffffff,sum_delta,offset);
569:   }
570:   if(lane==0){warp_weight[warp]=sum_weight;warp_delta[warp]=sum_delta;}
571:   __syncthreads();
572:   if(warp==0){float w=lane<kWarps?warp_weight[lane]:0.f;
573:     float d=lane<kWarps?warp_delta[lane]:0.f;
574:     for(int offset=16;offset>0;offset>>=1){w+=__shfl_down_sync(0xffffffff,w,offset);d+=__shfl_down_sync(0xffffffff,d,offset);}
575:     if(lane==0&&w>1.e-12f){
576:       float lo,hi;
577:       if(coefficient%9==0){lo=-weights.max_reverse_vx;hi=weights.max_vx;}
578:       else if(coefficient%9==1){lo=-weights.max_vy;hi=weights.max_vy;}
579:       else if(coefficient%9==2){lo=-weights.max_wz;hi=weights.max_wz;}
580:       else {lo=-limits.velocity[coefficient%9-3];hi=limits.velocity[coefficient%9-3];}
581:       nominal[coefficient]=clampf(current_nom+.65f*d/w,lo,hi);
582:     }}
583: }
584: 
585: void integrate_host(go_planner_common::WholeBodyState& s,const std::array<float,9>& u,float dt){
586:   const double c=std::cos(s.yaw),sn=std::sin(s.yaw);
587:   s.x+=(c*u[0]-sn*u[1])*dt;s.y+=(sn*u[0]+c*u[1])*dt;
588:   s.yaw=std::remainder(s.yaw+u[2]*dt,2.*M_PI);
589:   for(int j=0;j<6;++j)s.arm[j]+=u[3+j]*dt;
590: }
591: bool host_support(const GridSnapshot& map,go_planner_common::WholeBodyState& state){
592:   if(map.support_valid.empty())return true;
593:   const int ix=static_cast<int>(std::floor((state.x-map.origin_x)/map.resolution));
594:   const int iy=static_cast<int>(std::floor((state.y-map.origin_y)/map.resolution));
595:   if(ix<0||iy<0||ix>=map.nx||iy>=map.ny)return false;
596:   const auto id=static_cast<std::size_t>(iy)*map.nx+ix;if(!map.support_valid[id])return false;
597:   state.support_z=map.support_z[id];
598:   const float world_roll=map.support_roll[id],world_pitch=map.support_pitch[id];
599:   if(!std::isfinite(state.support_z)||!std::isfinite(world_roll)||!std::isfinite(world_pitch))return false;
600:   const float gx=-std::tan(std::clamp(world_pitch,-1.5f,1.5f));
601:   const float gy=std::tan(std::clamp(world_roll,-1.5f,1.5f));
602:   float body_roll=0.f,body_pitch=0.f;
603:   world_gradient_to_body_rp(gx,gy,static_cast<float>(state.yaw),body_roll,body_pitch);
604:   state.roll=body_roll;state.pitch=body_pitch;
605:   return std::isfinite(state.roll)&&std::isfinite(state.pitch);
606: }
607: }  // namespace
608: 
609: void world_gradient_to_body_roll_pitch(float gx,float gy,float yaw,float& roll,float& pitch){
610:   world_gradient_to_body_rp(gx,gy,yaw,roll,pitch);
611: }
612: 
613: std::array<float,kSplineKnots*kControlDim> build_shifted_nominal_knots(
614:     const std::vector<std::array<float,kControlDim>>& previous_controls,
615:     double elapsed_s,float dt,const Limits& limits,const Parameters& p){
616:   std::array<float,kSplineKnots*kControlDim> knots{};
617:   if(previous_controls.empty()||!(dt>0.f))return knots;
618:   const int h=static_cast<int>(previous_controls.size());
619:   const double shift_steps=std::clamp(elapsed_s/dt,0.0,static_cast<double>(h-1));
620:   for(int k=0;k<kSplineKnots;++k){
621:     const double knot_step=(static_cast<double>(k)*(h-1))/(kSplineKnots-1);
622:     const double src=std::clamp(knot_step+shift_steps,0.0,static_cast<double>(h-1));
623:     const int i0=static_cast<int>(std::floor(src));
624:     const int i1=std::min(h-1,i0+1);
625:     const float alpha=static_cast<float>(src-i0);
626:     for(int d=0;d<kControlDim;++d){
627:       float v=previous_controls[i0][d]+alpha*(previous_controls[i1][d]-previous_controls[i0][d]);
628:       if(d==0)v=std::clamp(v,-p.max_reverse_vx,p.max_vx);
629:       else if(d==1)v=std::clamp(v,-p.max_vy,p.max_vy);
630:       else if(d==2)v=std::clamp(v,-p.max_wz,p.max_wz);
631:       else v=std::clamp(v,-static_cast<float>(limits.velocity[d-3]),static_cast<float>(limits.velocity[d-3]));
632:       knots[k*kControlDim+d]=v;
633:     }
634:   }
635:   return knots;
636: }
637: 
638: bool GridSnapshot::valid()const{
639:   if(nx<=0||ny<=0||nz<=0||resolution<=0.f||!std::isfinite(resolution)||
640:       !std::isfinite(origin_x)||!std::isfinite(origin_y)||!std::isfinite(origin_z))return false;
641:   const auto n=cells(*this),nxy=static_cast<std::size_t>(nx)*ny;
642:   const bool any_terrain=!support_z.empty()||!support_roll.empty()||!support_pitch.empty()||
643:     !support_valid.empty()||!stair.empty();
644:   const bool terrain_ok=!any_terrain||(support_z.size()==nxy&&support_roll.size()==nxy&&
645:     support_pitch.size()==nxy&&support_valid.size()==nxy&&stair.size()==nxy);
646:   const bool self_ok=self_mask.empty()||self_mask.size()==n;
647:   const bool provenance_ok=(support_measured.empty()||support_measured.size()==nxy)&&
648:       (support_stance.empty()||support_stance.size()==nxy)&&
649:       (support_interpolated.empty()||support_interpolated.size()==nxy);
650:   const bool device_map_ok=(!device_observed&&!device_esdf_cm&&!device_self_mask)||
651:       (device_observed&&device_esdf_cm&&device_self_mask);
652:   const bool device_terrain_ok=(!device_support_valid&&!device_stair&&!device_support_z&&
653:       !device_support_roll&&!device_support_pitch)||(device_support_valid&&device_stair&&
654:       device_support_z&&device_support_roll&&device_support_pitch);
655:   const bool host_3d_ok=(observed.size()==n&&esdf_cm.size()==n&&self_ok);
656:   const bool device_3d_only_ok=(device_observed&&device_esdf_cm&&device_self_mask&&
657:       observed.empty()&&esdf_cm.empty()&&self_mask.empty());
658:   return (host_3d_ok||device_3d_only_ok)&&terrain_ok&&provenance_ok&&
659:       device_map_ok&&device_terrain_ok;
660: }
661: 
662: Candidate SplineDialMppi::solve(const go_planner_common::WholeBodyState& start,
663:     const Goal& goal,const GridSnapshot& snapshot,
664:     const std::vector<go_planner_common::PayloadSurfacePoint>& payload,
665:     const std::vector<DynamicEllipse>& obstacles,const Limits& limits,const Parameters& p,
666:     const PayloadMount& payload_mount,const WarmStart& warm_start)const{
667:   const auto solve_begin=std::chrono::steady_clock::now();
668:   auto& ws=workspace();std::unique_lock<std::mutex> workspace_lock(ws.mutex);
669:   if(!snapshot.valid())throw std::invalid_argument("MPPI requires a complete observed/ESDF snapshot");
670:   if(p.samples<8||p.iterations<1||p.iterations>8||p.dt<=0||p.temperature<=0||
671:       !std::isfinite(p.max_reverse_vx)||p.max_reverse_vx<=0.f||p.max_reverse_vx>.50f)
672:     throw std::invalid_argument("invalid MPPI sampling parameters");
673:   if(!std::isfinite(p.min_clearance)||p.min_clearance<.03f)
674:     throw std::invalid_argument("MPPI clearance must be finite and at least 0.03 m");
675:   if(!std::isfinite(p.soft_clearance_m)||p.soft_clearance_m<p.min_clearance||
676:       !std::isfinite(p.w_soft_clearance)||p.w_soft_clearance<0.f||
677:       !std::isfinite(p.min_self_clearance)||p.min_self_clearance<0.f)
678:     throw std::invalid_argument("invalid MPPI soft-clearance or self-collision parameters");
679:   if(!std::isfinite(p.base_height_m)||p.base_height_m<=0.f||
680:       !std::isfinite(p.w_unknown)||p.w_unknown<0.f||
681:       !std::isfinite(p.unknown_fraction_speed_limit)||p.unknown_fraction_speed_limit<0.f||
682:       p.unknown_fraction_speed_limit>1.f||!std::isfinite(p.unknown_max_speed_m_s)||
683:       p.unknown_max_speed_m_s<=0.f||p.unknown_max_speed_m_s>.25f)
684:     throw std::invalid_argument("invalid MPPI base height or unknown-risk parameters");
685:   if(payload.size()>4096||obstacles.size()>kMaxDynamicObstacles)
686:     throw std::invalid_argument("payload or dynamic-obstacle count exceeds kernel limit");
687:   const int sample_count=p.samples,horizon=kHorizonSteps;
688:   const float horizon_s=horizon*p.dt;
689:   const float dist_xy=static_cast<float>(std::hypot(goal.x-start.x,goal.y-start.y));
690:   const float along_xy=static_cast<float>((goal.x-start.x)*std::cos(start.yaw)+(goal.y-start.y)*std::sin(start.yaw));
691:   const float target_yaw=(!p.prefer_reverse&&dist_xy>.05f)?
692:       static_cast<float>(std::atan2(goal.y-start.y,goal.x-start.x)):static_cast<float>(goal.yaw);
693:   const float yaw_error=static_cast<float>(std::remainder(target_yaw-start.yaw,2.*M_PI));
694:   const float initial_vx=p.prefer_reverse?
695:       std::clamp(along_xy/horizon_s,-p.max_reverse_vx,p.max_vx):
696:       std::min(p.max_vx,std::max(-p.max_reverse_vx,dist_xy/horizon_s));
697:   const float initial_wz=std::clamp(yaw_error/horizon_s,-p.max_wz,p.max_wz);
698: 
699:   DeviceMap dm{};dm.nx=snapshot.nx;dm.ny=snapshot.ny;dm.nz=snapshot.nz;dm.resolution=snapshot.resolution;
700:   dm.ox=snapshot.origin_x;dm.oy=snapshot.origin_y;dm.oz=snapshot.origin_z;
701:   DeviceState ds{};ds.x=start.x;ds.y=start.y;ds.yaw=start.yaw;ds.z=start.support_z;ds.roll=start.roll;ds.pitch=start.pitch;
702:   for(int j=0;j<6;++j)ds.q[j]=start.arm[j];
703:   DeviceGoal dg{};dg.x=goal.x;dg.y=goal.y;dg.z=goal.z;dg.yaw=goal.yaw;for(int j=0;j<6;++j)dg.q[j]=goal.arm[j];
704:   const auto payload_mount_matrix=to_device_transform(go_planner_common::from_xyz_rpy(
705:       payload_mount.xyz[0],payload_mount.xyz[1],payload_mount.xyz[2],payload_mount.rpy[0],
706:       payload_mount.rpy[1],payload_mount.rpy[2]));
707:   DeviceKinematics model{};
708:   for(int i=0;i<6;++i)model.origins[i]=to_device_transform(go_planner_common::piper_joint_origin(i));
709:   DeviceLimits dl{};for(int j=0;j<6;++j){dl.lower[j]=limits.lower[j];dl.upper[j]=limits.upper[j];dl.velocity[j]=limits.velocity[j];}
710:   DeviceWeights dw{};dw.dt=p.dt;dw.temp=p.temperature;dw.max_vx=p.max_vx;dw.max_reverse_vx=p.max_reverse_vx;dw.max_vy=p.max_vy;dw.max_wz=p.max_wz;
711:   dw.min_clearance=p.min_clearance;dw.soft_clearance_m=p.soft_clearance_m;dw.w_soft_clearance=p.w_soft_clearance;
712:   dw.min_self_clearance=p.min_self_clearance;
713:   dw.goal_pos=p.goal_position_weight;dw.goal_yaw=p.goal_yaw_weight;
714:   dw.arm_goal=p.arm_goal_weight;dw.smoothness=p.smoothness_weight;dw.seed=p.seed;
715:   dw.w_vx=p.w_vx;dw.w_vy=p.w_vy;dw.w_wz=p.w_wz;
716:   dw.base_height=p.base_height_m;dw.w_unknown=p.w_unknown;
717:   dw.unknown_fraction_limit=p.unknown_fraction_speed_limit;
718:   dw.unknown_max_speed=p.unknown_max_speed_m_s;
719:   dw.cold_vx=initial_vx;dw.cold_wz=initial_wz;
720:   dw.enable_mixed_priors=p.enable_mixed_priors?1:0;
721:   dw.prefer_reverse=p.prefer_reverse?1:0;
722:   for(int d=0;d<9;++d)dw.noise[d]=p.control_noise[d];
723: 
724:   const auto n=cells(snapshot),nxy=static_cast<std::size_t>(snapshot.nx)*snapshot.ny;
725:   ensure_capacity(ws.payload,ws.payload_capacity,std::max<std::size_t>(1,payload.size()));
726:   ensure_capacity(ws.ellipses,ws.ellipse_capacity,std::max<std::size_t>(1,obstacles.size()));
727:   if(!ws.best)ws.best=allocate<DeviceBest>(1);
728:   if(!ws.diagnostics)ws.diagnostics=allocate<DeviceFailureDiagnostics>(1);
729:   if(!ws.nominal)ws.nominal=allocate<float>(kNoiseSize);
730:   if(ws.sample_capacity<static_cast<std::size_t>(sample_count)){
731:     cudaFree(ws.costs);cudaFree(ws.clearance);cudaFree(ws.valid);cudaFree(ws.first_failure);
732:     cudaFree(ws.unknown_fraction);cudaFree(ws.speed_limited);
733:     ws.sample_capacity=sample_count;ws.costs=allocate<float>(ws.sample_capacity);
734:     ws.clearance=allocate<float>(ws.sample_capacity);ws.valid=allocate<std::uint8_t>(ws.sample_capacity);
735:     ws.first_failure=allocate<std::uint32_t>(ws.sample_capacity);
736:     ws.unknown_fraction=allocate<float>(ws.sample_capacity);
737:     ws.speed_limited=allocate<std::uint8_t>(ws.sample_capacity);
738:   }
739:   const auto required_noise=static_cast<std::size_t>(sample_count)*kNoiseSize;
740:   ensure_capacity(ws.noise,ws.noise_capacity,required_noise);
741:   if(!snapshot.device_observed||!snapshot.device_esdf_cm||!snapshot.device_self_mask){
742:     if(ws.cell_capacity<n){cudaFree(ws.observed);cudaFree(ws.esdf);cudaFree(ws.self_mask);
743:       ws.cell_capacity=n;ws.observed=allocate<std::uint8_t>(n);ws.esdf=allocate<std::uint8_t>(n);
744:       ws.self_mask=allocate<std::uint8_t>(n);}
745:   }
746:   if(!snapshot.support_valid.empty()&&!snapshot.device_support_valid&&ws.xy_capacity<nxy){
747:     cudaFree(ws.support_valid);cudaFree(ws.stair);cudaFree(ws.support_z);cudaFree(ws.support_roll);cudaFree(ws.support_pitch);
748:     ws.xy_capacity=nxy;ws.support_valid=allocate<std::uint8_t>(nxy);ws.stair=allocate<std::uint8_t>(nxy);
749:     ws.support_z=allocate<float>(nxy);ws.support_roll=allocate<float>(nxy);ws.support_pitch=allocate<float>(nxy);
750:   }
751:   ws.ensure_events();
752:   DevicePoint* dp=ws.payload;DeviceEllipse* de=ws.ellipses;DeviceBest* dbest=ws.best;
753:   DeviceFailureDiagnostics* ddiag=ws.diagnostics;std::uint32_t* dfirst=ws.first_failure;
754:   std::uint8_t *do_=ws.observed,*dd=ws.esdf,*dsm=ws.self_mask,*dv=ws.valid;
755:   const bool need_support_copy=!snapshot.support_valid.empty()&&!snapshot.device_support_valid;
756:   std::uint8_t *dsv=need_support_copy?ws.support_valid:nullptr;
757:   std::uint8_t *dst=need_support_copy?ws.stair:nullptr;
758:   float *dn=ws.noise,*dc=ws.costs,*dcl=ws.clearance,*dnom=ws.nominal;
759:   float *dsz=need_support_copy?ws.support_z:nullptr;
760:   float *dsr=need_support_copy?ws.support_roll:nullptr;
761:   float *dsp=need_support_copy?ws.support_pitch:nullptr;
762:   // Host staging arrays are intentionally ordinary vectors; only the search and collision-heavy rollouts run on CUDA.
763:   std::vector<DevicePoint> pv;pv.reserve(payload.size());for(const auto& v:payload)pv.push_back({static_cast<float>(v.xyz[0]),static_cast<float>(v.xyz[1]),static_cast<float>(v.xyz[2]),static_cast<float>(v.radius)});
764:   std::vector<DeviceEllipse> ev;ev.reserve(obstacles.size());for(const auto& e:obstacles)ev.push_back({e.x,e.y,e.z,e.vx,e.vy,e.radius_x,e.radius_y,e.half_height,e.valid_for});
765:   if(!snapshot.device_observed)check(cudaMemcpy(do_,snapshot.observed.data(),n,cudaMemcpyHostToDevice),"copy observed snapshot");
766:   if(!snapshot.device_esdf_cm)check(cudaMemcpy(dd,snapshot.esdf_cm.data(),n,cudaMemcpyHostToDevice),"copy ESDF snapshot");
767:   if(!snapshot.device_self_mask){if(snapshot.self_mask.empty())check(cudaMemset(dsm,0,n),"clear self mask");
768:     else check(cudaMemcpy(dsm,snapshot.self_mask.data(),n,cudaMemcpyHostToDevice),"copy self mask snapshot");}
769:   if(dsv){check(cudaMemcpy(dsv,snapshot.support_valid.data(),nxy,cudaMemcpyHostToDevice),"copy support validity");
770:     check(cudaMemcpy(dst,snapshot.stair.data(),nxy,cudaMemcpyHostToDevice),"copy stair support flags");
771:     check(cudaMemcpy(dsz,snapshot.support_z.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support height");
772:     check(cudaMemcpy(dsr,snapshot.support_roll.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support roll");
773:     check(cudaMemcpy(dsp,snapshot.support_pitch.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support pitch");
774:     dm.support_valid=dsv;dm.stair=dst;dm.support_z=dsz;dm.support_roll=dsr;dm.support_pitch=dsp;}
775:   else if(snapshot.device_support_valid){dm.support_valid=snapshot.device_support_valid;
776:     dm.stair=snapshot.device_stair;dm.support_z=snapshot.device_support_z;
777:     dm.support_roll=snapshot.device_support_roll;dm.support_pitch=snapshot.device_support_pitch;}
778:   if(!pv.empty())check(cudaMemcpy(dp,pv.data(),pv.size()*sizeof(DevicePoint),cudaMemcpyHostToDevice),"copy payload samples");
779:   if(!ev.empty())check(cudaMemcpy(de,ev.data(),ev.size()*sizeof(DeviceEllipse),cudaMemcpyHostToDevice),"copy dynamic obstacles");
780:   dm.observed=snapshot.device_observed?snapshot.device_observed:do_;
781:   dm.esdf=snapshot.device_esdf_cm?snapshot.device_esdf_cm:dd;
782:   dm.self_mask=snapshot.device_self_mask?snapshot.device_self_mask:dsm;
783: 
784:   float nominal[kNoiseSize]{};
785:   if(warm_start.valid&&warm_start.controls.size()==static_cast<std::size_t>(horizon)){
786:     const auto shifted=build_shifted_nominal_knots(warm_start.controls,warm_start.elapsed_s,p.dt,limits,p);
787:     std::copy(shifted.begin(),shifted.end(),nominal);
788:   }else{
789:     for(int k=0;k<kSplineKnots;++k){nominal[k*kControlDim]=initial_vx;nominal[k*kControlDim+2]=initial_wz;
790:       for(int j=0;j<6;++j)nominal[k*kControlDim+3+j]=std::clamp(static_cast<float>((goal.arm[j]-start.arm[j])/horizon_s),-.35f,.35f);}
791:   }
792:   Candidate best;best.map_version=snapshot.map_version;
793:   check(cudaMemcpy(dnom,nominal,sizeof(nominal),cudaMemcpyHostToDevice),"copy initial spline nominal");
794:   initialize_best_kernel<<<1,1>>>(dbest);
795:   check(cudaGetLastError(),"initialize MPPI best candidate");
796:   const int noise_count=sample_count*kNoiseSize;
797:   const std::size_t shared_bytes=4u*static_cast<std::size_t>(horizon+1)*(10+payload.size())*sizeof(float);
798:   if(shared_bytes>48u*1024u)
799:     check(cudaFuncSetAttribute(rollout_kernel,cudaFuncAttributeMaxDynamicSharedMemorySize,
800:         static_cast<int>(shared_bytes)),"raise MPPI dynamic shared-memory limit");
801:   for(int iteration=0;iteration<p.iterations;++iteration){
802:     auto iter_weights=dw;iter_weights.temp=p.temperature/(1.f+.35f*iteration);
803:     for(int d=0;d<9;++d)iter_weights.noise[d]=p.control_noise[d]*std::pow(p.noise_decay,iteration);
804:     generate_samples_kernel<<<(noise_count+255)/256,256>>>(dnom,dn,sample_count,ds,dg,iter_weights,dl,horizon,
805:         p.seed+static_cast<std::uint32_t>(iteration)*0x9e3779b9u);
806:     check(cudaGetLastError(),"generate MPPI samples");
807:     check(cudaEventRecord(ws.events[iteration*4]),"record rollout start");
808:     rollout_kernel<<<sample_count,128,shared_bytes>>>(dn,dm,dp,pv.size(),de,ev.size(),ds,dg,
809:         payload_mount_matrix,model,dl,
810:         iter_weights,sample_count,horizon,dc,dcl,dv,dfirst,ws.unknown_fraction,ws.speed_limited);
811:     check(cudaGetLastError(),"launch MPPI cooperative rollout");
812:     if(iteration==0){record_initial_nominal_diagnostics<<<1,1>>>(dv,dfirst,ddiag);
813:       check(cudaGetLastError(),"record initial nominal failure diagnostics");}
814:     check(cudaEventRecord(ws.events[iteration*4+1]),"record rollout end");
815:     record_best_kernel<<<1,1>>>(dn,dc,dcl,dv,ws.unknown_fraction,ws.speed_limited,
816:         sample_count,horizon,iter_weights,dl,dbest);
817:     check(cudaGetLastError(),"record best MPPI candidate");
818:     check(cudaEventRecord(ws.events[iteration*4+2]),"record nominal update start");
819:     update_nominal_kernel<<<kNoiseSize,128>>>(dnom,dn,dc,dv,sample_count,iter_weights,dl);
820:     check(cudaGetLastError(),"launch GPU MPPI weighted update");
821:     check(cudaEventRecord(ws.events[iteration*4+3]),"record nominal update end");
822:   }
823:   reduce_failure_diagnostics<<<1,1>>>(dc,dv,dfirst,sample_count,ddiag);
824:   check(cudaGetLastError(),"reduce MPPI failure diagnostics");
825:   DeviceBest device_best{};
826:   check(cudaMemcpy(&device_best,dbest,sizeof(DeviceBest),cudaMemcpyDeviceToHost),"read final best candidate");
827:   best.valid=device_best.valid!=0;best.total_cost=device_best.cost;best.predicted_clearance=device_best.clearance;
828:   best.unknown_fraction=device_best.unknown_fraction;
829:   best.unknown_risk_cost=p.w_unknown*best.unknown_fraction;
830:   best.unknown_speed_limited=device_best.speed_limited!=0;
831:   DeviceFailureDiagnostics diagnostics{};
832:   check(cudaMemcpy(&diagnostics,ddiag,sizeof(diagnostics),cudaMemcpyDeviceToHost),"read MPPI diagnostics");
833:   best.failure_unknown_samples=diagnostics.unknown;
834:   best.failure_no_support_samples=diagnostics.no_support;
835:   best.failure_below_clearance_samples=diagnostics.below_clearance;
836:   best.failure_other_samples=diagnostics.other;
837:   best.failure_self_collision_samples=diagnostics.self_collision;
838:   best.nominal_valid=diagnostics.nominal_valid!=0;
839:   if(diagnostics.nominal_first_code!=0xffffffffu){
840:     const auto packed=diagnostics.nominal_first_code>>4;
841:     const auto stride=11u+static_cast<std::uint32_t>(payload.size());
842:     best.nominal_first_failure_step=packed/stride;
843:     const auto geometry=packed%stride;
844:     best.nominal_first_failure_geometry=geometry?static_cast<std::int32_t>(geometry-1):-1;
845:     best.nominal_first_failure_reason=static_cast<std::uint8_t>(diagnostics.nominal_first_code&0x0fu);
846:   }
847:   if(diagnostics.best_code!=0xffffffffu){
848:     best.first_failure_sample=diagnostics.best_sample;
849:     const auto packed=diagnostics.best_code>>4;
850:     const auto stride=11u+static_cast<std::uint32_t>(payload.size());
851:     best.first_failure_step=packed/stride;
852:     const auto geometry=packed%stride;
853:     best.first_failure_geometry=geometry?static_cast<std::int32_t>(geometry-1):-1;
854:     best.first_failure_reason=static_cast<std::uint8_t>(diagnostics.best_code&0x0fu);
855:   }
856:   if(best.valid){best.controls.resize(horizon);
857:     for(int t=0;t<horizon;++t)for(int d=0;d<kControlDim;++d)
858:       best.controls[t][d]=device_best.controls[t*kControlDim+d];}
859:   for(int i=0;i<p.iterations;++i){float elapsed=0.f;
860:     check(cudaEventElapsedTime(&elapsed,ws.events[i*4],ws.events[i*4+1]),"measure rollout event");best.rollout_kernel_ms+=elapsed;
861:     check(cudaEventElapsedTime(&elapsed,ws.events[i*4+2],ws.events[i*4+3]),"measure update event");best.update_kernel_ms+=elapsed;}
862:   if(best.valid){go_planner_common::WholeBodyState state=start;best.states.reserve(horizon);
863:     for(const auto& control:best.controls){integrate_host(state,control,p.dt);if(!host_support(snapshot,state)){best.valid=false;break;}best.states.push_back(state);}}
864:   best.compute_ms=std::chrono::duration<float,std::milli>(std::chrono::steady_clock::now()-solve_begin).count();
865:   return best;
866: }
867: }  // namespace go_planner_mppi
```

## 4. `src/go_planner_control/src/safety_shield_node.cpp` (246 lines)

```cpp
  1: #include <algorithm>
  2: #include <array>
  3: #include <cmath>
  4: #include <chrono>
  5: #include <iomanip>
  6: #include <sstream>
  7: #include <vector>
  8: #include <geometry_msgs/PoseStamped.h>
  9: #include <nav_msgs/Odometry.h>
 10: #include <ros/ros.h>
 11: #include <sensor_msgs/JointState.h>
 12: #include <sensor_msgs/PointCloud2.h>
 13: #include <sensor_msgs/point_cloud2_iterator.h>
 14: #include <std_msgs/Bool.h>
 15: #include <std_msgs/String.h>
 16: #include <tf2/LinearMath/Matrix3x3.h>
 17: #include <tf2_geometry_msgs/tf2_geometry_msgs.h>
 18: #include <go_planner_common/payload_sampler.hpp>
 19: #include <go_planner_common/robot_kinematics.cuh>
 20: #include <go_planner_control/official_sdk_backend.hpp>
 21: #include <go_planner_control/safety_core.hpp>
 22: 
 23: namespace {
 24: using namespace go_planner_control;
 25: class SafetyShieldNode {
 26:  public:
 27:   SafetyShieldNode():nh_(),pnh_("~"),enabled_(pnh_.param("enable_actuation",false)),backend_(nh_,enabled_){
 28:     max_speed_=std::clamp(pnh_.param("max_speed_m_s",.15),0.,.25);
 29:     max_reverse_speed_=std::clamp(pnh_.param("max_reverse_speed_m_s",.30),0.,.35);
 30:     nominal_height_=pnh_.param("nominal_base_height",.3921332061704855);
 31:     max_trajectory_age_=std::clamp(pnh_.param("max_trajectory_age_s",.4),.10,.8);
 32:     filter_current_self_returns_=pnh_.param("filter_current_self_returns",false);
 33:     if(enabled_&&filter_current_self_returns_)throw std::runtime_error(
 34:         "actuation with approximate current-self return filtering is not verified");
 35:     const auto yaml=pnh_.param<std::string>("payload_yaml","");
 36:     if(!yaml.empty()){
 37:       payload_=go_planner_common::load_payload_yaml(yaml,pnh_.param<std::string>("payload_name","long_rod_1500"));
 38:       payload_points_=go_planner_common::sample_payload_surface(payload_,96,.035);
 39:     }else if(enabled_)throw std::runtime_error("enabled shield requires ~payload_yaml");
 40:     cloud_sub_=nh_.subscribe("/cloud_registered",2,&SafetyShieldNode::cloudCallback,this);
 41:     odom_sub_=nh_.subscribe("/lio/odom",10,&SafetyShieldNode::odomCallback,this);
 42:     joints_sub_=nh_.subscribe("/joint_states",10,&SafetyShieldNode::jointsCallback,this);
 43:     trajectory_sub_=nh_.subscribe("/planning/candidates/clearance_checked",2,&SafetyShieldNode::trajectoryCallback,this);
 44:     goal_sub_=nh_.subscribe("/planning/goal_3d",2,&SafetyShieldNode::goalCallback,this);
 45:     replan_pub_=nh_.advertise<std_msgs::Bool>("/planning/FORCE_REPLAN",1);
 46:     state_pub_=nh_.advertise<std_msgs::String>("/planning/control/shield_state",1,true);
 47:     timer_=nh_.createTimer(ros::Duration(.02),&SafetyShieldNode::timerCallback,this);
 48:     ROS_WARN("Control %s: experimental discrete-clearance trajectories + raw-cloud shield; no continuous certificate.",enabled_?"enabled for isolated low-speed tests":"disabled");
 49:   }
 50:  private:
 51:   void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg){
 52:     if(msg->header.frame_id!="world"||!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.20)){
 53:       have_cloud_=false;return;
 54:     }
 55:     std::vector<ShieldPoint> points;points.reserve(msg->width*msg->height);
 56:     try{sensor_msgs::PointCloud2ConstIterator<float>x(*msg,"x"),y(*msg,"y"),z(*msg,"z");
 57:       for(std::size_t i=0;i<static_cast<std::size_t>(msg->width)*msg->height;++i,++x,++y,++z)
 58:         if(std::isfinite(*x)&&std::isfinite(*y)&&std::isfinite(*z))points.push_back({*x,*y,*z});
 59:     }catch(const std::runtime_error&){have_cloud_=false;return;}
 60:     if(points.empty()){have_cloud_=false;return;}
 61:     points_.swap(points);cloud_stamp_=msg->header.stamp;have_cloud_=true;
 62:   }
 63:   void odomCallback(const nav_msgs::OdometryConstPtr& msg){
 64:     const auto& p=msg->pose.pose.position;const auto& q=msg->pose.pose.orientation;
 65:     if(msg->header.frame_id!="world"||msg->child_frame_id!="base"||
 66:        !freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.15)||
 67:        !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z)||
 68:        !std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.z)||!std::isfinite(q.w)||
 69:        std::fabs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.05){have_odom_=false;return;}
 70:     odom_=*msg;have_odom_=true;
 71:   }
 72:   void jointsCallback(const sensor_msgs::JointStateConstPtr& msg){
 73:     if(!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),.10)){have_joints_=false;return;}
 74:     for(int j=0;j<6;++j){const auto it=std::find(msg->name.begin(),msg->name.end(),"piper_joint"+std::to_string(j+1));
 75:       if(it==msg->name.end()||static_cast<std::size_t>(it-msg->name.begin())>=msg->position.size()){
 76:         have_joints_=false;return;}
 77:       const double value=msg->position[it-msg->name.begin()];if(!std::isfinite(value)){have_joints_=false;return;}arm_[j]=value;
 78:     }
 79:     joints_stamp_=msg->header.stamp;have_joints_=true;
 80:   }
 81:   void goalCallback(const geometry_msgs::PoseStampedConstPtr& msg){
 82:     have_trajectory_=false;have_goal_=msg->header.frame_id=="world"&&std::isfinite(msg->pose.position.x)&&std::isfinite(msg->pose.position.y);
 83:     if(have_goal_){goal_=*msg;goal_stamp_=ros::Time::now();}
 84:   }
 85:   void trajectoryCallback(const go_planner_msgs::WholeBodyTrajConstPtr& msg){
 86:     std::string reason;
 87:     if(!validTrajectory(*msg,reason)){rejection_=reason;return;}
 88:     if(!freshStamp(ros::Time::now().toSec(),msg->header.stamp.toSec(),max_trajectory_age_)){
 89:       rejection_="stale_candidate";return;}
 90:     if(have_goal_&&msg->header.stamp+ros::Duration(.02)<goal_stamp_){rejection_="candidate_before_goal";return;}
 91:     if(msg->goal_generation<last_generation_||
 92:        (msg->goal_generation==last_generation_&&msg->trajectory_id<=last_id_)){rejection_="out_of_order_candidate";return;}
 93:     trajectory_=*msg;last_id_=msg->trajectory_id;last_generation_=msg->goal_generation;have_trajectory_=true;rejection_.clear();
 94:   }
 95:   std::vector<ShieldSphere> spheres(double x,double y,double z,double roll,double pitch,double yaw,const std::array<double,6>& arm) const{
 96:     using namespace go_planner_common;std::vector<ShieldSphere> result;result.reserve(106);
 97:     const auto base=from_xyz_rpy(x,y,z,roll,pitch,yaw);
 98:     const auto add=[&](const Transform3d&t,double px,double py,double pz,double radius){
 99:       result.push_back({t.v[0]*px+t.v[1]*py+t.v[2]*pz+t.v[3],t.v[4]*px+t.v[5]*py+t.v[6]*pz+t.v[7],t.v[8]*px+t.v[9]*py+t.v[10]*pz+t.v[11],radius});};
100:     for(int i=0;i<3;++i)add(base,(i-1)*.22,0,0,.26);
101:     Transform3d links[7];piper_fk_from_base(arm.data(),links);
102:     constexpr double radii[7]={.095,.060,.060,.055,.050,.045,.040};
103:     for(int i=0;i<7;++i)add(multiply(base,links[i]),0,0,0,radii[i]);
104:     const auto mount=from_xyz_rpy(payload_.mount_xyz[0],payload_.mount_xyz[1],payload_.mount_xyz[2],payload_.mount_rpy[0],payload_.mount_rpy[1],payload_.mount_rpy[2]);
105:     const auto payload=multiply(multiply(base,links[6]),mount);
106:     for(const auto& point:payload_points_)add(payload,point.xyz[0],point.xyz[1],point.xyz[2],point.radius);
107:     return result;
108:   }
109:   void publish(const std::string& reason,bool replan,double clearance=std::numeric_limits<double>::quiet_NaN()){
110:     std_msgs::Bool flag;flag.data=replan;replan_pub_.publish(flag);
111:     std_msgs::String state;std::ostringstream s;s<<std::setprecision(12)<<"reason="<<reason<<" experimental_discrete=true trajectory_id="<<(have_trajectory_?trajectory_.trajectory_id:0)
112:       <<" snapshot="<<(have_trajectory_?trajectory_.snapshot_version:0)
113:       <<" raw_preview_evaluated="<<(!std::isnan(clearance))<<" raw_preview_clearance=";
114:     // A freshness/candidate hold returns before the point-cloud preview. Do
115:     // not publish +inf as if that branch had established unlimited clearance.
116:     if(std::isnan(clearance))s<<"NOT_EVALUATED";else s<<clearance;
117:     s<<" speed="<<std::hypot(previous_.linear.x,previous_.linear.y)
118:       <<" stamp="<<ros::Time::now().toSec()<<" compute_ms="
119:       <<std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-timer_started_).count()
120:       <<" cycle_ms="<<cycle_ms_<<" rejection="<<rejection_;state.data=s.str();state_pub_.publish(state);
121:   }
122:   void armCommand(const std::array<double,6>& q,const std::array<double,6>& velocity){
123:     if(!have_joints_)return;trajectory_msgs::JointTrajectory message;message.header.stamp=ros::Time::now();message.points.resize(1);
124:     for(int j=0;j<6;++j)message.joint_names.push_back("piper_joint"+std::to_string(j+1));
125:     auto& p=message.points.front();p.positions.assign(q.begin(),q.end());p.velocities.assign(velocity.begin(),velocity.end());p.time_from_start=ros::Duration(.02);
126:     std::string reason;backend_.sendArm(message,reason);
127:   }
128:   void halt(const std::string& reason,bool force=true,double clearance=std::numeric_limits<double>::quiet_NaN()){
129:     previous_=geometry_msgs::Twist{};std::string error;backend_.sendBase(previous_,error);
130:     if(have_joints_&&freshStamp(ros::Time::now().toSec(),joints_stamp_.toSec(),.08))armCommand(arm_,{});
131:     publish(reason,force,clearance);
132:   }
133:   void timerCallback(const ros::TimerEvent& event){
134:     const auto tick=std::chrono::steady_clock::now();
135:     cycle_ms_=last_tick_.time_since_epoch().count()==0?0.:std::chrono::duration<double,std::milli>(tick-last_tick_).count();
136:     last_tick_=timer_started_=tick;
137:     if(!enabled_){publish("disabled_no_actuation",false);return;}
138:     const double now=ros::Time::now().toSec();
139:     if(!have_cloud_||!freshStamp(now,cloud_stamp_.toSec(),.20)){halt("hold_cloud_stale");return;}
140:     if(!have_odom_||!freshStamp(now,odom_.header.stamp.toSec(),.15)){halt("hold_odom_stale");return;}
141:     if(!have_joints_||!freshStamp(now,joints_stamp_.toSec(),.08)){halt("hold_joints_stale");return;}
142:     const auto& position=odom_.pose.pose.position;
143:     tf2::Quaternion quaternion;tf2::fromMsg(odom_.pose.pose.orientation,quaternion);double roll,pitch,yaw;
144:     tf2::Matrix3x3(quaternion).getRPY(roll,pitch,yaw);
145:     const auto current=spheres(position.x,position.y,position.z,roll,pitch,yaw,arm_);
146:     const double current_clearance=rawPreviewClearance(
147:         points_,current,current,position.z-nominal_height_,filter_current_self_returns_);
148:     if(have_goal_&&std::hypot(position.x-goal_.pose.position.x,position.y-goal_.pose.position.y)<=.05){
149:       const bool hazard=current_clearance<.10;
150:       if(!hazard)have_trajectory_=false;
151:       halt(current_clearance<.03?"raw_cloud_stationary_below_clearance_force_replan":"goal_reached",
152:            hazard,current_clearance);
153:       return;
154:     }
155:     if(!have_trajectory_||!freshStamp(now,trajectory_.header.stamp.toSec(),max_trajectory_age_)){
156:       const bool hazard=current_clearance<.03;
157:       halt(hazard?"hold_candidate_stale_raw_hazard_force_replan":"hold_candidate_stale_or_missing",
158:            true,current_clearance);
159:       return;
160:     }
161:     const double elapsed=std::max(0.,now-trajectory_.header.stamp.toSec());
162:     if(elapsed+.20>=trajectory_.points.size()*trajectory_.dt.toSec()){
163:       halt("hold_trajectory_suffix_exhausted",true,current_clearance);return;}
164:     const auto desired=trajectoryAt(trajectory_,elapsed);
165:     if(std::hypot(desired.x-position.x,desired.y-position.y)>.20||std::fabs(angleDifference(desired.yaw,yaw))>.35){
166:       halt("hold_trajectory_tracking_error",true,current_clearance);return;}
167:     for(int j=0;j<6;++j)if(std::fabs(desired.q[j]-arm_[j])>.25){
168:       halt("hold_arm_tracking_error",true,current_clearance);return;}
169:     const double dt=std::clamp((event.current_real-event.last_real).toSec(),.005,.05);
170:     geometry_msgs::Twist command;const double ex=desired.x-position.x,ey=desired.y-position.y;
171:     command.linear.x=desired.vx+1.2*(std::cos(yaw)*ex+std::sin(yaw)*ey);
172:     command.linear.y=desired.vy+1.2*(-std::sin(yaw)*ex+std::cos(yaw)*ey);
173:     command.angular.z=std::clamp(desired.wz+1.2*angleDifference(desired.yaw,yaw),-.5,.5);
174:     const double speed=std::hypot(command.linear.x,command.linear.y);
175:     const double speed_cap=(command.linear.x<-1e-4)?std::max(max_speed_,max_reverse_speed_):max_speed_;
176:     if(speed>speed_cap){command.linear.x*=speed_cap/speed;command.linear.y*=speed_cap/speed;}
177:     std::vector<ShieldSphere> nominal_future;
178:     nominal_future.reserve(current.size() * 4);
179:     for(int i=1;i<=4;++i){const auto next=trajectoryAt(trajectory_,elapsed+.05*i);
180:       std::array<double,6> q;std::copy(next.q.begin(),next.q.end(),q.begin());
181:       const auto future=spheres(next.x,next.y,next.hz+nominal_height_,roll,pitch,next.yaw,q);
182:       nominal_future.insert(nominal_future.end(),future.begin(),future.end());
183:     }
184:     const double nominal_future_clearance=rawPreviewClearance(points_,current,nominal_future,position.z-nominal_height_,filter_current_self_returns_);
185:     // If the nominal trajectory strictly escapes away from a close raw obstacle
186:     // while keeping all future preview poses >= 0.03 m, do not pin scale to the
187:     // smaller current_clearance (which would trap the robot in front of a moving box).
188:     const bool nominal_escaping=(nominal_future_clearance>current_clearance+.003&&nominal_future_clearance>=.03);
189:     const double nominal_clearance=nominal_escaping?nominal_future_clearance:std::min(current_clearance,nominal_future_clearance);
190:     double clearance=nominal_clearance,scale=protectionScale(clearance);
191:     if(scale==0.){halt("raw_cloud_below_clearance_force_replan",true,clearance);return;}
192:     const geometry_msgs::Twist requested=command;
193:     std::array<double,6> q,dq;
194:     bool accepted=false;
195:     for(int attempt=0;attempt<3;++attempt){
196:       // Protective scaling is coupled for base and arm; acceleration limiting
197:       // may still alter the path, so preview the FINAL values after all limits.
198:       command=requested;
199:       command.linear.x=previous_.linear.x+std::clamp(scale*requested.linear.x-previous_.linear.x,-.5*dt,.5*dt);
200:       command.linear.y=previous_.linear.y+std::clamp(scale*requested.linear.y-previous_.linear.y,-.5*dt,.5*dt);
201:       command.angular.z=previous_.angular.z+std::clamp(scale*requested.angular.z-previous_.angular.z,-.8*dt,.8*dt);
202:       for(int j=0;j<6;++j){dq[j]=scale*std::clamp(desired.dq[j]+2.*(desired.q[j]-arm_[j]),-.8,.8);q[j]=arm_[j]+dq[j]*dt;}
203:       std::vector<ShieldSphere> actual_future;
204:       actual_future.reserve(current.size() * 16);
205:       ShieldPose2d actual{position.x,position.y,yaw};
206:       // Include one control-cycle response delay as a second path, without
207:       // assuming instantaneous convergence to a newly ramped command.
208:       ShieldPose2d delayed=actual;
209:       for(int i=1;i<=8;++i){
210:         actual=advanceBodyCommand(actual,command.linear.x,command.linear.y,command.angular.z,.025);
211:         const auto& delayed_command=i==1?previous_:command;
212:         delayed=advanceBodyCommand(delayed,delayed_command.linear.x,delayed_command.linear.y,delayed_command.angular.z,.025);
213:         std::array<double,6> future_q;
214:         for(int j=0;j<6;++j)future_q[j]=arm_[j]+dq[j]*(.025*i);
215:         for(const auto& pose:{actual,delayed}){
216:           const auto future=spheres(pose.x,pose.y,position.z,roll,pitch,pose.yaw,future_q);
217:           actual_future.insert(actual_future.end(),future.begin(),future.end());
218:         }
219:       }
220:       const double actual_future_clearance=rawPreviewClearance(points_,current,actual_future,
221:           position.z-nominal_height_,filter_current_self_returns_);
222:       const bool actual_escaping=(actual_future_clearance>current_clearance+.003&&actual_future_clearance>=.03);
223:       const double actual_clearance=actual_escaping?actual_future_clearance:std::min(current_clearance,actual_future_clearance);
224:       clearance=std::min(nominal_clearance,actual_clearance);
225:       const double revised_scale=protectionScale(clearance);
226:       if(revised_scale<=0.){halt("raw_cloud_actual_command_below_clearance_force_replan",true,clearance);return;}
227:       if(revised_scale+1e-3<scale){scale=revised_scale;continue;}
228:       accepted=true;break;
229:     }
230:     if(!accepted){halt("raw_cloud_scaling_unsettled_force_replan",true,clearance);return;}
231:     previous_=command;std::string error;backend_.sendBase(command,error);armCommand(q,dq);
232:     publish(scale<1.?"raw_cloud_slowdown_force_replan":"tracking_discrete_candidate",scale<1.,clearance);
233:   }
234:   ros::NodeHandle nh_,pnh_;bool enabled_;OfficialSdkBackend backend_;
235:   double max_speed_{.15},max_reverse_speed_{.30},nominal_height_{.3921332061704855},max_trajectory_age_{.4};
236:   ros::Subscriber cloud_sub_,odom_sub_,joints_sub_,trajectory_sub_,goal_sub_;ros::Publisher replan_pub_,state_pub_;ros::Timer timer_;
237:   nav_msgs::Odometry odom_;geometry_msgs::PoseStamped goal_;go_planner_msgs::WholeBodyTraj trajectory_;
238:   geometry_msgs::Twist previous_;std::vector<ShieldPoint> points_;std::array<double,6>arm_{};
239:   go_planner_common::PayloadGeometry payload_;std::vector<go_planner_common::PayloadSurfacePoint>payload_points_;
240:   ros::Time cloud_stamp_,joints_stamp_,goal_stamp_;bool have_cloud_{false},have_odom_{false},have_joints_{false},have_trajectory_{false},have_goal_{false};
241:   std::uint64_t last_id_{0},last_generation_{0};std::string rejection_;
242:   bool filter_current_self_returns_{false};double cycle_ms_{0.};
243:   std::chrono::steady_clock::time_point timer_started_,last_tick_;
244: };
245: }
246: int main(int argc,char** argv){ros::init(argc,argv,"go_planner_safety_shield");SafetyShieldNode node;ros::spin();return 0;}
```

## 5. `src/go_planner_topology/include/go_planner_topology/projected_astar.hpp` (169 lines)

```cpp
  1: #pragma once
  2: #include <algorithm>
  3: #include <array>
  4: #include <cmath>
  5: #include <chrono>
  6: #include <cstdint>
  7: #include <limits>
  8: #include <queue>
  9: #include <vector>
 10: 
 11: namespace go_planner_topology {
 12: struct Grid2p5D {
 13:   int nx{0},ny{0};double resolution{0.05},origin_x{0},origin_y{0};
 14:   std::vector<float> ground_z;
 15:   std::vector<std::uint8_t> observed,occupied,stair,support_valid;
 16:   // Optional explicit exclusions for measured terrain that failed the slope /
 17:   // support tests. Absence of a support measurement alone is NOT an exclusion.
 18:   std::vector<std::uint8_t> terrain_blocked;
 19:   bool valid()const{const auto n=static_cast<std::size_t>(nx)*ny;
 20:     return nx>0&&ny>0&&resolution>0&&ground_z.size()==n&&observed.size()==n&&
 21:       occupied.size()==n&&stair.size()==n&&support_valid.size()==n&&
 22:       (terrain_blocked.empty()||terrain_blocked.size()==n);}
 23:   std::size_t index(int x,int y)const{return static_cast<std::size_t>(y)*nx+x;}
 24: };
 25: inline bool guide_cell_known(const Grid2p5D& g,std::size_t i){
 26:   // support-only cells may guide the advisory 2.5D search, but are not
 27:   // converted into observed-free voxels and cannot authorize MPPI execution.
 28:   return g.observed[i]||g.support_valid[i];
 29: }
 30: struct GridPose { int x{0},y{0},yaw_bin{0}; };
 31: struct AstarBudget {
 32:   // Zero means unlimited, for deterministic small offline comparisons. Online
 33:   // callers must supply a finite budget; TIMEOUT is not geometric NO_PATH.
 34:   std::size_t max_expansions{0};
 35:   double max_wall_time_ms{0.};
 36: };
 37: enum class AstarStatus { INVALID_INPUT, NO_PATH, SUCCESS, TIMEOUT };
 38: inline const char* astar_status_name(AstarStatus value) {
 39:   switch(value){case AstarStatus::INVALID_INPUT:return "invalid_input";
 40:     case AstarStatus::NO_PATH:return "no_path";case AstarStatus::SUCCESS:return "success";
 41:     case AstarStatus::TIMEOUT:return "timeout";}
 42:   return "invalid_input";
 43: }
 44: struct AstarResult { bool success{false};double cost{0};std::vector<GridPose> path;
 45:   std::size_t unknown_path_cells{0};
 46:   bool timed_out{false};AstarStatus status{AstarStatus::INVALID_INPUT};
 47:   std::size_t expanded_nodes{0},footprint_evaluations{0},footprint_cache_hits{0};
 48:   double compute_ms{0.}; };
 49: 
 50: inline bool terrain_transition_clear(const Grid2p5D& g,int ax,int ay,int bx,int by,
 51:     double max_step_m,double max_slope_rad) {
 52:   const auto a=g.index(ax,ay),b=g.index(bx,by);
 53:   if(!g.terrain_blocked.empty()&&(g.terrain_blocked[a]||g.terrain_blocked[b]))return false;
 54:   // Unknown height is not a zero-height measurement. This is advisory search,
 55:   // not a support certificate; unknown traversal receives risk cost below.
 56:   if(!g.support_valid[a]||!g.support_valid[b])return true;
 57:   if(!std::isfinite(g.ground_z[a])||!std::isfinite(g.ground_z[b]))return false;
 58:   const double dz=std::fabs(g.ground_z[b]-g.ground_z[a]);
 59:   const double run=std::hypot(bx-ax,by-ay)*g.resolution;
 60:   return dz<=max_step_m&&(run<=1e-9||std::atan2(dz,run)<=max_slope_rad);
 61: }
 62: 
 63: struct FootprintCheck { bool clear{true};bool unknown{false}; };
 64: inline FootprintCheck inspect_footprint(const Grid2p5D& g,int x,int y,int yaw_bin,
 65:     double radius,double offset,double max_step_m,double max_slope_rad) {
 66:   FootprintCheck result;
 67:   const double yaw=2.*M_PI*yaw_bin/16.;
 68:   for(double along:{-offset,offset}){
 69:     const double cx=x+along*std::cos(yaw)/g.resolution;
 70:     const double cy=y+along*std::sin(yaw)/g.resolution;
 71:     const int cr=static_cast<int>(std::ceil(radius/g.resolution));
 72:     for(int dy=-cr;dy<=cr;++dy)for(int dx=-cr;dx<=cr;++dx){
 73:       if(dx*dx+dy*dy>cr*cr)continue;
 74:       const int ix=static_cast<int>(std::floor(cx))+dx,iy=static_cast<int>(std::floor(cy))+dy;
 75:       if(ix<0||iy<0||ix>=g.nx||iy>=g.ny)return {false,false};
 76:       const auto i=g.index(ix,iy);
 77:       if(g.occupied[i]||(!g.terrain_blocked.empty()&&g.terrain_blocked[i]))return {false,false};
 78:       result.unknown|=!g.observed[i];
 79:       // Check measured terrain under the full footprint, not only its centre.
 80:       // Stair labels are annotations, never permission to bypass hard limits.
 81:       if(ix+1<g.nx&&!terrain_transition_clear(g,ix,iy,ix+1,iy,max_step_m,max_slope_rad))return {false,false};
 82:       if(iy+1<g.ny&&!terrain_transition_clear(g,ix,iy,ix,iy+1,max_step_m,max_slope_rad))return {false,false};
 83:     }
 84:   }
 85:   return result;
 86: }
 87: 
 88: inline bool footprint_clear(const Grid2p5D& g,int x,int y,int yaw_bin,
 89:                            double radius=.25,double offset=.18) {
 90:   return inspect_footprint(g,x,y,yaw_bin,radius,offset,.18,.45).clear;
 91: }
 92: 
 93: inline AstarResult projected_astar(const Grid2p5D& g,GridPose start,GridPose goal,
 94:     double max_step_m=.18,double max_slope_rad=.45,double radius=.25,double offset=.18,
 95:     double unknown_cost_multiplier=4.,AstarBudget budget={}) {
 96:   const auto started=std::chrono::steady_clock::now();AstarResult result;
 97:   const auto elapsed=[&](){return std::chrono::duration<double,std::milli>(
 98:       std::chrono::steady_clock::now()-started).count();};
 99:   const auto finish=[&](){result.compute_ms=elapsed();return result;};
100:   const auto time_expired=[&](){return budget.max_wall_time_ms>0.&&elapsed()>=budget.max_wall_time_ms;};
101:   const auto timeout=[&](){result.timed_out=true;result.status=AstarStatus::TIMEOUT;return finish();};
102:   if(!g.valid()||start.x<0||start.y<0||start.x>=g.nx||start.y>=g.ny||
103:       goal.x<0||goal.y<0||goal.x>=g.nx||goal.y>=g.ny||
104:       !std::isfinite(unknown_cost_multiplier)||unknown_cost_multiplier<1.||
105:       !std::isfinite(budget.max_wall_time_ms)||budget.max_wall_time_ms<0.||
106:       max_step_m<0.||max_slope_rad<0.||radius<0.||offset<0.)return finish();
107:   result.status=AstarStatus::NO_PATH;
108:   const auto count=static_cast<std::size_t>(g.nx)*g.ny*16;
109:   const auto encode=[&](GridPose p){return (static_cast<std::size_t>(p.y)*g.nx+p.x)*16+(p.yaw_bin&15);};
110:   const auto decode=[&](std::size_t id){GridPose p;p.yaw_bin=id%16;id/=16;p.x=id%g.nx;p.y=id/g.nx;return p;};
111:   struct Q {double f,g;std::size_t id;bool operator<(const Q& o)const{return f>o.f;}};
112:   std::priority_queue<Q> open;std::vector<double> costs(count,std::numeric_limits<double>::infinity());
113:   std::vector<std::size_t> parent(count,count);const auto sid=encode(start);
114:   std::vector<std::uint8_t> footprint_cache(count,0);
115:   const auto footprint=[&](GridPose p){const auto id=encode(p);auto& cached=footprint_cache[id];
116:     if(!cached){const auto check=inspect_footprint(g,p.x,p.y,p.yaw_bin,radius,offset,max_step_m,max_slope_rad);
117:       ++result.footprint_evaluations;cached=!check.clear?1:(check.unknown?3:2);}
118:     else ++result.footprint_cache_hits;
119:     return FootprintCheck{cached!=1,cached==3};};
120:   if(time_expired())return timeout();
121:   if(!footprint(start).clear)return finish();
122:   // Search reaches the goal XY with any feasible heading. If none can fit,
123:   // avoid exhausting every reachable heading state in the whole local map.
124:   bool goal_fits=false;
125:   for(int yaw=0;yaw<16;++yaw){if(time_expired())return timeout();
126:     if(footprint({goal.x,goal.y,yaw}).clear){goal_fits=true;break;}}
127:   if(!goal_fits)return finish();
128:   costs[sid]=0;open.push({0,0,sid});
129:   const int dxs[8]={1,1,0,-1,-1,-1,0,1},dys[8]={0,1,1,1,0,-1,-1,-1};
130:   std::size_t reached=count;
131:   while(!open.empty()){
132:     if(time_expired())return timeout();
133:     const auto top=open.top();open.pop();if(top.g!=costs[top.id])continue;
134:     const auto p=decode(top.id);if(p.x==goal.x&&p.y==goal.y){reached=top.id;break;}
135:     if(budget.max_expansions&&result.expanded_nodes>=budget.max_expansions)return timeout();
136:     ++result.expanded_nodes;
137:     auto relax=[&](GridPose q,double edge){const auto check=footprint(q);if(!check.clear)return;
138:       if(!terrain_transition_clear(g,p.x,p.y,q.x,q.y,max_step_m,max_slope_rad))return;
139:       const auto a=g.index(p.x,p.y),b=g.index(q.x,q.y);
140:       const double dz=g.support_valid[a]&&g.support_valid[b]?std::fabs(g.ground_z[b]-g.ground_z[a]):0.;
141:       const auto id=encode(q);const double next=top.g+edge*(check.unknown?unknown_cost_multiplier:1.)+dz;
142:       if(next<costs[id]){costs[id]=next;parent[id]=top.id;
143:         const double h=std::hypot(goal.x-q.x,goal.y-q.y)*g.resolution;
144:         open.push({next+h,next,id});}
145:     };
146:     for(int d=0;d<8;++d){GridPose q{p.x+dxs[d],p.y+dys[d],d*2};if(q.x<0||q.y<0||q.x>=g.nx||q.y>=g.ny)continue;
147:       // Unknown corners are costly advisory space, but occupied / excessive
148:       // terrain corners remain forbidden, including the complete footprint.
149:       if(d%2==1){const int sx=p.x+dxs[d],sy=p.y;const int tx=p.x,ty=p.y+dys[d];
150:         if(sx<0||tx<0||sy<0||ty<0||sx>=g.nx||tx>=g.nx||sy>=g.ny||ty>=g.ny)continue;
151:         if(!footprint({sx,sy,q.yaw_bin}).clear||!footprint({tx,ty,q.yaw_bin}).clear||
152:             !terrain_transition_clear(g,p.x,p.y,sx,sy,max_step_m,max_slope_rad)||
153:             !terrain_transition_clear(g,p.x,p.y,tx,ty,max_step_m,max_slope_rad)||
154:             !terrain_transition_clear(g,sx,sy,q.x,q.y,max_step_m,max_slope_rad)||
155:             !terrain_transition_clear(g,tx,ty,q.x,q.y,max_step_m,max_slope_rad))continue;}
156:       const double move=(d%2?1.41421356237:1.0)*g.resolution;relax(q,move);
157:     }
158:     // In-place yaw steps are available in open areas but still check swept footprint.
159:     for(int turn:{-1,1}){GridPose q{p.x,p.y,(p.yaw_bin+turn+16)%16};relax(q,0.04);}
160:   }
161:   if(reached==count)return finish();result.success=true;result.status=AstarStatus::SUCCESS;result.cost=costs[reached];
162:   for(auto id=reached;id!=count;id=parent[id]){result.path.push_back(decode(id));if(id==sid)break;}
163:   for(const auto p:result.path)if(footprint(p).unknown)++result.unknown_path_cells;
164:   std::reverse(result.path.begin(),result.path.end());return finish();
165: }
166: inline AstarResult projected_astar(const Grid2p5D& g,GridPose start,GridPose goal,AstarBudget budget) {
167:   return projected_astar(g,start,goal,.18,.45,.25,.18,4.,budget);
168: }
169: }  // namespace go_planner_topology
```

## 6. `src/go_planner_bringup/launch/task15_interactive_rviz.launch` (49 lines)

```xml
 1: <launch>
 2:   <!-- Interactive FAST-LIO2 closed-loop RViz launch.
 3:        All planning/tracking/control nodes remain 100% FAST-LIO2 driven with
 4:        zero simulation ground-truth subscriptions. Original preview launch is
 5:        strictly untouched. -->
 6:   <arg name="difficulty" default="easy"/>
 7:   <arg name="seed" default="0"/>
 8:   <arg name="override_start" default="false"/>
 9:   <arg name="start_x" default="-9.0"/>
10:   <arg name="start_y" default="-3.0"/>
11:   <arg name="start_yaw" default="0.0"/>
12:   <arg name="enable_actuation" default="true"/>
13:   <arg name="candidate_hz" default="30.0"/>
14:   <arg name="max_speed" default="0.15"/>
15:   <arg name="samples" default="512"/>
16:   <arg name="rviz" default="true"/>
17: 
18:   <include file="$(find go_planner_sim_assets)/launch/task15_closed_loop_test.launch">
19:     <arg name="difficulty" value="$(arg difficulty)"/>
20:     <arg name="seed" value="$(arg seed)"/>
21:     <arg name="override_start" value="$(arg override_start)"/>
22:     <arg name="start_x" value="$(arg start_x)"/>
23:     <arg name="start_y" value="$(arg start_y)"/>
24:     <arg name="start_yaw" value="$(arg start_yaw)"/>
25:     <arg name="enable_actuation" value="$(arg enable_actuation)"/>
26:     <arg name="candidate_hz" value="$(arg candidate_hz)"/>
27:     <arg name="max_speed" value="$(arg max_speed)"/>
28:     <arg name="samples" value="$(arg samples)"/>
29:   </include>
30: 
31:   <!-- Load go2w_piper.urdf with package:// mesh URIs resolved for RViz RobotModel -->
32:   <param name="robot_description"
33:          command="python3 -c 'import re, sys; s=open(sys.argv[1]).read(); print(re.sub(r&quot;filename=\&quot;(?!package://|file://)&quot;, &quot;filename=\&quot;package://go_local_description/models/&quot;, s))' $(find go_local_description)/models/go2w_piper.urdf"/>
34: 
35:   <node pkg="robot_state_publisher" type="robot_state_publisher"
36:         name="go2w_piper_state_publisher" output="screen"/>
37: 
38:   <!-- Human-only RViz scene & payload visualizer (never consumed by planning/control) -->
39:   <node pkg="go_planner_sim_assets" type="rviz_scene_visualizer.py"
40:         name="rviz_scene_visualizer" output="screen">
41:     <param name="task" value="15"/>
42:     <param name="difficulty" value="$(arg difficulty)"/>
43:     <param name="seed" value="$(arg seed)"/>
44:   </node>
45: 
46:   <node if="$(arg rviz)" pkg="rviz" type="rviz" name="go_planner_interactive_rviz"
47:         args="-d $(find go_planner_bringup)/rviz/go_planner_interactive.rviz"
48:         output="screen"/>
49: </launch>
```

## 7. `src/go_planner_sim_assets/launch/task15_closed_loop_test.launch` (46 lines)

```xml
 1: <launch>
 2:   <!-- Experimental discrete-clearance SIMULATION test, not real hardware.
 3:        The preview launch is deliberately left unchanged. -->
 4:   <arg name="difficulty" default="easy"/>
 5:   <arg name="seed" default="0"/>
 6:   <arg name="override_start" default="false"/>
 7:   <arg name="start_x" default="-9.0"/>
 8:   <arg name="start_y" default="-3.0"/>
 9:   <arg name="start_yaw" default="0.0"/>
10:   <arg name="enable_actuation" default="true"/>
11:   <arg name="candidate_hz" default="30.0"/>
12:   <arg name="max_speed" default="0.15"/>
13:   <arg name="samples" default="512"/>
14:   <param name="/mid360_style_sensor/enable_test_obstacles" value="true"/>
15:   <include file="$(find go_planner_sim_assets)/launch/task15_sensor_localization.launch">
16:     <arg name="difficulty" value="$(arg difficulty)"/>
17:     <arg name="seed" value="$(arg seed)"/>
18:     <arg name="override_start" value="$(arg override_start)"/>
19:     <arg name="start_x" value="$(arg start_x)"/>
20:     <arg name="start_y" value="$(arg start_y)"/>
21:     <arg name="start_yaw" value="$(arg start_yaw)"/>
22:   </include>
23:   <node pkg="go_planner_perception" type="go_planner_dynamic_tracker_node"
24:         name="go_planner_dynamic_tracker" output="screen"/>
25:   <node pkg="go_planner_runtime" type="unverified_candidate_node"
26:         name="whole_body_planner_node" output="screen" required="true">
27:     <param name="payload_yaml" value="$(find go_local_description)/config/payloads.yaml"/>
28:     <param name="payload_name" value="long_rod_1500"/>
29:     <param name="publish_clearance_checked" value="true"/>
30:     <param name="filter_self_returns_in_map" value="false"/>
31:     <param name="candidate_hz" value="$(arg candidate_hz)"/>
32:     <param name="samples" value="$(arg samples)"/>
33:     <param name="iterations" value="3"/>
34:     <param name="max_vx" value="$(arg max_speed)"/>
35:     <param name="max_vy" value="0.10"/>
36:   </node>
37:   <node pkg="go_planner_control" type="safety_shield_node"
38:         name="go_planner_safety_shield" output="screen" required="true">
39:     <param name="enable_actuation" value="$(arg enable_actuation)"/>
40:     <param name="max_speed_m_s" value="$(arg max_speed)"/>
41:     <param name="max_reverse_speed_m_s" value="0.30"/>
42:     <param name="payload_yaml" value="$(find go_local_description)/config/payloads.yaml"/>
43:     <param name="payload_name" value="long_rod_1500"/>
44:     <param name="nominal_base_height" value="0.3921332061704855"/>
45:   </node>
46: </launch>
```

