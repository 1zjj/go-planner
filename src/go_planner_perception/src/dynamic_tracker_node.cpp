#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <unordered_map>
#include <vector>

#include <geometry_msgs/Point.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <go_planner_msgs/DynamicObstacle.h>
#include <go_planner_msgs/DynamicObstacleArray.h>
#include "go_planner_perception/dynamic_tracker.hpp"

namespace {
struct Key {
  int x,y,z;
  bool operator==(const Key& other) const { return x==other.x&&y==other.y&&z==other.z; }
};
struct KeyHash {
  std::size_t operator()(const Key& k) const {
    std::uint64_t h=static_cast<std::uint32_t>(k.x)*0x9e3779b185ebca87ULL;
    h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y))*0xc2b2ae3d27d4eb4fULL;
    h^=static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.z))*0x165667b19e3779f9ULL;
    return static_cast<std::size_t>(h^(h>>32));
  }
};
struct Cell {
  std::array<double,3> sum{{0,0,0}};
  std::array<double,3> lo{{INFINITY,INFINITY,INFINITY}};
  std::array<double,3> hi{{-INFINITY,-INFINITY,-INFINITY}};
  unsigned count{0};
};
struct Cluster {std::array<double,3> center,radii;unsigned points;};
struct TrackRecord {go_planner_perception::DynamicTrack filter;
  go_planner_perception::HorizontalMotionEvidence motion;unsigned missed{0};};

class DynamicTrackerNode {
 public:
  DynamicTrackerNode():nh_(),pnh_("~"){
    const auto resolution=pnh_.param("cluster_voxel_m",.15);
    voxel_=std::clamp(resolution,.08,.30);
    base_height_=pnh_.param("base_height_m",.3921332061704855);
    cloud_sub_=nh_.subscribe("/cloud_registered",2,&DynamicTrackerNode::cloudCallback,this);
    odom_sub_=nh_.subscribe("/lio/odom",10,&DynamicTrackerNode::odomCallback,this);
    publisher_=nh_.advertise<go_planner_msgs::DynamicObstacleArray>("/planning/dynamic_obstacles",2);
    ROS_INFO("Sensor-only dynamic tracker publishes CV-filtered moving clusters; no truth input is subscribed.");
  }
 private:
  void odomCallback(const nav_msgs::OdometryConstPtr& msg){
    if(msg->header.frame_id!="world"||msg->child_frame_id!="base"||msg->header.stamp.isZero())return;
    odom_=*msg;have_odom_=true;
  }
  std::vector<Cluster> clusterCloud(const sensor_msgs::PointCloud2& cloud,double ground_z,
      double base_x,double base_y){
    std::unordered_map<Key,Cell,KeyHash> cells;cells.reserve(cloud.width*cloud.height/2+1);
    try{
      sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"x"),y(cloud,"y"),z(cloud,"z");
      for(std::size_t i=0;i<static_cast<std::size_t>(cloud.width)*cloud.height;++i,++x,++y,++z){
        if(!std::isfinite(*x)||!std::isfinite(*y)||!std::isfinite(*z))continue;
        // Remove the floor band and the robot's immediate base volume. This is
        // a clustering filter only; it does not create map-free evidence.
        if(*z<ground_z+.12||*z>ground_z+2.0)continue;
        if(std::hypot(*x-base_x,*y-base_y)<.48&&*z<ground_z+1.25)continue;
        const Key key{static_cast<int>(std::floor(*x/voxel_)),
          static_cast<int>(std::floor(*y/voxel_)),static_cast<int>(std::floor(*z/voxel_))};
        auto& cell=cells[key];const double p[3]={*x,*y,*z};
        for(int d=0;d<3;++d){cell.sum[d]+=p[d];cell.lo[d]=std::min(cell.lo[d],p[d]);cell.hi[d]=std::max(cell.hi[d],p[d]);}
        ++cell.count;
      }
    }catch(const std::runtime_error& e){ROS_WARN_THROTTLE(2.0,"dynamic tracker rejected cloud fields: %s",e.what());return {};}
    std::unordered_map<Key,std::size_t,KeyHash> ids;ids.reserve(cells.size());
    std::vector<Key> keys;keys.reserve(cells.size());for(const auto& entry:cells)keys.push_back(entry.first);
    std::sort(keys.begin(),keys.end(),[](const Key&a,const Key&b){
      return a.x!=b.x?a.x<b.x:(a.y!=b.y?a.y<b.y:a.z<b.z);});
    for(std::size_t i=0;i<keys.size();++i)ids.emplace(keys[i],i);
    std::vector<std::uint8_t> visited(keys.size(),0);std::vector<Cluster> clusters;
    std::deque<std::size_t> queue;
    for(std::size_t seed=0;seed<keys.size();++seed){if(visited[seed])continue;
      visited[seed]=1;queue.push_back(seed);std::array<double,3> sum{{0,0,0}},lo{{INFINITY,INFINITY,INFINITY}},hi{{-INFINITY,-INFINITY,-INFINITY}};
      unsigned count=0;std::size_t voxels=0;
      while(!queue.empty()){
        const auto index=queue.front();queue.pop_front();const auto& cell=cells.at(keys[index]);++voxels;count+=cell.count;
        for(int d=0;d<3;++d){sum[d]+=cell.sum[d];lo[d]=std::min(lo[d],cell.lo[d]);hi[d]=std::max(hi[d],cell.hi[d]);}
        for(int dz=-1;dz<=1;++dz)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx){
          if(!dx&&!dy&&!dz)continue;const Key next{keys[index].x+dx,keys[index].y+dy,keys[index].z+dz};
          const auto it=ids.find(next);if(it!=ids.end()&&!visited[it->second]){visited[it->second]=1;queue.push_back(it->second);}
        }
      }
      if(count<10||count>2500||voxels<2)continue;
      bool size_ok=true;const auto center=go_planner_perception::observedBoxCenter(lo,hi);std::array<double,3> radii{};
      // Point-density-weighted centroids move as the robot changes its view of
      // an otherwise static wall. Bounding midpoint removes density weighting;
      // shape and multi-frame motion gates below handle changing visibility.
      for(int d=0;d<3;++d){const double extent=hi[d]-lo[d];
        if(extent>.0&&extent>1.8)size_ok=false;radii[d]=std::clamp(extent*.5+.08,.12,.9);}
      if(size_ok)clusters.push_back({center,radii,count});
    }
    return clusters;
  }
  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& cloud){
    if(cloud->header.frame_id!="world"||cloud->header.stamp.isZero()||!have_odom_)return;
    const double age=(ros::Time::now()-odom_.header.stamp).toSec();
    const double cloud_age=(ros::Time::now()-cloud->header.stamp).toSec();
    if(age<-.01||age>.15||cloud_age<-.01||cloud_age>.20)return;
    const double stamp=cloud->header.stamp.toSec();
    if(last_stamp_&&stamp<=last_stamp_){tracks_.clear();last_stamp_=0.;return;}
    last_stamp_=stamp;
    const double bx=odom_.pose.pose.position.x,by=odom_.pose.pose.position.y;
    const double ground=odom_.pose.pose.position.z-base_height_;
    const auto clusters=clusterCloud(*cloud,ground,bx,by);
    for(auto& entry:tracks_)entry.second.missed++;
    struct Match {double distance;std::uint64_t track;std::size_t cluster;};
    std::vector<Match> matches;
    for(std::size_t i=0;i<clusters.size();++i)for(const auto& entry:tracks_){
      if(!go_planner_perception::compatibleTrackShape(entry.second.filter.radii,clusters[i].radii))continue;
      const double dt=stamp-entry.second.filter.stamp_s;if(dt<=0.||dt>.6)continue;
      const auto prediction=entry.second.filter.predict(dt);double d2=0.;
      for(int axis=0;axis<3;++axis){const double delta=clusters[i].center[axis]-prediction[axis];d2+=delta*delta;}
      if(d2<.75*.75)matches.push_back({d2,entry.first,i});
    }
    std::sort(matches.begin(),matches.end(),[](const Match&a,const Match&b){
      if(a.distance!=b.distance)return a.distance<b.distance;
      if(a.track!=b.track)return a.track<b.track;return a.cluster<b.cluster;});
    std::unordered_map<std::uint64_t,bool> assigned;std::vector<std::uint64_t> cluster_match(clusters.size(),0);
    for(const auto& match:matches)if(!assigned[match.track]&&!cluster_match[match.cluster]){
      assigned[match.track]=true;cluster_match[match.cluster]=match.track;}
    for(std::size_t index=0;index<clusters.size();++index){const auto& cluster=clusters[index];
      auto best=tracks_.find(cluster_match[index]);
      if(best==tracks_.end()){
        TrackRecord record;record.filter.id=next_id_++;record.filter.position=cluster.center;
        record.filter.radii=cluster.radii;record.filter.stamp_s=stamp;record.filter.confidence=.1;
        best=tracks_.emplace(record.filter.id,record).first;
      }else{
        try{best->second.filter.update(cluster.center,stamp);}catch(const std::invalid_argument&){continue;}
        for(int axis=0;axis<3;++axis)best->second.filter.radii[axis]=
            .7*best->second.filter.radii[axis]+.3*cluster.radii[axis];
      }
      best->second.motion.add(cluster.center,stamp);best->second.missed=0;
    }
    for(auto it=tracks_.begin();it!=tracks_.end();){
      if(it->second.missed>5||(stamp-it->second.filter.stamp_s)>.6)it=tracks_.erase(it);else ++it;
    }
    go_planner_msgs::DynamicObstacleArray output;output.header=cloud->header;
    for(const auto& entry:tracks_){const auto& track=entry.second.filter;
      const double speed=std::hypot(track.velocity[0],track.velocity[1]);
      if(track.confidence<.55||speed<.12||speed>3.0||entry.second.missed>1||!entry.second.motion.coherent())continue;
      const double dt=std::max(0.,stamp-track.stamp_s);
      const auto pos=dt>0.?track.predict(dt):track.position;
      go_planner_msgs::DynamicObstacle obstacle;obstacle.track_id=track.id;
      obstacle.center.x=pos[0];obstacle.center.y=pos[1];obstacle.center.z=pos[2];
      obstacle.velocity.x=track.velocity[0];obstacle.velocity.y=track.velocity[1];obstacle.velocity.z=track.velocity[2];
      obstacle.radii.x=track.radii[0];obstacle.radii.y=track.radii[1];obstacle.radii.z=track.radii[2];
      obstacle.confidence=track.confidence;obstacle.prediction_valid_for=ros::Duration(.6);
      output.obstacles.push_back(obstacle);
    }
    publisher_.publish(output);
    ROS_DEBUG_THROTTLE(2.0,"dynamic tracker clusters=%zu active_tracks=%zu emitted=%zu",
        clusters.size(),tracks_.size(),output.obstacles.size());
  }
  ros::NodeHandle nh_,pnh_;ros::Subscriber cloud_sub_,odom_sub_;ros::Publisher publisher_;
  nav_msgs::Odometry odom_;bool have_odom_{false};double voxel_{.15},last_stamp_{0.},base_height_{.3921332061704855};
  std::uint64_t next_id_{1};std::unordered_map<std::uint64_t,TrackRecord> tracks_;
};
}

int main(int argc,char** argv){ros::init(argc,argv,"go_planner_dynamic_tracker");DynamicTrackerNode node;ros::spin();return 0;}
