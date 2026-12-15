#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <limits>
#include <queue>
#include <vector>

namespace go_planner_topology {
struct Grid2p5D {
  int nx{0},ny{0};double resolution{0.05},origin_x{0},origin_y{0};
  std::vector<float> ground_z;
  std::vector<std::uint8_t> observed,occupied,stair,support_valid;
  // Optional explicit exclusions for measured terrain that failed the slope /
  // support tests. Absence of a support measurement alone is NOT an exclusion.
  std::vector<std::uint8_t> terrain_blocked;
  bool valid()const{const auto n=static_cast<std::size_t>(nx)*ny;
    return nx>0&&ny>0&&resolution>0&&ground_z.size()==n&&observed.size()==n&&
      occupied.size()==n&&stair.size()==n&&support_valid.size()==n&&
      (terrain_blocked.empty()||terrain_blocked.size()==n);}
  std::size_t index(int x,int y)const{return static_cast<std::size_t>(y)*nx+x;}
};
inline bool guide_cell_known(const Grid2p5D& g,std::size_t i){
  // support-only cells may guide the advisory 2.5D search, but are not
  // converted into observed-free voxels and cannot authorize MPPI execution.
  return g.observed[i]||g.support_valid[i];
}
struct GridPose { int x{0},y{0},yaw_bin{0}; };
struct AstarBudget {
  // Zero means unlimited, for deterministic small offline comparisons. Online
  // callers must supply a finite budget; TIMEOUT is not geometric NO_PATH.
  std::size_t max_expansions{0};
  double max_wall_time_ms{0.};
};
enum class AstarStatus { INVALID_INPUT, NO_PATH, SUCCESS, TIMEOUT };
inline const char* astar_status_name(AstarStatus value) {
  switch(value){case AstarStatus::INVALID_INPUT:return "invalid_input";
    case AstarStatus::NO_PATH:return "no_path";case AstarStatus::SUCCESS:return "success";
    case AstarStatus::TIMEOUT:return "timeout";}
  return "invalid_input";
}
struct AstarResult { bool success{false};double cost{0};std::vector<GridPose> path;
  std::size_t unknown_path_cells{0};
  bool timed_out{false};AstarStatus status{AstarStatus::INVALID_INPUT};
  std::size_t expanded_nodes{0},footprint_evaluations{0},footprint_cache_hits{0};
  double compute_ms{0.}; };

inline bool terrain_transition_clear(const Grid2p5D& g,int ax,int ay,int bx,int by,
    double max_step_m,double max_slope_rad) {
  const auto a=g.index(ax,ay),b=g.index(bx,by);
  if(!g.terrain_blocked.empty()&&(g.terrain_blocked[a]||g.terrain_blocked[b]))return false;
  // Unknown height is not a zero-height measurement. This is advisory search,
  // not a support certificate; unknown traversal receives risk cost below.
  if(!g.support_valid[a]||!g.support_valid[b])return true;
  if(!std::isfinite(g.ground_z[a])||!std::isfinite(g.ground_z[b]))return false;
  const double dz=std::fabs(g.ground_z[b]-g.ground_z[a]);
  const double run=std::hypot(bx-ax,by-ay)*g.resolution;
  return dz<=max_step_m&&(run<=1e-9||std::atan2(dz,run)<=max_slope_rad);
}

struct FootprintCheck { bool clear{true};bool unknown{false}; };
inline FootprintCheck inspect_footprint(const Grid2p5D& g,int x,int y,int yaw_bin,
    double radius,double offset,double max_step_m,double max_slope_rad) {
  FootprintCheck result;
  const double yaw=2.*M_PI*yaw_bin/16.;
  for(double along:{-offset,offset}){
    const double cx=x+along*std::cos(yaw)/g.resolution;
    const double cy=y+along*std::sin(yaw)/g.resolution;
    const int cr=static_cast<int>(std::ceil(radius/g.resolution));
    for(int dy=-cr;dy<=cr;++dy)for(int dx=-cr;dx<=cr;++dx){
      if(dx*dx+dy*dy>cr*cr)continue;
      const int ix=static_cast<int>(std::floor(cx))+dx,iy=static_cast<int>(std::floor(cy))+dy;
      if(ix<0||iy<0||ix>=g.nx||iy>=g.ny)return {false,false};
      const auto i=g.index(ix,iy);
      if(g.occupied[i]||(!g.terrain_blocked.empty()&&g.terrain_blocked[i]))return {false,false};
      result.unknown|=!g.observed[i];
      // Check measured terrain under the full footprint, not only its centre.
      // Stair labels are annotations, never permission to bypass hard limits.
      if(ix+1<g.nx&&!terrain_transition_clear(g,ix,iy,ix+1,iy,max_step_m,max_slope_rad))return {false,false};
      if(iy+1<g.ny&&!terrain_transition_clear(g,ix,iy,ix,iy+1,max_step_m,max_slope_rad))return {false,false};
    }
  }
  return result;
}

inline bool footprint_clear(const Grid2p5D& g,int x,int y,int yaw_bin,
                           double radius=.25,double offset=.18) {
  return inspect_footprint(g,x,y,yaw_bin,radius,offset,.18,.45).clear;
}

inline AstarResult projected_astar(const Grid2p5D& g,GridPose start,GridPose goal,
    double max_step_m=.18,double max_slope_rad=.45,double radius=.25,double offset=.18,
    double unknown_cost_multiplier=4.,AstarBudget budget={}) {
  const auto started=std::chrono::steady_clock::now();AstarResult result;
  const auto elapsed=[&](){return std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-started).count();};
  const auto finish=[&](){result.compute_ms=elapsed();return result;};
  const auto time_expired=[&](){return budget.max_wall_time_ms>0.&&elapsed()>=budget.max_wall_time_ms;};
  const auto timeout=[&](){result.timed_out=true;result.status=AstarStatus::TIMEOUT;return finish();};
  if(!g.valid()||start.x<0||start.y<0||start.x>=g.nx||start.y>=g.ny||
      goal.x<0||goal.y<0||goal.x>=g.nx||goal.y>=g.ny||
      !std::isfinite(unknown_cost_multiplier)||unknown_cost_multiplier<1.||
      !std::isfinite(budget.max_wall_time_ms)||budget.max_wall_time_ms<0.||
      max_step_m<0.||max_slope_rad<0.||radius<0.||offset<0.)return finish();
  result.status=AstarStatus::NO_PATH;
  const auto count=static_cast<std::size_t>(g.nx)*g.ny*16;
  const auto encode=[&](GridPose p){return (static_cast<std::size_t>(p.y)*g.nx+p.x)*16+(p.yaw_bin&15);};
  const auto decode=[&](std::size_t id){GridPose p;p.yaw_bin=id%16;id/=16;p.x=id%g.nx;p.y=id/g.nx;return p;};
  struct Q {double f,g;std::size_t id;bool operator<(const Q& o)const{return f>o.f;}};
  std::priority_queue<Q> open;std::vector<double> costs(count,std::numeric_limits<double>::infinity());
  std::vector<std::size_t> parent(count,count);const auto sid=encode(start);
  std::vector<std::uint8_t> footprint_cache(count,0);
  const auto footprint=[&](GridPose p){const auto id=encode(p);auto& cached=footprint_cache[id];
    if(!cached){const auto check=inspect_footprint(g,p.x,p.y,p.yaw_bin,radius,offset,max_step_m,max_slope_rad);
      ++result.footprint_evaluations;cached=!check.clear?1:(check.unknown?3:2);}
    else ++result.footprint_cache_hits;
    return FootprintCheck{cached!=1,cached==3};};
  if(time_expired())return timeout();
  if(!footprint(start).clear)return finish();
  // Search reaches the goal XY with any feasible heading. If none can fit,
  // avoid exhausting every reachable heading state in the whole local map.
  bool goal_fits=false;
  for(int yaw=0;yaw<16;++yaw){if(time_expired())return timeout();
    if(footprint({goal.x,goal.y,yaw}).clear){goal_fits=true;break;}}
  if(!goal_fits)return finish();
  costs[sid]=0;open.push({0,0,sid});
  const int dxs[8]={1,1,0,-1,-1,-1,0,1},dys[8]={0,1,1,1,0,-1,-1,-1};
  std::size_t reached=count;
  while(!open.empty()){
    if(time_expired())return timeout();
    const auto top=open.top();open.pop();if(top.g!=costs[top.id])continue;
    const auto p=decode(top.id);if(p.x==goal.x&&p.y==goal.y){reached=top.id;break;}
    if(budget.max_expansions&&result.expanded_nodes>=budget.max_expansions)return timeout();
    ++result.expanded_nodes;
    auto relax=[&](GridPose q,double edge){const auto check=footprint(q);if(!check.clear)return;
      if(!terrain_transition_clear(g,p.x,p.y,q.x,q.y,max_step_m,max_slope_rad))return;
      const auto a=g.index(p.x,p.y),b=g.index(q.x,q.y);
      const double dz=g.support_valid[a]&&g.support_valid[b]?std::fabs(g.ground_z[b]-g.ground_z[a]):0.;
      const auto id=encode(q);const double next=top.g+edge*(check.unknown?unknown_cost_multiplier:1.)+dz;
      if(next<costs[id]){costs[id]=next;parent[id]=top.id;
        const double h=std::hypot(goal.x-q.x,goal.y-q.y)*g.resolution;
        open.push({next+h,next,id});}
    };
    for(int d=0;d<8;++d){GridPose q{p.x+dxs[d],p.y+dys[d],d*2};if(q.x<0||q.y<0||q.x>=g.nx||q.y>=g.ny)continue;
      // Unknown corners are costly advisory space, but occupied / excessive
      // terrain corners remain forbidden, including the complete footprint.
      if(d%2==1){const int sx=p.x+dxs[d],sy=p.y;const int tx=p.x,ty=p.y+dys[d];
        if(sx<0||tx<0||sy<0||ty<0||sx>=g.nx||tx>=g.nx||sy>=g.ny||ty>=g.ny)continue;
        if(!footprint({sx,sy,q.yaw_bin}).clear||!footprint({tx,ty,q.yaw_bin}).clear||
            !terrain_transition_clear(g,p.x,p.y,sx,sy,max_step_m,max_slope_rad)||
            !terrain_transition_clear(g,p.x,p.y,tx,ty,max_step_m,max_slope_rad)||
            !terrain_transition_clear(g,sx,sy,q.x,q.y,max_step_m,max_slope_rad)||
            !terrain_transition_clear(g,tx,ty,q.x,q.y,max_step_m,max_slope_rad))continue;}
      const double move=(d%2?1.41421356237:1.0)*g.resolution;relax(q,move);
    }
    // In-place yaw steps are available in open areas but still check swept footprint.
    for(int turn:{-1,1}){GridPose q{p.x,p.y,(p.yaw_bin+turn+16)%16};relax(q,0.04);}
  }
  if(reached==count)return finish();result.success=true;result.status=AstarStatus::SUCCESS;result.cost=costs[reached];
  for(auto id=reached;id!=count;id=parent[id]){result.path.push_back(decode(id));if(id==sid)break;}
  for(const auto p:result.path)if(footprint(p).unknown)++result.unknown_path_cells;
  std::reverse(result.path.begin(),result.path.end());return finish();
}
inline AstarResult projected_astar(const Grid2p5D& g,GridPose start,GridPose goal,AstarBudget budget) {
  return projected_astar(g,start,goal,.18,.45,.25,.18,4.,budget);
}
}  // namespace go_planner_topology
