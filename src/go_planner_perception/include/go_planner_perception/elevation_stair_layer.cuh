#pragma once
#include <algorithm>
#include <cstdint>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace go_planner_perception {
struct ElevationSample { float height{0.f}; float slope_rad{0.f}; bool valid{false}; };

inline bool is_continuous_stair(const std::vector<float>& heights,
    float max_step_m=0.18f,float min_rise_m=0.04f) {
  if (heights.size()<3) return false;
  int sign=0;float rise_sum=0.f;
  for(std::size_t i=1;i<heights.size();++i){
    const float delta=heights[i]-heights[i-1];
    if(std::fabs(delta)>max_step_m||std::fabs(delta)<min_rise_m)return false;
    const int current=(delta>0.f)?1:-1;
    if(sign&&current!=sign)return false;
    sign=current;rise_sum+=std::fabs(delta);
  }
  return sign!=0&&rise_sum>=2.f*min_rise_m;
}

inline bool valid_support_sample(const ElevationSample& sample,
    float max_slope_rad=0.45f) {
  return sample.valid&&std::isfinite(sample.height)&&
         std::isfinite(sample.slope_rad)&&std::fabs(sample.slope_rad)<=max_slope_rad;
}

// Time-accumulated 2.5D support layer. Coordinates are local grid cells and
// must be shifted with the matching 3D circular-map slide. This layer never
// modifies the 3D observed/free or occupancy evidence.
class ElevationStairLayer {
 public:
  ElevationStairLayer(int nx, int ny, float resolution)
      : nx_(nx), ny_(ny), resolution_(resolution),
        height_(checkedSize(nx, ny), 0.f), pending_height_(height_.size(), 0.f),
        confidence_(height_.size(), 0), pending_count_(height_.size(), 0),
        measured_(height_.size(), 0), stance_(height_.size(), 0) {
    if (!(resolution > 0.f)) throw std::invalid_argument("support resolution must be positive");
  }

  void slide(int dx, int dy) {
    std::vector<float> height(height_.size(), 0.f), pending(height_.size(), 0.f);
    std::vector<std::uint8_t> confidence(height_.size(), 0), pending_count(height_.size(), 0);
    std::vector<std::uint8_t> measured(height_.size(), 0), stance(height_.size(), 0);
    for (int y = 0; y < ny_; ++y) for (int x = 0; x < nx_; ++x) {
      const int old_x = x + dx, old_y = y + dy;
      if (old_x < 0 || old_y < 0 || old_x >= nx_ || old_y >= ny_) continue;
      const auto dst = index(x, y), src = index(old_x, old_y);
      height[dst] = height_[src]; pending[dst] = pending_height_[src];
      confidence[dst] = confidence_[src]; pending_count[dst] = pending_count_[src];
      measured[dst] = measured_[src]; stance[dst] = stance_[src];
    }
    height_.swap(height); pending_height_.swap(pending);
    confidence_.swap(confidence); pending_count_.swap(pending_count);
    measured_.swap(measured); stance_.swap(stance);
  }

  void observe(int x, int y, float z, unsigned points_in_cell = 1) {
    if (!inside(x, y) || !std::isfinite(z) || points_in_cell == 0) return;
    const auto id = index(x, y);
    if (!measured_[id]) {
      height_[id] = z; measured_[id] = 1; stance_[id] = 0;
      confidence_[id] = static_cast<std::uint8_t>(std::min(8u, points_in_cell));
      pending_count_[id] = 0;
      return;
    }
    if (std::fabs(height_[id] - z) <= 0.03f) {
      stance_[id] = 0;
      const unsigned weight = std::max(1u, static_cast<unsigned>(confidence_[id]));
      height_[id] = (height_[id] * weight + z * points_in_cell) /
          static_cast<float>(weight + points_in_cell);
      confidence_[id] = static_cast<std::uint8_t>(std::min(8u, weight + points_in_cell));
      pending_count_[id] = 0;
      return;
    }
    // A changed height is accepted only after repeated current scans, so a
    // single stray return cannot move a persistent tread to another surface.
    if (pending_count_[id] && std::fabs(pending_height_[id] - z) <= 0.03f)
      pending_count_[id] = static_cast<std::uint8_t>(std::min(2, pending_count_[id] + 1));
    else { pending_height_[id] = z; pending_count_[id] = 1; }
    if (pending_count_[id] >= 2) {
      height_[id] = z; confidence_[id] = static_cast<std::uint8_t>(std::min(8u, points_in_cell));
      stance_[id] = 0;measured_[id]=1;
      pending_count_[id] = 0;
    }
  }

  // Seed only the present stance footprint. This is support evidence from
  // the robot being physically settled, not a 3D free-space observation.
  void seedDualCylinderFootprint(float cx, float cy, float yaw, float ground_z,
      float cylinder_radius = 0.22f, float center_offset = 0.22f) {
    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(yaw) ||
        !std::isfinite(ground_z)) return;
    const float c = std::cos(yaw), s = std::sin(yaw);
    for (int side : {-1, 1}) {
      const float center_x = cx + side * center_offset * c;
      const float center_y = cy + side * center_offset * s;
      const int min_x = static_cast<int>(std::floor((center_x-cylinder_radius)/resolution_));
      const int max_x = static_cast<int>(std::floor((center_x+cylinder_radius)/resolution_));
      const int min_y = static_cast<int>(std::floor((center_y-cylinder_radius)/resolution_));
      const int max_y = static_cast<int>(std::floor((center_y+cylinder_radius)/resolution_));
      for (int y = min_y; y <= max_y; ++y) for (int x = min_x; x <= max_x; ++x) {
        if (!inside(x,y)) continue;
        const float px = (x + .5f) * resolution_ - center_x;
        const float py = (y + .5f) * resolution_ - center_y;
        if (px*px + py*py > cylinder_radius*cylinder_radius) continue;
        const auto id=index(x,y);
        if (!measured_[id]) { height_[id]=ground_z; stance_[id]=1; }
      }
    }
  }

  void materialize(std::vector<float>& height, std::vector<std::uint8_t>& valid,
      std::vector<std::uint8_t>& measured, std::vector<std::uint8_t>& stance,
      std::vector<std::uint8_t>& interpolated) const {
    height = height_; measured = measured_; stance = stance_;
    valid = measured_;
    for (std::size_t i=0; i<valid.size(); ++i) if (stance_[i]) valid[i]=1;
    interpolated.assign(height_.size(), 0);
    // Fill at most one 5 cm cell, based only on persistent measured cells.
    // Never feed newly interpolated cells back into this pass.
    const auto original_valid = valid;
    for (int y=0; y<ny_; ++y) for (int x=0; x<nx_; ++x) {
      const auto id=index(x,y); if (original_valid[id]) continue;
      float sum=0.f, minimum=std::numeric_limits<float>::infinity();
      float maximum=-std::numeric_limits<float>::infinity(); int count=0;
      const int dx[4]={-1,1,0,0},dy[4]={0,0,-1,1};
      for(int k=0;k<4;++k){const int xx=x+dx[k],yy=y+dy[k];
        if(!inside(xx,yy))continue;const auto neighbor=index(xx,yy);
        if(!measured_[neighbor])continue;
        sum+=height_[neighbor];minimum=std::min(minimum,height_[neighbor]);
        maximum=std::max(maximum,height_[neighbor]);++count;
      }
      if(count>=2&&maximum-minimum<=0.04f){
        height[id]=sum/count;valid[id]=1;interpolated[id]=1;
      }
    }
  }

  int nx() const { return nx_; }
  int ny() const { return ny_; }
  float resolution() const { return resolution_; }

 private:
  static std::size_t checkedSize(int nx,int ny){
    if(nx<=0||ny<=0)throw std::invalid_argument("support dimensions must be positive");
    return static_cast<std::size_t>(nx)*ny;
  }
  bool inside(int x,int y)const{return x>=0&&y>=0&&x<nx_&&y<ny_;}
  std::size_t index(int x,int y)const{return static_cast<std::size_t>(y)*nx_+x;}
  int nx_,ny_;float resolution_;
  std::vector<float> height_,pending_height_;
  std::vector<std::uint8_t> confidence_,pending_count_,measured_,stance_;
};
}  // namespace go_planner_perception
