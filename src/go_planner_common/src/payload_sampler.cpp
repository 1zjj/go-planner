#include "go_planner_common/payload_sampler.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace go_planner_common {
namespace {
std::array<double, 3> read_vec3(const YAML::Node& node,
                               const std::array<double, 3>& fallback) {
  if (!node) return fallback;
  if (!node.IsSequence() || node.size() != 3)
    throw std::runtime_error("Expected a three-element YAML vector");
  return {node[0].as<double>(), node[1].as<double>(), node[2].as<double>()};
}

std::array<double, 3> rotate_rpy(const std::array<double, 3>& p,
                                const std::array<double, 3>& rpy) {
  const double cr=std::cos(rpy[0]), sr=std::sin(rpy[0]);
  const double cp=std::cos(rpy[1]), sp=std::sin(rpy[1]);
  const double cy=std::cos(rpy[2]), sy=std::sin(rpy[2]);
  return {{(cy*cp)*p[0] + (cy*sp*sr-sy*cr)*p[1] + (cy*sp*cr+sy*sr)*p[2],
           (sy*cp)*p[0] + (sy*sp*sr+cy*cr)*p[1] + (sy*sp*cr-cy*sr)*p[2],
           (-sp)*p[0] + (cp*sr)*p[1] + (cp*cr)*p[2]}};
}

double surface_area(const PayloadBox& b) {
  const auto& s=b.size;
  return 2.0*(s[0]*s[1]+s[0]*s[2]+s[1]*s[2]);
}

void add_point(std::vector<PayloadSurfacePoint>& out, const PayloadBox& box,
               std::size_t index, const std::array<double,3>& local,
               double radius, bool corner) {
  const auto rotated=rotate_rpy(local, box.rpy);
  PayloadSurfacePoint p;
  for (int i=0;i<3;++i) p.xyz[i]=box.center[i]+rotated[i];
  p.radius=radius; p.part_index=static_cast<std::uint32_t>(index);
  p.is_corner=corner; out.push_back(p);
}
}  // namespace

PayloadGeometry load_payload_yaml(const std::string& yaml_path,
                                  const std::string& payload_name) {
  const YAML::Node root=YAML::LoadFile(yaml_path);
  const YAML::Node entry=root[payload_name];
  if (!entry || !entry.IsMap())
    throw std::runtime_error("Payload not found in YAML: "+payload_name);
  PayloadGeometry result;
  result.name=payload_name;
  result.mount_xyz=read_vec3(entry["mount_xyz"], {{0,0,0}});
  result.mount_rpy=read_vec3(entry["mount_rpy"], {{0,0,0}});
  if (entry["mass_kg"]) result.mass_kg=entry["mass_kg"].as<double>();
  const YAML::Node parts=entry["parts"];
  if (!parts || !parts.IsSequence() || parts.size()==0)
    throw std::runtime_error("Payload has no parts: "+payload_name);
  for (const auto& part: parts) {
    PayloadBox box;
    box.center=read_vec3(part["center"], {{0,0,0}});
    box.size=read_vec3(part["size"], {{0,0,0}});
    box.rpy=read_vec3(part["rpy"], {{0,0,0}});
    for (double side:box.size) if (!(side>0.0))
      throw std::runtime_error("Payload box dimensions must be positive");
    result.boxes.push_back(box);
  }
  return result;
}

std::vector<PayloadSurfacePoint> sample_payload_surface(
    const PayloadGeometry& payload, std::size_t point_count,
    double point_radius) {
  if (payload.boxes.empty() || point_count < 8 || point_radius < 0.0)
    throw std::invalid_argument("Invalid payload surface sampling request");
  const std::size_t n=payload.boxes.size();
  const std::size_t corners=8*n;
  if (point_count < corners)
    throw std::invalid_argument("point_count cannot retain 8 corners per box");

  std::vector<std::size_t> allocation(n,8);
  const std::size_t remaining=point_count-corners;
  const double area_sum=std::accumulate(payload.boxes.begin(),payload.boxes.end(),0.0,
      [](double a,const PayloadBox& b){return a+surface_area(b);});
  std::vector<std::pair<double,std::size_t>> remainders;
  std::size_t assigned=0;
  for (std::size_t i=0;i<n;++i) {
    const double exact=remaining*surface_area(payload.boxes[i])/area_sum;
    const auto whole=static_cast<std::size_t>(std::floor(exact));
    allocation[i]+=whole; assigned+=whole;
    remainders.emplace_back(exact-whole,i);
  }
  std::sort(remainders.begin(),remainders.end(),[](auto a,auto b){
    if (a.first!=b.first) return a.first>b.first;
    return a.second<b.second;
  });
  for (std::size_t i=0;i<remaining-assigned;++i) ++allocation[remainders[i].second];

  std::vector<PayloadSurfacePoint> out; out.reserve(point_count);
  for (std::size_t part=0;part<n;++part) {
    const auto& b=payload.boxes[part];
    const std::array<double,3> h{{b.size[0]*0.5,b.size[1]*0.5,b.size[2]*0.5}};
    // Keep all eight AABB corners explicitly for conservative long-payload coverage.
    for (int mask=0;mask<8;++mask)
      add_point(out,b,part,{{(mask&1)?h[0]:-h[0],(mask&2)?h[1]:-h[1],
                            (mask&4)?h[2]:-h[2]}},point_radius,true);
    const std::size_t extra=allocation[part]-8;
    for (std::size_t j=0;j<extra;++j) {
      const std::size_t face=j%6;
      const double u=(static_cast<double>(j/6)+0.5)/
                     std::max(1.0,std::ceil(static_cast<double>(extra)/6.0));
      const double v=std::fmod((j+1)*0.6180339887498949,1.0);
      std::array<double,3> p{{(2*u-1)*h[0],(2*v-1)*h[1],(2*std::fmod(u+v,1.)-1)*h[2]}};
      switch(face) {
        case 0:p[0]=-h[0];break; case 1:p[0]=h[0];break;
        case 2:p[1]=-h[1];break; case 3:p[1]=h[1];break;
        case 4:p[2]=-h[2];break; default:p[2]=h[2];break;
      }
      add_point(out,b,part,p,point_radius,false);
    }
  }
  if (out.size()!=point_count)
    throw std::logic_error("Payload surface sampler returned unexpected count");
  return out;
}
}  // namespace go_planner_common
