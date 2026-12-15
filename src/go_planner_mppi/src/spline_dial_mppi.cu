#include "go_planner_mppi/spline_dial_mppi.cuh"
#include "go_planner_common/robot_kinematics.cuh"
#include <cuda_runtime.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>

namespace go_planner_mppi {
namespace {
using go_planner_common::Transform3d;
constexpr int kNoiseSize=kSplineKnots*kControlDim;
constexpr int kMaxDynamicObstacles=64;
struct DevicePoint {float x,y,z,r;};
struct DeviceEllipse {float x,y,z,vx,vy,rx,ry,hz,valid_for;};
struct DeviceMap {
  const std::uint8_t* observed;const std::uint8_t* esdf;const std::uint8_t* self_mask;
  const std::uint8_t* support_valid;const std::uint8_t* stair;
  const float* support_z;const float* support_roll;const float* support_pitch;
  int nx,ny,nz;float resolution,ox,oy,oz;
};
struct DeviceState {float x,y,yaw,z,roll,pitch,q[6];};
struct DeviceGoal {float x,y,z,yaw,q[6];};
struct DeviceTransform {float r[9],t[3];};
struct DeviceKinematics {DeviceTransform origins[6];};
struct DeviceLimits {float lower[6],upper[6],velocity[6];};
struct DeviceWeights {float noise[9],dt,horizon_s,temp,max_vx,max_reverse_vx,max_vy,max_wz,min_clearance;
  float soft_clearance_m,w_soft_clearance,min_self_clearance;
  float base_height,w_unknown,unknown_fraction_limit,unknown_max_speed;
  float goal_pos,goal_yaw,payload_progress,w_com_hinge,w_com_inertia,arm_goal,smoothness,w_vx,w_vy,w_wz,w_arm_vel,cold_vx,cold_wz;
  float w_esdf_openness,esdf_openness_gate_m,esdf_openness_delta_m;
  float w_arm_accel,w_arm_comfort,w_arm_limit_margin,arm_limit_margin_rad;
  float prev_arm_vel[6];
  float step_dt[kHorizonSteps],step_t[kHorizonSteps+1];
  std::uint32_t seed;std::uint8_t enable_mixed_priors,enable_reverse_prior,prefer_reverse,use_neutral_arm_seed;};
void check(cudaError_t e,const char* where){if(e!=cudaSuccess)
  throw std::runtime_error(std::string(where)+": "+cudaGetErrorString(e));}
template<class T> T* allocate(std::size_t n){T* p=nullptr;check(cudaMalloc(reinterpret_cast<void**>(&p),n*sizeof(T)),"cudaMalloc");return p;}
template<class T> void ensure_capacity(T*& pointer,std::size_t& capacity,std::size_t needed){
  if(capacity>=needed)return;
  if(pointer)check(cudaFree(pointer),"free undersized persistent buffer");
  pointer=allocate<T>(needed);capacity=needed;
}
std::size_t cells(const GridSnapshot& m){return static_cast<std::size_t>(m.nx)*m.ny*m.nz;}

struct DeviceBest;
struct DeviceFailureDiagnostics;
struct PersistentWorkspace {
  std::mutex mutex;
  DevicePoint *payload{nullptr};DeviceEllipse *ellipses{nullptr};DeviceBest *best{nullptr};
  DeviceFailureDiagnostics *diagnostics{nullptr};
  std::uint32_t *first_failure{nullptr};
  std::uint8_t *observed{nullptr},*esdf{nullptr},*self_mask{nullptr},*valid{nullptr},*speed_limited{nullptr};
  std::uint8_t *support_valid{nullptr},*stair{nullptr};
  float *noise{nullptr},*costs{nullptr},*clearance{nullptr},*nominal{nullptr},*unknown_fraction{nullptr};
  float *support_z{nullptr},*support_roll{nullptr},*support_pitch{nullptr};
  std::size_t payload_capacity{0},ellipse_capacity{0},sample_capacity{0};
  std::size_t cell_capacity{0},xy_capacity{0},noise_capacity{0};
  cudaEvent_t events[32]{};bool events_ready{false};
  ~PersistentWorkspace(){
    if(events_ready)for(auto event:events)cudaEventDestroy(event);
    cudaFree(payload);cudaFree(ellipses);cudaFree(best);cudaFree(diagnostics);cudaFree(first_failure);
    cudaFree(observed);cudaFree(esdf);cudaFree(self_mask);cudaFree(valid);cudaFree(speed_limited);cudaFree(unknown_fraction);
    cudaFree(support_valid);cudaFree(stair);cudaFree(noise);cudaFree(costs);cudaFree(clearance);
    cudaFree(nominal);cudaFree(support_z);cudaFree(support_roll);cudaFree(support_pitch);
  }
  void ensure_events(){if(events_ready)return;for(auto& event:events)
    check(cudaEventCreate(&event),"create persistent MPPI event");events_ready=true;}
};
PersistentWorkspace& workspace(){static PersistentWorkspace instance;return instance;}

__device__ std::uint32_t mix(std::uint32_t x){x^=x>>16;x*=0x7feb352du;x^=x>>15;x*=0x846ca68bu;x^=x>>16;return x;}
__device__ float uniform01(std::uint32_t x){return (mix(x)+1.f)/4294967297.f;}
__device__ float normal_sample(std::uint32_t seed){
  const float a=fmaxf(uniform01(seed),1.e-7f),b=uniform01(seed^0x9e3779b9u);
  return sqrtf(-2.f*logf(a))*cosf(6.28318530718f*b);
}
__device__ float wrap_angle(float a){while(a>3.14159265f)a-=6.2831853f;while(a< -3.14159265f)a+=6.2831853f;return a;}
__device__ float clampf(float v,float lo,float hi){return fminf(hi,fmaxf(lo,v));}
__host__ __device__ inline void world_gradient_to_body_rp(
    float gx,float gy,float yaw,float& roll,float& pitch){
  const float cy=::cosf(yaw),sy=::sinf(yaw);
  const float g_body_x=cy*gx+sy*gy;
  const float g_body_y=-sy*gx+cy*gy;
  pitch=-::atanf(g_body_x);
  roll=::atanf(g_body_y);
}
__device__ float spline_value(const float* sample_knots,int rollout,
    int step,int dim,int horizon,const DeviceWeights& weights){
  const float last_t=weights.step_t[horizon-1];
  const float frac=(last_t>1.e-6f)?(weights.step_t[step]/last_t):
      (static_cast<float>(step)/static_cast<float>(horizon-1));
  const float u=clampf(frac,0.f,1.f)*static_cast<float>(kSplineKnots-1);
  const int i=min(kSplineKnots-2,static_cast<int>(u));const float t=u-i,t2=t*t,t3=t2*t;
  const int i0=max(0,i-1),i1=i,i2=i+1,i3=min(kSplineKnots-1,i+2);
  const auto value=[&](int k){return sample_knots[rollout*kNoiseSize+k*kControlDim+dim];};
  const float p0=value(i0),p1=value(i1),p2=value(i2),p3=value(i3);
  return .5f*((2.f*p1)+(-p0+p2)*t+(2.f*p0-5.f*p1+4.f*p2-p3)*t2+
    (-p0+3.f*p1-3.f*p2+p3)*t3);
}

__device__ float lookup_clearance(const DeviceMap& map,float x,float y,float z,float radius,bool& known){
  const int ix=static_cast<int>(floorf((x-map.ox)/map.resolution));
  const int iy=static_cast<int>(floorf((y-map.oy)/map.resolution));
  const int iz=static_cast<int>(floorf((z-map.oz)/map.resolution));
  if(ix<0||iy<0||iz<0||ix>=map.nx||iy>=map.ny||iz>=map.nz){known=false;return -1.f;}
  const std::size_t id=(static_cast<std::size_t>(iz)*map.ny+iy)*map.nx+ix;
  // Self occupancy is not made free or observed. It is only a local semantic
  // exception for the exact modeled robot volume. Other in-window unknown
  // cells receive a separate risk cost; occupied-distance checks still apply.
  known=map.observed[id]!=0||(map.self_mask&&map.self_mask[id]!=0);
  return static_cast<float>(map.esdf[id])*.01f-radius;
}
__device__ bool query_support(const DeviceMap& map,float x,float y,float yaw,
    float& z,float& roll,float& pitch,float& normal_slope,bool& stair){
  if(!map.support_valid){normal_slope=0.f;return true;}
  const int ix=static_cast<int>(floorf((x-map.ox)/map.resolution));
  const int iy=static_cast<int>(floorf((y-map.oy)/map.resolution));
  if(ix<0||iy<0||ix>=map.nx||iy>=map.ny)return false;
  const auto id=static_cast<std::size_t>(iy)*map.nx+ix;
  if(!map.support_valid[id])return false;
  z=map.support_z[id];
  const float world_roll=map.support_roll[id],world_pitch=map.support_pitch[id];
  stair=map.stair[id]!=0;
  if(!isfinite(z)||!isfinite(world_roll)||!isfinite(world_pitch))return false;
  const float gx=-tanf(clampf(world_pitch,-1.5f,1.5f));
  const float gy=tanf(clampf(world_roll,-1.5f,1.5f));
  world_gradient_to_body_rp(gx,gy,yaw,roll,pitch);
  normal_slope=atanf(hypotf(gx,gy));
  return isfinite(roll)&&isfinite(pitch)&&isfinite(normal_slope);
}
DeviceTransform to_device_transform(const Transform3d& source){
  DeviceTransform out{};
  for(int r=0;r<3;++r){for(int c=0;c<3;++c)out.r[r*3+c]=static_cast<float>(source.v[r*4+c]);
    out.t[r]=static_cast<float>(source.v[r*4+3]);}
  return out;
}
__device__ DeviceTransform multiply_device(const DeviceTransform& a,const DeviceTransform& b){
  DeviceTransform c{};
  for(int r=0;r<3;++r)for(int k=0;k<3;++k)for(int col=0;col<3;++col)
    c.r[r*3+col]+=a.r[r*3+k]*b.r[k*3+col];
  for(int r=0;r<3;++r)c.t[r]=a.t[r]+a.r[r*3]*b.t[0]+a.r[r*3+1]*b.t[1]+a.r[r*3+2]*b.t[2];
  return c;
}
__device__ DeviceTransform base_transform(const DeviceState& state,float base_height){
  float sr,cr,sp,cp,sy,cy;sincosf(state.roll,&sr,&cr);sincosf(state.pitch,&sp,&cp);sincosf(state.yaw,&sy,&cy);
  DeviceTransform t{};
  t.r[0]=cy*cp;t.r[1]=cy*sp*sr-sy*cr;t.r[2]=cy*sp*cr+sy*sr;
  t.r[3]=sy*cp;t.r[4]=sy*sp*sr+cy*cr;t.r[5]=sy*sp*cr-cy*sr;
  t.r[6]=-sp;t.r[7]=cp*sr;t.r[8]=cp*cr;
  t.t[0]=state.x;t.t[1]=state.y;t.t[2]=state.z+base_height;
  return t;
}
__device__ void piper_fk_float(const DeviceState& state,const DeviceKinematics& model,
    DeviceTransform links[7]){
  links[0]={};links[0].r[0]=links[0].r[4]=links[0].r[8]=1.f;
  links[0].t[0]=.1934f;links[0].t[2]=.1038339833f;
  for(int i=0;i<6;++i){
    DeviceTransform t=multiply_device(links[i],model.origins[i]);
    float s,c;sincosf(state.q[i],&s,&c);
    DeviceTransform rz{};rz.r[0]=c;rz.r[1]=-s;rz.r[3]=s;rz.r[4]=c;rz.r[8]=1.f;
    links[i+1]=multiply_device(t,rz);
  }
}
__device__ void transform_point(const DeviceTransform& t,float x,float y,float z,
    float& ox,float& oy,float& oz){
  ox=t.r[0]*x+t.r[1]*y+t.r[2]*z+t.t[0];
  oy=t.r[3]*x+t.r[4]*y+t.r[5]*z+t.t[1];
  oz=t.r[6]*x+t.r[7]*y+t.r[8]*z+t.t[2];
}
__device__ void write_state_geometry(const DeviceState& state,const DeviceWeights& weights,
    const DeviceKinematics& model,const DeviceTransform& payload_mount,
    const DevicePoint* payload,int payload_count,float* geometry,
    float& payload_com_x,float& payload_com_y){
  const auto base_tf=base_transform(state,weights.base_height);
  int index=0;float bx,by,bz;
  for(int base_sample=0;base_sample<3;++base_sample){
    const float along=(base_sample-1)*.22f;transform_point(base_tf,along,0.f,0.f,bx,by,bz);
    geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=.26f;++index;}
  DeviceTransform links[7];piper_fk_float(state,model,links);
  const float link_radius[7]={.095f,.060f,.060f,.055f,.050f,.045f,.040f};
  DeviceTransform tool_world{};
  for(int i=0;i<7;++i){const auto world=multiply_device(base_tf,links[i]);
    if(i==6)tool_world=world;
    transform_point(world,0.f,0.f,0.f,bx,by,bz);
    geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=link_radius[i];++index;}
  const auto payload_tf=multiply_device(tool_world,payload_mount);
  payload_com_x=payload_tf.t[0];payload_com_y=payload_tf.t[1];
  for(int i=0;i<payload_count;++i){transform_point(payload_tf,payload[i].x,payload[i].y,payload[i].z,bx,by,bz);
    geometry[index*4]=bx;geometry[index*4+1]=by;geometry[index*4+2]=bz;geometry[index*4+3]=payload[i].r;++index;}
}
__device__ float check_sphere(const DeviceMap& map,float x,float y,float z,float radius,
    const DeviceEllipse* ellipses,int ellipse_count,int step,float time,float required_clearance,
    float start_static_min,bool& unknown,bool& safe,std::uint8_t& failure){
  bool known=false;float clearance=lookup_clearance(map,x,y,z,radius,known);
  unknown=!known;
  // Leaving the supplied world snapshot is not an in-window unknown risk.
  // No ESDF evidence exists there, so the candidate cannot be evaluated.
  // Static ESDF clearance rule:
  //   - step == 0 (immutable measured start): do not kill all rollouts on
  //     mild wall grazing/intrusion (>= -0.15 m); still hard-reject
  //     catastrophic base-center overlap (< -0.15 m).
  //   - Normal safe start (start_static_min >= required_clearance): enforce
  //     strict >= required_clearance (0.03 m) on every future step 1..horizon
  //     with zero negative-clearance tolerance.
  //   - Grazing / intruded start (start_static_min < required_clearance):
  //     only allow outward-pulling escape trajectories that never deepen
  //     penetration on step 1..3 (>= start_static_min - 0.002 m) and recover
  //     to >= min(required_clearance, start_static_min + 0.03 m) on step >= 4.
  constexpr float kCatastrophicStartClearance=-.15f;
  float static_hard_min=required_clearance;
  if(step==0){
    static_hard_min=kCatastrophicStartClearance;
  }else if(start_static_min<required_clearance){
    static_hard_min=(step<=3)?(start_static_min-.002f)
                             :fminf(required_clearance,start_static_min+.03f);
  }
  if(x<map.ox||y<map.oy||z<map.oz||x>=map.ox+map.nx*map.resolution||
      y>=map.oy+map.ny*map.resolution||z>=map.oz+map.nz*map.resolution){safe=false;failure=4;}
  else if(clearance<static_hard_min){safe=false;failure=3;}
  for(int i=0;i<ellipse_count;++i){const auto& e=ellipses[i];
    const float extra_t=fmaxf(0.f,time-e.valid_for);
    const float rx=fmaxf(e.rx+fabsf(e.vx)*extra_t,1.e-3f);
    const float ry=fmaxf(e.ry+fabsf(e.vy)*extra_t,1.e-3f);
    const float rz=fmaxf(e.hz,1.e-3f);
    const float dx=(x-(e.x+e.vx*time))/rx;
    const float dy=(y-(e.y+e.vy*time))/ry;
    const float dz=(z-e.z)/rz;
    const float norm=sqrtf(dx*dx+dy*dy+dz*dz);
    // A conservative distance bound, exact for a spherical obstacle. The
    // prior inflated-ellipse overlap test both omitted the 3 cm margin and
    // reported only static-map clearance in Candidate.predicted_clearance.
    const float axis=norm>=1.f?fminf(rx,fminf(ry,rz)):fmaxf(rx,fmaxf(ry,rz));
    const float dynamic_clearance=axis*(norm-1.f)-radius;
    clearance=fminf(clearance,dynamic_clearance);
    // At step 0..1, if the tracker's conservative inflation halo barely clips
    // the immutable current pose (while static ESDF is clear and no deep
    // penetration exists), allow step >= 2 escape trajectories to pull clear
    // rather than killing all 1024 rollouts and freezing in front of the box.
    const float dyn_hard_min=(step<=1)?-.05f:required_clearance;
    if(dynamic_clearance<dyn_hard_min){safe=false;if(!failure)failure=3;}
  }
  return clearance;
}

__device__ float prior_arm_rate(float target_q,float start_q,float horizon_s,float vel_limit){
  const float cap=fminf(.70f,vel_limit);
  return clampf((target_q-start_q)/horizon_s,-cap,cap);
}

__global__ void generate_samples_kernel(const float* nominal,float* sample_knots,int samples,
    const DeviceState start,const DeviceGoal goal,const DeviceWeights weights,
    const DeviceLimits limits,int horizon,std::uint32_t seed){
  const int count=samples*kNoiseSize;
  const int i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=count)return;
  const int sample=i/kNoiseSize,c=i%kNoiseSize,d=c%kControlDim;
  float lo,hi;
  if(d==0){lo=-weights.max_reverse_vx;hi=weights.max_vx;}
  else if(d==1){lo=-weights.max_vy;hi=weights.max_vy;}
  else if(d==2){lo=-weights.max_wz;hi=weights.max_wz;}
  else {lo=-limits.velocity[d-3];hi=limits.velocity[d-3];}
  bool has_noise=false;
  for(int j=0;j<kControlDim;++j)if(weights.noise[j]>0.f)has_noise=true;
  if(sample==0){sample_knots[i]=clampf(nominal[c],lo,hi);return;}
  const float z=normal_sample(seed^(sample*0x9e3779b9u)^(c*0x85ebca6bu));
  if(!weights.enable_mixed_priors||!has_noise||samples<16){
    sample_knots[i]=clampf(nominal[c]+z*weights.noise[d],lo,hi);return;
  }
  const int n_nominal=(samples*7)/10;
  if(sample<n_nominal){
    sample_knots[i]=clampf(nominal[c]+z*weights.noise[d],lo,hi);return;
  }
  const int rem=samples-n_nominal;
  const int n_pool_a=rem/3,n_pool_b=rem/3;
  const int pool_b_start=n_nominal+n_pool_a;
  const int pool_c_start=pool_b_start+n_pool_b;
  const float horizon_s=fmaxf(.1f,weights.horizon_s);
  // Verified self-collision-free 6-DOF postures spanning all 3 vertical workspace strata:
  //   - LOW  (0.775 m): kHomoLow, kLowRight
  //   - MID  (1.14~1.26 m): kMidCentered (q1=q4=0 tucked elbow), kMidSideRight (-Y), kMidSideLeft (+Y)
  //   - HIGH (1.64~1.82 m): kHomoVert, kVertPos, kVertNeg
  const float kVertPos[6]={-0.0870f, 1.4143f,-1.7817f, 0.3970f, 0.4873f, 1.2160f};
  const float kVertNeg[6]={-0.0967f, 1.4120f,-1.7795f, 0.4377f, 0.4950f,-1.9614f};
  const float kLowRight[6]={-0.5784f, 0.0800f,-0.0800f, 1.5355f,-0.9888f, 1.5168f};
  const float kHomoLow[6]={
      static_cast<float>(go_planner_common::kHomotopicLowLongArm[0]),
      static_cast<float>(go_planner_common::kHomotopicLowLongArm[1]),
      static_cast<float>(go_planner_common::kHomotopicLowLongArm[2]),
      static_cast<float>(go_planner_common::kHomotopicLowLongArm[3]),
      static_cast<float>(go_planner_common::kHomotopicLowLongArm[4]),
      static_cast<float>(go_planner_common::kHomotopicLowLongArm[5])};
  const float kHomoVert[6]={
      static_cast<float>(go_planner_common::kHomotopicVertArm[0]),
      static_cast<float>(go_planner_common::kHomotopicVertArm[1]),
      static_cast<float>(go_planner_common::kHomotopicVertArm[2]),
      static_cast<float>(go_planner_common::kHomotopicVertArm[3]),
      static_cast<float>(go_planner_common::kHomotopicVertArm[4]),
      static_cast<float>(go_planner_common::kHomotopicVertArm[5])};
  const float kMidCentered[6]={
      static_cast<float>(go_planner_common::kMidHeightCenteredArm[0]),
      static_cast<float>(go_planner_common::kMidHeightCenteredArm[1]),
      static_cast<float>(go_planner_common::kMidHeightCenteredArm[2]),
      static_cast<float>(go_planner_common::kMidHeightCenteredArm[3]),
      static_cast<float>(go_planner_common::kMidHeightCenteredArm[4]),
      static_cast<float>(go_planner_common::kMidHeightCenteredArm[5])};
  const float kMidSideRight[6]={
      static_cast<float>(go_planner_common::kMidHeightSideRightArm[0]),
      static_cast<float>(go_planner_common::kMidHeightSideRightArm[1]),
      static_cast<float>(go_planner_common::kMidHeightSideRightArm[2]),
      static_cast<float>(go_planner_common::kMidHeightSideRightArm[3]),
      static_cast<float>(go_planner_common::kMidHeightSideRightArm[4]),
      static_cast<float>(go_planner_common::kMidHeightSideRightArm[5])};
  const float kMidSideLeft[6]={
      static_cast<float>(go_planner_common::kMidHeightSideLeftArm[0]),
      static_cast<float>(go_planner_common::kMidHeightSideLeftArm[1]),
      static_cast<float>(go_planner_common::kMidHeightSideLeftArm[2]),
      static_cast<float>(go_planner_common::kMidHeightSideLeftArm[3]),
      static_cast<float>(go_planner_common::kMidHeightSideLeftArm[4]),
      static_cast<float>(go_planner_common::kMidHeightSideLeftArm[5])};
  const float kNeutralVert[6]={
      static_cast<float>(go_planner_common::kNeutralVertArm[0]),
      static_cast<float>(go_planner_common::kNeutralVertArm[1]),
      static_cast<float>(go_planner_common::kNeutralVertArm[2]),
      static_cast<float>(go_planner_common::kNeutralVertArm[3]),
      static_cast<float>(go_planner_common::kNeutralVertArm[4]),
      static_cast<float>(go_planner_common::kNeutralVertArm[5])};
  const float kLowLeft[6]={
      static_cast<float>(go_planner_common::kLowLeftMirrorArm[0]),
      static_cast<float>(go_planner_common::kLowLeftMirrorArm[1]),
      static_cast<float>(go_planner_common::kLowLeftMirrorArm[2]),
      static_cast<float>(go_planner_common::kLowLeftMirrorArm[3]),
      static_cast<float>(go_planner_common::kLowLeftMirrorArm[4]),
      static_cast<float>(go_planner_common::kLowLeftMirrorArm[5])};
  float base_u=0.f,noise_scale=1.f;
  if(sample<pool_b_start){
    // Pool A (10%): A* cruise + multi-height (low / mid-centered / mid-side / vertical) tuck-then-go priors.
    const int local=sample-n_nominal,variant=local%12;
    const int knot=c/kControlDim;
    const bool clean=local<12;
    const bool tuck_then_go=(variant==2||variant==3||variant==7||variant==9);
    if(d==0)base_u=(tuck_then_go&&knot<2)?0.f:weights.cold_vx;
    else if(d==1)base_u=0.f;
    else if(d==2)base_u=(tuck_then_go&&knot<2)?0.f:weights.cold_wz;
    else {
      const int j=d-3;float target_q=goal.q[j];
      if(weights.use_neutral_arm_seed){
        // De-biased 100% left-right symmetric neutral prior bank (zero right bias).
        if(variant==0||variant==2)target_q=kMidCentered[j];
        else if(variant==1||variant==3)target_q=kNeutralVert[j];
        else if(variant==4)target_q=kMidSideLeft[j];
        else if(variant==5)target_q=kMidSideRight[j];
        else if(variant==6)target_q=kLowLeft[j];
        else if(variant==7)target_q=kLowRight[j];
        else if(variant==8)target_q=kVertPos[j];
        else if(variant==9)target_q=kVertNeg[j];
        else target_q=goal.q[j];
      }else{
        if(variant==0||variant==2)target_q=kHomoLow[j];
        else if(variant==1||variant==3)target_q=kHomoVert[j];
        else if(variant==4||variant==7)target_q=kMidCentered[j];
        else if(variant==5)target_q=kMidSideRight[j];
        else if(variant==6)target_q=kMidSideLeft[j];
        else if(variant==8||variant==9)target_q=kVertPos[j];
        else if(variant==10)target_q=kVertNeg[j];
        else if(variant==11)target_q=kLowRight[j];
      }
      base_u=prior_arm_rate(target_q,start.q[j],horizon_s,limits.velocity[j]);
    }
    noise_scale=clean?0.f:(d<3?.5f:1.f);
  }else if(sample<pool_c_start){
    // Pool B (10%): emergency stop (vx=vy=wz=0) + multi-height (low / mid / vertical) avoidance.
    const int local=sample-pool_b_start,variant=local%9;
    const bool clean=local<9;
    if(d<3){base_u=0.f;noise_scale=0.f;}
    else {
      const int j=d-3;float target_q=start.q[j];
      if(weights.use_neutral_arm_seed){
        if(variant==1)target_q=kMidCentered[j];
        else if(variant==2)target_q=kNeutralVert[j];
        else if(variant==3)target_q=kMidSideLeft[j];
        else if(variant==4)target_q=kMidSideRight[j];
        else if(variant==5)target_q=kLowLeft[j];
        else if(variant==6)target_q=kLowRight[j];
        else if(variant==7)target_q=kVertPos[j];
        else if(variant==8)target_q=kVertNeg[j];
      }else{
        if(variant==1)target_q=kVertPos[j];
        else if(variant==2)target_q=kHomoVert[j];
        else if(variant==3)target_q=kHomoLow[j];
        else if(variant==4)target_q=kMidCentered[j];
        else if(variant==5)target_q=kMidSideRight[j];
        else if(variant==6)target_q=kMidSideLeft[j];
        else if(variant==7)target_q=kLowRight[j];
        else if(variant==8)target_q=kVertNeg[j];
      }
      base_u=prior_arm_rate(target_q,start.q[j],horizon_s,limits.velocity[j]);
      noise_scale=clean?0.f:1.3f;
    }
  }else if(weights.enable_reverse_prior&&weights.max_reverse_vx>1.e-4f){
    // Pool C (10%, gated): emergency reverse + multi-height retract/escape for backtrack or dynamics.
    const int local=sample-pool_c_start,variant=local%7;
    const bool clean=local<7;
    if(d==0){
      const float rev=weights.max_reverse_vx;
      base_u=(variant<4)?-fminf(rev,fmaxf(.14f,.90f*rev)):-fminf(rev,fmaxf(.12f,.80f*rev));
    }
    else if(d==1)base_u=0.f;
    else if(d==2)base_u=0.f;
    else {
      const int j=d-3;float target_q=start.q[j];
      if(weights.use_neutral_arm_seed){
        if(variant==0)target_q=kMidCentered[j];
        else if(variant==1)target_q=kNeutralVert[j];
        else if(variant==2)target_q=kMidSideLeft[j];
        else if(variant==3)target_q=kMidSideRight[j];
        else if(variant==4)target_q=kLowLeft[j];
        else if(variant==5)target_q=kLowRight[j];
        else if(variant==6)target_q=goal.q[j];
      }else{
        if(variant==0)target_q=kHomoLow[j];
        else if(variant==1)target_q=kHomoVert[j];
        else if(variant==2)target_q=kMidCentered[j];
        else if(variant==3)target_q=kMidSideRight[j];
        else if(variant==4)target_q=kMidSideLeft[j];
        else if(variant==5)target_q=kVertPos[j];
        else if(variant==6)target_q=kLowRight[j];
      }
      base_u=prior_arm_rate(target_q,start.q[j],horizon_s,limits.velocity[j]);
    }
    noise_scale=clean?0.f:(d<3?.5f:1.2f);
  }else{
    // Normal forward navigation: disable blind reverse priors; reuse budget for nominal exploration.
    sample_knots[i]=clampf(nominal[c]+z*weights.noise[d],lo,hi);return;
  }
  sample_knots[i]=clampf(base_u+z*weights.noise[d]*noise_scale,lo,hi);
}

struct DeviceBest {
  float cost,clearance,unknown_fraction;
  std::uint32_t valid,speed_limited;
  float controls[kHorizonSteps*kControlDim];
};
struct DeviceFailureDiagnostics {
  std::uint32_t unknown, no_support, below_clearance, other, self_collision;
  std::uint32_t best_sample, best_code;
  std::uint32_t nominal_valid,nominal_first_code;
  float best_cost;
};

// One block owns one candidate. Thread 0 integrates the complete 9D rollout
// and writes all per-step FK geometry to shared memory. Threads then check
// space-time samples independently and reduce once, avoiding per-step barriers.
// Single kernel launch per iteration: only blocks whose unknown_fraction exceeds
// the threshold AND whose planar speed exceeded unknown_max_speed perform an
// in-kernel speed-limited re-integration and full re-check.
__global__ void rollout_kernel(const float* sample_knots,const DeviceMap map,
  const DevicePoint* payload,int payload_count,const DeviceEllipse* ellipses,int ellipse_count,
  const DeviceState start,const DeviceGoal goal,const DeviceTransform payload_mount,
  const DeviceKinematics model,const DeviceLimits limits,
  const DeviceWeights weights,int samples,int horizon,float* costs,float* minimum_clearance,
  std::uint8_t* valid,std::uint32_t* first_failure,float* unknown_fraction,
  std::uint8_t* speed_limited){
  const int sample=blockIdx.x;if(sample>=samples)return;
  constexpr int kWarps=128/32;
  const int geometry_count=10+payload_count;
  const int total_items=(horizon+1)*geometry_count;
  extern __shared__ float sphere_data[];
  __shared__ DeviceState state;
  __shared__ float path_total,last_payload_x,last_payload_y,start_static_min,warp_min[kWarps],warp_penalty[kWarps],warp_soft[kWarps],warp_openness[kWarps];
  __shared__ int path_bad,warp_bad[kWarps],warp_unknown[kWarps],exceeded_speed,need_recheck;
  for(int pass=0;pass<2;++pass){
    const bool limit_unknown_speed=(pass==1);
    if(pass==1&&!need_recheck)break;
    if(threadIdx.x==0){
      state=start;path_total=0.f;path_bad=0;exceeded_speed=0;need_recheck=0;
      first_failure[sample]=0xffffffffu;
      speed_limited[sample]=limit_unknown_speed?1:0;
      // State zero is the measured start. Measure its immutable minimum static
      // ESDF clearance before checking future steps so safe starts enforce
      // strict >= 0.03 m on step 1..horizon while intruded starts can escape.
      float payload_com_x=state.x,payload_com_y=state.y;
      write_state_geometry(state,weights,model,payload_mount,payload,payload_count,sphere_data,
          payload_com_x,payload_com_y);
      float s_min=10.f;
      for(int gi=0;gi<geometry_count;++gi){
        const auto* sp=sphere_data+gi*4;
        if(sp[0]>=map.ox&&sp[1]>=map.oy&&sp[2]>=map.oz&&
            sp[0]<map.ox+map.nx*map.resolution&&
            sp[1]<map.oy+map.ny*map.resolution&&
            sp[2]<map.oz+map.nz*map.resolution){
          bool known_unused=false;
          s_min=fminf(s_min,lookup_clearance(map,sp[0],sp[1],sp[2],sp[3],known_unused));
        }
      }
      start_static_min=s_min;
      last_payload_x=payload_com_x;last_payload_y=payload_com_y;
      float previous[9]={0.f};
      if(weights.w_arm_accel>0.f){
        for(int j=0;j<6;++j)previous[3+j]=weights.prev_arm_vel[j];
      }
      for(int step=0;step<horizon;++step){
        const float sdt=weights.step_dt[step];
        const float previous_x=state.x,previous_y=state.y,previous_z=state.z;
        float u[9];for(int d=0;d<9;++d)u[d]=spline_value(sample_knots,sample,step,d,horizon,weights);
        u[0]=clampf(u[0],-weights.max_reverse_vx,weights.max_vx);u[1]=clampf(u[1],-weights.max_vy,weights.max_vy);
        u[2]=clampf(u[2],-weights.max_wz,weights.max_wz);
        const float speed=hypotf(u[0],u[1]);
        if(speed>weights.unknown_max_speed){
          exceeded_speed=1;
          if(limit_unknown_speed){const float scale=weights.unknown_max_speed/speed;u[0]*=scale;u[1]*=scale;}
        }
        for(int j=0;j<6;++j){u[3+j]=clampf(u[3+j],-limits.velocity[j],limits.velocity[j]);
          const float next=state.q[j]+u[3+j]*sdt;
          if(next<limits.lower[j]||next>limits.upper[j]){path_total+=100.f+25.f*fabsf(next-clampf(next,limits.lower[j],limits.upper[j]));path_bad=1;
            atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+4));}
          state.q[j]=clampf(next,limits.lower[j],limits.upper[j]);}
        const float c=cosf(state.yaw),s=sinf(state.yaw);
        state.x+=(c*u[0]-s*u[1])*sdt;state.y+=(s*u[0]+c*u[1])*sdt;
        state.yaw=wrap_angle(state.yaw+u[2]*sdt);
        float support_z=state.z,support_roll=state.roll,support_pitch=state.pitch,normal_slope=0.f;bool stair=false;
        if(!query_support(map,state.x,state.y,state.yaw,support_z,support_roll,support_pitch,normal_slope,stair)){
          path_total+=500.f;path_bad=1;
          atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+2));
        }else if(map.support_valid){
          const int previous_ix=static_cast<int>(floorf((previous_x-map.ox)/map.resolution));
          const int previous_iy=static_cast<int>(floorf((previous_y-map.oy)/map.resolution));
          const int current_ix=static_cast<int>(floorf((state.x-map.ox)/map.resolution));
          const int current_iy=static_cast<int>(floorf((state.y-map.oy)/map.resolution));
          const float cell_run=hypotf(static_cast<float>(current_ix-previous_ix),
              static_cast<float>(current_iy-previous_iy))*map.resolution;
          float previous_support_z=previous_z;
          if(previous_ix>=0&&previous_iy>=0&&previous_ix<map.nx&&previous_iy<map.ny){
            const auto previous_id=static_cast<std::size_t>(previous_iy)*map.nx+previous_ix;
            if(map.support_valid[previous_id])previous_support_z=map.support_z[previous_id];
          }
          const float terrain_rise=fabsf(support_z-previous_support_z);
          const float edge_slope=cell_run>1.e-6f?atan2f(terrain_rise,cell_run):0.f;
          // Allow wheel-leg traversable cable ramps / speed bumps (<= 3.5 cm) across a single 5 cm
          // cell without tripping the discrete edge_slope > 0.45 rad gate, while keeping strict
          // normal_slope <= 0.45 rad and >= 4 cm step/curb rejection intact.
          const bool small_traversable_bump=(terrain_rise<=.035f&&fabsf(support_z-previous_z)<=.035f);
          if(fabsf(support_z-previous_z)>.18f||terrain_rise>.18f||
              (!small_traversable_bump&&edge_slope>.45f)||normal_slope>.45f){path_total+=250.f;path_bad=1;
            atomicMin(first_failure+sample,static_cast<std::uint32_t>(((step+1)*(geometry_count+1))*16+2));}
          state.z=support_z;state.roll=support_roll;state.pitch=support_pitch;
        }
        if(weights.w_arm_accel>0.f){
          const float inv_sdt=1.f/fmaxf(.02f,sdt);
          float acc_sq=0.f;
          for(int j=0;j<6;++j){
            const float ddq=(u[3+j]-previous[3+j])*inv_sdt;
            acc_sq+=ddq*ddq;
          }
          path_total+=weights.w_arm_accel*acc_sq*sdt;
        }
        for(int d=0;d<9;++d){path_total+=weights.smoothness*(u[d]-previous[d])*(u[d]-previous[d]);previous[d]=u[d];}
        if(weights.w_arm_limit_margin>0.f){
          const float lm=weights.arm_limit_margin_rad;
          float lim_pen=0.f;
          for(int j=0;j<6;++j){
            const float ex_lo=fmaxf(0.f,(limits.lower[j]+lm)-state.q[j]);
            const float ex_hi=fmaxf(0.f,state.q[j]-(limits.upper[j]-lm));
            lim_pen+=ex_lo*ex_lo+ex_hi*ex_hi;
          }
          path_total+=weights.w_arm_limit_margin*lim_pen*sdt;
        }
        if(weights.w_arm_comfort>0.f){
          constexpr float kComfQ[6]={0.f,0.3731f,-1.0261f,0.f,-0.8040f,1.5708f};
          constexpr float kComfW[6]={1.6f,0.45f,0.45f,1.6f,0.45f,0.80f};
          float comf_pen=0.f;
          for(int j=0;j<6;++j){
            const float dq=state.q[j]-kComfQ[j];
            comf_pen+=kComfW[j]*dq*dq;
          }
          path_total+=weights.w_arm_comfort*comf_pen*sdt;
        }

        float* step_geometry=sphere_data+static_cast<std::size_t>(step+1)*geometry_count*4;
        write_state_geometry(state,weights,model,payload_mount,payload,payload_count,step_geometry,
            payload_com_x,payload_com_y);
        last_payload_x=payload_com_x;last_payload_y=payload_com_y;
        const float remaining=hypotf(goal.x-state.x,goal.y-state.y);
        path_total+=weights.goal_pos*remaining*remaining*sdt;
        if(payload_count>0&&weights.payload_progress>0.f){
          const float payload_rem=hypotf(goal.x-payload_com_x,goal.y-payload_com_y);
          path_total+=weights.payload_progress*weights.goal_pos*payload_rem*payload_rem*sdt;
        }
        if(payload_count>0&&(weights.w_com_hinge>0.f||weights.w_com_inertia>0.f)){
          const float cy_post=cosf(state.yaw),sy_post=sinf(state.yaw);
          const float rel_x=payload_com_x-state.x,rel_y=payload_com_y-state.y;
          const float x_base=cy_post*rel_x+sy_post*rel_y;
          const float y_base=-sy_post*rel_x+cy_post*rel_y;
          if(weights.w_com_hinge>0.f){
            const float ex=fmaxf(0.f,fabsf(x_base)-.25f);
            const float ey=fmaxf(0.f,fabsf(y_base)-.15f);
            path_total+=weights.w_com_hinge*(ex*ex+ey*ey)*sdt;
          }
          if(weights.w_com_inertia>0.f){
            path_total+=weights.w_com_inertia*(x_base*x_base+y_base*y_base)*u[2]*u[2]*sdt;
          }
        }
        path_total+=weights.w_vx*u[0]*u[0]+weights.w_vy*u[1]*u[1]+weights.w_wz*u[2]*u[2];
        if(weights.w_arm_vel>0.f){
          float arm_vel_sq=0.f;
          for(int j=0;j<6;++j)arm_vel_sq+=u[3+j]*u[3+j];
          path_total+=weights.w_arm_vel*arm_vel_sq*sdt;
        }
      }
    }
    __syncthreads();
    float local_min=10.f,local_penalty=0.f,local_soft=0.f,local_openness=0.f;int local_bad=0,local_unknown=0;
    for(int flat=threadIdx.x;flat<total_items;flat+=blockDim.x){
      const int step=flat/geometry_count;
      const int i=flat-step*geometry_count;
      const float* step_geometry=sphere_data+static_cast<std::size_t>(step)*geometry_count*4;
      bool sphere_safe=true,unknown=false;std::uint8_t failure=0;const auto* p=step_geometry+i*4;
      const float clearance=check_sphere(map,p[0],p[1],p[2],p[3],ellipses,ellipse_count,
          step,weights.step_t[step],weights.min_clearance,start_static_min,unknown,sphere_safe,failure);
      if(unknown)++local_unknown;
      local_min=fminf(local_min,clearance);
      if(clearance<weights.min_clearance){
        if(step>0){
          local_penalty+=200.f+1500.f*(weights.min_clearance-clearance);
        }
      }else if(clearance<weights.soft_clearance_m){
        const float margin=weights.soft_clearance_m-clearance;
        local_soft+=margin*margin;
      }
      if(weights.w_esdf_openness>0.f&&step>0&&i>=3&&clearance>=weights.min_clearance&&
          clearance<weights.esdf_openness_gate_m){
        const float gate=weights.esdf_openness_gate_m;
        const float u_g=clampf((gate-clearance)/fmaxf(.05f,gate-weights.min_clearance),0.f,1.f);
        const float gate_s=u_g*u_g*(3.f-2.f*u_g);
        const float d=weights.esdf_openness_delta_m;
        const float c_fb=clampf(clearance,0.f,gate);
        auto sample_nbr=[&](float nx,float ny,float nz){
          bool kn=false;
          const float cn=lookup_clearance(map,nx,ny,nz,p[3],kn);
          if(!kn&&cn<0.f)return c_fb;
          return clampf(cn,0.f,gate);
        };
        const float c_px=sample_nbr(p[0]+d,p[1],p[2]);
        const float c_mx=sample_nbr(p[0]-d,p[1],p[2]);
        const float c_py=sample_nbr(p[0],p[1]+d,p[2]);
        const float c_my=sample_nbr(p[0],p[1]-d,p[2]);
        const float c_pz=sample_nbr(p[0],p[1],p[2]+d);
        const float c_mz=sample_nbr(p[0],p[1],p[2]-d);
        const float nbr_mean=(c_px+c_mx+c_py+c_my+c_pz+c_mz)*(1.f/6.f);
        const float gx=c_px-c_mx,gy=c_py-c_my,gz=c_pz-c_mz;
        const float grad_mag=fminf(sqrtf(gx*gx+gy*gy+gz*gz)/(2.f*fmaxf(.05f,d)),1.f);
        const float deficit=fmaxf(0.f,gate-nbr_mean)/gate;
        local_openness+=gate_s*(deficit*deficit+0.25f*deficit*grad_mag);
      }
      // Basic payload-to-base/proximal-link self-collision check (excludes distal link5/link6).
      // Squared-distance gate is algebraically identical and avoids ~20M sqrtf calls per solve.
      if(i>=10&&weights.min_self_clearance>0.f){
        for(int j=0;j<8;++j){
          const auto* b=step_geometry+j*4;
          const float sdx=p[0]-b[0],sdy=p[1]-b[1],sdz=p[2]-b[2];
          const float rad_sum=p[3]+b[3];
          const float thresh=rad_sum+weights.min_self_clearance;
          const float d2=sdx*sdx+sdy*sdy+sdz*sdz;
          if(d2<thresh*thresh){
            const float self_dist=sqrtf(d2)-rad_sum;
            // Never permanently lock out all 512 rollouts at step==0 when physical arm
            // compliance grazes the 2 cm self-clearance halo without actual intersection;
            // still strictly reject true overlap (self_dist < 0) and all future steps (step > 0).
            if(step>0||self_dist<0.f){
              sphere_safe=false;
              if(!failure)failure=5;
            }
            local_penalty+=120.f+300.f*(weights.min_self_clearance-self_dist);
          }
        }
      }
      if(!sphere_safe)++local_bad;
      if(failure)atomicMin(first_failure+sample,
          static_cast<std::uint32_t>((step*(geometry_count+1)+(i+1))*16+failure));
    }
    const int lane=threadIdx.x&31,warp=threadIdx.x>>5;
    for(int offset=16;offset>0;offset>>=1){
      local_min=fminf(local_min,__shfl_down_sync(0xffffffff,local_min,offset));
      local_penalty+=__shfl_down_sync(0xffffffff,local_penalty,offset);
      local_soft+=__shfl_down_sync(0xffffffff,local_soft,offset);
      local_openness+=__shfl_down_sync(0xffffffff,local_openness,offset);
      local_bad+=__shfl_down_sync(0xffffffff,local_bad,offset);
      local_unknown+=__shfl_down_sync(0xffffffff,local_unknown,offset);
    }
    if(lane==0){warp_min[warp]=local_min;warp_penalty[warp]=local_penalty;warp_soft[warp]=local_soft;warp_openness[warp]=local_openness;warp_bad[warp]=local_bad;warp_unknown[warp]=local_unknown;}
    __syncthreads();
    if(warp==0){
      float m=lane<kWarps?warp_min[lane]:10.f;
      float p=lane<kWarps?warp_penalty[lane]:0.f;
      float soft=lane<kWarps?warp_soft[lane]:0.f;
      float openness=lane<kWarps?warp_openness[lane]:0.f;
      int b=lane<kWarps?warp_bad[lane]:0;
      int unknown=lane<kWarps?warp_unknown[lane]:0;
      for(int offset=16;offset>0;offset>>=1){
        m=fminf(m,__shfl_down_sync(0xffffffff,m,offset));
        p+=__shfl_down_sync(0xffffffff,p,offset);soft+=__shfl_down_sync(0xffffffff,soft,offset);
        openness+=__shfl_down_sync(0xffffffff,openness,offset);
        b+=__shfl_down_sync(0xffffffff,b,offset);
        unknown+=__shfl_down_sync(0xffffffff,unknown,offset);
      }
      if(lane==0){
        const float total_checks=static_cast<float>(total_items);
        const float uf=static_cast<float>(unknown)/total_checks;
        if(pass==0&&uf>=weights.unknown_fraction_limit){
          speed_limited[sample]=1;
          if(exceeded_speed)need_recheck=1;
        }
        if(!need_recheck){
          const float dx=goal.x-state.x,dy=goal.y-state.y,dyaw=wrap_angle(goal.yaw-state.yaw);
          const float dz=goal.z-state.z;float total=path_total+p;
          const float worst_margin=fmaxf(0.f,weights.soft_clearance_m-fmaxf(m,weights.min_clearance));
          total+=weights.w_soft_clearance*(soft/total_checks+.5f*worst_margin*worst_margin);
          if(weights.w_esdf_openness>0.f){
            total+=weights.w_esdf_openness*(openness/total_checks);
          }
          unknown_fraction[sample]=uf;
          total+=weights.w_unknown*uf;
          total+=weights.goal_pos*(dx*dx+dy*dy+dz*dz)+weights.goal_yaw*dyaw*dyaw;
          if(payload_count>0&&weights.payload_progress>0.f){
            const float pdx=goal.x-last_payload_x,pdy=goal.y-last_payload_y;
            total+=weights.payload_progress*weights.goal_pos*(pdx*pdx+pdy*pdy);
          }
          for(int j=0;j<6;++j){const float dq=goal.q[j]-state.q[j];total+=weights.arm_goal*dq*dq;}
          costs[sample]=total;minimum_clearance[sample]=m;
          valid[sample]=(path_bad||b)?0:1;
        }
      }
    }
    __syncthreads();
  }
}

__global__ void record_initial_nominal_diagnostics(const std::uint8_t* valid,
    const std::uint32_t* first_failure,DeviceFailureDiagnostics* diagnostics){
  if(blockIdx.x||threadIdx.x)return;
  diagnostics->nominal_valid=valid[0];
  diagnostics->nominal_first_code=first_failure[0];
}

__global__ void reduce_failure_diagnostics(const float* costs,const std::uint8_t* valid,
    const std::uint32_t* first_failure,int samples,DeviceFailureDiagnostics* diagnostics){
  if(blockIdx.x||threadIdx.x)return;
  DeviceFailureDiagnostics out{};out.best_code=0xffffffffu;out.best_cost=INFINITY;
  out.nominal_valid=diagnostics->nominal_valid;
  out.nominal_first_code=diagnostics->nominal_first_code;
  for(int i=0;i<samples;++i){
    if(valid[i])continue;
    const auto code=first_failure[i];const auto reason=code&0x0fu;
    if(reason==1)++out.unknown;else if(reason==2)++out.no_support;
    else if(reason==3)++out.below_clearance;else if(reason==5)++out.self_collision;else ++out.other;
    if(code!=0xffffffffu&&costs[i]<out.best_cost){
      out.best_cost=costs[i];out.best_sample=i;out.best_code=code;
    }
  }
  *diagnostics=out;
}

__global__ void initialize_best_kernel(DeviceBest* best){
  if(blockIdx.x||threadIdx.x)return;
  best->cost=INFINITY;best->clearance=0.f;best->valid=0;
  best->unknown_fraction=0.f;best->speed_limited=0;
  for(int i=0;i<kHorizonSteps*kControlDim;++i)best->controls[i]=0.f;
}

__global__ void record_best_kernel(const float* sample_knots,
    const float* costs,const float* clearance,const std::uint8_t* valid,
    const float* unknown_fraction,const std::uint8_t* speed_limited,
    int samples,int horizon,const DeviceWeights weights,const DeviceLimits limits,
    DeviceBest* best){
  if(blockIdx.x||threadIdx.x)return;
  int index=-1;float cost=INFINITY;
  for(int i=0;i<samples;++i)if(valid[i]&&costs[i]<cost){cost=costs[i];index=i;}
  if(index<0||cost>=best->cost)return;
  best->cost=cost;best->clearance=clearance[index];best->valid=1;
  best->unknown_fraction=unknown_fraction[index];best->speed_limited=speed_limited[index];
  for(int t=0;t<horizon;++t)for(int d=0;d<9;++d){
    float command=spline_value(sample_knots,index,t,d,horizon,weights);
    if(d==0)command=clampf(command,-weights.max_reverse_vx,weights.max_vx);
    else if(d==1)command=clampf(command,-weights.max_vy,weights.max_vy);
    else if(d==2)command=clampf(command,-weights.max_wz,weights.max_wz);
    else command=clampf(command,-limits.velocity[d-3],limits.velocity[d-3]);
    best->controls[t*9+d]=command;
  }
  if(best->speed_limited)for(int t=0;t<horizon;++t){
    const float speed=hypotf(best->controls[t*9],best->controls[t*9+1]);
    if(speed>weights.unknown_max_speed){const float scale=weights.unknown_max_speed/speed;
      best->controls[t*9]*=scale;best->controls[t*9+1]*=scale;}
  }
}

__global__ void update_nominal_kernel(float* nominal,const float* sample_knots,const float* costs,
    const std::uint8_t* valid,int samples,const DeviceWeights weights,const DeviceLimits limits){
  const int coefficient=blockIdx.x;if(coefficient>=kNoiseSize)return;
  constexpr int kWarps=128/32;const int lane=threadIdx.x&31,warp=threadIdx.x>>5;
  __shared__ float warp_min[kWarps],minimum,warp_weight[kWarps],warp_delta[kWarps];
  float local_min=INFINITY;
  for(int i=threadIdx.x;i<samples;i+=blockDim.x)if(valid[i])local_min=fminf(local_min,costs[i]);
  for(int offset=16;offset>0;offset>>=1)local_min=fminf(local_min,__shfl_down_sync(0xffffffff,local_min,offset));
  if(lane==0)warp_min[warp]=local_min;
  __syncthreads();
  if(warp==0){float value=lane<kWarps?warp_min[lane]:INFINITY;
    for(int offset=16;offset>0;offset>>=1)value=fminf(value,__shfl_down_sync(0xffffffff,value,offset));
    if(lane==0)minimum=value;}
  __syncthreads();
  if(!isfinite(minimum))return;
  float sum_weight=0.f,sum_delta=0.f;
  const float current_nom=nominal[coefficient];
  for(int i=threadIdx.x;i<samples;i+=blockDim.x)if(valid[i]){
    const float weight=expf(-fminf(80.f,(costs[i]-minimum)/weights.temp));
    sum_weight+=weight;sum_delta+=weight*(sample_knots[i*kNoiseSize+coefficient]-current_nom);
  }
  for(int offset=16;offset>0;offset>>=1){
    sum_weight+=__shfl_down_sync(0xffffffff,sum_weight,offset);
    sum_delta+=__shfl_down_sync(0xffffffff,sum_delta,offset);
  }
  if(lane==0){warp_weight[warp]=sum_weight;warp_delta[warp]=sum_delta;}
  __syncthreads();
  if(warp==0){float w=lane<kWarps?warp_weight[lane]:0.f;
    float d=lane<kWarps?warp_delta[lane]:0.f;
    for(int offset=16;offset>0;offset>>=1){w+=__shfl_down_sync(0xffffffff,w,offset);d+=__shfl_down_sync(0xffffffff,d,offset);}
    if(lane==0&&w>1.e-12f){
      float lo,hi;
      if(coefficient%9==0){lo=-weights.max_reverse_vx;hi=weights.max_vx;}
      else if(coefficient%9==1){lo=-weights.max_vy;hi=weights.max_vy;}
      else if(coefficient%9==2){lo=-weights.max_wz;hi=weights.max_wz;}
      else {lo=-limits.velocity[coefficient%9-3];hi=limits.velocity[coefficient%9-3];}
      nominal[coefficient]=clampf(current_nom+.65f*d/w,lo,hi);
    }}
}

void integrate_host(go_planner_common::WholeBodyState& s,const std::array<float,9>& u,float dt){
  const double c=std::cos(s.yaw),sn=std::sin(s.yaw);
  s.x+=(c*u[0]-sn*u[1])*dt;s.y+=(sn*u[0]+c*u[1])*dt;
  s.yaw=std::remainder(s.yaw+u[2]*dt,2.*M_PI);
  for(int j=0;j<6;++j)s.arm[j]+=u[3+j]*dt;
}
bool host_support(const GridSnapshot& map,go_planner_common::WholeBodyState& state){
  if(map.support_valid.empty())return true;
  const int ix=static_cast<int>(std::floor((state.x-map.origin_x)/map.resolution));
  const int iy=static_cast<int>(std::floor((state.y-map.origin_y)/map.resolution));
  if(ix<0||iy<0||ix>=map.nx||iy>=map.ny)return false;
  const auto id=static_cast<std::size_t>(iy)*map.nx+ix;if(!map.support_valid[id])return false;
  state.support_z=map.support_z[id];
  const float world_roll=map.support_roll[id],world_pitch=map.support_pitch[id];
  if(!std::isfinite(state.support_z)||!std::isfinite(world_roll)||!std::isfinite(world_pitch))return false;
  const float gx=-std::tan(std::clamp(world_pitch,-1.5f,1.5f));
  const float gy=std::tan(std::clamp(world_roll,-1.5f,1.5f));
  float body_roll=0.f,body_pitch=0.f;
  world_gradient_to_body_rp(gx,gy,static_cast<float>(state.yaw),body_roll,body_pitch);
  state.roll=body_roll;state.pitch=body_pitch;
  return std::isfinite(state.roll)&&std::isfinite(state.pitch);
}
}  // namespace

void world_gradient_to_body_roll_pitch(float gx,float gy,float yaw,float& roll,float& pitch){
  world_gradient_to_body_rp(gx,gy,yaw,roll,pitch);
}

std::array<float,kHorizonSteps> build_step_dts(const Parameters& p){
  std::array<float,kHorizonSteps> dts{};
  if(p.use_nonuniform_dt){
    // Dense near-field (10 x 0.08 s = 0.80 s) + coarse far-field (15 x 0.16 s = 2.40 s) = 3.20 s.
    for(int i=0;i<kHorizonSteps;++i)dts[i]=(i<10)?0.08f:0.16f;
  }else{
    dts.fill(p.dt);
  }
  return dts;
}

std::array<float,kSplineKnots*kControlDim> build_shifted_nominal_knots(
    const std::vector<std::array<float,kControlDim>>& previous_controls,
    double elapsed_s,float dt,const Limits& limits,const Parameters& p){
  std::array<float,kSplineKnots*kControlDim> knots{};
  if(previous_controls.empty()||!(dt>0.f))return knots;
  const int h=static_cast<int>(previous_controls.size());
  if(!p.use_nonuniform_dt||h!=kHorizonSteps){
    const double shift_steps=std::clamp(elapsed_s/dt,0.0,static_cast<double>(h-1));
    for(int k=0;k<kSplineKnots;++k){
      const double knot_step=(static_cast<double>(k)*(h-1))/(kSplineKnots-1);
      const double src=std::clamp(knot_step+shift_steps,0.0,static_cast<double>(h-1));
      const int i0=static_cast<int>(std::floor(src));
      const int i1=std::min(h-1,i0+1);
      const float alpha=static_cast<float>(src-i0);
      for(int d=0;d<kControlDim;++d){
        float v=previous_controls[i0][d]+alpha*(previous_controls[i1][d]-previous_controls[i0][d]);
        if(d==0)v=std::clamp(v,-p.max_reverse_vx,p.max_vx);
        else if(d==1)v=std::clamp(v,-p.max_vy,p.max_vy);
        else if(d==2)v=std::clamp(v,-p.max_wz,p.max_wz);
        else v=std::clamp(v,-static_cast<float>(limits.velocity[d-3]),static_cast<float>(limits.velocity[d-3]));
        knots[k*kControlDim+d]=v;
      }
    }
    return knots;
  }
  const auto step_dts=build_step_dts(p);
  std::array<double,kHorizonSteps> step_t{};
  step_t[0]=0.0;
  for(int i=1;i<kHorizonSteps;++i)step_t[i]=step_t[i-1]+step_dts[i-1];
  const double last_t=step_t[kHorizonSteps-1];
  for(int k=0;k<kSplineKnots;++k){
    const double knot_t=(static_cast<double>(k)*last_t)/(kSplineKnots-1);
    const double query_t=std::clamp(knot_t+elapsed_s,0.0,last_t);
    int i1=1;
    while(i1+1<kHorizonSteps&&step_t[i1]<query_t)++i1;
    const int i0=i1-1;
    const double span=std::max(1e-9,step_t[i1]-step_t[i0]);
    const float alpha=static_cast<float>(std::clamp((query_t-step_t[i0])/span,0.0,1.0));
    for(int d=0;d<kControlDim;++d){
      float v=previous_controls[i0][d]+alpha*(previous_controls[i1][d]-previous_controls[i0][d]);
      if(d==0)v=std::clamp(v,-p.max_reverse_vx,p.max_vx);
      else if(d==1)v=std::clamp(v,-p.max_vy,p.max_vy);
      else if(d==2)v=std::clamp(v,-p.max_wz,p.max_wz);
      else v=std::clamp(v,-static_cast<float>(limits.velocity[d-3]),static_cast<float>(limits.velocity[d-3]));
      knots[k*kControlDim+d]=v;
    }
  }
  return knots;
}

bool GridSnapshot::valid()const{
  if(nx<=0||ny<=0||nz<=0||resolution<=0.f||!std::isfinite(resolution)||
      !std::isfinite(origin_x)||!std::isfinite(origin_y)||!std::isfinite(origin_z))return false;
  const auto n=cells(*this),nxy=static_cast<std::size_t>(nx)*ny;
  const bool any_terrain=!support_z.empty()||!support_roll.empty()||!support_pitch.empty()||
    !support_valid.empty()||!stair.empty();
  const bool terrain_ok=!any_terrain||(support_z.size()==nxy&&support_roll.size()==nxy&&
    support_pitch.size()==nxy&&support_valid.size()==nxy&&stair.size()==nxy);
  const bool self_ok=self_mask.empty()||self_mask.size()==n;
  const bool provenance_ok=(support_measured.empty()||support_measured.size()==nxy)&&
      (support_stance.empty()||support_stance.size()==nxy)&&
      (support_interpolated.empty()||support_interpolated.size()==nxy);
  const bool device_map_ok=(!device_observed&&!device_esdf_cm&&!device_self_mask)||
      (device_observed&&device_esdf_cm&&device_self_mask);
  const bool device_terrain_ok=(!device_support_valid&&!device_stair&&!device_support_z&&
      !device_support_roll&&!device_support_pitch)||(device_support_valid&&device_stair&&
      device_support_z&&device_support_roll&&device_support_pitch);
  const bool host_3d_ok=(observed.size()==n&&esdf_cm.size()==n&&self_ok);
  const bool device_3d_only_ok=(device_observed&&device_esdf_cm&&device_self_mask&&
      observed.empty()&&esdf_cm.empty()&&self_mask.empty());
  return (host_3d_ok||device_3d_only_ok)&&terrain_ok&&provenance_ok&&
      device_map_ok&&device_terrain_ok;
}

Candidate SplineDialMppi::solve(const go_planner_common::WholeBodyState& start,
    const Goal& goal,const GridSnapshot& snapshot,
    const std::vector<go_planner_common::PayloadSurfacePoint>& payload,
    const std::vector<DynamicEllipse>& obstacles,const Limits& limits,const Parameters& p,
    const PayloadMount& payload_mount,const WarmStart& warm_start)const{
  const auto solve_begin=std::chrono::steady_clock::now();
  auto& ws=workspace();std::unique_lock<std::mutex> workspace_lock(ws.mutex);
  if(!snapshot.valid())throw std::invalid_argument("MPPI requires a complete observed/ESDF snapshot");
  if(p.samples<8||p.iterations<1||p.iterations>8||p.dt<=0||p.temperature<=0||
      !std::isfinite(p.max_reverse_vx)||p.max_reverse_vx<0.f||p.max_reverse_vx>.50f)
    throw std::invalid_argument("invalid MPPI sampling parameters");
  if(!std::isfinite(p.min_clearance)||p.min_clearance<.03f)
    throw std::invalid_argument("MPPI clearance must be finite and at least 0.03 m");
  if(!std::isfinite(p.soft_clearance_m)||p.soft_clearance_m<p.min_clearance||
      !std::isfinite(p.w_soft_clearance)||p.w_soft_clearance<0.f||
      !std::isfinite(p.min_self_clearance)||p.min_self_clearance<0.f)
    throw std::invalid_argument("invalid MPPI soft-clearance or self-collision parameters");
  if(!std::isfinite(p.base_height_m)||p.base_height_m<=0.f||
      !std::isfinite(p.w_unknown)||p.w_unknown<0.f||
      !std::isfinite(p.unknown_fraction_speed_limit)||p.unknown_fraction_speed_limit<0.f||
      p.unknown_fraction_speed_limit>1.f||!std::isfinite(p.unknown_max_speed_m_s)||
      p.unknown_max_speed_m_s<=0.f||p.unknown_max_speed_m_s>.25f)
    throw std::invalid_argument("invalid MPPI base height or unknown-risk parameters");
  if(payload.size()>4096||obstacles.size()>kMaxDynamicObstacles)
    throw std::invalid_argument("payload or dynamic-obstacle count exceeds kernel limit");
  const int sample_count=p.samples,horizon=kHorizonSteps;
  const auto step_dts=build_step_dts(p);
  std::array<float,kHorizonSteps+1> step_t{};
  step_t[0]=0.f;
  for(int i=0;i<kHorizonSteps;++i)step_t[i+1]=step_t[i]+step_dts[i];
  const float horizon_s=step_t[kHorizonSteps];
  const float dist_xy=static_cast<float>(std::hypot(goal.x-start.x,goal.y-start.y));
  const float along_xy=static_cast<float>((goal.x-start.x)*std::cos(start.yaw)+(goal.y-start.y)*std::sin(start.yaw));
  const float target_yaw=(!p.prefer_reverse&&dist_xy>.05f)?
      static_cast<float>(std::atan2(goal.y-start.y,goal.x-start.x)):static_cast<float>(goal.yaw);
  const float yaw_error=static_cast<float>(std::remainder(target_yaw-start.yaw,2.*M_PI));
  const float forward_align=std::max(0.0f,std::cos(yaw_error));
  const float initial_vx=p.prefer_reverse?
      std::clamp(along_xy/horizon_s,-p.max_reverse_vx,p.max_vx):
      std::min(p.max_vx,std::max(-p.max_reverse_vx,(dist_xy/horizon_s)*forward_align));
  const float initial_wz=std::clamp(yaw_error/horizon_s,-p.max_wz,p.max_wz);

  DeviceMap dm{};dm.nx=snapshot.nx;dm.ny=snapshot.ny;dm.nz=snapshot.nz;dm.resolution=snapshot.resolution;
  dm.ox=snapshot.origin_x;dm.oy=snapshot.origin_y;dm.oz=snapshot.origin_z;
  DeviceState ds{};ds.x=start.x;ds.y=start.y;ds.yaw=start.yaw;ds.z=start.support_z;ds.roll=start.roll;ds.pitch=start.pitch;
  for(int j=0;j<6;++j)ds.q[j]=start.arm[j];
  DeviceGoal dg{};dg.x=goal.x;dg.y=goal.y;dg.z=goal.z;dg.yaw=goal.yaw;for(int j=0;j<6;++j)dg.q[j]=goal.arm[j];
  const auto payload_mount_matrix=to_device_transform(go_planner_common::from_xyz_rpy(
      payload_mount.xyz[0],payload_mount.xyz[1],payload_mount.xyz[2],payload_mount.rpy[0],
      payload_mount.rpy[1],payload_mount.rpy[2]));
  DeviceKinematics model{};
  for(int i=0;i<6;++i)model.origins[i]=to_device_transform(go_planner_common::piper_joint_origin(i));
  DeviceLimits dl{};for(int j=0;j<6;++j){dl.lower[j]=limits.lower[j];dl.upper[j]=limits.upper[j];dl.velocity[j]=limits.velocity[j];}
  DeviceWeights dw{};dw.dt=step_dts[0];dw.horizon_s=horizon_s;dw.temp=p.temperature;
  dw.max_vx=p.max_vx;dw.max_reverse_vx=p.max_reverse_vx;dw.max_vy=p.max_vy;dw.max_wz=p.max_wz;
  dw.min_clearance=p.min_clearance;dw.soft_clearance_m=p.soft_clearance_m;dw.w_soft_clearance=p.w_soft_clearance;
  dw.min_self_clearance=p.min_self_clearance;
  dw.goal_pos=p.goal_position_weight;dw.goal_yaw=p.goal_yaw_weight;
  dw.payload_progress=p.payload_progress_weight;
  dw.w_com_hinge=std::max(0.f,p.w_com_hinge);
  dw.w_com_inertia=std::max(0.f,p.w_com_inertia);
  dw.arm_goal=p.arm_goal_weight;dw.smoothness=p.smoothness_weight;dw.seed=p.seed;
  dw.w_vx=p.w_vx;dw.w_vy=p.w_vy;dw.w_wz=p.w_wz;dw.w_arm_vel=p.w_arm_vel;
  dw.w_esdf_openness=std::max(0.f,p.w_esdf_openness);
  dw.esdf_openness_gate_m=std::max(p.min_clearance+0.05f,p.esdf_openness_gate_m);
  dw.esdf_openness_delta_m=std::clamp(p.esdf_openness_delta_m,0.05f,0.30f);
  dw.w_arm_accel=std::max(0.f,p.w_arm_accel);
  dw.w_arm_comfort=std::max(0.f,p.w_arm_comfort);
  dw.w_arm_limit_margin=std::max(0.f,p.w_arm_limit_margin);
  dw.arm_limit_margin_rad=std::clamp(p.arm_limit_margin_rad,0.05f,0.50f);
  for(int j=0;j<6;++j)dw.prev_arm_vel[j]=p.prev_arm_vel[j];
  dw.base_height=p.base_height_m;dw.w_unknown=p.w_unknown;
  dw.unknown_fraction_limit=p.unknown_fraction_speed_limit;
  dw.unknown_max_speed=p.unknown_max_speed_m_s;
  dw.cold_vx=initial_vx;dw.cold_wz=initial_wz;
  dw.enable_mixed_priors=p.enable_mixed_priors?1:0;
  dw.enable_reverse_prior=(p.enable_reverse_prior||p.prefer_reverse||!obstacles.empty())?1:0;
  dw.prefer_reverse=p.prefer_reverse?1:0;
  dw.use_neutral_arm_seed=p.use_neutral_arm_seed?1:0;
  for(int i=0;i<kHorizonSteps;++i)dw.step_dt[i]=step_dts[i];
  for(int i=0;i<=kHorizonSteps;++i)dw.step_t[i]=step_t[i];
  for(int d=0;d<9;++d)dw.noise[d]=p.control_noise[d];

  const auto n=cells(snapshot),nxy=static_cast<std::size_t>(snapshot.nx)*snapshot.ny;
  ensure_capacity(ws.payload,ws.payload_capacity,std::max<std::size_t>(1,payload.size()));
  ensure_capacity(ws.ellipses,ws.ellipse_capacity,std::max<std::size_t>(1,obstacles.size()));
  if(!ws.best)ws.best=allocate<DeviceBest>(1);
  if(!ws.diagnostics)ws.diagnostics=allocate<DeviceFailureDiagnostics>(1);
  if(!ws.nominal)ws.nominal=allocate<float>(kNoiseSize);
  if(ws.sample_capacity<static_cast<std::size_t>(sample_count)){
    cudaFree(ws.costs);cudaFree(ws.clearance);cudaFree(ws.valid);cudaFree(ws.first_failure);
    cudaFree(ws.unknown_fraction);cudaFree(ws.speed_limited);
    ws.sample_capacity=sample_count;ws.costs=allocate<float>(ws.sample_capacity);
    ws.clearance=allocate<float>(ws.sample_capacity);ws.valid=allocate<std::uint8_t>(ws.sample_capacity);
    ws.first_failure=allocate<std::uint32_t>(ws.sample_capacity);
    ws.unknown_fraction=allocate<float>(ws.sample_capacity);
    ws.speed_limited=allocate<std::uint8_t>(ws.sample_capacity);
  }
  const auto required_noise=static_cast<std::size_t>(sample_count)*kNoiseSize;
  ensure_capacity(ws.noise,ws.noise_capacity,required_noise);
  if(!snapshot.device_observed||!snapshot.device_esdf_cm||!snapshot.device_self_mask){
    if(ws.cell_capacity<n){cudaFree(ws.observed);cudaFree(ws.esdf);cudaFree(ws.self_mask);
      ws.cell_capacity=n;ws.observed=allocate<std::uint8_t>(n);ws.esdf=allocate<std::uint8_t>(n);
      ws.self_mask=allocate<std::uint8_t>(n);}
  }
  if(!snapshot.support_valid.empty()&&!snapshot.device_support_valid&&ws.xy_capacity<nxy){
    cudaFree(ws.support_valid);cudaFree(ws.stair);cudaFree(ws.support_z);cudaFree(ws.support_roll);cudaFree(ws.support_pitch);
    ws.xy_capacity=nxy;ws.support_valid=allocate<std::uint8_t>(nxy);ws.stair=allocate<std::uint8_t>(nxy);
    ws.support_z=allocate<float>(nxy);ws.support_roll=allocate<float>(nxy);ws.support_pitch=allocate<float>(nxy);
  }
  ws.ensure_events();
  DevicePoint* dp=ws.payload;DeviceEllipse* de=ws.ellipses;DeviceBest* dbest=ws.best;
  DeviceFailureDiagnostics* ddiag=ws.diagnostics;std::uint32_t* dfirst=ws.first_failure;
  std::uint8_t *do_=ws.observed,*dd=ws.esdf,*dsm=ws.self_mask,*dv=ws.valid;
  const bool need_support_copy=!snapshot.support_valid.empty()&&!snapshot.device_support_valid;
  std::uint8_t *dsv=need_support_copy?ws.support_valid:nullptr;
  std::uint8_t *dst=need_support_copy?ws.stair:nullptr;
  float *dn=ws.noise,*dc=ws.costs,*dcl=ws.clearance,*dnom=ws.nominal;
  float *dsz=need_support_copy?ws.support_z:nullptr;
  float *dsr=need_support_copy?ws.support_roll:nullptr;
  float *dsp=need_support_copy?ws.support_pitch:nullptr;
  // Host staging arrays are intentionally ordinary vectors; only the search and collision-heavy rollouts run on CUDA.
  std::vector<DevicePoint> pv;pv.reserve(payload.size());for(const auto& v:payload)pv.push_back({static_cast<float>(v.xyz[0]),static_cast<float>(v.xyz[1]),static_cast<float>(v.xyz[2]),static_cast<float>(v.radius)});
  std::vector<DeviceEllipse> ev;ev.reserve(obstacles.size());for(const auto& e:obstacles)ev.push_back({e.x,e.y,e.z,e.vx,e.vy,e.radius_x,e.radius_y,e.half_height,e.valid_for});
  if(!snapshot.device_observed)check(cudaMemcpy(do_,snapshot.observed.data(),n,cudaMemcpyHostToDevice),"copy observed snapshot");
  if(!snapshot.device_esdf_cm)check(cudaMemcpy(dd,snapshot.esdf_cm.data(),n,cudaMemcpyHostToDevice),"copy ESDF snapshot");
  if(!snapshot.device_self_mask){if(snapshot.self_mask.empty())check(cudaMemset(dsm,0,n),"clear self mask");
    else check(cudaMemcpy(dsm,snapshot.self_mask.data(),n,cudaMemcpyHostToDevice),"copy self mask snapshot");}
  if(dsv){check(cudaMemcpy(dsv,snapshot.support_valid.data(),nxy,cudaMemcpyHostToDevice),"copy support validity");
    check(cudaMemcpy(dst,snapshot.stair.data(),nxy,cudaMemcpyHostToDevice),"copy stair support flags");
    check(cudaMemcpy(dsz,snapshot.support_z.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support height");
    check(cudaMemcpy(dsr,snapshot.support_roll.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support roll");
    check(cudaMemcpy(dsp,snapshot.support_pitch.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support pitch");
    dm.support_valid=dsv;dm.stair=dst;dm.support_z=dsz;dm.support_roll=dsr;dm.support_pitch=dsp;}
  else if(snapshot.device_support_valid){dm.support_valid=snapshot.device_support_valid;
    dm.stair=snapshot.device_stair;dm.support_z=snapshot.device_support_z;
    dm.support_roll=snapshot.device_support_roll;dm.support_pitch=snapshot.device_support_pitch;}
  if(!pv.empty())check(cudaMemcpy(dp,pv.data(),pv.size()*sizeof(DevicePoint),cudaMemcpyHostToDevice),"copy payload samples");
  if(!ev.empty())check(cudaMemcpy(de,ev.data(),ev.size()*sizeof(DeviceEllipse),cudaMemcpyHostToDevice),"copy dynamic obstacles");
  dm.observed=snapshot.device_observed?snapshot.device_observed:do_;
  dm.esdf=snapshot.device_esdf_cm?snapshot.device_esdf_cm:dd;
  dm.self_mask=snapshot.device_self_mask?snapshot.device_self_mask:dsm;

  float nominal[kNoiseSize]{};
  if(warm_start.valid&&warm_start.controls.size()==static_cast<std::size_t>(horizon)){
    const auto shifted=build_shifted_nominal_knots(warm_start.controls,warm_start.elapsed_s,p.dt,limits,p);
    std::copy(shifted.begin(),shifted.end(),nominal);
  }else{
    for(int k=0;k<kSplineKnots;++k){nominal[k*kControlDim]=initial_vx;nominal[k*kControlDim+2]=initial_wz;
      for(int j=0;j<6;++j)nominal[k*kControlDim+3+j]=std::clamp(static_cast<float>((goal.arm[j]-start.arm[j])/horizon_s),-.35f,.35f);}
  }
  Candidate best;best.map_version=snapshot.map_version;
  check(cudaMemcpy(dnom,nominal,sizeof(nominal),cudaMemcpyHostToDevice),"copy initial spline nominal");
  initialize_best_kernel<<<1,1>>>(dbest);
  check(cudaGetLastError(),"initialize MPPI best candidate");
  const int noise_count=sample_count*kNoiseSize;
  const std::size_t shared_bytes=4u*static_cast<std::size_t>(horizon+1)*(10+payload.size())*sizeof(float);
  if(shared_bytes>48u*1024u)
    check(cudaFuncSetAttribute(rollout_kernel,cudaFuncAttributeMaxDynamicSharedMemorySize,
        static_cast<int>(shared_bytes)),"raise MPPI dynamic shared-memory limit");
  for(int iteration=0;iteration<p.iterations;++iteration){
    auto iter_weights=dw;iter_weights.temp=p.temperature/(1.f+.35f*iteration);
    for(int d=0;d<9;++d)iter_weights.noise[d]=p.control_noise[d]*std::pow(p.noise_decay,iteration);
    generate_samples_kernel<<<(noise_count+255)/256,256>>>(dnom,dn,sample_count,ds,dg,iter_weights,dl,horizon,
        p.seed+static_cast<std::uint32_t>(iteration)*0x9e3779b9u);
    check(cudaGetLastError(),"generate MPPI samples");
    check(cudaEventRecord(ws.events[iteration*4]),"record rollout start");
    rollout_kernel<<<sample_count,128,shared_bytes>>>(dn,dm,dp,pv.size(),de,ev.size(),ds,dg,
        payload_mount_matrix,model,dl,
        iter_weights,sample_count,horizon,dc,dcl,dv,dfirst,ws.unknown_fraction,ws.speed_limited);
    check(cudaGetLastError(),"launch MPPI cooperative rollout");
    if(iteration==0){record_initial_nominal_diagnostics<<<1,1>>>(dv,dfirst,ddiag);
      check(cudaGetLastError(),"record initial nominal failure diagnostics");}
    check(cudaEventRecord(ws.events[iteration*4+1]),"record rollout end");
    record_best_kernel<<<1,1>>>(dn,dc,dcl,dv,ws.unknown_fraction,ws.speed_limited,
        sample_count,horizon,iter_weights,dl,dbest);
    check(cudaGetLastError(),"record best MPPI candidate");
    check(cudaEventRecord(ws.events[iteration*4+2]),"record nominal update start");
    update_nominal_kernel<<<kNoiseSize,128>>>(dnom,dn,dc,dv,sample_count,iter_weights,dl);
    check(cudaGetLastError(),"launch GPU MPPI weighted update");
    check(cudaEventRecord(ws.events[iteration*4+3]),"record nominal update end");
  }
  reduce_failure_diagnostics<<<1,1>>>(dc,dv,dfirst,sample_count,ddiag);
  check(cudaGetLastError(),"reduce MPPI failure diagnostics");
  DeviceBest device_best{};
  check(cudaMemcpy(&device_best,dbest,sizeof(DeviceBest),cudaMemcpyDeviceToHost),"read final best candidate");
  best.valid=device_best.valid!=0;best.total_cost=device_best.cost;best.predicted_clearance=device_best.clearance;
  best.unknown_fraction=device_best.unknown_fraction;
  best.unknown_risk_cost=p.w_unknown*best.unknown_fraction;
  best.unknown_speed_limited=device_best.speed_limited!=0;
  DeviceFailureDiagnostics diagnostics{};
  check(cudaMemcpy(&diagnostics,ddiag,sizeof(diagnostics),cudaMemcpyDeviceToHost),"read MPPI diagnostics");
  best.failure_unknown_samples=diagnostics.unknown;
  best.failure_no_support_samples=diagnostics.no_support;
  best.failure_below_clearance_samples=diagnostics.below_clearance;
  best.failure_other_samples=diagnostics.other;
  best.failure_self_collision_samples=diagnostics.self_collision;
  best.nominal_valid=diagnostics.nominal_valid!=0;
  if(diagnostics.nominal_first_code!=0xffffffffu){
    const auto packed=diagnostics.nominal_first_code>>4;
    const auto stride=11u+static_cast<std::uint32_t>(payload.size());
    best.nominal_first_failure_step=packed/stride;
    const auto geometry=packed%stride;
    best.nominal_first_failure_geometry=geometry?static_cast<std::int32_t>(geometry-1):-1;
    best.nominal_first_failure_reason=static_cast<std::uint8_t>(diagnostics.nominal_first_code&0x0fu);
  }
  if(diagnostics.best_code!=0xffffffffu){
    best.first_failure_sample=diagnostics.best_sample;
    const auto packed=diagnostics.best_code>>4;
    const auto stride=11u+static_cast<std::uint32_t>(payload.size());
    best.first_failure_step=packed/stride;
    const auto geometry=packed%stride;
    best.first_failure_geometry=geometry?static_cast<std::int32_t>(geometry-1):-1;
    best.first_failure_reason=static_cast<std::uint8_t>(diagnostics.best_code&0x0fu);
  }
  if(best.valid){best.controls.resize(horizon);
    for(int t=0;t<horizon;++t)for(int d=0;d<kControlDim;++d)
      best.controls[t][d]=device_best.controls[t*kControlDim+d];}
  for(int i=0;i<p.iterations;++i){float elapsed=0.f;
    check(cudaEventElapsedTime(&elapsed,ws.events[i*4],ws.events[i*4+1]),"measure rollout event");best.rollout_kernel_ms+=elapsed;
    check(cudaEventElapsedTime(&elapsed,ws.events[i*4+2],ws.events[i*4+3]),"measure update event");best.update_kernel_ms+=elapsed;}
  if(best.valid){
    best.step_dts.assign(step_dts.begin(),step_dts.end());
    best.step_times.assign(step_t.begin()+1,step_t.end());
    go_planner_common::WholeBodyState state=start;best.states.reserve(horizon);
    for(int t=0;t<horizon;++t){integrate_host(state,best.controls[t],step_dts[t]);if(!host_support(snapshot,state)){best.valid=false;break;}best.states.push_back(state);}}
  best.compute_ms=std::chrono::duration<float,std::milli>(std::chrono::steady_clock::now()-solve_begin).count();
  return best;
}
}  // namespace go_planner_mppi
