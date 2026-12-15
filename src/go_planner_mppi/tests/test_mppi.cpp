#include <gtest/gtest.h>
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
#include <yaml-cpp/yaml.h>
#include "go_planner_common/payload_sampler.hpp"
#include "go_planner_common/robot_kinematics.cuh"
#include "go_planner_mppi/spline_dial_mppi.cuh"
#include "go_planner_perception/gpu_circular_map.cuh"

namespace {
go_planner_mppi::GridSnapshot open_snapshot(){
  go_planner_mppi::GridSnapshot s;s.nx=100;s.ny=100;s.nz=50;s.resolution=.05f;
  s.origin_x=-2.5f;s.origin_y=-2.5f;s.origin_z=-.5f;s.map_version=17;
  const auto n=static_cast<std::size_t>(s.nx)*s.ny*s.nz;s.observed.assign(n,1);s.esdf_cm.assign(n,255);return s;
}
bool gpu_available(){int n=0;return cudaGetDeviceCount(&n)==cudaSuccess&&n>0;}
}

TEST(SplineDialMppi, GeneratesWholeBodyCandidateOnObservedMap){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto geometry=go_planner_common::load_payload_yaml(
    GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.y=.0;goal.yaw=0.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;params.seed=11;
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
  const auto map=open_snapshot();go_planner_mppi::SplineDialMppi planner;
  const auto warmup=planner.solve(start,goal,map,points,{},go_planner_mppi::Limits{},params,mount);
  ASSERT_TRUE(warmup.valid);
  std::vector<float> times;go_planner_mppi::Candidate result;
  for(int i=0;i<5;++i){result=planner.solve(start,goal,map,points,{},go_planner_mppi::Limits{},params,mount);
    ASSERT_TRUE(result.valid);times.push_back(result.compute_ms);}
  std::sort(times.begin(),times.end());
  ASSERT_TRUE(result.valid);EXPECT_EQ(result.map_version,17u);EXPECT_EQ(result.controls.size(),25u);
  EXPECT_EQ(result.states.size(),25u);EXPECT_GT(result.predicted_clearance,.03f);
  EXPECT_GT(result.states.back().x,start.x);
  testing::Test::RecordProperty("mppi_1024x3_median_ms",std::to_string(times[times.size()/2]));
  testing::Test::RecordProperty("mppi_1024x3_max_ms",std::to_string(times.back()));
  testing::Test::RecordProperty("mppi_gpu_rollout_kernels_ms",std::to_string(result.rollout_kernel_ms));
  testing::Test::RecordProperty("mppi_gpu_nominal_update_kernels_ms",std::to_string(result.update_kernel_ms));
}

TEST(SplineDialMppi, FullCallWithBorrowedL1DeviceViews){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=100,ny=100,nz=50;go_planner_perception::GpuCircularMap gpu(nx,ny,nz,.05f);
  const auto n=static_cast<std::size_t>(nx)*ny*nz,nxy=static_cast<std::size_t>(nx)*ny;
  std::vector<std::uint8_t> occupied(n,0),observed(n,1),self(n,0),support_valid(nxy,1),stair(nxy,0);
  std::vector<float> support_z(nxy,0.f),support_roll(nxy,0.f),support_pitch(nxy,0.f);
  gpu.set_occupancy(occupied,observed);gpu.set_self_mask(self);
  gpu.set_support(support_z,support_roll,support_pitch,support_valid,stair);gpu.rebuild_esdf();
  auto map=open_snapshot();map.observed=observed;map.esdf_cm=gpu.esdf_cm();map.self_mask=self;
  map.support_z=support_z;map.support_roll=support_roll;map.support_pitch=support_pitch;
  map.support_valid=support_valid;map.stair=stair;
  map.device_observed=gpu.device_observed();map.device_esdf_cm=gpu.device_esdf_cm();
  map.device_self_mask=gpu.device_self_mask();map.device_support_valid=gpu.device_support_valid();
  map.device_stair=gpu.device_stair();map.device_support_z=gpu.device_support_z();
  map.device_support_roll=gpu.device_support_roll();map.device_support_pitch=gpu.device_support_pitch();
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;params.seed=119;
  const auto payload=go_planner_common::sample_payload_surface(
      go_planner_common::load_payload_yaml(GO_PLANNER_TEST_PAYLOADS,"long_rod_1500"),96,.035);
  go_planner_mppi::SplineDialMppi planner;ASSERT_TRUE(planner.solve(start,goal,map,payload,{},
      go_planner_mppi::Limits{},params).valid);
  std::vector<float> times;
  for(int i=0;i<5;++i){const auto result=planner.solve(start,goal,map,payload,{},
      go_planner_mppi::Limits{},params);ASSERT_TRUE(result.valid);times.push_back(result.compute_ms);}
  std::sort(times.begin(),times.end());
  testing::Test::RecordProperty("mppi_l1_device_view_median_ms",std::to_string(times[times.size()/2]));
  testing::Test::RecordProperty("mppi_l1_device_view_max_ms",std::to_string(times.back()));
}

TEST(SplineDialMppi, HalfAndOneMeterWorldGoalsProduceClearCandidates){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};go_planner_mppi::Parameters params;
  params.samples=256;params.iterations=2;params.seed=71;
  for(const double distance:{.5,1.0}){
    go_planner_mppi::Goal goal;goal.x=distance;goal.y=0.;goal.z=start.support_z;
    goal.yaw=0.;goal.arm=start.arm;
    const auto candidate=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
        go_planner_mppi::Limits{},params);
    ASSERT_TRUE(candidate.valid)<<"world goal x="<<distance;
    EXPECT_GT(candidate.predicted_clearance,params.min_clearance);
    EXPECT_EQ(candidate.states.size(),static_cast<std::size_t>(go_planner_mppi::kHorizonSteps));
  }
}

TEST(SplineDialMppi, NominalComparatorDoesNotForceUnnecessaryArmDrift){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.30;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;
  // Isolate arm exploration: all 1023 noisy samples retain their six joint
  // noise channels, while the nominal straight-body path is shared.
  params.control_noise[0]=params.control_noise[1]=params.control_noise[2]=0.f;
  params.max_vx=.15f;
  for(const std::uint32_t seed:{1u,11u,71u}){
    params.seed=seed;
    const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
        go_planner_mppi::Limits{},params);
    ASSERT_TRUE(result.valid);
    EXPECT_TRUE(result.nominal_valid);
    EXPECT_EQ(result.nominal_first_failure_reason,0u);
    EXPECT_GT(result.states.back().x,.29);
    for(std::size_t t=0;t<result.controls.size();++t)for(int j=0;j<6;++j){
      EXPECT_FLOAT_EQ(result.controls[t][j+3],0.f);
      EXPECT_NEAR(result.states[t].arm[j],start.arm[j],1e-7);
    }
  }
}

TEST(SplineDialMppi, NominalFailureSurvivesSelectionOfAValidAlternative){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  // Nominal traverses this single unsupported contact cell. Lateral noisy
  // samples can avoid it, so successful candidate output must not erase the
  // diagnostic explaining why direct progress was unavailable.
  map.support_valid[static_cast<std::size_t>(50)*map.nx+52]=0;
  go_planner_common::WholeBodyState start;start.y=.012;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.30;goal.y=start.y;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=1024;params.iterations=3;params.max_vx=.15f;params.seed=31;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);EXPECT_FALSE(result.nominal_valid);
  EXPECT_EQ(result.nominal_first_failure_reason,2u);
  EXPECT_EQ(result.nominal_first_failure_geometry,-1);
  EXPECT_GT(result.nominal_first_failure_step,0u);
  EXPECT_LE(result.nominal_first_failure_step,25u);
  // A subsequent solve uses the same persistent GPU diagnostics buffer; the
  // initial nominal metadata must be replaced, not inherited from this run.
  map.support_valid[static_cast<std::size_t>(50)*map.nx+52]=1;
  const auto reopened=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(reopened.valid);EXPECT_TRUE(reopened.nominal_valid);
  EXPECT_EQ(reopened.nominal_first_failure_reason,0u);
  EXPECT_EQ(reopened.nominal_first_failure_geometry,-1);
}

TEST(SplineDialMppi, UnknownSpaceIsSoftRiskAndEnforcesReevaluatedSpeedLimit){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.observed.begin(),map.observed.end(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);
  EXPECT_EQ(result.failure_unknown_samples,0u);
  EXPECT_FLOAT_EQ(result.unknown_fraction,1.f);
  EXPECT_FLOAT_EQ(result.unknown_risk_cost,params.w_unknown);
  EXPECT_TRUE(result.unknown_speed_limited);
  double integrated_x=start.x,integrated_y=start.y,yaw=start.yaw;
  for(std::size_t i=0;i<result.controls.size();++i){const auto& u=result.controls[i];
    EXPECT_LE(std::hypot(u[0],u[1]),.250001f);
    integrated_x+=(std::cos(yaw)*u[0]-std::sin(yaw)*u[1])*params.dt;
    integrated_y+=(std::sin(yaw)*u[0]+std::cos(yaw)*u[1])*params.dt;
    yaw=std::remainder(yaw+u[2]*params.dt,2.*M_PI);
    EXPECT_NEAR(result.states[i].x,integrated_x,1e-6);
    EXPECT_NEAR(result.states[i].y,integrated_y,1e-6);
  }
  EXPECT_NEAR(result.states.back().x,.5,1e-5);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
}

TEST(SplineDialMppi, LeavingCurrentSelfMaskAddsRiskWithoutInventingObservedFree){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.observed.begin(),map.observed.end(),0);
  map.self_mask.assign(map.observed.size(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  const auto base=go_planner_common::from_xyz_rpy(start.x,start.y,start.support_z+.32,0,0,start.yaw);
  const auto mark=[&](double x,double y,double z,double radius){
    const int min_x=std::max(0,static_cast<int>(std::floor((x-radius-map.origin_x)/map.resolution)));
    const int max_x=std::min(map.nx-1,static_cast<int>(std::floor((x+radius-map.origin_x)/map.resolution)));
    const int min_y=std::max(0,static_cast<int>(std::floor((y-radius-map.origin_y)/map.resolution)));
    const int max_y=std::min(map.ny-1,static_cast<int>(std::floor((y+radius-map.origin_y)/map.resolution)));
    const int min_z=std::max(0,static_cast<int>(std::floor((z-radius-map.origin_z)/map.resolution)));
    const int max_z=std::min(map.nz-1,static_cast<int>(std::floor((z+radius-map.origin_z)/map.resolution)));
    for(int iz=min_z;iz<=max_z;++iz)for(int iy=min_y;iy<=max_y;++iy)for(int ix=min_x;ix<=max_x;++ix){
      const double half=.5*map.resolution;
      const double dx=std::max(0.,std::fabs(map.origin_x+(ix+.5)*map.resolution-x)-half);
      const double dy=std::max(0.,std::fabs(map.origin_y+(iy+.5)*map.resolution-y)-half);
      const double dz=std::max(0.,std::fabs(map.origin_z+(iz+.5)*map.resolution-z)-half);
      if(dx*dx+dy*dy+dz*dz<=radius*radius)
        map.self_mask[(static_cast<std::size_t>(iz)*map.ny+iy)*map.nx+ix]=1;
    }
  };
  for(int i=0;i<3;++i){const double x=(i-1)*.22;
    mark(base.v[0]*x+base.v[3],base.v[4]*x+base.v[7],base.v[8]*x+base.v[11],.26);}
  double q[6];for(int i=0;i<6;++i)q[i]=start.arm[i];
  go_planner_common::Transform3d links[7];go_planner_common::piper_fk_from_base(q,links);
  constexpr double radii[7]={.095,.060,.060,.055,.050,.045,.040};
  for(int i=0;i<7;++i){const auto world=go_planner_common::multiply(base,links[i]);
    mark(world.v[3],world.v[7],world.v[11],radii[i]);}
  go_planner_mppi::Parameters params;params.samples=8;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  go_planner_mppi::Goal goal;goal.x=start.x;goal.y=start.y;goal.z=start.support_z;
  goal.yaw=start.yaw;goal.arm=start.arm;
  const auto hold=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_TRUE(hold.valid);
  EXPECT_FLOAT_EQ(hold.unknown_fraction,0.f);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
  goal.x=.05;
  const auto near_body=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_TRUE(near_body.valid);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
  goal.x=.5;
  const auto forward=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_TRUE(forward.valid);
  EXPECT_GT(forward.unknown_fraction,0.f);
  EXPECT_GT(forward.unknown_risk_cost,0.f);
  EXPECT_TRUE(forward.unknown_speed_limited);
  EXPECT_TRUE(std::all_of(map.observed.begin(),map.observed.end(),[](std::uint8_t v){return v==0;}));
}

TEST(SplineDialMppi, UnknownDoesNotBypassOccupiedDistanceHardRejection){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.observed.begin(),map.observed.end(),0);
  std::fill(map.esdf_cm.begin(),map.esdf_cm.end(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);EXPECT_EQ(result.first_failure_reason,3u);
  EXPECT_GT(result.failure_below_clearance_samples,0u);
  EXPECT_EQ(result.failure_unknown_samples,0u);
}

TEST(SplineDialMppi, SpeedLimitedControlsAreRecheckedAgainstDynamicObstacleTimes){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  // A moving object follows just behind the rear base sphere. The original
  // .35 m/s candidate pulls away, but simply scaling it to .25 m/s would hit
  // this object. Re-integration must therefore invalidate the limited path.
  go_planner_mppi::DynamicEllipse obstacle;
  obstacle.x=-.565f;obstacle.y=0.f;obstacle.z=params.base_height_m;
  obstacle.vx=.30f;obstacle.radius_x=.05f;obstacle.radius_y=.05f;obstacle.half_height=.05f;
  const auto observed=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {obstacle},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(observed.valid);EXPECT_FALSE(observed.unknown_speed_limited);
  EXPECT_NEAR(observed.predicted_clearance,.035f,1e-5);
  std::fill(map.observed.begin(),map.observed.end(),0);
  const auto unknown=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {obstacle},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(unknown.valid);EXPECT_EQ(unknown.first_failure_reason,3u);
  EXPECT_GT(unknown.failure_below_clearance_samples,0u);
}

TEST(SplineDialMppi, OccupiedInitialPoseCannotEscapeTheFirstSampleCheck){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  go_planner_common::WholeBodyState start;start.x=.049;start.y=.012;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  const int x=static_cast<int>(std::floor((start.x-map.origin_x)/map.resolution));
  const int y=static_cast<int>(std::floor((start.y-map.origin_y)/map.resolution));
  const int z=static_cast<int>(std::floor((.32-map.origin_z)/map.resolution));
  // The first .028 m command leaves this center cell, but t=0 is occupied.
  map.esdf_cm[(static_cast<std::size_t>(z)*map.ny+y)*map.nx+x]=0;
  go_planner_mppi::Goal goal;goal.x=1.;goal.y=start.y;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  const auto candidate=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(candidate.valid);EXPECT_EQ(candidate.first_failure_reason,3u);
  EXPECT_EQ(candidate.first_failure_step,0u);
  EXPECT_EQ(candidate.first_failure_geometry,1);
}

TEST(SplineDialMppi, OutsideSnapshotRemainsHardRejected){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();map.origin_x=3.f;
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);EXPECT_EQ(result.first_failure_reason,4u);
  EXPECT_GT(result.failure_other_samples,0u);
}

TEST(SplineDialMppi, CalibratedBaseHeightIsAppliedToCollisionGeometry){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  for(int z=0;z<map.nz;++z){const float height=map.origin_z+(z+.5f)*map.resolution;
    if(height<.30f||height>=.35f)continue;
    for(int y=0;y<map.ny;++y)for(int x=0;x<map.nx;++x)
      map.esdf_cm[(static_cast<std::size_t>(z)*map.ny+y)*map.nx+x]=0;
  }
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  EXPECT_FALSE(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params).valid);
  params.base_height_m=.3921332061704855f;
  EXPECT_TRUE(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params).valid);
}

TEST(SplineDialMppi, UnknownSupportCannotBecomeAValidCandidate){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,0);map.stair.assign(nxy,0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.2;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
    go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);
  EXPECT_GT(result.failure_no_support_samples,0u);
  EXPECT_EQ(result.first_failure_reason,2u);
}

TEST(SplineDialMppi, ClearanceFailureIsReportedSeparately){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();std::fill(map.esdf_cm.begin(),map.esdf_cm.end(),0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.2;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(result.valid);EXPECT_GT(result.failure_below_clearance_samples,0u);
  EXPECT_EQ(result.first_failure_reason,3u);
}

TEST(SplineDialMppi, GentleSupportHeightChangeDoesNotDependOnSpeed){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  for(int y=0;y<map.ny;++y)for(int x=52;x<map.nx;++x){const auto i=static_cast<std::size_t>(y)*map.nx+x;
    map.support_z[i]=.01f;}
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;params.seed=31;
  params.max_vx=.15f;for(float& noise:params.control_noise)noise=0.f;
  const auto points=go_planner_common::sample_payload_surface(
    go_planner_common::load_payload_yaml(GO_PLANNER_TEST_PAYLOADS,"long_rod_1500"),96,.035);
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
    go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);ASSERT_FALSE(result.states.empty());
  EXPECT_NEAR(result.states.back().support_z,.01,1e-6);
  params.max_vx=.05f;
  const auto slower=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
      go_planner_mppi::Limits{},params);
  EXPECT_TRUE(slower.valid);
}

TEST(SplineDialMppi, TerrainLimitsRemainHardEvenWithStairFlag){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,1);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;params.max_vx=.15f;
  for(float& noise:params.control_noise)noise=0.f;
  for(float height:{.04f,.20f}){
    for(int y=0;y<map.ny;++y)for(int x=52;x<map.nx;++x)
      map.support_z[static_cast<std::size_t>(y)*map.nx+x]=height;
    const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
        go_planner_mppi::Limits{},params);
    EXPECT_FALSE(result.valid);EXPECT_EQ(result.first_failure_reason,2u);
  }
  std::fill(map.support_z.begin(),map.support_z.end(),0.f);
  std::fill(map.support_pitch.begin(),map.support_pitch.end(),.46f);
  EXPECT_FALSE(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params).valid);
}

TEST(SplineDialMppi, StationaryInferredHeightOffsetIsNotAnInfiniteTerrainSlope){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,.01f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);EXPECT_NEAR(result.states.front().support_z,.01,1e-6);
}

TEST(SplineDialMppi, ClearanceCannotBeConfiguredBelowThreeCentimeters){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  go_planner_mppi::Goal goal;go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  params.min_clearance=.029f;
  EXPECT_THROW(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params),std::invalid_argument);
  params.min_clearance=std::numeric_limits<float>::quiet_NaN();
  EXPECT_THROW(go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params),std::invalid_argument);
}

TEST(SplineDialMppi, YawSeedIsNormalizedByHorizonDuration){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.5;goal.y=.5;goal.yaw=M_PI/4.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;params.max_wz=.8f;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);
  const float expected_wz=static_cast<float>((M_PI/4.)/(go_planner_mppi::kHorizonSteps*params.dt));
  EXPECT_NEAR(result.controls.front()[2],expected_wz,1e-4f);
  EXPECT_NEAR(result.states.back().yaw,M_PI/4.,1e-3);
}

TEST(SplineDialMppi, ShiftWarmStartAdvancesNominalControls){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  go_planner_mppi::Limits limits;go_planner_mppi::Parameters params;
  std::vector<std::array<float,go_planner_mppi::kControlDim>> prev(go_planner_mppi::kHorizonSteps);
  for(int t=0;t<go_planner_mppi::kHorizonSteps;++t){
    prev[t].fill(0.f);
    prev[t][0]=.01f*static_cast<float>(t);
    prev[t][3]=.02f*static_cast<float>(t);
  }
  // Shift by 6 steps (one knot spacing): knots 0..3 advance by +6 steps, knot 4 holds tail.
  const auto shifted=go_planner_mppi::build_shifted_nominal_knots(
      prev,6.*params.dt,params.dt,limits,params);
  EXPECT_NEAR(shifted[0*9+0],.06f,1e-5f);
  EXPECT_NEAR(shifted[1*9+0],.12f,1e-5f);
  EXPECT_NEAR(shifted[2*9+0],.18f,1e-5f);
  EXPECT_NEAR(shifted[3*9+0],.24f,1e-5f);
  EXPECT_NEAR(shifted[4*9+0],.24f,1e-5f);
  EXPECT_NEAR(shifted[0*9+3],.12f,1e-5f);

  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=0.;goal.y=0.;goal.arm=start.arm;
  params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  go_planner_mppi::WarmStart warm;warm.valid=true;warm.elapsed_s=6.*params.dt;warm.controls=prev;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      limits,params,go_planner_mppi::PayloadMount{},warm);
  ASSERT_TRUE(result.valid);
  EXPECT_NEAR(result.controls.front()[0],.06f,1e-4f);
  EXPECT_NEAR(result.controls.front()[3],.12f,1e-4f);
}

TEST(SplineDialMppi, SoftClearanceRepulsionPenalizesNearObstacles){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  // Set ESDF so base sphere (radius 0.26) has clearance 0.34 - 0.26 = 0.08 m (< 0.22 m, >= 0.03 m).
  std::fill(map.esdf_cm.begin(),map.esdf_cm.end(),34);
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.2;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  params.soft_clearance_m=.22f;params.w_soft_clearance=0.f;
  const auto no_soft=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  params.w_soft_clearance=40.f;
  const auto with_soft=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(no_soft.valid);ASSERT_TRUE(with_soft.valid);
  const float expected_soft=40.f*(.3f*.14f*.14f+.5f*.14f*.14f);
  EXPECT_NEAR(with_soft.total_cost-no_soft.total_cost,expected_soft,1e-3f);
}

TEST(SplineDialMppi, SelfCollisionRejectsPayloadIntersectingBase){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();
  const auto geometry=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;

  // Safe carrying posture passes self-collision check.
  go_planner_common::WholeBodyState safe_start;
  safe_start.arm={{0.04643402,1.47736019,-0.85645732,-0.60127442,0.15154103,0.61906439}};
  go_planner_mppi::Goal safe_goal;safe_goal.arm=safe_start.arm;
  const auto safe=go_planner_mppi::SplineDialMppi{}.solve(safe_start,safe_goal,map,points,{},
      go_planner_mppi::Limits{},params,mount);
  ASSERT_TRUE(safe.valid);
  EXPECT_EQ(safe.failure_self_collision_samples,0u);

  // Twisting wrist joint6 by +1.0 rad drives the 1.5 m rod into the base spheres.
  go_planner_common::WholeBodyState bad_start=safe_start;bad_start.arm[5]+=1.0;
  go_planner_mppi::Goal bad_goal;bad_goal.arm=bad_start.arm;
  const auto bad=go_planner_mppi::SplineDialMppi{}.solve(bad_start,bad_goal,map,points,{},
      go_planner_mppi::Limits{},params,mount);
  EXPECT_FALSE(bad.valid);
  EXPECT_EQ(bad.first_failure_reason,5u);
  EXPECT_GT(bad.failure_self_collision_samples,0u);
}

TEST(SplineDialMppi, NonZeroYawSlopeMaintainsConsistentBodyRollPitch){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  // World slope uphill along +X: gx = tan(0.25), gy = 0 -> world_pitch = -0.25, world_roll = 0.
  const float slope=0.25f,gx=std::tan(slope),gy=0.f;
  float r=0.f,p=0.f;
  go_planner_mppi::world_gradient_to_body_roll_pitch(gx,gy,0.f,r,p);
  EXPECT_NEAR(r,0.f,1e-5f);EXPECT_NEAR(p,-slope,1e-5f);
  go_planner_mppi::world_gradient_to_body_roll_pitch(gx,gy,static_cast<float>(M_PI/2.),r,p);
  EXPECT_NEAR(r,-slope,1e-5f);EXPECT_NEAR(p,0.f,1e-5f);
  go_planner_mppi::world_gradient_to_body_roll_pitch(gx,gy,static_cast<float>(M_PI),r,p);
  EXPECT_NEAR(r,0.f,1e-5f);EXPECT_NEAR(p,slope,1e-5f);

  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,-slope);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  go_planner_common::WholeBodyState start;start.yaw=M_PI/2.;start.roll=-slope;start.pitch=0.;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=0.;goal.y=.2;goal.yaw=M_PI/2.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);ASSERT_FALSE(result.states.empty());
  for(const auto& s:result.states){
    EXPECT_NEAR(s.pitch,0.,1e-4);
    EXPECT_NEAR(s.roll,-slope,1e-4);
    // Verify world body +Z normal aligns with terrain normal (-gx, -gy, 1) / norm.
    const auto tf=go_planner_common::from_xyz_rpy(0,0,0,s.roll,s.pitch,s.yaw);
    const double inv=1./std::hypot(gx,1.);
    EXPECT_NEAR(tf.v[2],-gx*inv,1e-4);
    EXPECT_NEAR(tf.v[6],0.,1e-4);
    EXPECT_NEAR(tf.v[10],inv,1e-4);
  }
}

TEST(SplineDialMppi, MixedPriorPoolFindsEscapeAgainstApproachingObstacle){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();
  const auto geometry=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
  go_planner_common::WholeBodyState start;
  start.arm={{0.04643402,1.47736019,-0.85645732,-0.60127442,0.15154103,0.61906439}};
  go_planner_mppi::Goal goal;goal.x=.5;goal.y=0.;goal.arm=start.arm;
  // Moving box starts clear at t=0 (x=0.80, y=1.05) and sweeps across the
  // forward rod path (vy=-0.45 m/s) so direct nominal fails while priors escape.
  go_planner_mppi::DynamicEllipse obstacle;
  obstacle.x=.80f;obstacle.y=1.05f;obstacle.z=.65f;obstacle.vx=0.f;obstacle.vy=-.45f;
  obstacle.radius_x=.15f;obstacle.radius_y=.15f;obstacle.half_height=.60f;obstacle.valid_for=.6f;
  go_planner_mppi::Parameters params;params.samples=512;params.iterations=3;params.max_vx=.15f;
  params.seed=42;params.enable_mixed_priors=true;
  go_planner_mppi::Limits limits;limits.velocity.fill(.75);
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{obstacle},
      limits,params,mount);
  EXPECT_FALSE(result.nominal_valid);
  ASSERT_TRUE(result.valid);
  EXPECT_GE(result.predicted_clearance,params.min_clearance);
}

TEST(SplineDialMppi, StairModePenalizesLateralAndYawMotion){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.30;goal.y=.12;goal.yaw=0.;goal.arm=start.arm;
  go_planner_mppi::Parameters flat;flat.samples=256;flat.iterations=2;flat.seed=77;
  auto stair=flat;stair.w_vy=6.0f;stair.w_wz=4.0f;stair.w_vx=0.005f;stair.max_vy=0.04f;
  const auto flat_res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},flat);
  const auto stair_res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},stair);
  ASSERT_TRUE(flat_res.valid);ASSERT_TRUE(stair_res.valid);
  float max_stair_vy=0.f;
  for(const auto& u:stair_res.controls)max_stair_vy=std::max(max_stair_vy,std::fabs(u[1]));
  EXPECT_LE(max_stair_vy,.0401f);
  EXPECT_GT(stair_res.states.back().x,start.x+.10);
}

TEST(SplineDialMppi, PreferReverseFollowsBacktrackWithoutSpinning){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.x=0.;start.y=0.;start.yaw=0.;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=-.30;goal.y=0.;goal.yaw=0.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  params.prefer_reverse=true;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);
  EXPECT_LT(result.controls.front()[0],-.10f);
  EXPECT_NEAR(result.controls.front()[2],0.f,1e-4f);
  EXPECT_NEAR(result.states.back().x,-.30,1e-3);
  EXPECT_NEAR(result.states.back().yaw,0.,1e-3);
}

TEST(SplineDialMppi, ZeroCopyDeviceSnapshotValidWithoutHost3dArrays){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=64,ny=64,nz=32;
  const auto n=static_cast<std::size_t>(nx)*ny*nz,nxy=static_cast<std::size_t>(nx)*ny;
  std::vector<std::uint8_t> occ(n,0),obs(n,1),self(n,0),svalid(nxy,1),stair(nxy,0);
  std::vector<float> sz(nxy,0.f),sr(nxy,0.f),sp(nxy,0.f);
  go_planner_perception::GpuCircularMap gpu(nx,ny,nz,.05f);
  gpu.set_occupancy(occ,obs);gpu.set_self_mask(self);
  gpu.set_support(sz,sr,sp,svalid,stair);gpu.rebuild_esdf();
  go_planner_mppi::GridSnapshot snap;
  snap.nx=nx;snap.ny=ny;snap.nz=nz;snap.resolution=.05f;
  snap.origin_x=-1.6f;snap.origin_y=-1.6f;snap.origin_z=-.5f;snap.map_version=7;
  // Deliberately leave 3D host vectors EMPTY (zero 3D D2H copy).
  snap.support_z=sz;snap.support_roll=sr;snap.support_pitch=sp;snap.support_valid=svalid;snap.stair=stair;
  snap.device_observed=gpu.device_observed();snap.device_esdf_cm=gpu.device_esdf_cm();
  snap.device_self_mask=gpu.device_self_mask();
  snap.device_support_valid=gpu.device_support_valid();snap.device_stair=gpu.device_stair();
  snap.device_support_z=gpu.device_support_z();snap.device_support_roll=gpu.device_support_roll();
  snap.device_support_pitch=gpu.device_support_pitch();
  ASSERT_TRUE(snap.valid());
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=128;params.iterations=2;
  const auto res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,snap,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(res.valid);
  EXPECT_GT(res.states.back().x,.15);
}

TEST(SplineDialMppi, EmergencyReverseUpToThirtyCmPerSec){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.x=0.;start.y=0.;start.yaw=0.;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=-.70;goal.y=0.;goal.yaw=0.;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  params.prefer_reverse=true;params.max_reverse_vx=.30f;
  for(float& noise:params.control_noise)noise=0.f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);
  EXPECT_NEAR(result.controls.front()[0],-.30f,1e-3f);
  EXPECT_LT(result.states.back().x,-.55);
}

TEST(SplineDialMppi, BenchmarkK512AndK1024OnSlim200x200x80DeviceView){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=200,ny=200,nz=80;
  const auto n=static_cast<std::size_t>(nx)*ny*nz,nxy=static_cast<std::size_t>(nx)*ny;
  std::vector<std::uint8_t> occ(n,0),obs(n,1),self(n,0),svalid(nxy,1),stair(nxy,0);
  std::vector<float> sz(nxy,0.f),sr(nxy,0.f),sp(nxy,0.f);
  go_planner_perception::GpuCircularMap gpu(nx,ny,nz,.05f);
  gpu.set_occupancy(occ,obs);gpu.set_self_mask(self);
  gpu.set_support(sz,sr,sp,svalid,stair);gpu.rebuild_esdf();
  go_planner_mppi::GridSnapshot snap;
  snap.nx=nx;snap.ny=ny;snap.nz=nz;snap.resolution=.05f;
  snap.origin_x=-5.f;snap.origin_y=-5.f;snap.origin_z=-.5f;snap.map_version=1;
  snap.support_z=sz;snap.support_roll=sr;snap.support_pitch=sp;snap.support_valid=svalid;snap.stair=stair;
  snap.device_observed=gpu.device_observed();snap.device_esdf_cm=gpu.device_esdf_cm();
  snap.device_self_mask=gpu.device_self_mask();
  snap.device_support_valid=gpu.device_support_valid();snap.device_stair=gpu.device_stair();
  snap.device_support_z=gpu.device_support_z();snap.device_support_roll=gpu.device_support_roll();
  snap.device_support_pitch=gpu.device_support_pitch();
  std::vector<go_planner_common::PayloadSurfacePoint> payload(96);
  for(int i=0;i<96;++i){payload[i].xyz={{0.,-.75+1.5*(i/95.),.08}};payload[i].radius=.035;}
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.80;goal.arm=start.arm;
  go_planner_mppi::SplineDialMppi solver;
  for(int K:{512,1024}){
    go_planner_mppi::Parameters params;params.samples=K;params.iterations=3;params.max_vx=.15f;params.max_vy=.10f;
    // Warm up 5 solves then record 30 solves for P50/P95/P99.
    for(int w=0;w<5;++w){params.seed=1+w;ASSERT_TRUE(solver.solve(start,goal,snap,payload,{},go_planner_mppi::Limits{},params).valid);}
    std::vector<float> times;times.reserve(30);
    for(int r=0;r<30;++r){
      params.seed=100+r;
      const auto res=solver.solve(start,goal,snap,payload,{},go_planner_mppi::Limits{},params);
      ASSERT_TRUE(res.valid);times.push_back(res.compute_ms);
    }
    std::sort(times.begin(),times.end());
    const float p50=times[15],p95=times[28],p99=times[29];
    const std::string tag="mppi_K"+std::to_string(K)+"_ms";
    testing::Test::RecordProperty((tag+"_p50").c_str(),std::to_string(p50));
    testing::Test::RecordProperty((tag+"_p95").c_str(),std::to_string(p95));
    testing::Test::RecordProperty((tag+"_p99").c_str(),std::to_string(p99));
    std::cout<<"[BENCHMARK] "<<tag<<" P50="<<p50<<" P95="<<p95<<" P99="<<p99<<std::endl;
  }
}

TEST(SplineDialMppi, FovSafetyDisablesBlindReverseAndScalesColdStartByHeading){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.x=0.;start.y=0.;start.yaw=0.;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  // Goal directly behind robot: in forward FOV mode (max_reverse_vx=0, enable_reverse_prior=false)
  // MPPI must never emit negative vx and must rotate in place rather than driving blind backward.
  go_planner_mppi::Goal goal;goal.x=-1.0;goal.y=0.05;goal.yaw=M_PI;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=256;params.iterations=2;params.seed=11;
  params.max_vx=0.0f;params.max_reverse_vx=0.0f;params.enable_reverse_prior=false;
  params.goal_yaw_weight=6.0f;
  const auto result=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(result.valid);
  for(const auto& u:result.controls){
    EXPECT_GE(u[0],-1e-6f);
    EXPECT_LE(u[0],1e-6f);
  }
  EXPECT_GT(std::fabs(result.states.back().yaw-start.yaw),0.20);
}

TEST(SplineDialMppi, VerifiedSixDofVerticalAndLowBeamPosturesAreSelfCollisionFree){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();
  const auto geometry=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
  const std::array<std::array<double,6>,4> poses={{
    {{-0.0870, 1.4143,-1.7817, 0.3970, 0.4873, 1.2160}},  // centered vertical +q6
    {{-0.0967, 1.4120,-1.7795, 0.4377, 0.4950,-1.9614}},  // centered vertical -q6
    {{-0.5784, 0.0800,-0.0800, 1.5355,-0.9888, 1.5168}},  // low-beam longitudinal right
    {{ 0.7477, 0.0800,-0.0800,-1.5461,-0.8211,-1.5234}},  // low-beam longitudinal left
  }};
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  params.base_height_m=0.3921332061704855f;params.min_self_clearance=0.02f;
  for(float& noise:params.control_noise)noise=0.f;
  for(const auto& q:poses){
    go_planner_common::WholeBodyState start;start.arm=q;
    go_planner_mppi::Goal goal;goal.x=0.;goal.y=0.;goal.arm=q;
    const auto res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
        go_planner_mppi::Limits{},params,mount);
    EXPECT_TRUE(res.valid);
    EXPECT_EQ(res.failure_self_collision_samples,0u);
  }
}

TEST(SplineDialMppi, NonUniformHorizonReachesThreePointTwoSecondsWithAlignedDynamicAndWarmStart){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  const auto map=open_snapshot();go_planner_common::WholeBodyState start;
  start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.0;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  params.use_nonuniform_dt=true;params.max_vx=0.25f;
  for(float& noise:params.control_noise)noise=0.f;
  const auto dts=go_planner_mppi::build_step_dts(params);
  float total_t=0.f;for(float d:dts)total_t+=d;
  EXPECT_NEAR(total_t,3.20f,1e-5f);
  const auto res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(res.valid);
  ASSERT_EQ(res.step_times.size(),static_cast<std::size_t>(go_planner_mppi::kHorizonSteps));
  EXPECT_NEAR(res.step_times[9],0.80f,1e-5f);
  EXPECT_NEAR(res.step_times.back(),3.20f,1e-5f);
  // At max_vx = 0.25 m/s over 3.20 s, terminal x reaches 0.25 * 3.20 = 0.80 m.
  EXPECT_NEAR(res.states.back().x,0.80,1e-4);

  // Verify warm-start shift on non-uniform physical times advances knots cleanly.
  std::vector<std::array<float,go_planner_mppi::kControlDim>> prev(go_planner_mppi::kHorizonSteps);
  float t_acc=0.f;
  for(int i=0;i<go_planner_mppi::kHorizonSteps;++i){
    prev[i].fill(0.f);
    prev[i][0]=0.05f*t_acc;
    t_acc+=dts[i];
  }
  const auto shifted=go_planner_mppi::build_shifted_nominal_knots(
      prev,0.80,params.dt,go_planner_mppi::Limits{},params);
  EXPECT_NEAR(shifted[0*9+0],0.04f,1e-4f);  // t=0.80 s -> 0.05 * 0.80 = 0.04
}

TEST(SplineDialMppi, SafeStartStrictlyRejectsAnyBelowThreeCentimeterOnEarlySteps){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto make_grazing_map=[](std::uint8_t esdf_cm_val){
    auto map=open_snapshot();
    // Place a thin wall slice strictly ahead of step=0's front base sphere
    // (front base sphere starts at x=0.22 in ix=54 with esdf=255; at step=2
    //  it reaches x=0.22+2*0.028=0.276 inside ix=55 [0.25, 0.30), then clears
    //  it on step>=3).
    const int ix=static_cast<int>(std::floor((0.27-map.origin_x)/map.resolution));
    for(int iz=0;iz<map.nz;++iz){
      for(int iy=0;iy<map.ny;++iy){
        map.esdf_cm[(static_cast<std::size_t>(iz)*map.ny+iy)*map.nx+ix]=esdf_cm_val;
      }
    }
    return map;
  };
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.0;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
  params.max_vx=0.35f;
  for(float& noise:params.control_noise)noise=0.f;

  // Case 1: clearance = 0.25 - 0.26 = -0.01 m on step 2 (previously allowed by -0.015 m window).
  const auto neg_map=make_grazing_map(25);
  const auto neg_res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,neg_map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(neg_res.valid);
  EXPECT_EQ(neg_res.first_failure_reason,3u);
  EXPECT_GE(neg_res.first_failure_step,1u);
  EXPECT_LE(neg_res.first_failure_step,3u);

  // Case 2: clearance = 0.28 - 0.26 = +0.02 m (< 0.03 m) on step 2 must also be rejected.
  const auto low_map=make_grazing_map(28);
  const auto low_res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,low_map,{}, {},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(low_res.valid);
  EXPECT_EQ(low_res.first_failure_reason,3u);
  EXPECT_GE(low_res.first_failure_step,1u);
  EXPECT_LE(low_res.first_failure_step,3u);
}

TEST(SplineDialMppi, IntrudedStartProducesOutwardEscapeInsteadOfStepZeroLockout){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();
  // Wall plane at x = -0.44 m: rear base sphere (x = -0.22 m, r = 0.26 m) starts at
  // clearance = (0.22 - 0.26) = -0.04 m (mild wall intrusion >= -0.15 m).
  for(int z=0;z<map.nz;++z){
    for(int y=0;y<map.ny;++y){
      for(int x=0;x<map.nx;++x){
        const float wx=map.origin_x+(x+0.5f)*map.resolution;
        const float dist_m=std::max(0.f,wx-(-0.44f));
        const int cm=std::min(255,static_cast<int>(std::lround(dist_m*100.f)));
        map.esdf_cm[(static_cast<std::size_t>(z)*map.ny+y)*map.nx+x]=static_cast<std::uint8_t>(cm);
      }
    }
  }
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=1.0;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=256;params.iterations=3;
  params.max_vx=0.25f;params.max_reverse_vx=0.20f;params.enable_reverse_prior=true;
  const auto escape=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(escape.valid);
  // Must strictly pull outward (+x) away from the wall and reach >= 0.03 m clearance.
  EXPECT_GT(escape.states[4].x,start.x+0.04);
  EXPECT_GT(escape.states.back().x,start.x+0.20);
  for(std::size_t k=1;k<escape.states.size();++k){
    EXPECT_GE(escape.states[k].x,escape.states[k-1].x-1e-3);
  }
  // A frozen trajectory that cannot pull out by step 4 must still be rejected.
  go_planner_mppi::Parameters frozen=params;
  frozen.max_vx=0.f;frozen.max_reverse_vx=0.f;frozen.max_vy=0.f;frozen.max_wz=0.f;
  for(float& n:frozen.control_noise)n=0.f;
  const auto stuck=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{}, {},
      go_planner_mppi::Limits{},frozen);
  EXPECT_FALSE(stuck.valid);
  EXPECT_EQ(stuck.first_failure_reason,3u);
  EXPECT_EQ(stuck.first_failure_step,4u);
}

TEST(SplineDialMppi, BalancedPayloadProgressAndInPlaceVerticalPostureConvergence){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  go_planner_mppi::Parameters params;
  EXPECT_NEAR(params.payload_progress_weight,0.15f,1e-6f);
  const auto map=open_snapshot();
  const auto geometry=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
  const std::array<double,6> kVertPos={{-0.0870,1.4143,-1.7817,0.3970,0.4873,1.2160}};
  go_planner_common::WholeBodyState start;
  start.arm={{0.0,0.7,-1.0,0.0,0.0,0.0}};
  go_planner_mppi::Goal goal;goal.x=0.0;goal.y=0.0;goal.yaw=1.4;goal.arm=kVertPos;
  params.samples=256;params.iterations=3;params.seed=19;
  params.base_height_m=0.3921332061704855f;
  params.max_vx=0.0f;params.max_reverse_vx=0.0f;params.max_vy=0.0f;
  params.goal_yaw_weight=6.0f;params.arm_goal_weight=0.35f;
  const auto res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
      go_planner_mppi::Limits{},params,mount);
  ASSERT_TRUE(res.valid);
  double dist_start=0.0,dist_end=0.0;
  for(int j=0;j<6;++j){
    dist_start+=(start.arm[j]-kVertPos[j])*(start.arm[j]-kVertPos[j]);
    dist_end+=(res.states.back().arm[j]-kVertPos[j])*(res.states.back().arm[j]-kVertPos[j]);
  }
  EXPECT_LT(dist_end,dist_start);
  EXPECT_GT(res.states.back().yaw,0.20);
}

TEST(SplineDialMppi, WbcPayloadComDeadbandHingeAndStairWeighting){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  go_planner_mppi::Parameters defaults;
  EXPECT_NEAR(defaults.w_com_hinge,0.4f,1e-6f);
  EXPECT_NEAR(defaults.w_com_inertia,0.3f,1e-6f);

  const auto map=open_snapshot();
  const auto geometry=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;

  // Zero-noise deterministic evaluation at fixed extended arm pose (COM outside deadband |x_base|>0.25)
  // vs centered vertical pose (COM inside deadband |x_base|<=0.25, |y_base|<=0.15).
  go_planner_mppi::Parameters p;
  p.samples=16;p.iterations=1;p.base_height_m=0.3921332061704855f;
  p.max_vx=0.0f;p.max_reverse_vx=0.0f;p.max_vy=0.0f;p.max_wz=0.0f;
  for(float& n:p.control_noise)n=0.f;

  // Extended forward arm pose: payload COM has |x_base| > 0.25 m.
  go_planner_common::WholeBodyState ext;
  ext.arm={{0.0,0.4,-0.3,0.0,0.0,0.0}};
  go_planner_mppi::Goal goal_ext;goal_ext.arm=ext.arm;
  p.w_com_hinge=0.0f;p.w_com_inertia=0.0f;
  const auto c_zero=go_planner_mppi::SplineDialMppi{}.solve(ext,goal_ext,map,points,{},
      go_planner_mppi::Limits{},p,mount);
  p.w_com_hinge=0.4f;
  const auto c_flat=go_planner_mppi::SplineDialMppi{}.solve(ext,goal_ext,map,points,{},
      go_planner_mppi::Limits{},p,mount);
  p.w_com_hinge=1.0f;  // 2.5x stair weighting
  const auto c_stair=go_planner_mppi::SplineDialMppi{}.solve(ext,goal_ext,map,points,{},
      go_planner_mppi::Limits{},p,mount);
  ASSERT_TRUE(c_zero.valid&&c_flat.valid&&c_stair.valid);
  const float delta_flat=c_flat.total_cost-c_zero.total_cost;
  const float delta_stair=c_stair.total_cost-c_zero.total_cost;
  EXPECT_GT(delta_flat,0.01f);
  EXPECT_NEAR(delta_stair,2.5f*delta_flat,1e-3f);

  // Tucked pose with payload COM = (0.134, 0.0, 0.774) strictly inside deadband
  // (|x_base| <= 0.25, |y_base| <= 0.15) -> exact zero hinge penalty!
  go_planner_common::WholeBodyState tucked;
  tucked.arm={{0.0,0.4,-1.4,0.0,0.0,0.0}};
  go_planner_mppi::Goal goal_tucked;goal_tucked.arm=tucked.arm;
  p.w_com_hinge=0.0f;p.w_com_inertia=0.0f;
  const auto v_zero=go_planner_mppi::SplineDialMppi{}.solve(tucked,goal_tucked,map,points,{},
      go_planner_mppi::Limits{},p,mount);
  p.w_com_hinge=1.0f;
  const auto v_hinge=go_planner_mppi::SplineDialMppi{}.solve(tucked,goal_tucked,map,points,{},
      go_planner_mppi::Limits{},p,mount);
  ASSERT_TRUE(v_zero.valid&&v_hinge.valid);
  EXPECT_NEAR(v_hinge.total_cost,v_zero.total_cost,1e-4f);

  // Rotational inertia coupling w_com_inertia: zero when wz == 0, strictly positive when wz != 0.
  p.w_com_hinge=0.0f;p.w_com_inertia=0.3f;
  const auto v_still_inert=go_planner_mppi::SplineDialMppi{}.solve(tucked,goal_tucked,map,points,{},
      go_planner_mppi::Limits{},p,mount);
  ASSERT_TRUE(v_still_inert.valid);
  EXPECT_NEAR(v_still_inert.total_cost,v_zero.total_cost,1e-4f);

  go_planner_mppi::Parameters p_rot=p;
  p_rot.max_wz=0.6f;p_rot.w_com_hinge=0.0f;
  go_planner_mppi::Goal goal_rot=goal_ext;goal_rot.yaw=1.2f;
  p_rot.w_com_inertia=0.0f;
  const auto r_zero=go_planner_mppi::SplineDialMppi{}.solve(ext,goal_rot,map,points,{},
      go_planner_mppi::Limits{},p_rot,mount);
  p_rot.w_com_inertia=0.3f;
  const auto r_inert=go_planner_mppi::SplineDialMppi{}.solve(ext,goal_rot,map,points,{},
      go_planner_mppi::Limits{},p_rot,mount);
  ASSERT_TRUE(r_zero.valid&&r_inert.valid);
  EXPECT_GT(r_inert.total_cost,r_zero.total_cost+1e-3f);
}

TEST(SplineDialMppi, SmallSpeedBumpPassesWhileAbruptStepRemainsRejected){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto map=open_snapshot();const auto nxy=static_cast<std::size_t>(map.nx)*map.ny;
  map.support_z.assign(nxy,0.f);map.support_roll.assign(nxy,0.f);map.support_pitch.assign(nxy,0.f);
  map.support_valid.assign(nxy,1);map.stair.assign(nxy,0);
  // 0.03 m rubber cable ramp across a 0.05 m local support grid (edge_slope=atan2(0.03,0.05)=0.54 rad):
  // wheel-leg traversable bump should pass while normal_slope stays <= 0.45 rad.
  for(int y=0;y<map.ny;++y)for(int x=52;x<=59;++x)
    map.support_z[static_cast<std::size_t>(y)*map.nx+x]=.03f;
  go_planner_common::WholeBodyState start;start.arm={{0.,1.5,-1.4,0.,0.,0.}};
  go_planner_mppi::Goal goal;goal.x=.35;goal.arm=start.arm;
  go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;params.max_vx=.15f;
  for(float& noise:params.control_noise)noise=0.f;
  const auto bump_ok=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{},{},
      go_planner_mppi::Limits{},params);
  ASSERT_TRUE(bump_ok.valid);
  ASSERT_FALSE(bump_ok.states.empty());
  EXPECT_NEAR(bump_ok.states.back().support_z,.03,1e-5);

  // An abrupt > 0.04 m non-stair step on the same 0.05 m grid must still be strictly rejected.
  for(int y=0;y<map.ny;++y)for(int x=52;x<=59;++x)
    map.support_z[static_cast<std::size_t>(y)*map.nx+x]=.045f;
  const auto steep_rej=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,{},{},
      go_planner_mppi::Limits{},params);
  EXPECT_FALSE(steep_rej.valid);
  EXPECT_EQ(steep_rej.first_failure_reason,2u);
}

TEST(SplineDialMppi, HomotopicXzSagittalPostureFamilyHasNoLateralSweepAndNoSelfCollision){
  const auto geometry=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  const auto mount_tf=go_planner_common::from_xyz_rpy(
      geometry.mount_xyz[0],geometry.mount_xyz[1],geometry.mount_xyz[2],
      geometry.mount_rpy[0],geometry.mount_rpy[1],geometry.mount_rpy[2]);
  constexpr double kBaseZ=0.438;
  constexpr double kRodHalfLen=0.75;
  constexpr double kRodHalfWidth=0.0225;
  constexpr double kLinkRadii[5]={0.095,0.060,0.060,0.055,0.050};

  auto eval_posture=[&](const std::array<double,6>& q,
                        double& out_max_abs_y,double& out_min_z,double& out_max_z,
                        double& out_min_self){
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q.data(),links);
    const auto payload_tf=go_planner_common::multiply(links[6],mount_tf);
    auto xform=[](const go_planner_common::Transform3d& t,double px,double py,double pz){
      return go_planner_common::Vec3d{
          t.v[0]*px+t.v[1]*py+t.v[2]*pz+t.v[3],
          t.v[4]*px+t.v[5]*py+t.v[6]*pz+t.v[7],
          t.v[8]*px+t.v[9]*py+t.v[10]*pz+t.v[11]};
    };
    const auto e0=xform(payload_tf,0.0,-kRodHalfLen,0.0);
    const auto e1=xform(payload_tf,0.0,+kRodHalfLen,0.0);
    out_max_abs_y=std::max(std::fabs(e0.y),std::fabs(e1.y))+kRodHalfWidth;
    out_min_z=std::min(e0.z,e1.z)+kBaseZ;
    out_max_z=std::max(e0.z,e1.z)+kBaseZ;
    // Mirror exact spline_dial_mppi.cu self-collision spheres (3 base spheres + proximal link0..4).
    out_min_self=1e9;
    for(const auto& pt:points){
      const auto p=xform(payload_tf,pt.xyz[0],pt.xyz[1],pt.xyz[2]);
      for(int b=0;b<3;++b){
        const double bx=(b-1)*0.22;
        const double d=std::sqrt((p.x-bx)*(p.x-bx)+p.y*p.y+p.z*p.z)-pt.radius-0.26;
        out_min_self=std::min(out_min_self,d);
      }
      for(int l=0;l<5;++l){
        const auto lp=go_planner_common::translation(links[l]);
        const double d=std::sqrt((p.x-lp.x)*(p.x-lp.x)+(p.y-lp.y)*(p.y-lp.y)+(p.z-lp.z)*(p.z-lp.z))
                       -pt.radius-kLinkRadii[l];
        out_min_self=std::min(out_min_self,d);
      }
    }
  };

  std::array<double,6> q_low{},q_vert{};
  for(int j=0;j<6;++j){
    q_low[j]=go_planner_common::kHomotopicLowLongArm[j];
    q_vert[j]=go_planner_common::kHomotopicVertArm[j];
  }
  double max_y=0.,min_z=0.,max_z=0.,min_self=0.;
  eval_posture(q_low,max_y,min_z,max_z,min_self);
  EXPECT_GE(min_z,0.765);
  EXPECT_LE(max_z,0.785);
  EXPECT_LE(max_y,0.22);
  EXPECT_GE(min_self,0.02);

  // 1. Linear interpolation q(u) = (1-u)*kHomotopicLowLongArm + u*kHomotopicVertArm, step 0.05.
  double worst_lin_y=0.0,worst_lin_self=1e9;
  for(int step=0;step<=20;++step){
    const double u=step*0.05;
    std::array<double,6> q{};
    for(int j=0;j<6;++j) q[j]=(1.0-u)*q_low[j]+u*q_vert[j];
    eval_posture(q,max_y,min_z,max_z,min_self);
    worst_lin_y=std::max(worst_lin_y,max_y);
    worst_lin_self=std::min(worst_lin_self,min_self);
    EXPECT_LE(max_y,0.22)<<"Lateral sweep violation at u="<<u;
    EXPECT_GE(min_self,0.02)<<"Self-collision violation at u="<<u;
  }

  // 2. Independent per-joint rate-limited transitions in BOTH directions (shield velocity-cap regime).
  double worst_rl_y=0.0,worst_rl_self=1e9;
  for(const double dq_cap:{0.04,0.10,0.18}){
    for(int dir=0;dir<2;++dir){
      auto cur=(dir==0)?q_low:q_vert;
      const auto& dst=(dir==0)?q_vert:q_low;
      for(int iter=0;iter<40;++iter){
        double rem=0.0;
        for(int j=0;j<6;++j){
          const double d=dst[j]-cur[j];
          cur[j]+=std::clamp(d,-dq_cap,dq_cap);
          rem=std::max(rem,std::fabs(dst[j]-cur[j]));
        }
        eval_posture(cur,max_y,min_z,max_z,min_self);
        worst_rl_y=std::max(worst_rl_y,max_y);
        worst_rl_self=std::min(worst_rl_self,min_self);
        EXPECT_LE(max_y,0.22)<<"Rate-limited lateral sweep violation dir="<<dir<<" dq="<<dq_cap;
        EXPECT_GE(min_self,0.02)<<"Rate-limited self-collision violation dir="<<dir<<" dq="<<dq_cap;
        if(rem<1e-9) break;
      }
    }
  }
  testing::Test::RecordProperty("homotopic_linear_max_abs_y",std::to_string(worst_lin_y));
  testing::Test::RecordProperty("homotopic_ratelimited_max_abs_y",std::to_string(worst_rl_y));
  testing::Test::RecordProperty("homotopic_min_self_clearance",std::to_string(std::min(worst_lin_self,worst_rl_self)));

  // 3. Cross-check endpoints and midpoints on GPU rollout kernel.
  if(gpu_available()){
    const auto map=open_snapshot();
    go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
    go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
    params.base_height_m=static_cast<float>(kBaseZ);params.min_self_clearance=0.02f;
    for(float& noise:params.control_noise)noise=0.f;
    for(const double u:{0.0,0.25,0.50,0.75,1.0}){
      std::array<double,6> q{};
      for(int j=0;j<6;++j) q[j]=(1.0-u)*q_low[j]+u*q_vert[j];
      go_planner_common::WholeBodyState start;start.arm=q;
      go_planner_mppi::Goal goal;goal.x=0.;goal.y=0.;goal.arm=q;
      const auto res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
          go_planner_mppi::Limits{},params,mount);
      EXPECT_TRUE(res.valid)<<"GPU solve failed at u="<<u;
      EXPECT_EQ(res.failure_self_collision_samples,0u)<<"GPU self-collision at u="<<u;
    }
  }
}

TEST(SplineDialMppi, MidHeightMultimodalSeedsSpanWorkspaceWithSafeLimitsAndSelfClearance){
  const auto geometry=go_planner_common::load_payload_yaml(
      GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  const go_planner_mppi::Limits lim{};
  const auto mount_tf=go_planner_common::from_xyz_rpy(
      geometry.mount_xyz[0],geometry.mount_xyz[1],geometry.mount_xyz[2],
      geometry.mount_rpy[0],geometry.mount_rpy[1],geometry.mount_rpy[2]);
  constexpr double kBaseZ=0.438;
  constexpr double kLinkR[7]={0.095,0.060,0.060,0.055,0.050,0.045,0.040};
  const auto base_tf=go_planner_common::from_xyz_rpy(0.,0.,kBaseZ,0.,0.,0.);

  auto check_seed=[&](const double q_arr[6],double& min_z,double& max_z,
                      double& min_y,double& max_y,double& elbow_y,double& min_self){
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q_arr,links);
    go_planner_common::Transform3d world_links[7];
    for(int i=0;i<7;++i) world_links[i]=go_planner_common::multiply(base_tf,links[i]);
    elbow_y=world_links[3].v[7];
    const auto payload_tf=go_planner_common::multiply(world_links[6],mount_tf);
    min_z=1e9;max_z=-1e9;min_y=1e9;max_y=-1e9;min_self=1e9;
    for(const auto& pt:points){
      const double wx=payload_tf.v[0]*pt.xyz[0]+payload_tf.v[1]*pt.xyz[1]+payload_tf.v[2]*pt.xyz[2]+payload_tf.v[3];
      const double wy=payload_tf.v[4]*pt.xyz[0]+payload_tf.v[5]*pt.xyz[1]+payload_tf.v[6]*pt.xyz[2]+payload_tf.v[7];
      const double wz=payload_tf.v[8]*pt.xyz[0]+payload_tf.v[9]*pt.xyz[1]+payload_tf.v[10]*pt.xyz[2]+payload_tf.v[11];
      min_z=std::min(min_z,wz);max_z=std::max(max_z,wz);
      min_y=std::min(min_y,wy);max_y=std::max(max_y,wy);
      for(int bs=0;bs<3;++bs){
        const double bx=(bs-1)*0.22;
        const double d=std::sqrt((wx-bx)*(wx-bx)+wy*wy+(wz-kBaseZ)*(wz-kBaseZ))-(pt.radius+0.26);
        min_self=std::min(min_self,d);
      }
      for(int li=0;li<5;++li){
        const double lx=world_links[li].v[3],ly=world_links[li].v[7],lz=world_links[li].v[11];
        const double d=std::sqrt((wx-lx)*(wx-lx)+(wy-ly)*(wy-ly)+(wz-lz)*(wz-lz))-(pt.radius+kLinkR[li]);
        min_self=std::min(min_self,d);
      }
    }
    for(int j=0;j<6;++j){
      EXPECT_GE(q_arr[j]-lim.lower[j],0.30)<<"Joint "<<j<<" too close to lower limit";
      EXPECT_GE(lim.upper[j]-q_arr[j],0.30)<<"Joint "<<j<<" too close to upper limit";
    }
  };

  double min_z=0,max_z=0,min_y=0,max_y=0,elbow_y=0,min_self=0;
  // 1. Mid-height centered tucked-elbow seed.
  check_seed(go_planner_common::kMidHeightCenteredArm,min_z,max_z,min_y,max_y,elbow_y,min_self);
  EXPECT_GE(min_z,1.10);EXPECT_LE(max_z,1.30);
  EXPECT_LE(std::fabs(elbow_y),0.05);
  EXPECT_LE(std::max(std::fabs(min_y),std::fabs(max_y)),0.08);
  EXPECT_GE(min_self,0.05);

  // 2. Mid-height right-side (-Y) over-table seed.
  check_seed(go_planner_common::kMidHeightSideRightArm,min_z,max_z,min_y,max_y,elbow_y,min_self);
  EXPECT_GE(min_z,1.10);EXPECT_LE(max_z,1.30);
  EXPECT_LT(0.5*(min_y+max_y),-0.20);
  EXPECT_LE(max_y,0.05);
  EXPECT_LE(elbow_y,0.05);
  EXPECT_GE(min_self,0.05);

  // 3. Mid-height left-side (+Y) over-table seed.
  check_seed(go_planner_common::kMidHeightSideLeftArm,min_z,max_z,min_y,max_y,elbow_y,min_self);
  EXPECT_GE(min_z,1.10);EXPECT_LE(max_z,1.30);
  EXPECT_GT(0.5*(min_y+max_y),0.20);
  EXPECT_GE(min_y,-0.05);
  EXPECT_GE(elbow_y,-0.05);
  EXPECT_GE(min_self,0.05);

  // 4. GPU rollout verification on all 3 mid-height seeds.
  if(gpu_available()){
    const auto map=open_snapshot();
    go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
    go_planner_mppi::Parameters params;params.samples=16;params.iterations=1;
    params.base_height_m=static_cast<float>(kBaseZ);params.min_self_clearance=0.02f;
    for(float& noise:params.control_noise)noise=0.f;
    for(const double* seed:{go_planner_common::kMidHeightCenteredArm,
                            go_planner_common::kMidHeightSideRightArm,
                            go_planner_common::kMidHeightSideLeftArm}){
      go_planner_common::WholeBodyState start;
      for(int j=0;j<6;++j) start.arm[j]=seed[j];
      go_planner_mppi::Goal goal;goal.x=0.;goal.y=0.;goal.arm=start.arm;
      const auto res=go_planner_mppi::SplineDialMppi{}.solve(start,goal,map,points,{},
          lim,params,mount);
      EXPECT_TRUE(res.valid);
      EXPECT_EQ(res.failure_self_collision_samples,0u);
    }
  }
}

TEST(SplineDialMppi, NeutralSeedAndLowMirrorsAreSymmetricAndCollisionFree){
  auto geometry=go_planner_common::load_payload_yaml(GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  const auto mount_tf=go_planner_common::from_xyz_rpy(
      geometry.mount_xyz[0],geometry.mount_xyz[1],geometry.mount_xyz[2],
      geometry.mount_rpy[0],geometry.mount_rpy[1],geometry.mount_rpy[2]);
  constexpr double kBaseZ=0.438;
  const auto base_tf=go_planner_common::from_xyz_rpy(0.,0.,kBaseZ,0.,0.,0.);
  go_planner_mppi::Limits lim;
  auto eval=[&](const double q[6],double& min_z,double& max_z,double& cy,double& min_self){
    go_planner_common::Transform3d links[7];
    go_planner_common::piper_fk_from_base(q,links);
    const auto ptf=go_planner_common::multiply(go_planner_common::multiply(base_tf,links[6]),mount_tf);
    min_z=10.;max_z=-10.;min_self=10.;cy=ptf.v[7];
    for(const auto& pt:points){
      const double wx=ptf.v[0]*pt.xyz[0]+ptf.v[1]*pt.xyz[1]+ptf.v[2]*pt.xyz[2]+ptf.v[3];
      const double wy=ptf.v[4]*pt.xyz[0]+ptf.v[5]*pt.xyz[1]+ptf.v[6]*pt.xyz[2]+ptf.v[7];
      const double wz=ptf.v[8]*pt.xyz[0]+ptf.v[9]*pt.xyz[1]+ptf.v[10]*pt.xyz[2]+ptf.v[11];
      min_z=std::min(min_z,wz);max_z=std::max(max_z,wz);
      for(int b=-1;b<=1;++b){
        const double bx=b*0.22;
        min_self=std::min(min_self,std::sqrt((wx-bx)*(wx-bx)+wy*wy+(wz-kBaseZ)*(wz-kBaseZ))-(pt.radius+0.26));
      }
    }
  };
  double nz0,nz1,ncy,nself;
  eval(go_planner_common::kNeutralVertArm,nz0,nz1,ncy,nself);
  EXPECT_LE(std::fabs(ncy),0.01);
  EXPECT_GE(nz1-nz0,1.40);
  EXPECT_GE(nself,0.04);
  for(int j=0;j<6;++j){
    EXPECT_GE(go_planner_common::kNeutralVertArm[j]-lim.lower[j],0.45);
    EXPECT_GE(lim.upper[j]-go_planner_common::kNeutralVertArm[j],0.45);
  }
  double lz0,lz1,lcy,lself,rz0,rz1,rcy,rself;
  eval(go_planner_common::kLowLeftMirrorArm,lz0,lz1,lcy,lself);
  eval(go_planner_common::kLowRightMirrorArm,rz0,rz1,rcy,rself);
  EXPECT_NEAR(lcy,-rcy,0.01);
  EXPECT_GT(lcy,0.10);
  EXPECT_LT(rcy,-0.10);
  EXPECT_NEAR(lz1,rz1,0.01);
  EXPECT_LE(lz1,0.85);
  EXPECT_GE(lself,0.04);
  EXPECT_GE(rself,0.04);
}

TEST(SplineDialMppi, EsdfOpennessGuidanceAndJointComfortSmoothMotion){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  auto geometry=go_planner_common::load_payload_yaml(GO_PLANNER_TEST_PAYLOADS,"long_rod_1500");
  const auto points=go_planner_common::sample_payload_surface(geometry,96,.035);
  go_planner_mppi::PayloadMount mount;mount.xyz=geometry.mount_xyz;mount.rpy=geometry.mount_rpy;
  // Build real 3D ESDF with a right-side wall at y <= -0.35 m (open on left +Y).
  constexpr int nx=100,ny=100,nz=50;
  go_planner_perception::GpuCircularMap gpu(nx,ny,nz,.05f);
  const auto n=static_cast<std::size_t>(nx)*ny*nz;
  std::vector<std::uint8_t> occupied(n,0),observed(n,1),self(n,0);
  for(int iz=0;iz<nz;++iz)for(int iy=0;iy<ny;++iy)for(int ix=0;ix<nx;++ix){
    const float wy=-2.5f+(iy+0.5f)*0.05f;
    if(wy<=-0.35f)occupied[(static_cast<std::size_t>(iz)*ny+iy)*nx+ix]=1;
  }
  gpu.set_occupancy(occupied,observed);gpu.set_self_mask(self);gpu.rebuild_esdf();
  auto map=open_snapshot();map.observed=observed;map.esdf_cm=gpu.esdf_cm();map.self_mask=self;
  go_planner_common::WholeBodyState start;
  for(int j=0;j<6;++j)start.arm[j]=go_planner_common::kMidHeightCenteredArm[j];
  go_planner_mppi::Goal goal;goal.x=0.60;goal.y=0.0;goal.arm=start.arm;
  go_planner_mppi::Parameters params;
  params.samples=512;params.iterations=3;params.seed=37;
  params.base_height_m=0.438f;params.use_nonuniform_dt=true;
  params.use_neutral_arm_seed=true;
  params.w_esdf_openness=18.0f;params.esdf_openness_gate_m=0.30f;params.esdf_openness_delta_m=0.15f;
  params.w_arm_accel=1.2f;params.w_arm_vel=0.45f;
  params.w_arm_comfort=0.40f;params.w_arm_limit_margin=4.0f;params.arm_limit_margin_rad=0.25f;
  const auto res=go_planner_mppi::SplineDialMppi{}.solve(
      start,goal,map,points,{},go_planner_mppi::Limits{},params,mount);
  ASSERT_TRUE(res.valid);
  EXPECT_GE(res.predicted_clearance,params.min_clearance);
  EXPECT_GT(res.states.back().x,start.x);
  EXPECT_LT(res.compute_ms,20.0f);
}

int main(int argc,char** argv){testing::InitGoogleTest(&argc,argv);return RUN_ALL_TESTS();}
