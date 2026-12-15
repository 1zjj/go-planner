#include <gtest/gtest.h>
#include <cuda_runtime.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include "go_planner_perception/gpu_circular_map.cuh"

namespace {
bool gpu_available(){int n=0;return cudaGetDeviceCount(&n)==cudaSuccess&&n>0;}
std::size_t at(int x,int y,int z,int nx,int ny){return (static_cast<std::size_t>(z)*ny+y)*nx+x;}
}

TEST(GpuCircularMap, ExactEuclideanDistanceAndIntegerSlide) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=9,ny=9,nz=7;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  std::vector<std::uint8_t> occ(nx*ny*nz,0),obs(nx*ny*nz,1);
  occ[at(4,4,3,nx,ny)]=1;map.set_occupancy(occ,obs);map.rebuild_esdf();
  auto d=map.esdf_cm();EXPECT_EQ(d[at(4,4,3,nx,ny)],0);
  EXPECT_EQ(d[at(7,4,3,nx,ny)],15);
  EXPECT_EQ(d[at(5,5,3,nx,ny)],7);
  map.slide(2,0,0);EXPECT_EQ(map.origin_x(),2);
  auto moved=map.occupancy();EXPECT_EQ(moved[at(2,4,3,nx,ny)],1);
  EXPECT_EQ(moved[at(7,4,3,nx,ny)],0);
  auto seen=map.observed();EXPECT_EQ(seen[at(7,4,3,nx,ny)],0);
}

TEST(GpuCircularMap, DdaRayCarvesFreeCellsAndMarksEndpoint) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=12,ny=8,nz=6;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  map.integrate_rays({{1.5f,2.5f,2.5f,7.5f,2.5f,2.5f}});
  const auto occ=map.occupancy();const auto obs=map.observed();
  for(int x=1;x<7;++x){EXPECT_EQ(occ[at(x,2,2,nx,ny)],0);EXPECT_EQ(obs[at(x,2,2,nx,ny)],1);}
  EXPECT_EQ(occ[at(7,2,2,nx,ny)],1);EXPECT_EQ(obs[at(7,2,2,nx,ny)],1);
  std::vector<std::uint8_t> direct(obs.size());
  ASSERT_EQ(cudaMemcpy(direct.data(),map.device_observed(),direct.size(),cudaMemcpyDeviceToHost),cudaSuccess);
  EXPECT_EQ(direct,obs);
}

TEST(GpuCircularMap, SupportLayerHasPersistentDeviceView){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  go_planner_perception::GpuCircularMap map(4,3,2,.05f);const std::size_t n=12;
  std::vector<float> z(n,.15f),roll(n,0.f),pitch(n,0.f);
  std::vector<std::uint8_t> valid(n,1),stair(n,0);stair[5]=1;
  map.set_support(z,roll,pitch,valid,stair);
  std::vector<std::uint8_t> gpu_stair(n);std::vector<float> gpu_z(n);
  ASSERT_EQ(cudaMemcpy(gpu_stair.data(),map.device_stair(),n,cudaMemcpyDeviceToHost),cudaSuccess);
  ASSERT_EQ(cudaMemcpy(gpu_z.data(),map.device_support_z(),n*sizeof(float),cudaMemcpyDeviceToHost),cudaSuccess);
  EXPECT_EQ(gpu_stair[5],1);EXPECT_NEAR(gpu_z[5],.15f,1e-6);
}

TEST(GpuCircularMap, SelfReturnDoesNotBecomeEnvironmentObstacleOrObservedFree) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=12,ny=8,nz=6;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  std::vector<std::uint8_t> self(nx*ny*nz,0);self[at(7,2,2,nx,ny)]=1;map.set_self_mask(self);
  map.integrate_rays({{1.5f,2.5f,2.5f,7.5f,2.5f,2.5f,true}});
  map.rebuild_esdf();
  const auto occ=map.occupancy();const auto obs=map.observed();const auto sm=map.self_mask();
  for(int x=1;x<7;++x){EXPECT_EQ(occ[at(x,2,2,nx,ny)],0);EXPECT_EQ(obs[at(x,2,2,nx,ny)],1);}
  EXPECT_EQ(occ[at(7,2,2,nx,ny)],0);
  EXPECT_EQ(obs[at(7,2,2,nx,ny)],0);
  EXPECT_EQ(sm[at(7,2,2,nx,ny)],1);
  EXPECT_EQ(map.esdf_cm()[at(7,2,2,nx,ny)],255);
}

TEST(GpuCircularMap, UnmaskedEsdfRetainsExternalObstaclesInsideSelfMask) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=12,ny=8,nz=6;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  std::vector<std::uint8_t> self(nx*ny*nz,0);self[at(7,2,2,nx,ny)]=1;map.set_self_mask(self);
  map.integrate_rays({{1.5f,2.5f,2.5f,7.5f,2.5f,2.5f,false}});
  map.rebuild_esdf(true);
  EXPECT_EQ(map.esdf_cm()[at(7,2,2,nx,ny)],255);
  map.rebuild_esdf(false);
  EXPECT_EQ(map.esdf_cm()[at(7,2,2,nx,ny)],0);
  EXPECT_EQ(map.esdf_cm()[at(6,2,2,nx,ny)],5);
}

TEST(GpuCircularMap, DynamicReturnCarvesFreeSpaceWithoutPollutingStaticEsdf) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=12,ny=8,nz=6;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  map.integrate_rays({{1.5f,2.5f,2.5f,7.5f,2.5f,2.5f,false,true}});
  map.rebuild_esdf(false);
  const auto occ=map.occupancy();const auto obs=map.observed();
  for(int x=1;x<7;++x){EXPECT_EQ(occ[at(x,2,2,nx,ny)],0);EXPECT_EQ(obs[at(x,2,2,nx,ny)],1);}
  EXPECT_EQ(occ[at(7,2,2,nx,ny)],0);
  EXPECT_EQ(obs[at(7,2,2,nx,ny)],0);
  EXPECT_EQ(map.esdf_cm()[at(7,2,2,nx,ny)],255);
}

TEST(GpuCircularMap, ClearDynamicBoxesRemovesResidualOccupancyWithoutFabricatingObserved) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=12,ny=8,nz=8;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  std::vector<std::uint8_t> occ(nx*ny*nz,0),obs(nx*ny*nz,0);
  // Residual dynamic obstacle hit at z=4, static floor hit at z=1, untouched unknown cell at (6,3,4).
  occ[at(5,3,4,nx,ny)]=1;obs[at(5,3,4,nx,ny)]=1;
  occ[at(5,3,1,nx,ny)]=1;obs[at(5,3,1,nx,ny)]=1;
  map.set_occupancy(occ,obs);
  map.clear_dynamic_boxes({{4,2,3,7,4,6}});
  map.rebuild_esdf(false);
  const auto after_occ=map.occupancy();const auto after_obs=map.observed();
  EXPECT_EQ(after_occ[at(5,3,4,nx,ny)],0);
  EXPECT_EQ(after_obs[at(5,3,4,nx,ny)],1);
  // Unknown cell inside dynamic box must NEVER become observed=1.
  EXPECT_EQ(after_obs[at(6,3,4,nx,ny)],0);
  // Ground cell below box min_z must remain intact.
  EXPECT_EQ(after_occ[at(5,3,1,nx,ny)],1);
  EXPECT_EQ(map.esdf_cm()[at(5,3,1,nx,ny)],0);
  EXPECT_EQ(map.esdf_cm()[at(5,3,4,nx,ny)],15);
}

TEST(GpuCircularMap, ExtendFovClippedColumnsProtectsUnobservedTopOnly) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=8,ny=8,nz=10;go_planner_perception::GpuCircularMap map(nx,ny,nz,.05f);
  std::vector<std::uint8_t> occ(nx*ny*nz,0),obs(nx*ny*nz,0);
  // Column (3,3): 3-voxel vertical wall at z=1..3, unobserved above z=4..7 -> extends occupied, keeps observed=0.
  for(int z=1;z<=3;++z){occ[at(3,3,z,nx,ny)]=1;obs[at(3,3,z,nx,ny)]=1;}
  // Column (5,3): 3-voxel vertical wall at z=1..3, observed-free at z=4 -> must stop extension immediately!
  for(int z=1;z<=3;++z){occ[at(5,3,z,nx,ny)]=1;obs[at(5,3,z,nx,ny)]=1;}
  obs[at(5,3,4,nx,ny)]=1;
  // Column (6,3): single-voxel horizontal stair tread at z=3 -> must NOT extend into a vertical wall!
  occ[at(6,3,3,nx,ny)]=1;obs[at(6,3,3,nx,ny)]=1;
  map.set_occupancy(occ,obs);
  map.extend_fov_clipped_columns(3,7);
  const auto after_occ=map.occupancy();const auto after_obs=map.observed();
  EXPECT_EQ(after_occ[at(3,3,5,nx,ny)],1);
  EXPECT_EQ(after_obs[at(3,3,5,nx,ny)],0);
  EXPECT_EQ(after_occ[at(5,3,4,nx,ny)],0);
  EXPECT_EQ(after_occ[at(5,3,5,nx,ny)],0);
  EXPECT_EQ(after_occ[at(6,3,5,nx,ny)],0);
}

TEST(GpuCircularMap, FullLocalVolumeEsdfBenchmarkAndEmptyMapSaturatesFar){
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  go_planner_perception::GpuCircularMap map(200,200,100,.05f);
  map.enable_profiling(true);
  const auto t0=std::chrono::steady_clock::now();map.rebuild_esdf();
  const auto elapsed=std::chrono::duration<float,std::milli>(std::chrono::steady_clock::now()-t0).count();
  const auto esdf=map.esdf_cm();ASSERT_EQ(esdf.size(),4000000u);
  EXPECT_EQ(esdf[esdf.size()/2],255);
  testing::Test::RecordProperty("esdf_200x200x100_ms",std::to_string(elapsed));
  const auto& profile=map.last_profile();
  testing::Test::RecordProperty("esdf_kernel_total_ms",std::to_string(profile.total_kernel_ms));
  testing::Test::RecordProperty("esdf_axis_x_ms",std::to_string(profile.x_axis_ms));
  testing::Test::RecordProperty("esdf_axis_y_ms",std::to_string(profile.y_axis_ms));
  testing::Test::RecordProperty("esdf_axis_z_ms",std::to_string(profile.z_axis_ms));
  testing::Test::RecordProperty("esdf_init_ms",std::to_string(profile.initialize_ms));
  testing::Test::RecordProperty("esdf_quantize_ms",std::to_string(profile.quantize_ms));
}

TEST(GpuCircularMap, Gpu2dProjectionMatchesCpuProjectionCellByCell) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=32,ny=28,nz=40;
  constexpr float res=.05f,origin_z=-.50f,fallback_ground=0.f;
  go_planner_perception::GpuCircularMap map(nx,ny,nz,res);
  const auto n=static_cast<std::size_t>(nx)*ny*nz;
  const auto nxy=static_cast<std::size_t>(nx)*ny;
  std::vector<std::uint8_t> occ(n,0),obs(n,0),self(n,0);
  std::vector<float> sz(nxy,0.f),sr(nxy,0.f),sp(nxy,0.f);
  std::vector<std::uint8_t> svalid(nxy,1),stair(nxy,0),near_stair(nxy,0);
  for(int y=0;y<ny;++y)for(int x=0;x<nx;++x){
    const auto id=static_cast<std::size_t>(y)*nx+x;
    sz[id]=0.05f*((x/4)%4);
    if((x+y)%9==0)svalid[id]=0;
    if(x>=12&&x<=20)near_stair[id]=1;
    // Place varied observed, occupied, and self_mask voxels across Z.
    const int zg=static_cast<int>(std::floor((sz[id]-origin_z)/res));
    if(zg+2<nz)obs[at(x,y,zg+2,nx,ny)]=((x+2*y)%3!=0)?1:0;
    if(zg+3<nz&&((x*3+y)%7==0)){occ[at(x,y,zg+3,nx,ny)]=1;obs[at(x,y,zg+3,nx,ny)]=1;}
    if(zg+6<nz&&((x+y)%11==0)){occ[at(x,y,zg+6,nx,ny)]=1;obs[at(x,y,zg+6,nx,ny)]=1;}
    if(zg+4<nz&&((x*5+y)%13==0)){self[at(x,y,zg+4,nx,ny)]=1;}
  }
  map.set_occupancy(occ,obs);
  map.set_self_mask(self);
  map.set_support(sz,sr,sp,svalid,stair);
  std::vector<std::uint8_t> gpu_obs2d,gpu_occ2d,gpu_wall2d;
  map.project_2d_layer(near_stair,fallback_ground,origin_z,gpu_obs2d,gpu_occ2d);
  map.compute_wall_above_2d(sz,svalid,origin_z,gpu_wall2d);
  ASSERT_EQ(gpu_obs2d.size(),nxy);ASSERT_EQ(gpu_occ2d.size(),nxy);ASSERT_EQ(gpu_wall2d.size(),nxy);
  for(int y=0;y<ny;++y)for(int x=0;x<nx;++x){
    const auto id=static_cast<std::size_t>(y)*nx+x;
    const float ground=svalid[id]?sz[id]:fallback_ground;
    const float z_margin=near_stair[id]?.16f:.08f;
    const int z0=std::max(0,static_cast<int>(std::ceil((ground+z_margin-origin_z)/res)));
    const int z1=std::min(nz-1,static_cast<int>(std::ceil((ground+.80f-origin_z)/res)));
    std::uint8_t cpu_obs=0,cpu_occ=0;
    for(int z=z0;z<=z1;++z){
      cpu_obs|=obs[at(x,y,z,nx,ny)];
      cpu_occ|=occ[at(x,y,z,nx,ny)];
    }
    if(!cpu_obs){
      for(int z=z0;z<=z1;++z)if(self[at(x,y,z,nx,ny)]){cpu_obs=1;break;}
    }
    if(!svalid[id])cpu_obs=0;
    EXPECT_EQ(gpu_obs2d[id],cpu_obs)<<"obs mismatch at ("<<x<<","<<y<<")";
    EXPECT_EQ(gpu_occ2d[id],cpu_occ)<<"occ mismatch at ("<<x<<","<<y<<")";
    std::uint8_t cpu_wall=0;
    if(svalid[id]){
      const int wz0=std::max(0,std::min(nz-1,static_cast<int>(std::floor((sz[id]+.22f-origin_z)/res))));
      const int wz1=std::max(0,std::min(nz-1,static_cast<int>(std::floor((sz[id]+.42f-origin_z)/res))));
      for(int z=wz0;z<=wz1;++z)if(occ[at(x,y,z,nx,ny)]){cpu_wall=1;break;}
    }
    EXPECT_EQ(gpu_wall2d[id],cpu_wall)<<"wall_above mismatch at ("<<x<<","<<y<<")";
  }
}

TEST(GpuCircularMap, ElevatedStairTreadsAndSixCmRiserAreNotProjectedAs2dWalls) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=24,ny=16,nz=40;
  constexpr float res=.05f,origin_z=-.50f,fallback_ground=0.f;
  go_planner_perception::GpuCircularMap map(nx,ny,nz,res);
  const auto n=static_cast<std::size_t>(nx)*ny*nz;
  const auto nxy=static_cast<std::size_t>(nx)*ny;
  std::vector<std::uint8_t> occ(n,0),obs(n,0),svalid(nxy,1),stair(nxy,0),near_stair(nxy,0);
  std::vector<float> sz(nxy,0.f),sr(nxy,0.f),sp(nxy,0.f);
  // Column (10,8): upper stair tread at +0.48 m with 0.06 m riser voxel (z=+0.54 m < 0.48+0.08).
  const auto stair_id=static_cast<std::size_t>(8)*nx+10;
  sz[stair_id]=0.48f;
  const int z_tread=static_cast<int>(std::floor((0.48f-origin_z)/res));
  const int z_riser=static_cast<int>(std::floor((0.54f-origin_z)/res));
  occ[at(10,8,z_tread,nx,ny)]=1; obs[at(10,8,z_tread,nx,ny)]=1;
  occ[at(10,8,z_riser,nx,ny)]=1; obs[at(10,8,z_riser,nx,ny)]=1;
  // Open air above tread observed free.
  for(int z=z_riser+1;z<nz;++z)obs[at(10,8,z,nx,ny)]=1;
  // Column (14,8): real wall rising +0.30 m above +0.48 m platform -> MUST project occupied!
  const auto wall_id=static_cast<std::size_t>(8)*nx+14;
  sz[wall_id]=0.48f;
  const int z_wall=static_cast<int>(std::floor((0.78f-origin_z)/res));
  occ[at(14,8,z_wall,nx,ny)]=1; obs[at(14,8,z_wall,nx,ny)]=1;

  map.set_occupancy(occ,obs);
  map.set_support(sz,sr,sp,svalid,stair);
  std::vector<std::uint8_t> gpu_obs2d,gpu_occ2d;
  map.project_2d_layer(near_stair,fallback_ground,origin_z,gpu_obs2d,gpu_occ2d);
  EXPECT_EQ(gpu_obs2d[stair_id],1u);
  EXPECT_EQ(gpu_occ2d[stair_id],0u);  // +0.48 m tread & 0.06 m riser must NOT become 2D wall!
  EXPECT_EQ(gpu_occ2d[wall_id],1u);   // Real wall at +0.30 m above platform MUST remain occupied!
}

TEST(GpuCircularMap, Slim200x200x80EsdfBenchmarkAndStairZWindowBounds) {
  if(!gpu_available())GTEST_SKIP()<<"CUDA device unavailable";
  constexpr int nx=200,ny=200,nz=80;
  constexpr float res=.05f;
  // Verify odom.z - 0.9 m covers [-0.5 m, +3.5 m] relative to feet on flat, ascent, and descent.
  constexpr double base_h=0.3921332061704855;
  for(double foot_z:{0.0, 0.48}){
    const double odom_z=foot_z+base_h;
    const double origin_z=std::floor((odom_z-0.9)/res)*res;
    const double top_z=origin_z+nz*res;
    EXPECT_LE(origin_z,foot_z-0.48+1e-6);  // Full 8-step descent (-0.48 m) fits inside window
    EXPECT_GE(top_z,foot_z+3.45-1e-6);     // >= 3.45 m overhead headroom above feet
  }
  go_planner_perception::GpuCircularMap map(nx,ny,nz,res);
  map.enable_profiling(true);
  // Warm up once, then measure 5 iterations.
  map.rebuild_esdf();
  std::vector<float> wall_ms;
  for(int i=0;i<5;++i){
    const auto t0=std::chrono::steady_clock::now();
    map.rebuild_esdf();
    wall_ms.push_back(std::chrono::duration<float,std::milli>(
        std::chrono::steady_clock::now()-t0).count());
  }
  std::sort(wall_ms.begin(),wall_ms.end());
  const float median_ms=wall_ms[wall_ms.size()/2];
  EXPECT_EQ(map.nx(),200);EXPECT_EQ(map.ny(),200);EXPECT_EQ(map.nz(),80);
  EXPECT_EQ(map.esdf_cm().size(),3200000u);
  testing::Test::RecordProperty("esdf_200x200x80_median_ms",std::to_string(median_ms));
  testing::Test::RecordProperty("esdf_200x200x80_kernel_ms",std::to_string(map.last_profile().total_kernel_ms));
  std::cout<<"[BENCHMARK] esdf_200x200x80 wall_median_ms="<<median_ms<<" kernel_ms="<<map.last_profile().total_kernel_ms<<std::endl;
}

int main(int argc,char** argv){
  testing::InitGoogleTest(&argc,argv);
  return RUN_ALL_TESTS();
}
