#include "go_planner_perception/gpu_circular_map.cuh"
#include <cuda_runtime.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace go_planner_perception {
namespace {
constexpr float kInf=1.0e20f;
void check(cudaError_t e,const char* what) {
  if(e!=cudaSuccess) throw std::runtime_error(std::string(what)+": "+cudaGetErrorString(e));
}
__host__ __device__ int wrap(int x,int n) { x%=n; return x<0?x+n:x; }
__host__ __device__ std::size_t index3(int x,int y,int z,int nx,int ny) {
  return (static_cast<std::size_t>(z)*ny+y)*nx+x;
}
__host__ __device__ std::size_t physical_index(int x,int y,int z,int nx,int ny,int nz,
                                                int ox,int oy,int oz) {
  return index3(wrap(x+ox,nx),wrap(y+oy,ny),wrap(z+oz,nz),nx,ny);
}

__global__ void set_log_kernel(const std::uint8_t* in_occ,const std::uint8_t* in_obs,
    std::int32_t* logodds,std::uint8_t* occ,std::uint32_t* obs,int nx,int ny,int nz,
    int ox,int oy,int oz) {
  const std::size_t logical=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(logical>=n)return;
  const int x=logical%nx,y=(logical/nx)%ny,z=logical/(static_cast<std::size_t>(nx)*ny);
  const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
  const bool hit=in_occ[logical]!=0; occ[p]=hit?1:0;obs[p]=in_obs[logical];logodds[p]=hit?100:0;
}

__global__ void set_self_mask_kernel(const std::uint8_t* input,std::uint8_t* output,
    int nx,int ny,int nz,int ox,int oy,int oz) {
  const std::size_t logical=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(logical>=n)return;
  const int x=logical%nx,y=(logical/nx)%ny,z=logical/(static_cast<std::size_t>(nx)*ny);
  output[physical_index(x,y,z,nx,ny,nz,ox,oy,oz)]=input[logical];
}

__global__ void carve_rays_kernel(const RayObservation* rays,int count,
    std::int32_t* logodds,std::uint32_t* observed,int nx,int ny,int nz,
    int ox,int oy,int oz) {
  const int r=blockIdx.x*blockDim.x+threadIdx.x;if(r>=count)return;
  const auto a=rays[r];
  int x=floorf(a.sx),y=floorf(a.sy),z=floorf(a.sz);
  const int ex=floorf(a.ex),ey=floorf(a.ey),ez=floorf(a.ez);
  const float dx=a.ex-a.sx,dy=a.ey-a.sy,dz=a.ez-a.sz;
  const int sx=(dx>0)-(dx<0),sy=(dy>0)-(dy<0),sz=(dz>0)-(dz<0);
  const float inf=INFINITY;
  const float txd=sx?fabsf(1.f/dx):inf,tyd=sy?fabsf(1.f/dy):inf,tzd=sz?fabsf(1.f/dz):inf;
  float tx=sx?((sx>0?x+1.f:x)-a.sx)/dx:inf;
  float ty=sy?((sy>0?y+1.f:y)-a.sy)/dy:inf;
  float tz=sz?((sz>0?z+1.f:z)-a.sz)/dz:inf;
  const int max_steps=nx+ny+nz+8;
  for(int step=0;step<max_steps && (x!=ex||y!=ey||z!=ez);++step) {
    if(x>=0&&x<nx&&y>=0&&y<ny&&z>=0&&z<nz) {
      const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
      atomicAdd(logodds+p,-40);atomicExch(observed+p,1u);
    }
    if(tx<=ty&&tx<=tz){x+=sx;tx+=txd;}
    else if(ty<=tz){y+=sy;ty+=tyd;}
    else {z+=sz;tz+=tzd;}
  }
}

__global__ void hit_rays_kernel(const RayObservation* rays,int count,
    std::int32_t* logodds,std::uint32_t* observed,int nx,int ny,int nz,
    int ox,int oy,int oz) {
  const int r=blockIdx.x*blockDim.x+threadIdx.x;if(r>=count)return;
  const auto a=rays[r];if(a.self_return||a.dynamic_return)return;
  const int x=floorf(a.ex),y=floorf(a.ey),z=floorf(a.ez);
  if(x<0||x>=nx||y<0||y>=ny||z<0||z>=nz)return;
  const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
  atomicAdd(logodds+p,85);atomicExch(observed+p,1u);
}

__global__ void clear_dynamic_boxes_kernel(const VoxelBox* boxes,int box_count,
    std::int32_t* logodds,std::uint8_t* occupied,int nx,int ny,int nz,
    int ox,int oy,int oz) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(i>=n)return;
  const int x=i%nx,y=(i/nx)%ny,z=i/(static_cast<std::size_t>(nx)*ny);
  for(int b=0;b<box_count;++b){
    const auto box=boxes[b];
    if(x>=box.min_x&&x<=box.max_x&&y>=box.min_y&&y<=box.max_y&&z>=box.min_z&&z<=box.max_z){
      const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
      if(logodds[p]>0)logodds[p]=0;
      occupied[p]=0;
      return;
    }
  }
}

__global__ void classify_kernel(std::int32_t* logodds,std::uint8_t* occupied,
                                std::size_t n) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
  int value=logodds[i];value=max(-200,min(200,value));logodds[i]=value;
  occupied[i]=value>=50?1:0;
}

__global__ void extend_fov_clipped_columns_kernel(std::uint8_t* occupied,
    const std::uint32_t* observed,int nx,int ny,int nz,int ox,int oy,int oz,
    int min_z,int max_z) {
  const int id=blockIdx.x*blockDim.x+threadIdx.x;
  if(id>=nx*ny)return;
  const int x=id%nx,y=id/nx;
  const int z0=max(0,min_z),z1=min(nz-1,max_z);
  const int z_scan=max(0,z0-3);
  int vertical_run=0;
  bool carrying=false;
  for(int z=z_scan;z<=z1;++z){
    const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
    if(occupied[p]){++vertical_run;if(vertical_run>=3)carrying=true;}
    else if(observed[p]){vertical_run=0;carrying=false;}
    else if(carrying&&z>=z0){occupied[p]=1;}
    else{vertical_run=0;}
  }
}

__global__ void clear_slid_kernel(std::int32_t* logodds,std::uint8_t* occupied,
    std::uint8_t* self_mask,std::uint32_t* observed,std::uint8_t* ground,float* da,float* db,
    int nx,int ny,int nz,int ox,int oy,int oz,int dx,int dy,int dz) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(i>=n)return;
  const int x=i%nx,y=(i/nx)%ny,z=i/(static_cast<std::size_t>(nx)*ny);
  const bool cx=dx>=nx||dx<=-nx||(dx>0&&x>=nx-dx)||(dx<0&&x< -dx);
  const bool cy=dy>=ny||dy<=-ny||(dy>0&&y>=ny-dy)||(dy<0&&y< -dy);
  const bool cz=dz>=nz||dz<=-nz||(dz>0&&z>=nz-dz)||(dz<0&&z< -dz);
  if(cx||cy||cz){const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
    logodds[p]=0;occupied[p]=0;self_mask[p]=0;observed[p]=0;ground[p]=0;da[p]=kInf;db[p]=kInf;}
}

__global__ void refresh_logical_views_kernel(
    const std::uint8_t* occ,const std::uint32_t* obs,const std::uint8_t* self_mask,
    std::uint8_t* logical_occ,std::uint8_t* logical_obs,std::uint8_t* logical_self,
    int nx,int ny,int nz,int ox,int oy,int oz) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  const std::size_t n=static_cast<std::size_t>(nx)*ny*nz;if(i>=n)return;
  const int x=i%nx,y=(i/nx)%ny,z=i/(static_cast<std::size_t>(nx)*ny);
  const auto p=physical_index(x,y,z,nx,ny,nz,ox,oy,oz);
  logical_occ[i]=occ[p];
  logical_obs[i]=obs[p]?1:0;
  logical_self[i]=self_mask[p];
}

__global__ void init_edt_kernel(const std::uint8_t* occ,const std::uint8_t* self_mask,
    float* d,std::size_t n,bool mask_self) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;
  if(i<n)d[i]=(occ[i]&&(!mask_self||!self_mask[i]))?0.f:kInf;
}

// Exact Felzenszwalb-Huttenlocher 1-D squared-distance transform.
// Uses a full 32-thread warp per CTA and transposed [q * 32 + lane] dynamic
// shared memory layout for zero bank conflicts and minimal SMEM footprint.
__global__ void edt_axis_kernel(const float* src,float* dst,int nx,int ny,int nz,int axis) {
  extern __shared__ float smem[];
  const int lines=axis==0?ny*nz:(axis==1?nx*nz:nx*ny);
  const int lane=threadIdx.x;const int line=blockIdx.x*32+lane;if(line>=lines)return;
  const int length=axis==0?nx:(axis==1?ny:nz);
  float* f=smem;
  float* z=f+static_cast<std::size_t>(length)*32;
  std::uint8_t* v=reinterpret_cast<std::uint8_t*>(z+static_cast<std::size_t>(length+1)*32);
  const std::size_t stride=axis==0?1u:(axis==1?static_cast<std::size_t>(nx):static_cast<std::size_t>(nx)*ny);
  const int base_x=axis==0?0:(line%nx);
  const int base_y=axis==0?(line%ny):(axis==1?0:(line/nx));
  const int base_z=axis==0?(line/ny):(axis==1?(line/nx):0);
  const std::size_t base=index3(base_x,base_y,base_z,nx,ny);
  for(int q=0;q<length;++q){
    f[q*32+lane]=src[base+static_cast<std::size_t>(q)*stride];
  }
  int k=0;v[lane]=0;z[lane]=-INFINITY;z[32+lane]=INFINITY;
  for(int q=1;q<length;++q){
    const float fq=f[q*32+lane]+static_cast<float>(q*q);
    float s;
    do {
      const int vk=static_cast<int>(v[k*32+lane]);
      s=(fq-(f[vk*32+lane]+static_cast<float>(vk*vk)))/(2.f*static_cast<float>(q-vk));
      if(s<=z[k*32+lane])--k;else break;
    } while(k>=0);
    if(k<0){k=0;v[lane]=static_cast<std::uint8_t>(q);z[lane]=-INFINITY;z[32+lane]=INFINITY;}
    else {++k;v[k*32+lane]=static_cast<std::uint8_t>(q);z[k*32+lane]=s;z[(k+1)*32+lane]=INFINITY;}
  }
  k=0;
  for(int q=0;q<length;++q){
    while(z[(k+1)*32+lane]<static_cast<float>(q))++k;
    const int vk=static_cast<int>(v[k*32+lane]);
    const float delta=static_cast<float>(q-vk);
    dst[base+static_cast<std::size_t>(q)*stride]=delta*delta+f[vk*32+lane];
  }
}

void launch_edt_axis(const float* src,float* dst,int nx,int ny,int nz,int axis) {
  const int lines=axis==0?ny*nz:(axis==1?nx*nz:nx*ny);
  const int length=axis==0?nx:(axis==1?ny:nz);
  const int blocks=(lines+31)/32;
  const std::size_t shared_bytes=static_cast<std::size_t>((2*length+1)*sizeof(float)+length)*32u;
  if(shared_bytes>48u*1024u){
    check(cudaFuncSetAttribute(edt_axis_kernel,cudaFuncAttributeMaxDynamicSharedMemorySize,
        static_cast<int>(shared_bytes)),"raise EDT dynamic shared memory");
  }
  edt_axis_kernel<<<blocks,32,shared_bytes>>>(src,dst,nx,ny,nz,axis);
}

__global__ void quantize_edt_kernel(const float* squared,std::uint8_t* out,
                                    std::size_t n,float resolution) {
  const std::size_t i=blockIdx.x*blockDim.x+threadIdx.x;if(i>=n)return;
  float meters=sqrtf(squared[i])*resolution;
  int cm=static_cast<int>(roundf(meters*100.f));cm=max(0,min(255,cm));out[i]=cm;
}

__global__ void detect_wall_above_support_kernel(
    const std::uint8_t* logical_occupied,const float* support_z,
    const std::uint8_t* support_valid,float origin_z,float resolution,
    int nx,int ny,int nz,std::uint8_t* wall_above_2d) {
  const int id=blockIdx.x*blockDim.x+threadIdx.x;
  const int nxy=nx*ny;
  if(id>=nxy)return;
  if(!support_valid[id]){wall_above_2d[id]=0;return;}
  const int x=id%nx,y=id/nx;
  const float gz=support_z[id];
  const int z0=max(0,min(nz-1,static_cast<int>(floorf((gz+.22f-origin_z)/resolution))));
  const int z1=max(0,min(nz-1,static_cast<int>(floorf((gz+.42f-origin_z)/resolution))));
  std::uint8_t wall=0;
  for(int zz=z0;zz<=z1;++zz){
    if(logical_occupied[(static_cast<std::size_t>(zz)*ny+y)*nx+x]){wall=1;break;}
  }
  wall_above_2d[id]=wall;
}

__global__ void project_2d_layer_kernel(
    const std::uint8_t* logical_observed,const std::uint8_t* logical_occupied,
    const std::uint8_t* logical_self_mask,const float* support_z,
    const std::uint8_t* support_valid,const std::uint8_t* near_stair,
    float fallback_ground_z,float origin_z,float resolution,
    int nx,int ny,int nz,std::uint8_t* out_observed_2d,std::uint8_t* out_occupied_2d) {
  const int id=blockIdx.x*blockDim.x+threadIdx.x;
  const int nxy=nx*ny;
  if(id>=nxy)return;
  const int x=id%nx,y=id/nx;
  const bool valid=support_valid[id]!=0;
  const float ground=valid?support_z[id]:fallback_ground_z;
  // 0.08 m non-stair floor margin clears 0.06 m single stair risers outside the
  // near_stair dilation zone while still catching all real walls and low obstacles.
  const float z_floor_margin=(near_stair&&near_stair[id])?.16f:.08f;
  // Use ceilf so the 2D obstacle projection band always starts strictly >= z_floor_margin
  // above ground (preventing floorf from pulling z0 down into a 3 cm threshold / cable ramp voxel).
  const int z0=max(0,static_cast<int>(ceilf((ground+z_floor_margin-origin_z)/resolution)));
  const int z1=min(nz-1,static_cast<int>(ceilf((ground+.80f-origin_z)/resolution)));
  std::uint8_t obs=0,occ=0;
  for(int z=z0;z<=z1;++z){
    const std::size_t voxel=(static_cast<std::size_t>(z)*ny+y)*nx+x;
    obs|=logical_observed[voxel];
    occ|=logical_occupied[voxel];
  }
  if(!obs&&logical_self_mask){
    for(int z=z0;z<=z1;++z){
      const std::size_t voxel=(static_cast<std::size_t>(z)*ny+y)*nx+x;
      if(logical_self_mask[voxel]){obs=1;break;}
    }
  }
  if(!valid)obs=0;
  out_observed_2d[id]=obs;
  out_occupied_2d[id]=occ;
}
}  // namespace

GpuCircularMap::GpuCircularMap(int nx,int ny,int nz,float resolution)
    :nx_(nx),ny_(ny),nz_(nz),resolution_(resolution) {
  if(nx<=0||ny<=0||nz<=0||nx>255||ny>255||nz>255||resolution<=0)
    throw std::invalid_argument("map dimensions must be 1..255 and resolution positive");
  const auto n=size();
  check(cudaMalloc(&log_odds_,n*sizeof(std::int32_t)),"alloc log odds");
  check(cudaMalloc(&occupied_,n),"alloc occupancy");check(cudaMalloc(&self_mask_,n),"alloc self mask");
  check(cudaMalloc(&observed_,n*sizeof(std::uint32_t)),"alloc observed");
  check(cudaMalloc(&ground_,n),"alloc ground");check(cudaMalloc(&distance_a_,n*sizeof(float)),"alloc EDT A");
  check(cudaMalloc(&distance_b_,n*sizeof(float)),"alloc EDT B");check(cudaMalloc(&esdf_,n),"alloc ESDF");
  check(cudaMalloc(&logical_occupied_,n),"alloc linear occupancy view");
  check(cudaMalloc(&logical_observed_,n),"alloc linear observed view");
  check(cudaMalloc(&logical_self_mask_,n),"alloc linear self-mask view");
  check(cudaMalloc(&logical_esdf_,n),"alloc linear ESDF view");
  check(cudaMalloc(&input_occupancy_,n),"alloc occupancy input staging");
  check(cudaMalloc(&input_observed_,n),"alloc observed input staging");
  check(cudaMalloc(&input_self_mask_,n),"alloc self-mask input staging");
  check(cudaMalloc(&support_z_,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"alloc support heights");
  check(cudaMalloc(&support_roll_,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"alloc support rolls");
  check(cudaMalloc(&support_pitch_,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"alloc support pitches");
  check(cudaMalloc(&support_valid_,static_cast<std::size_t>(nx_)*ny_),"alloc support validity");
  check(cudaMalloc(&support_stair_,static_cast<std::size_t>(nx_)*ny_),"alloc stair flags");
  check(cudaMalloc(&proj_observed_2d_,static_cast<std::size_t>(nx_)*ny_),"alloc 2d observed");
  check(cudaMalloc(&proj_occupied_2d_,static_cast<std::size_t>(nx_)*ny_),"alloc 2d occupied");
  check(cudaMalloc(&proj_near_stair_2d_,static_cast<std::size_t>(nx_)*ny_),"alloc 2d near stair");
  check(cudaMalloc(&wall_above_2d_,static_cast<std::size_t>(nx_)*ny_),"alloc 2d wall above");
  ray_capacity_=65536;
  check(cudaMalloc(&ray_buffer_,ray_capacity_*sizeof(RayObservation)),"alloc ray input buffer");
  check(cudaMemset(log_odds_,0,n*sizeof(std::int32_t)),"init log odds");
  check(cudaMemset(occupied_,0,n),"init occupancy");check(cudaMemset(self_mask_,0,n),"init self mask");
  check(cudaMemset(observed_,0,n*sizeof(std::uint32_t)),"init observed");
  check(cudaMemset(ground_,0,n),"init ground");
  check(cudaMemset(logical_occupied_,0,n),"init linear occupancy");
  check(cudaMemset(logical_observed_,0,n),"init linear observation");
  check(cudaMemset(logical_self_mask_,0,n),"init linear self-mask");
  check(cudaMemset(logical_esdf_,255,n),"init linear ESDF");
  check(cudaMemset(support_z_,0,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"init support heights");
  check(cudaMemset(support_roll_,0,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"init support rolls");
  check(cudaMemset(support_pitch_,0,static_cast<std::size_t>(nx_)*ny_*sizeof(float)),"init support pitches");
  check(cudaMemset(support_valid_,0,static_cast<std::size_t>(nx_)*ny_),"init support validity");
  check(cudaMemset(support_stair_,0,static_cast<std::size_t>(nx_)*ny_),"init stair flags");
  check(cudaMemset(proj_observed_2d_,0,static_cast<std::size_t>(nx_)*ny_),"init 2d observed");
  check(cudaMemset(proj_occupied_2d_,0,static_cast<std::size_t>(nx_)*ny_),"init 2d occupied");
  check(cudaMemset(proj_near_stair_2d_,0,static_cast<std::size_t>(nx_)*ny_),"init 2d near stair");
  check(cudaMemset(wall_above_2d_,0,static_cast<std::size_t>(nx_)*ny_),"init 2d wall above");
}

GpuCircularMap::~GpuCircularMap(){cudaFree(log_odds_);cudaFree(occupied_);cudaFree(self_mask_);cudaFree(observed_);
  cudaFree(ground_);cudaFree(distance_a_);cudaFree(distance_b_);cudaFree(esdf_);
  cudaFree(logical_occupied_);cudaFree(logical_observed_);cudaFree(logical_self_mask_);cudaFree(logical_esdf_);
  cudaFree(input_occupancy_);cudaFree(input_observed_);cudaFree(input_self_mask_);cudaFree(ray_buffer_);
  cudaFree(dynamic_box_buffer_);
  cudaFree(support_z_);cudaFree(support_roll_);cudaFree(support_pitch_);cudaFree(support_valid_);cudaFree(support_stair_);
  cudaFree(proj_observed_2d_);cudaFree(proj_occupied_2d_);cudaFree(proj_near_stair_2d_);cudaFree(wall_above_2d_);}

std::size_t GpuCircularMap::size()const{return static_cast<std::size_t>(nx_)*ny_*nz_;}

void GpuCircularMap::refresh_logical_views(bool force){
  if(defer_view_refresh_&&!force)return;
  const int blocks=static_cast<int>((size()+255)/256);
  refresh_logical_views_kernel<<<blocks,256>>>(
      occupied_,observed_,self_mask_,logical_occupied_,logical_observed_,logical_self_mask_,
      nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
  check(cudaGetLastError(),"refresh linear map views");
}

void GpuCircularMap::set_occupancy(const std::vector<std::uint8_t>& occ,
                                   const std::vector<std::uint8_t>& obs){
  if(occ.size()!=size()||obs.size()!=size())throw std::invalid_argument("map buffer size mismatch");
  {check(cudaMemcpy(input_occupancy_,occ.data(),size(),cudaMemcpyHostToDevice),"copy occupancy");
    check(cudaMemcpy(input_observed_,obs.data(),size(),cudaMemcpyHostToDevice),"copy observed");
    const int blocks=static_cast<int>((size()+255)/256);
    set_log_kernel<<<blocks,256>>>(input_occupancy_,input_observed_,log_odds_,occupied_,observed_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"set map launch");check(cudaDeviceSynchronize(),"set map sync");}
  refresh_logical_views();
}

void GpuCircularMap::set_self_mask(const std::vector<std::uint8_t>& mask){
  if(mask.size()!=size())throw std::invalid_argument("self-mask buffer size mismatch");
  {
    check(cudaMemcpy(input_self_mask_,mask.data(),size(),cudaMemcpyHostToDevice),"copy logical self mask");
    const int blocks=static_cast<int>((size()+255)/256);
    set_self_mask_kernel<<<blocks,256>>>(input_self_mask_,self_mask_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"set self mask launch");check(cudaDeviceSynchronize(),"set self mask sync");
  }
  refresh_logical_views();
}

void GpuCircularMap::set_support(const std::vector<float>& z,const std::vector<float>& roll,
    const std::vector<float>& pitch,const std::vector<std::uint8_t>& valid,
    const std::vector<std::uint8_t>& stair){
  const auto nxy=static_cast<std::size_t>(nx_)*ny_;
  if(z.size()!=nxy||roll.size()!=nxy||pitch.size()!=nxy||valid.size()!=nxy||stair.size()!=nxy)
    throw std::invalid_argument("support buffer size mismatch");
  check(cudaMemcpy(support_z_,z.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support heights");
  check(cudaMemcpy(support_roll_,roll.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support rolls");
  check(cudaMemcpy(support_pitch_,pitch.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support pitches");
  check(cudaMemcpy(support_valid_,valid.data(),nxy,cudaMemcpyHostToDevice),"copy support validity");
  check(cudaMemcpy(support_stair_,stair.data(),nxy,cudaMemcpyHostToDevice),"copy stair flags");
}

void GpuCircularMap::compute_wall_above_2d(const std::vector<float>& support_z,
    const std::vector<std::uint8_t>& support_valid,float origin_z,
    std::vector<std::uint8_t>& out_wall_above_2d){
  const auto nxy=static_cast<std::size_t>(nx_)*ny_;
  if(support_z.size()!=nxy||support_valid.size()!=nxy)
    throw std::invalid_argument("support 2d buffer size mismatch");
  check(cudaMemcpy(support_z_,support_z.data(),nxy*sizeof(float),cudaMemcpyHostToDevice),"copy support z for wall check");
  check(cudaMemcpy(support_valid_,support_valid.data(),nxy,cudaMemcpyHostToDevice),"copy support valid for wall check");
  const int blocks=static_cast<int>((nxy+255)/256);
  detect_wall_above_support_kernel<<<blocks,256>>>(
      logical_occupied_,support_z_,support_valid_,origin_z,resolution_,nx_,ny_,nz_,wall_above_2d_);
  check(cudaGetLastError(),"wall-above-support launch");
  out_wall_above_2d.resize(nxy);
  check(cudaMemcpy(out_wall_above_2d.data(),wall_above_2d_,nxy,cudaMemcpyDeviceToHost),"read 2d wall above");
}

void GpuCircularMap::project_2d_layer(const std::vector<std::uint8_t>& near_stair,
    float fallback_ground_z,float origin_z,
    std::vector<std::uint8_t>& out_observed_2d,
    std::vector<std::uint8_t>& out_occupied_2d){
  const auto nxy=static_cast<std::size_t>(nx_)*ny_;
  if(!near_stair.empty()&&near_stair.size()!=nxy)
    throw std::invalid_argument("near_stair 2d buffer size mismatch");
  const std::uint8_t* near_ptr=nullptr;
  if(!near_stair.empty()){
    check(cudaMemcpy(proj_near_stair_2d_,near_stair.data(),nxy,cudaMemcpyHostToDevice),"copy 2d near stair");
    near_ptr=proj_near_stair_2d_;
  }
  const int blocks=static_cast<int>((nxy+255)/256);
  project_2d_layer_kernel<<<blocks,256>>>(
      logical_observed_,logical_occupied_,logical_self_mask_,
      support_z_,support_valid_,near_ptr,fallback_ground_z,origin_z,resolution_,
      nx_,ny_,nz_,proj_observed_2d_,proj_occupied_2d_);
  check(cudaGetLastError(),"project 2d layer launch");
  out_observed_2d.resize(nxy);
  out_occupied_2d.resize(nxy);
  check(cudaMemcpy(out_observed_2d.data(),proj_observed_2d_,nxy,cudaMemcpyDeviceToHost),"read 2d observed");
  check(cudaMemcpy(out_occupied_2d.data(),proj_occupied_2d_,nxy,cudaMemcpyDeviceToHost),"read 2d occupied");
}

void GpuCircularMap::integrate_rays(const std::vector<RayObservation>& rays){
  if(rays.empty())return;
  if(rays.size()>ray_capacity_){cudaFree(ray_buffer_);ray_capacity_=std::max(rays.size(),ray_capacity_*2);
    check(cudaMalloc(&ray_buffer_,ray_capacity_*sizeof(RayObservation)),"grow persistent ray buffer");}
  {check(cudaMemcpy(ray_buffer_,rays.data(),rays.size()*sizeof(RayObservation),cudaMemcpyHostToDevice),"copy rays");
    const int blocks=static_cast<int>((rays.size()+127)/128);
    carve_rays_kernel<<<blocks,128>>>(ray_buffer_,rays.size(),log_odds_,observed_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"ray carve launch");
    hit_rays_kernel<<<blocks,128>>>(ray_buffer_,rays.size(),log_odds_,observed_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
    check(cudaGetLastError(),"ray hit launch");
    const int map_blocks=static_cast<int>((size()+255)/256);
    classify_kernel<<<map_blocks,256>>>(log_odds_,occupied_,size());
    check(cudaGetLastError(),"classify launch");check(cudaDeviceSynchronize(),"ray integration sync");
  }
  refresh_logical_views();
}

void GpuCircularMap::clear_dynamic_boxes(const std::vector<VoxelBox>& boxes){
  if(boxes.empty())return;
  if(boxes.size()>dynamic_box_capacity_){
    cudaFree(dynamic_box_buffer_);
    dynamic_box_capacity_=std::max(boxes.size(),std::max<std::size_t>(16,dynamic_box_capacity_*2));
    check(cudaMalloc(&dynamic_box_buffer_,dynamic_box_capacity_*sizeof(VoxelBox)),"grow dynamic box buffer");
  }
  check(cudaMemcpy(dynamic_box_buffer_,boxes.data(),boxes.size()*sizeof(VoxelBox),cudaMemcpyHostToDevice),"copy dynamic boxes");
  const int map_blocks=static_cast<int>((size()+255)/256);
  clear_dynamic_boxes_kernel<<<map_blocks,256>>>(dynamic_box_buffer_,static_cast<int>(boxes.size()),
      log_odds_,occupied_,nx_,ny_,nz_,ring_[0],ring_[1],ring_[2]);
  check(cudaGetLastError(),"clear dynamic boxes launch");
  check(cudaDeviceSynchronize(),"clear dynamic boxes sync");
  refresh_logical_views();
}

void GpuCircularMap::extend_fov_clipped_columns(int min_z,int max_z){
  if(min_z>max_z)return;
  const int nxy=nx_*ny_;
  const int blocks=(nxy+255)/256;
  extend_fov_clipped_columns_kernel<<<blocks,256>>>(occupied_,observed_,nx_,ny_,nz_,
      ring_[0],ring_[1],ring_[2],min_z,max_z);
  check(cudaGetLastError(),"extend FOV-clipped columns launch");
  check(cudaDeviceSynchronize(),"extend FOV-clipped columns sync");
  refresh_logical_views();
}

void GpuCircularMap::rebuild_esdf(bool mask_self_in_esdf){
  // A map transaction can batch self-mask and ray writes. Materialize the
  // logical-order views exactly once immediately before the ESDF pass.
  refresh_logical_views(true);
  defer_view_refresh_=false;
  const int blocks=static_cast<int>((size()+255)/256);
  cudaEvent_t events[12]{};
  if(profiling_enabled_)for(auto& event:events)check(cudaEventCreate(&event),"create ESDF profile event");
  auto record=[&](int event){if(profiling_enabled_)check(cudaEventRecord(events[event]),"record ESDF profile event");};
  record(0);
  record(1);
  init_edt_kernel<<<blocks,256>>>(logical_occupied_,logical_self_mask_,distance_a_,size(),mask_self_in_esdf);check(cudaGetLastError(),"EDT init");
  record(2);
  record(3);
  launch_edt_axis(distance_a_,distance_b_,nx_,ny_,nz_,0);check(cudaGetLastError(),"EDT X");
  record(4);
  record(5);
  launch_edt_axis(distance_b_,distance_a_,nx_,ny_,nz_,1);check(cudaGetLastError(),"EDT Y");
  record(6);
  record(7);
  launch_edt_axis(distance_a_,distance_b_,nx_,ny_,nz_,2);check(cudaGetLastError(),"EDT Z");
  record(8);
  record(9);
  quantize_edt_kernel<<<blocks,256>>>(distance_b_,logical_esdf_,size(),resolution_);
  check(cudaGetLastError(),"EDT quantize");record(10);record(11);
  check(cudaDeviceSynchronize(),"EDT sync");
  last_profile_={};
  if(profiling_enabled_){
    check(cudaEventElapsedTime(&last_profile_.total_kernel_ms,events[0],events[11]),"measure ESDF total");
    check(cudaEventElapsedTime(&last_profile_.initialize_ms,events[1],events[2]),"measure ESDF init");
    check(cudaEventElapsedTime(&last_profile_.x_axis_ms,events[3],events[4]),"measure ESDF x axis");
    check(cudaEventElapsedTime(&last_profile_.y_axis_ms,events[5],events[6]),"measure ESDF y axis");
    check(cudaEventElapsedTime(&last_profile_.z_axis_ms,events[7],events[8]),"measure ESDF z axis");
    check(cudaEventElapsedTime(&last_profile_.quantize_ms,events[9],events[10]),"measure ESDF quantize");
    for(auto event:events)cudaEventDestroy(event);
  }
}

void GpuCircularMap::slide(int dx,int dy,int dz){
  origin_[0]+=dx;origin_[1]+=dy;origin_[2]+=dz;
  ring_[0]=wrap(ring_[0]+dx,nx_);ring_[1]=wrap(ring_[1]+dy,ny_);ring_[2]=wrap(ring_[2]+dz,nz_);
  const int blocks=static_cast<int>((size()+255)/256);
  clear_slid_kernel<<<blocks,256>>>(log_odds_,occupied_,self_mask_,observed_,ground_,distance_a_,distance_b_,
      nx_,ny_,nz_,ring_[0],ring_[1],ring_[2],dx,dy,dz);
  check(cudaGetLastError(),"clear slid map");check(cudaDeviceSynchronize(),"slide sync");
  refresh_logical_views();
}

std::vector<std::uint8_t> GpuCircularMap::occupancy()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_occupied_,size(),cudaMemcpyDeviceToHost),"read linear occupancy");return out;}
std::vector<std::uint8_t> GpuCircularMap::observed()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_observed_,size(),cudaMemcpyDeviceToHost),"read linear observation");return out;}
std::vector<std::uint8_t> GpuCircularMap::self_mask()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_self_mask_,size(),cudaMemcpyDeviceToHost),"read linear self mask");return out;}
std::vector<std::uint8_t> GpuCircularMap::esdf_cm()const{std::vector<std::uint8_t> out(size());
  check(cudaMemcpy(out.data(),logical_esdf_,size(),cudaMemcpyDeviceToHost),"read linear ESDF");return out;}
}  // namespace go_planner_perception
