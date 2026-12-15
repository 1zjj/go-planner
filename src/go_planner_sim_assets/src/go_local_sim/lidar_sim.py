"""Deterministic visibility-limited point-cloud simulation for local tests."""
import math
import numpy as np

from go_local_core.geometry import box as make_box
from .scenes import event_box

def route_fraction(position,scene):
    points=[scene.start[:2],*[np.asarray(p,float) for p in scene.checkpoints],scene.goal[:2]]
    lengths=np.asarray([np.linalg.norm(b-a) for a,b in zip(points[:-1],points[1:])]);total=float(np.sum(lengths))
    best=(float('inf'),0.);travelled=0.
    for a,b,length in zip(points[:-1],points[1:],lengths):
        if length<=1e-9:continue
        u=float(np.clip((np.asarray(position[:2])-a)@(b-a)/(length*length),0.,1.))
        projection=a+u*(b-a);distance=float(np.linalg.norm(np.asarray(position[:2])-projection))
        if distance<best[0]:best=(distance,(travelled+u*length)/max(total,1e-9))
        travelled+=length
    return best[1]


def mid360_directions(horizontal_samples=560,vertical_samples=28,
                      vertical_min=math.radians(-7.),
                      vertical_max=math.radians(52.)):
    """Return one deterministic unit vector for every simulated laser shot.

    The old simulator projected an already sampled surface into angular bins;
    an empty bin therefore meant "no surface sample happened to land here",
    not "this laser missed".  This array is the actual acquisition lattice:
    every row is fired exactly once and can produce at most one nearest hit.
    """
    horizontal_samples=int(horizontal_samples);vertical_samples=int(vertical_samples)
    if horizontal_samples<1 or vertical_samples<1 or vertical_max<=vertical_min:
        raise ValueError('invalid MID360 angular lattice')
    azimuth=np.linspace(-math.pi,math.pi,horizontal_samples,endpoint=False)
    elevation=np.linspace(float(vertical_min),float(vertical_max),vertical_samples)
    ee,aa=np.meshgrid(elevation,azimuth,indexing='ij')
    cosine=np.cos(ee)
    return np.ascontiguousarray(np.c_[
        (cosine*np.cos(aa)).ravel(),
        (cosine*np.sin(aa)).ravel(),
        np.sin(ee).ravel()])


def _ray_box_distances(origin,directions,boxes,minimum_range,maximum_range,
                       batch_size=8):
    """Vectorised nearest positive ray/OBB slab intersection."""
    nearest=np.full(len(directions),float(maximum_range)+1.,float)
    origin=np.asarray(origin,float)
    boxes=list(boxes)
    for begin in range(0,len(boxes),int(batch_size)):
        batch=boxes[begin:begin+int(batch_size)]
        centres=np.asarray([box.center for box in batch],float)
        rotations=np.asarray([box.R for box in batch],float)
        halves=np.asarray([box.half for box in batch],float)
        # Box.R maps local vectors to world vectors.  Row-vector world input
        # is therefore transformed to local coordinates with ``@ box.R``.
        local_origin=np.einsum('bi,bij->bj',origin-centres,rotations)
        local_direction=np.einsum('ni,bij->bnj',directions,rotations,
            optimize=True)
        parallel=np.abs(local_direction)<1e-12
        outside=np.any(parallel&(
            np.abs(local_origin)[:,None,:]>halves[:,None,:]),axis=2)
        with np.errstate(divide='ignore',invalid='ignore'):
            a=(-halves[:,None,:]-local_origin[:,None,:])/local_direction
            b=( halves[:,None,:]-local_origin[:,None,:])/local_direction
        low=np.where(parallel,-np.inf,np.minimum(a,b))
        high=np.where(parallel,np.inf,np.maximum(a,b))
        enter=np.max(low,axis=2);leave=np.min(high,axis=2)
        distance=np.where((~outside)&(leave>=np.maximum(enter,0.)),
            np.where(enter>=minimum_range,enter,leave),np.inf)
        valid=(distance>=minimum_range)&(distance<=maximum_range)
        batch_nearest=np.min(np.where(valid,distance,np.inf),axis=0)
        nearest=np.minimum(nearest,batch_nearest)
    return nearest


def scene_ray_geometry(scene):
    """Compile declarative terrain into analytic planes and solid steps.

    Scenario terrain is intentionally restricted to a bounded plane plus
    rectangular platforms/stair treads.  Intersecting those primitives is
    both more accurate and substantially faster than sampling a Cartesian
    truth cloud or marching millions of raster points per scan.
    """
    terrain=(scene.config or {}).get('terrain',{})
    base_z=float(terrain.get('base_z',0.))
    slope_x=float(terrain.get('slope_x',0.)) if terrain.get('type')=='plane' else 0.
    slope_y=float(terrain.get('slope_y',0.)) if terrain.get('type')=='plane' else 0.
    planes=[(slope_x,slope_y,base_z,np.asarray(scene.bounds,float).copy())]
    solids=[]
    for index,platform in enumerate(terrain.get('platforms',[])):
        region=np.asarray(platform['region'],float);height=float(platform['height'])
        if height<=base_z:continue
        size=region[:,1]-region[:,0]
        solids.append(make_box('terrain_platform_'+str(index),
            [(region[0,0]+region[0,1])*.5,(region[1,0]+region[1,1])*.5,
             base_z+(height-base_z)*.5],
            [size[0],size[1],height-base_z]))
    for stair_index,stair in enumerate(terrain.get('stairs',[])):
        start=np.asarray(stair['start'],float)
        axis=np.asarray(stair.get('axis',[1.,0.]),float);axis/=np.linalg.norm(axis)
        steps=int(stair['steps']);tread=float(stair['tread']);rise=float(stair['rise'])
        width=float(stair['width']);top=float(stair.get('top_z',steps*rise))
        yaw=math.atan2(axis[1],axis[0])
        for step_index in range(steps):
            height=((step_index+1)*rise if stair.get('direction','up')=='up'
                else top-(step_index+1)*rise)
            if height<=base_z:continue
            centre=start+axis*((step_index+.5)*tread)
            solids.append(make_box('terrain_stair_{}_{}'.format(stair_index,step_index),
                [centre[0],centre[1],base_z+(height-base_z)*.5],
                [tread,width,height-base_z],[0.,0.,yaw]))
    return {'planes':planes,'boxes':solids}


def _ray_plane_distances(origin,directions,planes,minimum_range,maximum_range):
    """Nearest intersection with bounded z=a*x+b*y+c terrain planes."""
    nearest=np.full(len(directions),float(maximum_range)+1.,float)
    origin=np.asarray(origin,float)
    for a,b,c,bounds in planes:
        denominator=directions[:,2]-float(a)*directions[:,0]-float(b)*directions[:,1]
        numerator=float(a)*origin[0]+float(b)*origin[1]+float(c)-origin[2]
        with np.errstate(divide='ignore',invalid='ignore'):
            distance=numerator/denominator
        xy=origin[:2]+directions[:,:2]*distance[:,None]
        inside=((xy[:,0]>=bounds[0,0]-1e-9)&(xy[:,0]<=bounds[0,1]+1e-9)&
            (xy[:,1]>=bounds[1,0]-1e-9)&(xy[:,1]<=bounds[1,1]+1e-9))
        valid=inside&(distance>=minimum_range)&(distance<=maximum_range)
        nearest[valid]=np.minimum(nearest[valid],distance[valid])
    return nearest


def _ray_terrain_distances(origin,directions,terrain,minimum_range,maximum_range,
                           chunk_size=2048):
    """Intersect downward rays with a measured height field.

    XY cells are traversed at half the terrain raster spacing and the first
    height crossing is refined by six bisection steps.  The computation is
    chunked so a full 15.7k-ray frame has bounded temporary memory.
    """
    nearest=np.full(len(directions),float(maximum_range)+1.,float)
    if terrain is None:return nearest
    origin=np.asarray(origin,float);directions=np.asarray(directions,float)
    downward=np.flatnonzero(directions[:,2]<-1e-6)
    if not len(downward):return nearest
    layer_lo=np.asarray(terrain.origin,float)
    layer_hi=layer_lo+np.asarray(terrain.height.shape,float)*float(terrain.resolution)
    step=max(.025,.5*float(terrain.resolution))
    for begin in range(0,len(downward),int(chunk_size)):
        rows=downward[begin:begin+int(chunk_size)];ray=directions[rows]
        # Stop marching after leaving the finite XY terrain raster.
        exit_scale=np.full((len(ray),2),np.inf,float)
        for axis in range(2):
            positive=ray[:,axis]>1e-9;negative=ray[:,axis]<-1e-9
            exit_scale[positive,axis]=(layer_hi[axis]-origin[axis])/ray[positive,axis]
            exit_scale[negative,axis]=(layer_lo[axis]-origin[axis])/ray[negative,axis]
        limit=np.minimum(float(maximum_range),np.min(exit_scale,axis=1))
        active=limit>=float(minimum_range)
        if not np.any(active):continue
        active_rows=rows[active];active_ray=ray[active];active_limit=limit[active]
        count=max(1,int(math.ceil((float(np.max(active_limit))-minimum_range)/step))+1)
        distance=float(minimum_range)+step*np.arange(count,dtype=float)
        sample=origin[None,None,:]+active_ray[:,None,:]*distance[None,:,None]
        height,valid=terrain.nearest_heights(sample[:,:,:2].reshape(-1,2))
        height=np.asarray(height,float).reshape(len(active_ray),count)
        valid=np.asarray(valid,bool).reshape(len(active_ray),count)
        within=distance[None,:]<=active_limit[:,None]+1e-9
        crossed=valid&within&(sample[:,:,2]<=height+.002)
        any_cross=np.any(crossed,axis=1)
        if not np.any(any_cross):continue
        selected=np.flatnonzero(any_cross)
        first=np.argmax(crossed[selected],axis=1)
        hi=distance[first].copy();lo=np.maximum(float(minimum_range),hi-step)
        refine_ray=active_ray[selected]
        # Refine against the actual cell height, including stair/platform
        # discontinuities, instead of returning the coarse marching sample.
        for _ in range(6):
            middle=.5*(lo+hi)
            point=origin+refine_ray*middle[:,None]
            middle_height,middle_valid=terrain.nearest_heights(point[:,:2])
            below=np.asarray(middle_valid,bool)&(
                point[:,2]<=np.asarray(middle_height,float)+.002)
            hi=np.where(below,middle,hi);lo=np.where(below,lo,middle)
        nearest[active_rows[selected]]=hi
    return nearest


def render_ray_scan(boxes,terrain,sensor_position,sensor_rotation,
                    horizontal_samples=560,vertical_samples=28,
                    vertical_min=math.radians(-7.),vertical_max=math.radians(52.),
                    minimum_range=.10,maximum_range=30.,noise_std=.0,seed=0,
                    directions=None):
    """Fire angular rays and return nearest hits in the LiDAR frame.

    ``sensor_rotation`` maps LiDAR-frame vectors into world coordinates.  A
    row exists in the output only when the corresponding physical ray hits a
    box or the terrain height field inside the configured range.
    """
    position=np.asarray(sensor_position,float);rotation=np.asarray(sensor_rotation,float)
    if position.shape!=(3,) or rotation.shape!=(3,3):
        raise ValueError('render_ray_scan expects xyz and a 3x3 lidar rotation')
    local=(mid360_directions(horizontal_samples,vertical_samples,
        vertical_min,vertical_max) if directions is None else
        np.ascontiguousarray(directions,dtype=float).reshape(-1,3))
    norm=np.linalg.norm(local,axis=1)
    if np.any(~np.isfinite(local)) or np.any(norm<=1e-9):
        raise ValueError('ray directions must be finite and non-zero')
    local=local/norm[:,None]
    world_direction=local@rotation.T
    terrain_boxes=(terrain.get('boxes',[]) if isinstance(terrain,dict) else [])
    box_distance=_ray_box_distances(position,world_direction,
        list(boxes)+list(terrain_boxes),
        float(minimum_range),float(maximum_range))
    terrain_distance=(_ray_plane_distances(position,world_direction,
        terrain.get('planes',[]),float(minimum_range),float(maximum_range))
        if isinstance(terrain,dict) else
        _ray_terrain_distances(position,world_direction,terrain,
            float(minimum_range),float(maximum_range)))
    distance=np.minimum(box_distance,terrain_distance)
    hit=distance<=float(maximum_range)
    if not np.any(hit):return np.empty((0,3),float),np.empty(0,dtype=np.int64)
    selected_distance=distance[hit]
    if noise_std>0.:
        selected_distance+=np.random.default_rng(int(seed)).normal(
            0.,float(noise_std),len(selected_distance))
        selected_distance=np.clip(selected_distance,float(minimum_range),float(maximum_range))
    return local[hit]*selected_distance[:,None],np.flatnonzero(hit)


def render_scan(points,sensor_pose,horizontal_samples=900,vertical_samples=32,
                vertical_min=-.90,vertical_max=.35,minimum_range=.10,
                maximum_range=30.,noise_std=.02,seed=0,
                surface_resolution=.10):
    """Return visibility-limited hits from a sampled physical surface.

    A one-cell z-buffer is insufficient for sampled walls: at close range a
    10 cm wall patch spans several angular cells, and the empty cells expose
    samples from geometry behind it.  Multi-scale angular depth dilation
    gives each sampled patch its conservative angular footprint before the
    nearest-return selection.  It intentionally creates a shadow (no return)
    at an uncertain silhouette instead of fabricating a point behind it.
    """
    cloud=np.asarray(points,float);pose=np.asarray(sensor_pose,float)
    if cloud.ndim!=2 or cloud.shape[1]!=3 or pose.shape not in ((4,),(5,)):
        raise ValueError('render_scan expects Nx3 points and [x,y,z,yaw(,down_pitch)] pose')
    relative=cloud-pose[:3];yaw=float(pose[3]);pitch=float(pose[4]) if len(pose)==5 else 0.
    cy=math.cos(yaw);sy=math.sin(yaw);cp=math.cos(pitch);sp=math.sin(pitch)
    # R_world_lidar = Rz(yaw) Ry(down_pitch); row-vector conversion to
    # sensor coordinates is relative @ R_world_lidar.
    rotation=np.array([[cy*cp,-sy,cy*sp],[sy*cp,cy,sy*sp],[-sp,0.,cp]])
    local=relative@rotation
    ranges=np.linalg.norm(local,axis=1);horizontal=np.arctan2(local[:,1],local[:,0])
    vertical=np.arctan2(local[:,2],np.maximum(np.linalg.norm(local[:,:2],axis=1),1e-9))
    mask=(ranges>=minimum_range)&(ranges<=maximum_range)&(vertical>=vertical_min)&(vertical<=vertical_max)
    if not np.any(mask):return np.empty((0,3),float)
    indices=np.flatnonzero(mask);ranges=ranges[mask];horizontal=horizontal[mask];vertical=vertical[mask]
    hi=np.clip(np.floor((horizontal+math.pi)/(2.*math.pi)*horizontal_samples).astype(int),0,horizontal_samples-1)
    vi=np.clip(np.floor((vertical-vertical_min)/(vertical_max-vertical_min)*vertical_samples).astype(int),0,vertical_samples-1)
    bins=vi*horizontal_samples+hi
    depth=np.full((vertical_samples,horizontal_samples),np.inf,float)
    np.minimum.at(depth.ravel(),bins,ranges)
    # A 10 cm surface cell spans about 5.7 degrees at 1 m, 1.1 degrees
    # at 5 m, and less than one horizontal bin at long range.
    far=minimum_filter(depth,size=(3,3),mode=('nearest','wrap'))
    middle=minimum_filter(np.where(depth<=5.,depth,np.inf),size=(3,7),mode=('nearest','wrap'))
    close=minimum_filter(np.where(depth<=2.,depth,np.inf),size=(5,17),mode=('nearest','wrap'))
    occluder=np.minimum(far,np.minimum(middle,close))[vi,hi]
    tolerance=max(.04,float(surface_resolution)*.75,3.*float(noise_std))
    visible=ranges<=occluder+tolerance
    indices=indices[visible];ranges=ranges[visible];bins=bins[visible]
    if not len(indices):return np.empty((0,3),float)
    order=np.lexsort((ranges,bins));ordered_bins=bins[order]
    nearest=order[np.r_[True,ordered_bins[1:]!=ordered_bins[:-1]]]
    selected=indices[nearest];result=cloud[selected].copy()
    if noise_std>0. and len(result):
        ray=result-pose[:3];length=np.linalg.norm(ray,axis=1);unit=ray/np.maximum(length[:,None],1e-9)
        result+=unit*np.random.default_rng(int(seed)).normal(0.,float(noise_std),len(result))[:,None]
    return result

