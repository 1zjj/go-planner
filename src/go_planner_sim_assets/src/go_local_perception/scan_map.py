"""Robot-centric voxel map, immutable snapshots and a queryable 3-D ESDF."""
from dataclasses import dataclass
import hashlib
import math
import numpy as np
from scipy.ndimage import binary_closing,distance_transform_edt,maximum_filter,median_filter,minimum_filter,uniform_filter
from scipy.spatial import cKDTree

from go_local_core.terrain import TerrainPose, fit_ground


@dataclass(frozen=True)
class Traversability:
    pose: TerrainPose
    slope_rad: float
    roughness_m: float
    step_m: float
    samples: int


@dataclass(frozen=True)
class TerrainLayer:
    """Immutable 2.5-D terrain cache; arrays use XY indexing."""
    origin: np.ndarray
    resolution: float
    height: np.ndarray
    roll: np.ndarray
    pitch: np.ndarray
    slope: np.ndarray
    roughness: np.ndarray
    step: np.ndarray
    samples: np.ndarray

    def _query_fields(self,points,fields):
        p=np.asarray(points,float);single=p.shape==(2,);p=p.reshape(-1,2)
        u=(p-self.origin)/self.resolution-.5
        lo=np.floor(u).astype(int);fraction=u-lo;hi=lo+1
        shape=np.asarray(self.height.shape);inside=np.all((lo>=0)&(hi<shape),axis=1)
        out=[np.zeros(len(p),float) for _ in fields]
        for mask in range(4):
            bits=np.array([mask&1,(mask>>1)&1],int);index=lo+bits
            valid=inside
            weight=np.prod(np.where(bits,fraction,1.-fraction),axis=1)
            for target,field in zip(out,fields):
                target[valid]+=weight[valid]*field[index[valid,0],index[valid,1]]
        if single:return tuple(float(value[0]) for value in out)
        return tuple(out)

    def poses(self,points):
        return self._query_fields(points,(self.height,self.roll,self.pitch))

    def nearest_fields(self,points,fields):
        p=np.asarray(points,float);single=p.shape==(2,);p=p.reshape(-1,2)
        index=np.floor((p-self.origin)/self.resolution).astype(int)
        shape=np.asarray(self.height.shape);inside=np.all((index>=0)&(index<shape),axis=1)
        out=[]
        for field in fields:
            values=np.zeros(len(p),float);values[inside]=field[index[inside,0],index[inside,1]];out.append(values)
        if single:return tuple(float(value[0]) for value in out)
        return tuple(out)

    def nearest_heights(self,points):
        p=np.asarray(points,float);single=p.shape==(2,);p=p.reshape(-1,2)
        index=np.floor((p-self.origin)/self.resolution).astype(int)
        shape=np.asarray(self.height.shape);inside=np.all((index>=0)&(index<shape),axis=1)
        values=np.zeros(len(p),float);values[inside]=self.height[index[inside,0],index[inside,1]]
        # Height values are nearest-filled to support gradients at the edge
        # of a measured patch, but nearest fill is not observation evidence.
        # A wheel contact is valid only in a cell backed by recent ground
        # samples (expanded one cell below when the layer is built).
        valid_index=np.flatnonzero(inside)
        inside[valid_index]&=(self.samples[
            index[valid_index,0],index[valid_index,1]]>0.)
        if single:return float(values[0]),bool(inside[0])
        return values,inside

    def layered_heights(self,points,radius_cells=2,step_threshold=.03):
        """Fit each contact inside one local elevation layer.

        A wheel footprint may overlap both faces of a stair edge.  Ordinary
        bilinear interpolation averages those faces into a fictitious ramp,
        while nearest-neighbour lookup jumps a complete voxel at the cell
        boundary.  Select the height cluster connected to the query cell and
        fit only that layer.  The subsequent support-pose filter handles the
        physically finite wheel climb without ever mixing upper/lower treads.
        """
        p=np.asarray(points,float);single=p.shape==(2,);p=p.reshape(-1,2)
        nearest,inside=self.nearest_heights(p);result=np.asarray(nearest,float).copy()
        # Most safety-monitor samples lie on a locally planar floor.  Handle
        # those contacts with one vectorised bilinear query and reserve the
        # per-contact layer fit for actual step/edge neighbourhoods.  This is
        # mathematically the same single-layer interpolation, while avoiding
        # hundreds of Python lstsq calls in each 20 Hz monitor tick.
        smooth=np.asarray(self.poses(p)[0],float)
        local_step=np.asarray(self.nearest_fields(p,(self.step,))[0],float)
        planar=inside&(local_step<=.015)&(np.abs(smooth-nearest)<=float(step_threshold))
        result[planar]=smooth[planar]
        centre=np.floor((p-self.origin)/self.resolution).astype(int)
        shape=np.asarray(self.height.shape);radius=max(1,int(radius_cells))
        for row in np.flatnonzero(inside&~planar):
            index=centre[row];lo=np.maximum(index-radius,0);hi=np.minimum(index+radius+1,shape)
            ii,jj=np.meshgrid(np.arange(lo[0],hi[0]),np.arange(lo[1],hi[1]),indexing='ij')
            valid=self.samples[ii,jj]>0.
            if np.count_nonzero(valid)<3:continue
            values=self.height[ii[valid],jj[valid]].astype(float)
            # Anchor the cluster to the actual contact cell.  This preserves
            # a sharp tread edge and rejects the opposite face explicitly.
            layer=np.abs(values-nearest[row])<=float(step_threshold)
            if np.count_nonzero(layer)<3:continue
            xy=self.origin+(np.c_[ii[valid][layer],jj[valid][layer]].astype(float)+.5)*self.resolution
            values=values[layer];distance=np.linalg.norm(xy-p[row],axis=1)
            weight=1./np.maximum(distance,.5*self.resolution)
            A=np.c_[xy,np.ones(len(xy))]
            try:
                coefficient=np.linalg.lstsq(A*weight[:,None],values*weight,rcond=None)[0]
                estimate=float(np.r_[p[row],1.]@coefficient)
                if abs(estimate-nearest[row])<=float(step_threshold):result[row]=estimate
            except np.linalg.LinAlgError:
                result[row]=float(np.median(values))
        if single:return float(result[0]),bool(inside[0])
        return result,inside

    def report(self,x,y):
        z,roll,pitch,slope,roughness,step,samples=self._query_fields(
            [x,y],(self.height,self.roll,self.pitch,self.slope,self.roughness,self.step,self.samples))
        return Traversability(TerrainPose(z,roll,pitch),slope,roughness,step,int(round(samples)))


@dataclass(frozen=True)
class ESDFVolume:
    origin: np.ndarray
    resolution: float
    distance: np.ndarray
    gradient: tuple
    version: int

    def query(self, points, with_gradient=False):
        p=np.asarray(points,float);single=p.shape==(3,);p=p.reshape(-1,3)
        u=(p-self.origin)/self.resolution-.5
        lo=np.floor(u).astype(int);fraction=u-lo;hi=lo+1
        shape=np.asarray(self.distance.shape);inside=np.all((lo>=0)&(hi<shape),axis=1)
        values=np.full(len(p),-self.resolution);grads=np.zeros((len(p),3))
        for row in np.flatnonzero(inside):
            value=0.;gradient=np.zeros(3)
            for mask in range(8):
                bits=np.array([(mask>>axis)&1 for axis in range(3)],int)
                index=lo[row]+bits
                weight=float(np.prod(np.where(bits,fraction[row],1.-fraction[row])))
                value+=weight*self.distance[tuple(index)]
                gradient+=weight*np.array([g[tuple(index)] for g in self.gradient])
            values[row]=value;grads[row]=gradient
        if single:return (float(values[0]),grads[0]) if with_gradient else float(values[0])
        return (values,grads) if with_gradient else values


@dataclass(frozen=True)
class MapSnapshot:
    center: np.ndarray
    origin: np.ndarray
    resolution: float
    occupied: np.ndarray
    ground_points: np.ndarray
    version: int
    identity: str
    esdf: object=None
    terrain: object=None
    support_footprint: object=None
    stairs: object=None
    log_odds: object=None
    observed: object=None
    require_observed_free: bool=False
    occupied_indices: object=None
    occupancy_version: int=0
    slide_epoch: int=0


class SlidingVoxelMap:
    def __init__(self, resolution=0.05, size=(10.0, 10.0, 5.0), slide_threshold=0.2,
                 require_observed_free=False, decay_s=2.0):
        self.resolution = float(resolution)
        self.size = np.asarray(size, dtype=float)
        self.slide_threshold = float(slide_threshold)
        if self.resolution <= 0 or self.size.shape != (3,) or np.any(self.size <= 0):
            raise ValueError("Invalid sliding-map geometry")
        self.shape = np.maximum(1, np.ceil(self.size / self.resolution).astype(int))
        self.center = np.zeros(3)
        self.origin = self.center - self.shape * self.resolution / 2.0
        self.occupied = np.zeros(self.shape, dtype=bool)
        self.log_odds = np.zeros(self.shape, dtype=np.float32)
        self.observed = np.zeros(self.shape, dtype=bool)
        self.require_observed_free = bool(require_observed_free)
        self.decay_s = float(decay_s)
        self._last_cloud_s = None
        self.ground_points = np.empty((0, 3), dtype=float)
        self._ground_pending = {}
        self.static_boxes = []
        self.version = 0
        self.occupancy_version = 0
        self.slide_epoch = 0
        self._esdf = None
        self._terrain = None
        self._terrain_ground_id = None
        self._occupied_indices_version = -1
        self._occupied_indices_cache = np.empty((0,3),dtype=np.int32)
        self._occupancy_digest_version = -1
        self._occupancy_digest_cache = b''
        self.support_footprint = None
        self.stairs = []

    def configure_support(self,footprint):
        footprint=np.asarray(footprint,float)
        if footprint.ndim!=2 or footprint.shape[1]!=2 or len(footprint)<3:
            raise ValueError('support footprint must contain at least three XY contacts')
        self.support_footprint=footprint.copy()

    def support_report(self,x,y,yaw):
        if self.support_footprint is None or self.terrain_layer is None:
            report=self.traversability(x,y)
            from go_local_core.terrain_support import SupportReport
            return SupportReport(report.pose,np.empty((0,2)),np.empty(0),0,0.,report.slope_rad,report.roughness_m,report.step_m)
        from go_local_core.terrain_support import estimate_support
        return estimate_support(self.terrain_layer,self.support_footprint,x,y,yaw)

    def support_poses(self,states):
        states=np.asarray(states,float).reshape(-1,3)
        layer=self.terrain_layer
        if self.support_footprint is None or layer is None:
            z,roll,pitch=layer.poses(states[:,:2]) if layer is not None else (
                np.zeros(len(states)),np.zeros(len(states)),np.zeros(len(states)))
            return np.asarray(z),np.asarray(roll),np.asarray(pitch)
        # Vectorised four-contact support-plane fit.  The former Python loop
        # called dataclass construction, interpolation and lstsq once for each
        # finite-difference state (often 144 states per optimiser evaluation),
        # adding 200+ ms to an otherwise sub-50 ms local cycle.
        footprint=np.asarray(self.support_footprint,float)
        c=np.cos(states[:,2]);s=np.sin(states[:,2])
        ox=footprint[None,:,0]*c[:,None]-footprint[None,:,1]*s[:,None]
        oy=footprint[None,:,0]*s[:,None]+footprint[None,:,1]*c[:,None]
        contacts=np.stack((states[:,None,0]+ox,states[:,None,1]+oy),axis=2)
        heights,inside=layer.layered_heights(contacts.reshape(-1,2));heights=heights.reshape(len(states),-1);inside=inside.reshape(len(states),-1)
        z=np.zeros(len(states));roll=np.zeros(len(states));pitch=np.zeros(len(states));complete=np.all(inside,axis=1)
        if np.any(complete):
            A=np.concatenate((contacts[complete],np.ones((int(np.count_nonzero(complete)),len(footprint),1))),axis=2)
            ata=np.einsum('nfi,nfj->nij',A,A);atz=np.einsum('nfi,nf->ni',A,heights[complete])
            coefficients=np.linalg.solve(ata,atz);indices=np.flatnonzero(complete)
            z[indices]=coefficients[:,0]*states[indices,0]+coefficients[:,1]*states[indices,1]+coefficients[:,2]
            pitch[indices]=-np.arctan(coefficients[:,0]);roll[indices]=np.arctan(coefficients[:,1])
        missing=np.flatnonzero(~complete)
        if len(missing):
            # Roof LiDAR blind spots commonly leave all four wheel cells
            # unobserved even though a wide, sensor-derived floor strip is
            # present nearby.  ``estimate_support`` deliberately handles
            # that case, but calling it once per 5 mm audit state repeatedly
            # rescanned the complete terrain raster (64 scans per native
            # collision chunk).  Build the measured-cell tree once and apply
            # the identical dominant-layer / robust-plane gates to each
            # missing state.  This changes no support acceptance threshold.
            measured=np.argwhere(layer.samples>0.)
            if len(measured):
                measured_xy=layer.origin+(measured.astype(float)+.5)*layer.resolution
                measured_z=layer.height[measured[:,0],measured[:,1]].astype(float)
                tree=cKDTree(measured_xy)
                neighbourhoods=tree.query_ball_point(states[missing,:2],r=.85)
                for index,neighbours in zip(missing,neighbourhoods):
                    if (len(neighbours)<12 or (len(neighbours) and
                            np.max(np.ptp(measured_xy[neighbours],axis=0))<.45)):
                        neighbours=tree.query_ball_point(states[index,:2],r=1.65)
                    if len(neighbours)<12:continue
                    xy=measured_xy[neighbours];values=measured_z[neighbours]
                    if np.max(np.ptp(xy,axis=0))<.45:continue
                    ordered=np.sort(values);best_begin=best_end=end=0
                    for begin in range(len(ordered)):
                        end=max(end,begin)
                        while end<len(ordered) and ordered[end]-ordered[begin]<=.05:end+=1
                        if end-begin>best_end-best_begin:best_begin,best_end=begin,end
                    dominant=ordered[best_begin:best_end]
                    if len(dominant)>=max(12,int(math.ceil(.70*len(ordered)))):
                        z[index]=float(np.median(dominant));continue
                    A=np.c_[xy,np.ones(len(xy))]
                    coefficients=np.linalg.lstsq(A,values,rcond=None)[0]
                    residual=values-A@coefficients;median=float(np.median(residual))
                    inlier=np.abs(residual-median)<=.025
                    if np.count_nonzero(inlier)<12:continue
                    A=A[inlier];values=values[inlier];xy=xy[inlier]
                    a,b,c0=np.linalg.lstsq(A,values,rcond=None)[0]
                    residual=values-A@np.array([a,b,c0])
                    rough=float(np.sqrt(np.mean(residual*residual)))
                    height_range=float(np.ptp(values));slope=math.atan(math.hypot(float(a),float(b)))
                    if rough>.015 or height_range>.06 or slope>math.radians(15.):continue
                    z[index]=float(a*states[index,0]+b*states[index,1]+c0)
                    pitch[index]=-math.atan(float(a));roll[index]=math.atan(float(b))
        # Ordered trajectory samples receive a causal 6 Hz support filter.
        # Its first-order group-delay bound is 1/(2*pi*fc)=26.6 ms, below the
        # 35 ms budget.  Rate and acceleration limiting model a finite wheel
        # climb instead of transferring a voxel edge directly to the arm.
        if len(states)>1:
            from go_local_core.terrain_support import filter_support_sequence
            z,roll,pitch=filter_support_sequence(states,z,roll,pitch)
        return z,roll,pitch

    def stair_report(self,x,y,yaw):
        point=np.array([x,y],float)
        for stair in self.stairs:
            start=np.asarray(stair['start'],float);axis=np.asarray(stair.get('axis',[1.,0.]),float);axis/=np.linalg.norm(axis)
            relative=point-start;along=float(relative@axis);side=float(relative@np.array([-axis[1],axis[0]]))
            if 0.<=along<=float(stair['steps'])*float(stair['tread']) and abs(side)<=float(stair['width'])/2.:
                error=abs((float(yaw)-math.atan2(axis[1],axis[0])+math.pi/2.)%math.pi-math.pi/2.)
                return True,error,float(stair['rise'])
        return False,0.,0.

    def reset(self, center=(0.0, 0.0, 0.0)):
        self.center = np.asarray(center, dtype=float).copy()
        if self.center.shape != (3,) or not np.all(np.isfinite(self.center)):
            raise ValueError("Map center must be finite xyz")
        self.origin = self.center - self.shape * self.resolution / 2.0
        self.occupied.fill(False)
        self.log_odds.fill(0.)
        self.observed.fill(False)
        self.ground_points=np.empty((0,3),dtype=float)
        self._ground_pending.clear()
        self._rasterize_static()
        if self.static_boxes:
            self.log_odds[self.occupied]=4.
            self.observed.fill(True)
        self._esdf = None
        self._terrain = None
        self.version += 1
        self.occupancy_version += 1
        self.slide_epoch += 1

    def maybe_slide(self, center):
        center = np.asarray(center, dtype=float)
        if np.linalg.norm(center[:2] - self.center[:2]) >= self.slide_threshold:
            old_origin=self.origin.copy();old_log=self.log_odds;old_observed=self.observed
            old_ground=self.ground_points
            self.center=center.copy();self.origin=self.center-self.shape*self.resolution/2.
            shift=np.rint((self.origin-old_origin)/self.resolution).astype(int)
            next_log=np.zeros(self.shape,np.float32);next_observed=np.zeros(self.shape,bool)
            src=[];dst=[]
            for amount,limit in zip(shift,self.shape):
                if amount>=0:
                    src.append(slice(amount,limit));dst.append(slice(0,limit-amount))
                else:
                    src.append(slice(0,limit+amount));dst.append(slice(-amount,limit))
            if all(value.stop>value.start for value in src):
                next_log[tuple(dst)]=old_log[tuple(src)]
                next_observed[tuple(dst)]=old_observed[tuple(src)]
            self.log_odds=next_log;self.observed=next_observed
            self.occupied=self.log_odds>.50
            if self.static_boxes:
                self._rasterize_static();self.log_odds[self.occupied]=4.
            if len(old_ground):
                index=self.index(old_ground);self.ground_points=old_ground[self.inside_index(index)]
            self._esdf=None;self._terrain=None;self._terrain_ground_id=None;self.version+=1
            self.occupancy_version+=1
            self.slide_epoch+=1
            return True
        return False

    def index(self, points):
        p = np.asarray(points, dtype=float)
        return np.floor((p - self.origin) / self.resolution).astype(int)

    def inside_index(self, idx):
        i = np.asarray(idx)
        return np.all((i >= 0) & (i < self.shape), axis=-1)

    def world(self, idx):
        return self.origin + (np.asarray(idx, dtype=float) + 0.5) * self.resolution

    def insert_cloud(self, points, sensor_center=None, sensor_origin=None,
                     ground_percentile=12.0, stamp_s=None, max_rays=0,
                     raycast_max_range=5.0):
        import time
        insert_began=time.perf_counter();timing={}
        points = np.asarray(points, dtype=float)
        if points.ndim != 2 or points.shape[1] != 3:
            raise ValueError("Point cloud must be Nx3")
        points = points[np.all(np.isfinite(points), axis=1)]
        slid=self.maybe_slide(sensor_center) if sensor_center is not None else False
        if len(points) == 0:
            return 0
        if stamp_s is not None and self._last_cloud_s is not None and stamp_s<self._last_cloud_s:
            raise ValueError('Point cloud timestamp regressed')
        if stamp_s is not None and self._last_cloud_s is not None and self.decay_s>0:
            factor=math.exp(-max(0.,float(stamp_s)-self._last_cloud_s)/self.decay_s)
            self.log_odds*=factor
        if stamp_s is not None:self._last_cloud_s=float(stamp_s)
        timing['decay_ms']=1000.*(time.perf_counter()-insert_began)
        ground_began=time.perf_counter()
        # Segment support surfaces per XY column and relative to the sensor,
        # not by a whole-frame percentile.  With the real MID-360 -7 degree
        # lower FOV a corridor scan contains mostly walls; its 12th percentile
        # can be half a metre above the floor and used to tilt/lift the robot.
        ground_mask=np.zeros(len(points),bool)
        # Occupancy classification may grow a trusted horizontal seed across
        # nearby returns on the same layer.  Those extra returns are useful for
        # clearing near-floor speckle, but are not independent terrain-height
        # measurements: range quantisation/noise can put all of them above the
        # actual surface and bias a per-cell median upward.  Keep a separate
        # mask for the normal-checked, lowest-per-cell support observations.
        support_ground_mask=np.zeros(len(points),bool)
        origin=np.asarray(sensor_origin if sensor_origin is not None else sensor_center,float) if (sensor_origin is not None or sensor_center is not None) else None
        if origin is not None and origin.shape==(3,) and np.all(np.isfinite(origin)):
            plausible=np.flatnonzero(points[:,2]<=origin[2]-.12)
            if len(plausible):
                if len(points)>=20:
                    # A single return in a wall XY column has zero vertical
                    # range and was previously mislabelled as ground.  Use a
                    # local 3-D surface normal instead: floor/platform/tread
                    # samples have a near-vertical normal, while walls,
                    # rails and risers do not.  FAST-LIO's 20 cm output
                    # filter is sparse, so a 35 cm neighbourhood is used.
                    tree=cKDTree(points);horizontal=[]
                    # Estimate at most one lowest candidate per 10 cm XY
                    # cell.  Repeating the same eigendecomposition for every
                    # point in a dense wall/floor column needlessly held the
                    # Python map worker near 50 ms and reduced the nominal
                    # 20 Hz safety callback rate.
                    normal_cell=max(self.resolution*2.,.10)
                    normal_keys=np.floor(points[plausible,:2]/normal_cell).astype(np.int64)
                    normal_order=np.lexsort((points[plausible,2],normal_keys[:,1],normal_keys[:,0]))
                    ordered_plausible=plausible[normal_order]
                    ordered_keys=normal_keys[normal_order]
                    first=np.r_[True,np.any(ordered_keys[1:]!=ordered_keys[:-1],axis=1)]
                    normal_candidates=ordered_plausible[first]
                    if len(normal_candidates):
                        # Query and diagonalise the local covariance batches
                        # in native NumPy/SciPy code.  The former per-cell
                        # Python query/eigendecomposition loop held the GIL
                        # for 100--200 ms on a MID360 frame and indirectly
                        # stalled both the 5 Hz planner and the 20 Hz monitor.
                        neighbour_count=min(24,len(points))
                        distances,neighbours=tree.query(
                            points[normal_candidates],k=neighbour_count,
                            distance_upper_bound=.35)
                        if neighbour_count==1:
                            distances=distances[:,None];neighbours=neighbours[:,None]
                        valid_neighbours=np.isfinite(distances)&(neighbours<len(points))
                        counts=np.sum(valid_neighbours,axis=1)
                        safe_neighbours=np.where(valid_neighbours,neighbours,
                            normal_candidates[:,None])
                        neighbourhood=points[safe_neighbours]
                        weights=valid_neighbours[:,:,None].astype(float)
                        means=np.sum(neighbourhood*weights,axis=1)/np.maximum(
                            counts[:,None],1)
                        centred=(neighbourhood-means[:,None,:])*weights
                        covariances=np.einsum('nki,nkj->nij',centred,centred)/np.maximum(
                            counts[:,None,None],1)
                        _,vectors=np.linalg.eigh(covariances)
                        horizontal=list(normal_candidates[(counts>=5)&
                            (np.abs(vectors[:,2,0])>=.80)])
                    if horizontal:
                        horizontal=np.asarray(horizontal,int)
                        ground_mask[horizontal]=True
                        support_ground_mask[horizontal]=True
                        # FAST-LIO voxel filtering leaves some genuine floor
                        # returns with too few 3-D neighbours to estimate a
                        # normal.  Grow each trusted horizontal seed only
                        # across the same height layer and a bounded 45 cm XY
                        # neighbourhood.  Vertical wall faces remain
                        # obstacles; at most their floor-contact edge joins
                        # the support surface.
                        support=points[horizontal]
                        support_tree=cKDTree(support[:,:2])
                        distance,nearest=support_tree.query(points[plausible,:2],k=1)
                        same_layer=np.abs(points[plausible,2]-support[nearest,2])<=.05
                        ground_mask[plausible[(distance<=.45)&same_layer]]=True
                else:
                    # Tiny deterministic unit clouds do not contain enough
                    # neighbours for a normal.  Preserve the conservative
                    # per-column rule used by those fixtures.
                    cell=max(self.resolution*2.,.10)
                    columns=np.floor(points[plausible,:2]/cell).astype(np.int64)
                    order=np.lexsort((points[plausible,2],columns[:,1],columns[:,0]))
                    ordered=plausible[order];ordered_columns=columns[order]
                    first=np.r_[True,np.any(ordered_columns[1:]!=ordered_columns[:-1],axis=1)]
                    starts=np.flatnonzero(first);ends=np.r_[starts[1:],len(ordered)]
                    for begin,end in zip(starts,ends):
                        indices=ordered[begin:end];values=points[indices,2]
                        if np.ptp(values)<=.15:
                            accepted=indices[values<=np.min(values)+.08]
                            ground_mask[accepted]=True
                            support_ground_mask[accepted]=True
        elif len(points):
            cutoff=float(np.percentile(points[:,2],ground_percentile))+.08
            ground_mask=points[:,2]<=cutoff
            support_ground_mask=ground_mask.copy()
        ground=points[ground_mask]
        terrain_ground=points[support_ground_mask]
        obstacle_points=points[~ground_mask]
        # Reject isolated near-floor FAST-LIO returns only when an accumulated
        # trusted support sample corroborates the same XY neighbourhood.  A
        # sparse floor hit with too few neighbours for a normal otherwise
        # becomes one occupied 5 cm voxel and makes the second projected base
        # cylinder look blocked.  The 30 mm vertical band is below the hard
        # obstacle contract; walls/risers retain every return above it.
        if len(obstacle_points) and len(self.ground_points):
            support_tree=cKDTree(self.ground_points[:,:2])
            distance,nearest=support_tree.query(obstacle_points[:,:2],k=1)
            floor_speckle=((distance<=.25)&
                (np.abs(obstacle_points[:,2]-self.ground_points[nearest,2])<=.03))
            if np.any(floor_speckle):
                ground=np.vstack([ground,obstacle_points[floor_speckle]])
                obstacle_points=obstacle_points[~floor_speckle]
        timing['ground_segment_ms']=1000.*(time.perf_counter()-ground_began)
        idx = self.index(obstacle_points)
        valid = self.inside_index(idx)
        idx = idx[valid]
        obstacle_count=int(len(idx))
        changed=False
        native_updated=False
        native_sparse=None
        observed_before_count=int(np.count_nonzero(self.observed))
        if origin is not None and origin.shape==(3,) and np.all(np.isfinite(origin)):
            from go_local_core.native import update_voxel_evidence
            update_points=np.vstack((ground,obstacle_points))
            update_ground=np.r_[np.ones(len(ground),dtype=np.uint8),
                np.zeros(len(obstacle_points),dtype=np.uint8)]
            # SCAN-style local evidence is bounded by range, not by an
            # arbitrary count of points.  A return beyond the local raycast
            # horizon still certifies free space up to the horizon, but the
            # synthetic clipped endpoint must never become occupied.
            vectors=update_points-origin
            ranges=np.linalg.norm(vectors,axis=1)
            clipped=ranges>float(raycast_max_range)
            timing['clipped_rays']=int(np.count_nonzero(clipped))
            if np.any(clipped):
                update_points=update_points.copy()
                update_points[clipped]=(origin+vectors[clipped]/
                    np.maximum(ranges[clipped,None],1e-12)*float(raycast_max_range))
                update_ground[clipped]=1
            # One ray per endpoint voxel is sufficient for a common origin.
            # Prefer a non-ground hit if ground and obstacle classification
            # collide in the same voxel so endpoint occupancy wins.
            if len(update_points):
                endpoint_key=self.index(update_points)
                order=np.lexsort((update_ground,endpoint_key[:,2],
                    endpoint_key[:,1],endpoint_key[:,0]))
                ordered_key=endpoint_key[order]
                first=np.r_[True,np.any(ordered_key[1:]!=ordered_key[:-1],axis=1)]
                selected=order[first]
                update_points=update_points[selected]
                update_ground=update_ground[selected]
            timing['unique_rays']=int(len(update_points))
            native_began=time.perf_counter()
            native_changed,native_sparse,hit_voxels,miss_voxels=update_voxel_evidence(
                update_points,update_ground,origin,self,max_rays)
            changed=bool(native_changed)
            timing['hit_voxels']=int(hit_voxels)
            timing['miss_voxels']=int(miss_voxels)
            timing['inverse_sensor_ms']=1000.*(time.perf_counter()-native_began)
            native_updated=True
        # Conservative inverse sensor model.  A bounded ray subset marks
        # traversed voxels observed-free; endpoints then add occupied
        # evidence.  This keeps the online planner from treating unobserved
        # space as free while avoiding an unbounded Python ray loop.
        if (not native_updated and origin is not None and origin.shape==(3,) and
                np.all(np.isfinite(origin))):
            if max_rays==0 or len(points)<=max_rays:
                cloud=points
            else:
                # FAST-LIO output order is not angular.  Uniform array-index
                # sampling could discard nearly every downward floor ray and
                # leave the entire near-field body volume unknown.  Preserve
                # the lowest half (support/free-space evidence) and use the
                # remaining budget across the complete frame.
                low_count=max(1,int(max_rays)//2)
                low=np.argpartition(points[:,2],low_count-1)[:low_count]
                broad=np.linspace(0,len(points)-1,int(max_rays)-low_count,dtype=int)
                selected=np.unique(np.r_[low,broad])
                cloud=points[selected]
            # Batch the inverse sensor rays.  The previous per-ray Python
            # loop monopolised the GIL for thousands of iterations and could
            # starve the 20 Hz safety worker.  This bounded matrix samples the
            # same endpoint-exclusive segments and performs one voxel update.
            vectors=cloud-origin
            # Do not sample tens of metres of a ray after it has already left
            # this sliding map.  FAST-LIO publishes the full MID-360 range,
            # while only the segment inside the current AABB can mutate this
            # map.  Clipping here keeps the latest-only worker bounded.
            lower=self.origin;upper=self.origin+np.asarray(self.shape)*self.resolution
            exits=np.full((len(vectors),3),np.inf,float)
            positive=vectors>1e-9;negative=vectors<-1e-9
            exits[positive]=np.broadcast_to(upper-origin,vectors.shape)[positive]/vectors[positive]
            exits[negative]=np.broadcast_to(lower-origin,vectors.shape)[negative]/vectors[negative]
            scale=np.minimum(1.,np.maximum(0.,np.min(exits,axis=1)-1e-6))
            vectors=vectors*scale[:,None];lengths=np.linalg.norm(vectors,axis=1)
            counts=np.maximum(1,(lengths/max(self.resolution*1.5,1e-6)).astype(int))
            active=counts>1
            if np.any(active):
                vectors=vectors[active];counts=counts[active];maximum=int(np.max(counts))
                steps=np.arange(maximum)[None,:];valid=steps<counts[:,None]
                fractions=steps/np.maximum(counts[:,None],1)
                samples=origin+vectors[:,None,:]*fractions[:,:,None]
                free=self.index(samples[valid]);free=free[self.inside_index(free)]
                if len(free):
                    free=np.unique(free,axis=0)
                    # Rasterise the finite angular beam footprint into the
                    # 5 cm grid.  A centreline-only update leaves one-voxel
                    # checkerboard holes that no circular robot footprint can
                    # ever satisfy, even with dense MID-360 returns.  This
                    # expands observation evidence only; occupied log-odds
                    # and endpoint hits are never cleared.
                    # Nine direct indexed writes are substantially cheaper
                    # than materialising and sorting a 9*N array with
                    # np.unique (about 80 ms for a 4k-point scan).
                    for dx in (-1,0,1):
                        for dy in (-1,0,1):
                            observed=free+[dx,dy,0]
                            observed=observed[self.inside_index(observed)]
                            self.observed[observed[:,0],observed[:,1],observed[:,2]]=True
                    self.log_odds[free[:,0],free[:,1],free[:,2]]-=.40
        if not native_updated and len(idx):
            unique=np.unique(idx,axis=0)
            self.observed[unique[:,0],unique[:,1],unique[:,2]]=True
            self.log_odds[unique[:,0],unique[:,1],unique[:,2]]+=.85
        before=self.occupied.copy() if not native_updated else None
        # Schmitt trigger for online occupancy.  A single missed FAST-LIO
        # frame must not erase a wall voxel and make the next endpoint look
        # like "new" geometry again.  New occupancy still requires >0.50;
        # an occupied voxel is released only after repeated free-ray evidence
        # drives log-odds below 0.10.  This is conservative and also makes the
        # pending-audit incremental conflict detector stable across scans.
        if not native_updated:
            self.occupied[:]=(before&(self.log_odds>.10))|(~before&(self.log_odds>.50))
            changed=bool(np.any(before!=self.occupied))
        merge_began=time.perf_counter();ground_changed=self.merge_ground_observations(terrain_ground)
        timing['ground_merge_ms']=1000.*(time.perf_counter()-merge_began)
        self._terrain = None
        self._terrain_ground_id = None
        if changed:
            self._esdf = None
            self.occupancy_version += 1
            if native_sparse is not None:
                self._occupied_indices_cache=native_sparse
                self._occupied_indices_version=self.occupancy_version
        observed_changed=int(np.count_nonzero(self.observed))!=observed_before_count
        if (changed or ground_changed or observed_changed) and not slid:self.version += 1
        timing['observed_changed']=int(observed_changed)
        timing['total_ms']=1000.*(time.perf_counter()-insert_began)
        self.last_insert_timings=timing
        return obstacle_count

    def merge_ground_observations(self,points,maximum=200000):
        """Accumulate a robust temporal support height per local XY cell.

        Registered LiDAR returns contain centimetre-scale Z noise even on a
        level floor.  Replacing every cell with its newest sample transfers
        that noise directly into the base spline.  Aggregate each incoming
        cell by its median, blend consistent observations, and require three
        repeated observations before accepting a discontinuous replacement.
        New cells (including new stair treads) are accepted immediately, so
        this does not blur a step edge into a ramp.
        """
        points=np.asarray(points,float).reshape(-1,3)
        points=points[np.all(np.isfinite(points),axis=1)]
        if not len(points):return 0
        cell=max(self.resolution*2.,.10)
        incoming_key=np.floor(points[:,:2]/cell).astype(np.int64)
        order=np.lexsort((points[:,2],incoming_key[:,1],incoming_key[:,0]))
        ordered_key=incoming_key[order];ordered_z=points[order,2]
        first=np.r_[True,np.any(ordered_key[1:]!=ordered_key[:-1],axis=1)]
        starts=np.flatnonzero(first);ends=np.r_[starts[1:],len(order)]
        incoming_keys=ordered_key[starts]
        # ``ordered_z`` is already sorted inside each XY group by the lexsort
        # above, so group medians need no Python slicing or per-cell calls.
        lower=(starts+ends-1)//2;upper=(starts+ends)//2
        incoming_height=.5*(ordered_z[lower]+ordered_z[upper])
        incoming_count=ends-starts

        if len(self.ground_points):
            old_keys=np.floor(self.ground_points[:,:2]/cell).astype(np.int64)
            old_height=np.asarray(self.ground_points[:,2],float)
        else:
            old_keys=np.empty((0,2),np.int64);old_height=np.empty(0,float)
        # One vectorised union replaces rebuilding and walking a roughly
        # 10,000-entry Python dictionary on every MID360 frame.  NumPy's sort
        # and indexed updates release the GIL, while the exceptional height
        # discontinuities below retain the original three-frame confirmation.
        combined=np.vstack((old_keys,incoming_keys))
        keys,inverse=np.unique(combined,axis=0,return_inverse=True)
        old_index=inverse[:len(old_keys)];new_index=inverse[len(old_keys):]
        heights=np.full(len(keys),np.nan,float)
        if len(old_keys):heights[old_index]=old_height
        original=heights.copy()
        old_at_new=heights[new_index]
        new_cell=~np.isfinite(old_at_new)
        incoming_delta=np.full(len(incoming_height),np.inf,float)
        np.subtract(incoming_height,old_at_new,out=incoming_delta,
                    where=~new_cell)
        consistent=(~new_cell)&(np.abs(incoming_delta)<=.06)
        if np.any(new_cell):heights[new_index[new_cell]]=incoming_height[new_cell]
        if np.any(consistent):
            heights[new_index[consistent]]=(.70*old_at_new[consistent]+
                                             .30*incoming_height[consistent])
        if self._ground_pending:
            for index in np.flatnonzero(new_cell|consistent):
                self._ground_pending.pop(tuple(map(int,incoming_keys[index])),None)
        discontinuous=np.flatnonzero(~new_cell&~consistent)
        for index in discontinuous:
            key=tuple(map(int,incoming_keys[index]));height=float(incoming_height[index])
            candidate,repeats=self._ground_pending.get(key,(height,0))
            repeats=repeats+1 if abs(candidate-height)<=.025 else 1
            candidate=.5*candidate+.5*height if repeats>1 else height
            if repeats>=3 and incoming_count[index]>=2:
                heights[new_index[index]]=candidate;self._ground_pending.pop(key,None)
            else:self._ground_pending[key]=(candidate,repeats)
        lo=self.origin[:2];hi=self.origin[:2]+self.size[:2]
        xy=(keys.astype(float)+.5)*cell
        inside=np.all(xy>=lo,axis=1)&np.all(xy<hi,axis=1)&np.isfinite(heights)
        selected=np.flatnonzero(inside)[-int(maximum):]
        self.ground_points=np.c_[xy[selected],heights[selected]].reshape(-1,3)
        # Pending discontinuities are normally a handful of stair/wall-edge
        # cells; pruning only that sparse set avoids recreating the full map as
        # Python tuples.
        if self._ground_pending:
            active_keys={tuple(map(int,key)) for key in keys[inside]}
            self._ground_pending={key:value for key,value in self._ground_pending.items()
                                  if key in active_keys}
        self._terrain=None;self._terrain_ground_id=None
        existing=np.isfinite(original);height_delta=np.full(len(heights),np.inf,float)
        np.subtract(heights,original,out=height_delta,where=existing)
        changed=int(np.count_nonzero(np.isfinite(heights)&(
            ~existing|(np.abs(height_delta)>.002))))
        return int(changed)

    def set_static_boxes(self, boxes):
        self.static_boxes = list(boxes)
        self.occupied.fill(False)
        self._rasterize_static()
        self.log_odds.fill(0.);self.log_odds[self.occupied]=4.;self.observed.fill(True)
        self._esdf = None
        self.version += 1
        self.occupancy_version += 1

    def _rasterize_static(self):
        for obstacle in self.static_boxes:
            lo, hi = obstacle.aabb()
            a = np.maximum(self.index(lo), 0)
            b = np.minimum(self.index(hi) + 1, self.shape)
            if np.any(b <= a):
                continue
            # For rotated boxes, filter the AABB voxel centres in the local frame.
            ix = np.arange(a[0], b[0]); iy = np.arange(a[1], b[1]); iz = np.arange(a[2], b[2])
            for x0 in range(0, len(ix), 32):
                xx, yy, zz = np.meshgrid(ix[x0:x0 + 32], iy, iz, indexing="ij")
                indices = np.c_[xx.ravel(), yy.ravel(), zz.ravel()]
                world = self.world(indices)
                local = (world - obstacle.center) @ obstacle.R
                mask = np.all(np.abs(local) <= obstacle.half + self.resolution * 0.5, axis=1)
                hit = indices[mask]
                if len(hit):
                    self.occupied[hit[:, 0], hit[:, 1], hit[:, 2]] = True

    def occupied_at(self, point):
        idx = self.index(point)
        return bool(self.inside_index(idx) and self.occupied[tuple(idx)])

    def cylinder_free(self, center, radius, z_min, z_max):
        center = np.asarray(center, dtype=float)
        lo = self.index([center[0] - radius, center[1] - radius, z_min])
        hi = self.index([center[0] + radius, center[1] + radius, z_max]) + 1
        lo = np.maximum(lo, 0); hi = np.minimum(hi, self.shape)
        if np.any(hi <= lo):
            return False
        block = self.occupied[lo[0]:hi[0], lo[1]:hi[1], lo[2]:hi[2]]
        if self.require_observed_free:
            observed=self.observed[lo[0]:hi[0],lo[1]:hi[1],lo[2]:hi[2]]
            # A 3-D LiDAR certifies rays, not every voxel in an empty volume.
            # Require each footprint column to contain free-space evidence;
            # demanding every vertical voxel would make motion impossible.
            columns=np.any(observed,axis=2)
            # Close only isolated raster holes inside this already bounded
            # footprint.  border_value=1 prevents morphology from eroding the
            # crop edge; it does not expand the queried footprint or clear an
            # occupied endpoint.
            columns=binary_closing(columns,structure=np.ones((3,3),bool),border_value=1)
            xx,yy=np.meshgrid(np.arange(lo[0],hi[0]),np.arange(lo[1],hi[1]),indexing='ij')
            xy=self.world(np.c_[xx.ravel(),yy.ravel(),np.full(xx.size,lo[2])])[:,:2]
            relevant=(np.sum((xy-center[:2])**2,axis=1)<=(radius+self.resolution*.5)**2).reshape(columns.shape)
            if np.any(relevant&~columns):return False
        if not np.any(block):
            return True
        hit = np.argwhere(block) + lo
        xy = self.world(hit)[:, :2]
        return not np.any(np.sum((xy - center[:2]) ** 2, axis=1) <= (radius + self.resolution * 0.5) ** 2)

    def mark_robot_columns_observed(self, center, radius, z):
        """Mark LiDAR self-shadow as observed without erasing obstacles."""
        center=np.asarray(center,float)
        lo=self.index([center[0]-radius,center[1]-radius,z])
        hi=self.index([center[0]+radius,center[1]+radius,z])+1
        lo=np.maximum(lo,0);hi=np.minimum(hi,self.shape)
        if np.any(hi<=lo):return 0
        xx,yy=np.meshgrid(np.arange(lo[0],hi[0]),np.arange(lo[1],hi[1]),indexing='ij')
        iz=int(np.clip(self.index([center[0],center[1],z])[2],0,self.shape[2]-1))
        indices=np.c_[xx.ravel(),yy.ravel(),np.full(xx.size,iz)]
        xy=self.world(indices)[:,:2]
        inside=np.sum((xy-center[:2])**2,axis=1)<=(radius+self.resolution*.5)**2
        hit=indices[inside]
        if len(hit):self.observed[hit[:,0],hit[:,1],hit[:,2]]=True
        return int(len(hit))

    def terrain_pose(self, x, y):
        layer=self.terrain_layer
        if layer is None:return fit_ground(self.ground_points,x,y,fallback=TerrainPose())
        z,roll,pitch=layer.poses([x,y]);return TerrainPose(z,roll,pitch)

    # MobileCollision accepts either pose() or terrain_pose().  Providing the
    # former avoids repeated hasattr branches in the tight collision loop.
    def pose(self,x,y):
        return self.terrain_pose(x,y)

    def terrain_poses(self,xy):
        layer=self.terrain_layer
        if layer is not None:return layer.poses(xy)
        values=[fit_ground(self.ground_points,p[0],p[1],fallback=TerrainPose()) for p in np.asarray(xy,float)]
        return (np.asarray([v.z for v in values]),np.asarray([v.roll for v in values]),np.asarray([v.pitch for v in values]))

    def traversability(self,x,y,radius=.30):
        layer=self.terrain_layer
        if layer is not None:return layer.report(x,y)
        pose=self.terrain_pose(x,y);points=self.ground_points
        if len(points)<3:return Traversability(pose,0.,0.,0.,0)
        mask=np.sum((points[:,:2]-[x,y])**2,axis=1)<=float(radius)**2;local=points[mask]
        if len(local)<3:return Traversability(pose,0.,0.,0.,len(local))
        normal=np.array([math.sin(pose.pitch),-math.sin(pose.roll)*math.cos(pose.pitch),
                         math.cos(pose.roll)*math.cos(pose.pitch)])
        slope=math.acos(float(np.clip(normal[2],-1.,1.)))
        A=np.c_[local[:,:2],np.ones(len(local))];fit=A@np.linalg.lstsq(A,local[:,2],rcond=None)[0]
        residual=local[:,2]-fit
        return Traversability(pose,slope,float(np.sqrt(np.mean(residual**2))),
                              float(np.max(residual)-np.min(residual)),len(local))

    def rebuild_terrain_layer(self,resolution=None):
        """Aggregate ground points once instead of fitting at every state."""
        points=np.asarray(self.ground_points,float)
        if len(points)<3:
            self._terrain=None;self._terrain_ground_id=id(self.ground_points);return None
        resolution=max(self.resolution*2.,.10) if resolution is None else float(resolution)
        shape=np.maximum(2,np.ceil(self.size[:2]/resolution).astype(int));origin=self.origin[:2].copy()
        index=np.floor((points[:,:2]-origin)/resolution).astype(int)
        valid=np.all((index>=0)&(index<shape),axis=1);index=index[valid];z_points=points[valid,2]
        count=np.zeros(shape,np.float32);total=np.zeros(shape,np.float64);square=np.zeros(shape,np.float64)
        np.add.at(count,(index[:,0],index[:,1]),1.);np.add.at(total,(index[:,0],index[:,1]),z_points);np.add.at(square,(index[:,0],index[:,1]),z_points*z_points)
        known=count>0;height=np.zeros(shape,np.float64);height[known]=total[known]/count[known]
        if np.any(~known):
            nearest=distance_transform_edt(~known,return_distances=False,return_indices=True)
            height[~known]=height[nearest[0][~known],nearest[1][~known]]
        # Suppress cell-to-cell range quantisation on an observed plane before
        # support pose/gradient extraction.  Apply the spatial median only to
        # a neighbourhood whose complete height span is below 4 cm.  Task15
        # stair treads are separated by 6 cm, so their two elevation layers
        # are never interpolated or blurred across an edge.
        spatial_median=median_filter(height,size=5,mode='nearest')
        spatial_range=(maximum_filter(height,size=5,mode='nearest')-
                       minimum_filter(height,size=5,mode='nearest'))
        planar=spatial_range<.04
        height[planar]=spatial_median[planar]
        # Reject isolated single-cell LIO height spikes before deriving
        # traversability.  Broad stair edges survive the 3x3 median, whereas
        # one noisy floor return formerly appeared as a 14 cm step and made a
        # flat corridor locally infeasible.
        median=median_filter(height,size=3,mode='nearest')
        outlier=(np.abs(height-median)>.08)&(count<=1.)
        height[outlier]=median[outlier]
        gx,gy=np.gradient(height,resolution,resolution)
        pitch=-np.arctan(gx);roll=np.arctan(gy);slope=np.arctan(np.hypot(gx,gy))
        # Remove the local tangent trend before measuring roughness; raw
        # within-cell variance incorrectly labels a perfectly planar slope as
        # rough merely because samples occupy different XY positions.
        residual=height-uniform_filter(height,size=3,mode='nearest')
        roughness=np.sqrt(np.maximum(0.,uniform_filter(residual*residual,size=3,mode='nearest')))
        local_range=maximum_filter(height,size=3,mode='nearest')-minimum_filter(height,size=3,mode='nearest')
        expected=2.*resolution*(np.abs(gx)+np.abs(gy));step=np.maximum(0.,local_range-expected)
        # A 10 cm support grid receives sparse angular samples and the
        # roof-mounted MID360 has an unavoidable blind disc around the base.
        # At a stair edge one wheel contact can consequently be two cells
        # away from the closest measured tread even though the remaining
        # three contacts and the surrounding tread are well observed.  A
        # one-cell evidence dilation made that contact invalid, causing the
        # four-contact gate to fall back to a zero-height TerrainPose and
        # stop permanently at the first stair.
        #
        # Extend *terrain evidence only* by two 10 cm cells.  Height still
        # comes from the nearest measured cell and layered_heights keeps the
        # sharp elevation cluster at a tread edge.  This does not touch the
        # 3-D observed/free volume, occupancy, ESDF, or any collision margin,
        # so unknown space cannot become executable free space through this
        # support-only interpolation.
        support_samples=maximum_filter(count,size=5,mode='constant')
        arrays=[height,roll,pitch,slope,roughness,step,support_samples]
        arrays=[np.asarray(value,np.float32) for value in arrays]
        for value in arrays:value.flags.writeable=False
        self._terrain=TerrainLayer(origin,resolution,*arrays);self._terrain_ground_id=id(self.ground_points)
        return self._terrain

    @property
    def terrain_layer(self):
        if self._terrain is None or self._terrain_ground_id!=id(self.ground_points):self.rebuild_terrain_layer()
        return self._terrain

    def update_esdf(self,center=None,size=(8.,8.,3.)):
        """Build an atomically published robot-centred planning ESDF crop."""
        version=int(self.version);center=self.center if center is None else np.asarray(center,float)
        crop=np.minimum(np.asarray(size,float),self.size);lo=np.maximum(self.index(center-crop/2.),0)
        hi=np.minimum(lo+np.ceil(crop/self.resolution).astype(int),self.shape);lo=np.maximum(0,hi-np.ceil(crop/self.resolution).astype(int))
        occupied=self.occupied[lo[0]:hi[0],lo[1]:hi[1],lo[2]:hi[2]].copy()
        outside=distance_transform_edt(~occupied)*self.resolution
        inside=distance_transform_edt(occupied)*self.resolution
        distance=(outside-inside).astype(np.float32)
        gradient=tuple(np.asarray(g,np.float32) for g in np.gradient(distance,self.resolution))
        for array in (distance,*gradient):array.flags.writeable=False
        volume=ESDFVolume(self.origin+lo*self.resolution,self.resolution,distance,gradient,version)
        if self.version==version:self._esdf=volume
        return volume

    @property
    def esdf(self):
        return self._esdf if self._esdf is not None and self._esdf.version==self.version else None

    def snapshot(self,with_esdf=True,with_probabilities=True,rebuild_terrain=True,
                 with_log_odds=True):
        occupied=self.occupied.copy();ground=self.ground_points.copy()
        # Frontier extraction needs observed/free evidence, but neither the
        # immutable route view nor the safety kernel reads historical
        # log-odds.  Allow the 16 MB float volume to stay out of the 10 Hz
        # handoff while preserving the default for offline snapshots.
        log_odds=(self.log_odds.copy() if
            with_probabilities and with_log_odds else None)
        observed=self.observed.copy() if with_probabilities else None
        occupied.flags.writeable=False;ground.flags.writeable=False
        if log_odds is not None:log_odds.flags.writeable=False
        if observed is not None:observed.flags.writeable=False
        # Map reception can hand ground samples to a dedicated snapshot
        # worker; rebuilding the 2.5-D terrain layer must not stall the 10 Hz
        # inverse-sensor transaction.
        terrain=(self.terrain_layer if rebuild_terrain else self._terrain)
        return MapSnapshot(self.center.copy(),self.origin.copy(),self.resolution,occupied,ground,
                           int(self.version),self.identity,self.esdf if with_esdf else None,terrain,
                           None if self.support_footprint is None else self.support_footprint.copy(),tuple(self.stairs),log_odds,observed,self.require_observed_free,
                           self.occupied_indices.copy(),int(self.occupancy_version),
                           int(self.slide_epoch))

    @classmethod
    def from_snapshot(cls,snapshot,slide_threshold=.2,copy_arrays=True):
        size=np.asarray(snapshot.occupied.shape)*float(snapshot.resolution)
        grid=cls(snapshot.resolution,size,slide_threshold)
        grid.shape=np.asarray(snapshot.occupied.shape,int);grid.center=np.asarray(snapshot.center,float).copy()
        grid.origin=np.asarray(snapshot.origin,float).copy()
        copy=lambda value,dtype:np.asarray(value,dtype=dtype).copy() if copy_arrays else np.asarray(value,dtype=dtype)
        grid.occupied=copy(snapshot.occupied,bool)
        if snapshot.log_odds is not None:grid.log_odds=copy(snapshot.log_odds,np.float32)
        elif copy_arrays:grid.log_odds=np.where(snapshot.occupied,4.,0.).astype(np.float32)
        else:grid.log_odds=np.broadcast_to(np.float32(0.),snapshot.occupied.shape)
        if snapshot.observed is not None:grid.observed=copy(snapshot.observed,bool)
        elif copy_arrays:grid.observed=np.ones_like(snapshot.occupied,bool)
        else:grid.observed=np.broadcast_to(False,snapshot.occupied.shape)
        grid.require_observed_free=bool(getattr(snapshot,'require_observed_free',False))
        grid.ground_points=np.asarray(snapshot.ground_points,float).copy();grid.version=int(snapshot.version);grid._esdf=snapshot.esdf
        grid.occupancy_version=int(getattr(snapshot,'occupancy_version',snapshot.version))
        grid.slide_epoch=int(getattr(snapshot,'slide_epoch',0))
        grid._terrain=snapshot.terrain;grid._terrain_ground_id=id(grid.ground_points)
        grid.support_footprint=None if snapshot.support_footprint is None else np.asarray(snapshot.support_footprint,float).copy()
        grid.stairs=list(snapshot.stairs or [])
        if snapshot.occupied_indices is not None:
            grid._occupied_indices_cache=copy(snapshot.occupied_indices,np.int32)
            grid._occupied_indices_version=grid.occupancy_version
        return grid

    @property
    def occupied_indices(self):
        """Cached exact sparse representation of the current occupancy epoch."""
        if self._occupied_indices_version!=self.occupancy_version:
            self._occupied_indices_cache=np.ascontiguousarray(
                np.argwhere(self.occupied),dtype=np.int32)
            self._occupied_indices_version=self.occupancy_version
        return self._occupied_indices_cache

    @property
    def identity(self):
        digest = hashlib.sha256()
        digest.update(np.asarray(self.center, dtype="<f8").tobytes())
        digest.update(np.asarray(self.shape, dtype="<i8").tobytes())
        if self._occupancy_digest_version!=self.occupancy_version:
            self._occupancy_digest_cache=hashlib.sha256(
                np.packbits(self.occupied.ravel()).tobytes()).digest()
            self._occupancy_digest_version=self.occupancy_version
        digest.update(self._occupancy_digest_cache)
        # Terrain is part of the planning identity.  A trajectory certified on
        # a flat floor must not retain the same hash after a stair tread enters
        # the registered cloud.
        ground=np.asarray(np.round(self.ground_points,4),dtype="<f4")
        if len(ground):ground=ground[np.lexsort((ground[:,2],ground[:,1],ground[:,0]))]
        digest.update(ground.tobytes())
        return digest.hexdigest()


def scene_to_sliding_map(scene, resolution=0.05, size=None,
                         ground_sample_resolution=None):
    bounds = np.asarray(scene.bounds, dtype=float)
    if size is None:
        size = (max(10.0, bounds[0, 1] - bounds[0, 0] + 1.0),
                max(10.0, bounds[1, 1] - bounds[1, 0] + 1.0), 5.0)
    voxel_map = SlidingVoxelMap(resolution, size)
    center = [(bounds[0, 0] + bounds[0, 1]) * 0.5,
              (bounds[1, 0] + bounds[1, 1]) * 0.5, 2.0]
    voxel_map.static_boxes = list(scene.obstacles)
    voxel_map.reset(center)
    # Static benchmark scenes have a flat floor unless explicit terrain points are supplied.
    # Static planning maps only need one terrain sample per 10 cm.  A ray
    # sensor simulator needs denser physical surface samples: near a scene
    # boundary the downward MID-360 cone intersects only a short floor arc,
    # and a 10 cm mesh can leave too few returns after FAST-LIO voxelisation
    # to estimate a support plane.  Keep the historical default and let the
    # sensor-only caller explicitly request its physical surface resolution.
    ground_step=(max(0.1,resolution*2) if ground_sample_resolution is None else
        max(.01,float(ground_sample_resolution)))
    xs = np.arange(bounds[0, 0], bounds[0, 1] + ground_step, ground_step)
    ys = np.arange(bounds[1, 0], bounds[1, 1] + ground_step, ground_step)
    xx, yy = np.meshgrid(xs, ys, indexing="ij")
    terrain=(scene.config or {}).get('terrain',{})
    voxel_map.stairs=list(terrain.get('stairs',[]))
    if terrain.get('type')=='plane':
        zz=float(terrain.get('slope_x',0.))*xx+float(terrain.get('slope_y',0.))*yy
    else:
        zz=np.full_like(xx,float(terrain.get('base_z',0.)))
        for platform in terrain.get('platforms',[]):
            region=np.asarray(platform['region'],float)
            mask=(xx>=region[0,0])&(xx<=region[0,1])&(yy>=region[1,0])&(yy<=region[1,1])
            zz[mask]=float(platform['height'])
        for stair in terrain.get('stairs',[]):
            start=np.asarray(stair['start'],float);axis=np.asarray(stair.get('axis',[1.,0.]),float);axis/=np.linalg.norm(axis)
            lateral=np.array([-axis[1],axis[0]]);dx=xx-start[0];dy=yy-start[1]
            along=dx*axis[0]+dy*axis[1];side=dx*lateral[0]+dy*lateral[1]
            steps=int(stair['steps']);tread=float(stair['tread']);rise=float(stair['rise']);width=float(stair['width'])
            mask=(along>=0)&(along<=steps*tread)&(np.abs(side)<=width/2.)
            index=np.minimum(steps-1,np.maximum(0,np.floor(along/tread).astype(int)))
            if stair.get('direction','up')=='up':height=(index+1)*rise
            else:height=float(stair.get('top_z',steps*rise))-(index+1)*rise
            zz[mask]=height[mask]
    voxel_map.ground_points = np.c_[xx.ravel(), yy.ravel(), zz.ravel()]
    # Preserve discrete tread heights in deterministic scenes.  The generic
    # live-cloud cache may use a coarser layer, but doubling a 0.10 m scene
    # grid blends adjacent steps and creates false ramps/clearance.
    voxel_map.rebuild_terrain_layer(resolution=max(.10,float(resolution)))
    return voxel_map
