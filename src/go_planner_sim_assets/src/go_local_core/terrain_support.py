"""Yaw-dependent four-contact terrain support for the Go2W base.

The support pose is a derived state.  It is intentionally kept outside the
9-D optimisation vector and is shared by planning, collision checking and the
RViz kinematic simulator.
"""
from dataclasses import dataclass
import math
import numpy as np

from .terrain import TerrainPose


@dataclass(frozen=True)
class SupportReport:
    pose: TerrainPose
    contacts_xy: np.ndarray
    contacts_z: np.ndarray
    valid_contacts: int
    support_margin_m: float
    slope_rad: float
    roughness_m: float
    step_m: float


def _polygon_margin(points):
    """Distance from the footprint centre to its convex polygon boundary."""
    points=np.asarray(points,float)
    if len(points)<3:return 0.
    order=np.argsort(np.arctan2(points[:,1],points[:,0]));polygon=points[order]
    margin=float('inf')
    for a,b in zip(polygon,np.roll(polygon,-1,axis=0)):
        edge=b-a;length=float(np.linalg.norm(edge))
        if length>1e-9:margin=min(margin,abs(float(np.cross(edge,-a)))/length)
    return 0. if not np.isfinite(margin) else margin


def estimate_support(layer,footprint,x,y,yaw):
    footprint=np.asarray(footprint,float).reshape(-1,2)
    c=math.cos(float(yaw));s=math.sin(float(yaw));R=np.array([[c,-s],[s,c]])
    offsets=footprint@R.T;contacts=offsets+np.array([x,y],float)
    heights,inside=(layer.layered_heights(contacts) if hasattr(layer,'layered_heights')
                    else layer.nearest_heights(contacts))
    valid=int(np.count_nonzero(inside))
    # A roof-mounted scanner sees the wheel-contact cells only through the
    # edge of its blind spot.  On a genuinely single-level patch, four
    # internally consistent contacts can therefore share the same range-bin
    # bias.  Re-anchor that flat patch to the dominant nearby measured layer.
    # The gate is deliberately stricter than a Task15 stair: a 6 cm tread or
    # mixed contact set fails the 4 cm layer dominance / 2 cm contact-span
    # tests and remains represented by the per-wheel layered heights above.
    if valid==len(footprint) and np.ptp(heights[inside])<=.02:
        measured=np.argwhere(layer.samples>0.)
        if len(measured):
            measured_xy=layer.origin+(measured.astype(float)+.5)*layer.resolution
            local=np.linalg.norm(measured_xy-np.array([x,y],float),axis=1)<=.85
            local_z=layer.height[measured[local,0],measured[local,1]].astype(float)
            if len(local_z)>=12:
                ordered=np.sort(local_z);best_begin=best_end=end=0
                for begin in range(len(ordered)):
                    end=max(end,begin)
                    while end<len(ordered) and ordered[end]-ordered[begin]<.04:end+=1
                    if end-begin>best_end-best_begin:best_begin,best_end=begin,end
                dominant=ordered[best_begin:best_end]
                if len(dominant)>=max(12,int(math.ceil(.70*len(ordered)))):
                    plane_height=float(np.median(dominant))
                    if abs(plane_height-float(np.median(heights[inside])))<.04:
                        heights=np.full(len(footprint),plane_height,float)
    if valid<len(footprint):
        # A roof-mounted MID360 cannot directly see the four wheel contacts.
        # On a genuinely planar patch, infer the blind-spot support plane from
        # nearby measured ground cells.  This is sensor-derived extrapolation,
        # not odometry/truth height injection.  Multi-level stair edges and
        # rough surfaces fail the strict residual/range gates below.
        #
        # Treat the common 3/4 case here as well.  Previously it fell between
        # the direct four-contact gate and this blind-spot fallback forever:
        # one decayed wheel cell made vertical_ready false even while hundreds
        # of nearby LiDAR floor returns described the same flat plane.  The
        # stricter 90%/25 mm single-layer gate below is used for 3/4 support,
        # so a three-wheels-on-one-tread stair edge cannot invent the fourth
        # contact on the other tread.
        almost_complete=(valid==len(footprint)-1)
        # Registered MID360 floor cells around one footprint routinely span
        # 20--30 mm after voxelisation and LIO attitude correction.  The old
        # 15 mm pre-gate rejected that ordinary single-floor noise before the
        # much stronger 90%-within-25-mm neighbourhood test below could run,
        # leaving readiness permanently at 3/4 contacts.  Keep this only as
        # a coarse stair-edge rejection; the local evidence gate remains the
        # authority for inferring the missing contact.
        if almost_complete and np.ptp(heights[inside])>.035:
            return SupportReport(TerrainPose(),contacts,heights,valid,0.,float('inf'),float('inf'),float('inf'))
        measured=np.argwhere(layer.samples>0.)
        if len(measured):
            xy=layer.origin+(measured.astype(float)+.5)*layer.resolution
            z=layer.height[measured[:,0],measured[:,1]].astype(float)
            distance=np.linalg.norm(xy-np.array([x,y],float),axis=1)
            local=distance<=.85
            # Prefer the genuinely local support patch.  Expand to the old
            # roof-LiDAR ring only when the blind spot leaves too little
            # evidence to fit a plane at all.
            local_xy=xy[local]
            if (np.count_nonzero(local)<12 or
                    (len(local_xy) and np.max(np.ptp(local_xy,axis=0))<.45)):
                local=distance<=1.65
            xy=xy[local];z=z[local]
        if len(measured)==0 or len(xy)<12:
            return SupportReport(TerrainPose(),contacts,heights,valid,0.,float('inf'),float('inf'),float('inf'))
        # The local map already admitted only near-horizontal surface
        # normals.  A roof lidar may see the floor as a transverse strip, so
        # require useful extent in either axis instead of inventing a second
        # axis of coverage.  Multi-height strips are rejected below.
        if np.max(np.ptp(xy,axis=0))<.45:
            return SupportReport(TerrainPose(),contacts,heights,valid,0.,float('inf'),float('inf'),float('inf'))
        ordered=np.sort(z);best_begin=0;best_end=0;end=0
        layer_band=.025 if almost_complete else .05
        for begin in range(len(ordered)):
            end=max(end,begin)
            while end<len(ordered) and ordered[end]-ordered[begin]<=layer_band:end+=1
            if end-begin>best_end-best_begin:best_begin,best_end=begin,end
        dominant=ordered[best_begin:best_end]
        required_fraction=.90 if almost_complete else .70
        if len(dominant)>=max(12,int(math.ceil(required_fraction*len(ordered)))):
            z0=float(np.median(dominant));heights=np.full(len(footprint),z0,float)
            return SupportReport(TerrainPose(z0,0.,0.),contacts,heights,len(footprint),
                _polygon_margin(offsets),0.,float(np.std(dominant)),float(np.ptp(dominant)))
        if almost_complete:
            return SupportReport(TerrainPose(),contacts,heights,valid,0.,float('inf'),float('inf'),float('inf'))
        A=np.c_[xy,np.ones(len(xy))];coefficients=np.linalg.lstsq(A,z,rcond=None)[0]
        residual=z-A@coefficients;median=float(np.median(residual))
        inlier=np.abs(residual-median)<=.025
        if np.count_nonzero(inlier)<12:
            return SupportReport(TerrainPose(),contacts,heights,valid,0.,float('inf'),float('inf'),float('inf'))
        A=A[inlier];z=z[inlier];xy=xy[inlier]
        a,b,c0=np.linalg.lstsq(A,z,rcond=None)[0]
        residual=z-A@np.array([a,b,c0]);rough=float(np.sqrt(np.mean(residual*residual)))
        height_range=float(np.ptp(z))
        slope=math.atan(math.hypot(float(a),float(b)))
        if rough>.015 or height_range>.06 or slope>math.radians(15.):
            return SupportReport(TerrainPose(),contacts,heights,valid,0.,float('inf'),float('inf'),float('inf'))
        heights=a*contacts[:,0]+b*contacts[:,1]+c0
        z0=float(a*x+b*y+c0);pitch=-math.atan(float(a));roll=math.atan(float(b))
        return SupportReport(TerrainPose(z0,roll,pitch),contacts,heights,len(footprint),
            _polygon_margin(offsets),slope,rough,height_range)
    A=np.c_[contacts[inside],np.ones(valid)]
    a,b,c0=np.linalg.lstsq(A,heights[inside],rcond=None)[0]
    z=float(a*x+b*y+c0);pitch=-math.atan(float(a));roll=math.atan(float(b))
    slope=math.atan(math.hypot(float(a),float(b)))
    residual=heights[inside]-(A@np.array([a,b,c0]))
    rough=float(np.sqrt(np.mean(residual*residual)))
    step_values=layer.nearest_fields(contacts,(layer.step,))[0]
    step=float(np.max(step_values[inside]))
    margin=_polygon_margin(offsets[inside]) if valid==len(footprint) else 0.
    return SupportReport(TerrainPose(z,roll,pitch),contacts,heights,valid,margin,slope,rough,step)


def filter_support_sequence(states,z,roll,pitch,cutoff_hz=6.,nominal_speed=.25,
        max_z_rate=.25,max_angle_rate=1.,max_z_acceleration=1.5,
        max_angle_acceleration=6.):
    """Causally smooth an ordered support-pose sequence.

    At the default cutoff the first-order phase-delay bound is 26.6 ms.  The
    function is deterministic and stateless so planning snapshots remain
    immutable; callers pass samples in increasing path/time order.
    """
    states=np.asarray(states,float).reshape(-1,3)
    output=[np.asarray(value,float).copy() for value in (z,roll,pitch)]
    if len(states)<2:return tuple(output)
    rates=np.zeros(3,float);limits=np.asarray([max_z_rate,max_angle_rate,max_angle_rate],float)
    accelerations=np.asarray([max_z_acceleration,max_angle_acceleration,max_angle_acceleration],float)
    values=np.column_stack(output);filtered=values.copy()
    for index in range(1,len(states)):
        distance=float(np.linalg.norm(states[index,:2]-states[index-1,:2]))
        # Geometry-only callers do not provide timestamps.  A polyline corner
        # can therefore contain an instantaneous tangent-yaw change; treating
        # that angle as elapsed time used to grant the height filter 1.57 s at
        # a right-angle corner and release an entire stair-height jump in one
        # sample.  Derive pseudo-time from path distance and cap it at 20 ms.
        # Stationary yaw samples use the 1 ms floor, which is conservative for
        # terrain support because the base has not translated.
        dt=max(.001,min(.020,distance/max(float(nominal_speed),1e-3)))
        alpha=1.-math.exp(-2.*math.pi*float(cutoff_hz)*dt)
        requested=(values[index]-filtered[index-1])/dt
        requested=np.clip(requested,-limits,limits)
        rates=np.clip(requested,rates-accelerations*dt,rates+accelerations*dt)
        limited=filtered[index-1]+rates*dt
        filtered[index]=filtered[index-1]+alpha*(limited-filtered[index-1])
    return filtered[:,0],filtered[:,1],filtered[:,2]
