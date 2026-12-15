"""Conservative collision primitives and exact box-union payloads.
SAT returns a lower bound on separation (not Euclidean signed penetration).
"""
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation


def polyline_distances_xy(points,route):
    """Exact Euclidean point-to-polyline distances, including zero edges."""
    points=np.asarray(points,float)[:,:2];route=np.asarray(route,float)[:,:2]
    if len(route)<2:
        return np.linalg.norm(points-route[0],axis=1)
    delta=route[1:]-route[:-1]
    u=np.clip(np.einsum('nsi,si->ns',points[:,None,:]-route[None,:-1,:],delta)/
        np.maximum(np.sum(delta*delta,axis=1),1e-20),0.,1.)
    closest=route[None,:-1,:]+u[:,:,None]*delta[None,:,:]
    return np.min(np.linalg.norm(points[:,None,:]-closest,axis=2),axis=1)


def rotation_matrix(value):
    """Support Ubuntu/ROS SciPy 1.3 (`as_dcm`) and newer SciPy."""
    return value.as_matrix() if hasattr(value,'as_matrix') else value.as_dcm()


def rotation_from_matrix(value):
    """Support SciPy's `from_dcm` to `from_matrix` API rename."""
    return (Rotation.from_matrix(value) if hasattr(Rotation, 'from_matrix')
            else Rotation.from_dcm(value))


def rotation_magnitude(value):
    """Return the angle on SciPy versions predating `Rotation.magnitude`."""
    return (float(value.magnitude()) if hasattr(value, 'magnitude')
            else float(np.linalg.norm(value.as_rotvec())))


def xyz(s,default='0 0 0'):
    return np.fromstring(default if s is None else s,sep=' ',dtype=float)


def pose(p=(0,0,0),rpy=(0,0,0)):
    T=np.eye(4); T[:3,3]=p; T[:3,:3]=rotation_matrix(Rotation.from_euler('xyz',rpy)); return T


def rot(axis,a):
    T=np.eye(4); T[:3,:3]=rotation_matrix(Rotation.from_rotvec(np.asarray(axis)*a)); return T

@dataclass
class Box:
    name: str
    center: np.ndarray
    R: np.ndarray
    half: np.ndarray
    owner: str=''
    def aabb(self):
        d=np.abs(self.R)@self.half
        return self.center-d,self.center+d
    def capsule(self):
        k=int(np.argmax(self.half)); v=self.R[:,k]*self.half[k]
        return self.center-v,self.center+v,float(np.linalg.norm(np.delete(self.half,k)))


def box(name,center,size,rpy=(0,0,0),owner=''):
    return Box(name,np.asarray(center,float),rotation_matrix(Rotation.from_euler('xyz',rpy)),np.asarray(size,float)*0.5,owner)


def moved(b,T):
    return Box(b.name,T[:3,:3]@b.center+T[:3,3],T[:3,:3]@b.R,b.half,b.owner)


def segment_dist(a,b,c,d):
    # Ericson-style closest points, including degenerate segments.
    u=b-a; v=d-c; w=a-c; A=u@u; E=v@v; f=v@w
    if A<1e-15 and E<1e-15: return float(np.linalg.norm(w))
    if A<1e-15: s=0.; t=np.clip(f/E,0,1)
    else:
        C=u@w
        if E<1e-15: t=0.; s=np.clip(-C/A,0,1)
        else:
            B=u@v; D=A*E-B*B
            s=np.clip((B*f-C*E)/D,0,1) if D>1e-15 else 0.
            t=(B*s+f)/E
            if t<0: t=0.; s=np.clip(-C/A,0,1)
            elif t>1: t=1.; s=np.clip((B-C)/A,0,1)
    return float(np.linalg.norm(w+s*u-t*v))


def capsule_gap(a,b):
    p,q,r=a.capsule(); x,y,s=b.capsule()
    return segment_dist(p,q,x,y)-r-s


def sat_gap(a,b):
    # 15 axes; max positive projected gap is a separation lower bound.
    axes=np.concatenate((a.R.T,b.R.T,np.cross(a.R.T[:,None,:],b.R.T[None,:,:]).reshape(-1,3)))
    n=np.linalg.norm(axes,axis=1); axes=axes[n>1e-9]/n[n>1e-9,None]
    gaps=np.abs(axes@(b.center-a.center))-np.abs(axes@a.R)@a.half-np.abs(axes@b.R)@b.half
    return float(np.max(gaps))


def box_sdf(point,b):
    d=np.abs(b.R.T@(np.asarray(point)-b.center))-b.half
    return float(np.linalg.norm(np.maximum(d,0))+min(np.max(d),0))


def lower_z(b):
    return float(b.center[2]-np.abs(b.R[2,:])@b.half)
