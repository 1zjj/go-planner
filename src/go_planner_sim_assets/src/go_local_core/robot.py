"""URDF-driven kinematics.

The active mobile-manipulator API uses a 9-D
``[x,y,yaw,arm1..6]`` state and a fixed locomotion envelope.  Legacy 12-D
helpers remain only for historical result inspection and are not used by the
SCAN planner.
"""
from dataclasses import dataclass
from pathlib import Path
import json, math, xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .geometry import Box, box, moved, pose, rot, xyz, rotation_matrix
from .mesh import load_mesh
from go_local_description.model_utils import transform, PREFIXES, GENERATED, sha


def wrap(a): return (a+np.pi)%(2*np.pi)-np.pi

@dataclass
class Joint:
    name:str; parent:str; child:str; kind:str; T:np.ndarray; axis:np.ndarray; lo:float; hi:float; velocity:float

@dataclass
class Shape:
    name:str; owner:str; T:np.ndarray; kind:str; args:np.ndarray; mesh:object=None; filename:object=None
    def bounds(self):
        if self.kind=='box': return -self.args/2,self.args/2
        if self.kind=='sphere': return np.full(3,-self.args[0]),np.full(3,self.args[0])
        if self.kind=='cylinder':
            x=np.array([self.args[0],self.args[0],self.args[1]/2]); return -x,x
        return self.mesh.bounds
    def bounding_box(self):
        lo,hi=self.bounds(); return moved(Box(self.name,(lo+hi)/2,np.eye(3),np.maximum((hi-lo)/2,1e-5),self.owner),self.T)
    def support_min_z(self,T):
        G=T@self.T; z=G[2,3]; u=G[2,:3]
        if self.kind=='sphere': return z-self.args[0]
        if self.kind=='cylinder': return z-self.args[0]*np.linalg.norm(u[:2])-self.args[1]/2*abs(u[2])
        if self.kind=='box': return z-np.abs(u)@(self.args/2)
        # Actual vertex extrema of the local mesh (not the bounding box).
        return z+float(np.min(self.mesh.vertices@u))

class Leg:
    def __init__(self,robot,prefix,fixture):
        js=robot.joints
        self.j=[js[prefix+'_'+s+'_joint'] for s in ('hip','thigh','calf')]
        distal=self.j[-1].child
        # Follow a fixed sub-tree from calf to the sole rotating wheel or fixed foot.
        tails=[]
        def walk(parent,T):
            for j in robot.children.get(parent,[]):
                W=T@j.T
                if (not fixture and j.kind in ('revolute','continuous')) or (fixture and 'foot' in j.child.lower()):
                    tails.append((j,W))
                elif j.kind=='fixed': walk(j.child,W)
        walk(distal,np.eye(4))
        if len(tails)!=1: raise ValueError('Cannot uniquely identify '+prefix+' wheel/foot: '+str([j.name for j,_ in tails]))
        self.end,self.tail=tails[0]
        self.shapes=robot.shapes_by_link.get(self.end.child,[])
        if not self.shapes: raise ValueError('Missing wheel/foot collision geometry '+self.end.child)
        if not fixture:
            # Replace wheel collision with a conservative rotational envelope derived from its URDF geometry.
            # Original official URDF visuals remain unchanged. This is a planning approximation.
            axis=self.end.axis; lo=float('inf');hi=-float('inf');rad=0.
            for sh in self.shapes:
                R=sh.T[:3,:3];center=sh.T[:3,3];ac=float(center@axis);off=np.linalg.norm(center-ac*axis)
                if sh.kind=='cylinder' and abs(abs(R[:,2]@axis)-1)<1e-6:
                    rad=max(rad,float(sh.args[0])+off);lo=min(lo,ac-sh.args[1]/2);hi=max(hi,ac+sh.args[1]/2)
                elif sh.kind=='sphere':
                    rad=max(rad,float(sh.args[0])+off);lo=min(lo,ac-sh.args[0]);hi=max(hi,ac+sh.args[0])
                else:
                    if sh.kind=='mesh': V=sh.mesh.vertices@R.T+center
                    else:
                        import itertools
                        a,b=sh.bounds();V=np.array(list(itertools.product(*[(a[i],b[i]) for i in range(3)])))@R.T+center
                    axial=V@axis;lo=min(lo,float(axial.min()));hi=max(hi,float(axial.max()));rad=max(rad,float(np.max(np.linalg.norm(V-np.outer(axial,axis),axis=1))))
            if rad<=0 or hi<=lo:raise ValueError('Invalid wheel rotational envelope '+self.end.name)
            # Build orthonormal basis with cylinder local z parallel to wheel axis.
            v=np.array([1.,0,0]) if abs(axis[0])<.9 else np.array([0.,1,0]); x=v-axis*(v@axis);x/=np.linalg.norm(x);y=np.cross(axis,x)
            T=np.eye(4);T[:3,:3]=np.column_stack([x,y,axis]);T[:3,3]=axis*(lo+hi)/2
            new=Shape(self.end.child+':wheel_envelope',self.end.child,T,'cylinder',np.array([rad,hi-lo]))
            robot.shapes=[s for s in robot.shapes if s.owner!=self.end.child]+[new];robot.shapes_by_link[self.end.child]=[new];self.shapes=[new]
        for j,axis in zip(self.j,([1,0,0],[0,1,0],[0,1,0])):
            if np.linalg.norm(j.T[:3,:3]-np.eye(3))>1e-4 or np.linalg.norm(j.axis-axis)>1e-4:
                raise ValueError('Unsupported Go2 leg axes/origin orientation in '+j.name+'; adapt IK explicitly')
        self.a=self.j[1].T[:3,3]; self.b=self.j[2].T[:3,3]; self.c=self.tail[:3,3]
        if np.linalg.norm(self.a[[0,2]])>1e-4: raise ValueError('Unexpected hip-thigh offset')
        self.L1=np.linalg.norm(self.b[[0,2]]); self.L2=np.linalg.norm(self.c[[0,2]])
        self.alpha1=math.atan2(-self.b[0],-self.b[2]); self.alpha2=math.atan2(-self.c[0],-self.c[2]); self.d=self.a[1]+self.b[1]+self.c[1]
        seed=np.clip([0.,.8,-1.6],[j.lo for j in self.j],[j.hi for j in self.j]); T=self.end_pose(seed)
        self.xy=T[:2,3].copy(); self.nominal_height=-self.min_z(T)
        cyl=[s for s in self.shapes if s.kind=='cylinder']; self.radius=float(cyl[0].args[0]) if cyl else None
        if not fixture and self.radius is None:
            # Mesh wheel: infer radius from geometry projected perpendicular to declared axis; use only for visual wheel rotation.
            verts=[]
            for s in self.shapes:
                if s.kind=='mesh': verts.append(s.mesh.vertices@s.T[:3,:3].T+s.T[:3,3])
            if not verts: raise ValueError('Wheel radius cannot be derived '+self.end.name)
            V=np.concatenate(verts); axis=self.end.axis; self.radius=float(np.max(np.linalg.norm(V-np.outer(V@axis,axis),axis=1)))
    def end_pose(self,q):
        T=np.eye(4)
        for j,a in zip(self.j,q): T=T@j.T@rot(j.axis,a)
        return T@self.tail
    def min_z(self,T): return min(s.support_min_z(T) for s in self.shapes)
    def analytic(self,target):
        x,y,z=target-self.j[0].T[:3,3]
        D=y*y+z*z-self.d*self.d
        if D<0: return None
        zp=-math.sqrt(max(D,0)); hip=wrap(math.atan2(z,y)-math.atan2(zp,self.d))
        r=(x*x+zp*zp-self.L1*self.L1-self.L2*self.L2)/(2*self.L1*self.L2)
        if abs(r)>1+1e-9: return None
        for rel in (-math.acos(np.clip(r,-1,1)),math.acos(np.clip(r,-1,1))):
            calf=wrap(rel+self.alpha1-self.alpha2)
            thigh=wrap(math.atan2(-x,-zp)-math.atan2(self.L2*math.sin(rel),self.L1+self.L2*math.cos(rel))-self.alpha1)
            q=np.array([hip,thigh,calf]);
            # permit angles equivalent modulo 2*pi within URDF limits.
            for i,j in enumerate(self.j):
                if q[i]<j.lo and q[i]+2*np.pi<=j.hi: q[i]+=2*np.pi
                if q[i]>j.hi and q[i]-2*np.pi>=j.lo: q[i]-=2*np.pi
            if all(j.lo-1e-8<=a<=j.hi+1e-8 for j,a in zip(self.j,q)) and np.linalg.norm(self.end_pose(q)[:3,3]-target)<1e-5: return q
        return None
    def solve(self,R,h):
        # R excludes yaw: footprint expressed in yaw-aligned world frame.
        # Iteratively solve wheel-centre height from exact cylinder/mesh support.
        z=max(0.01,self.nominal_height+self.end_pose([0.,.8,-1.6])[2,3])
        for _ in range(12):
            q=self.analytic(R.T@(np.array([*self.xy,z])-np.array([0.,0.,h])))
            if q is None: return None
            W=np.eye(4); W[:3,:3]=R; W[2,3]=h; W=W@self.end_pose(q)
            err=self.min_z(W)
            if abs(err)<0.0003: return q
            z-=err
        return None

class Robot:
    def __init__(self,urdf=None,allow_fixture=False):
        self.path=Path(urdf or GENERATED/'go2w_piper.urdf').resolve()
        if not self.path.is_file(): raise FileNotFoundError('Run scripts/setup.sh to import official Go2W first: '+str(self.path))
        self.manifest=json.loads((self.path.parent/'manifest.json').read_text())
        if self.manifest.get('combined_sha256')!=sha(self.path): raise ValueError('Combined URDF hash mismatch; rerun importer instead of editing generated file')
        self.fixture=self.manifest['fixture_only']
        if self.fixture and not allow_fixture: raise ValueError('Original Go2 test fixture is NOT official Go2W. Pass --fixture only for offline smoke tests.')
        self.root=ET.parse(str(self.path)).getroot(); self.body=self.manifest['body_frame']; self.root_link=self.manifest['root_frame']
        self.joints={}; self.children={}; self.parent={}; self.shapes_by_link={}; self.shapes=[]; self.mesh_cache={}
        self.link_names=[x.get('name') for x in self.root.findall('link')]
        for e in self.root.findall('joint'):
            name=e.get('name'); k=e.get('type'); a=e.find('axis'); l=e.find('limit')
            axis=xyz(a.get('xyz') if a is not None else '1 0 0'); n=np.linalg.norm(axis)
            if k!='fixed' and n<1e-12: raise ValueError('Invalid axis '+name)
            if n>0: axis/=n
            if k not in ('revolute','continuous','fixed'): raise ValueError('Unsupported joint '+name+' '+k)
            lo=float(l.get('lower','-inf')) if l is not None and k!='continuous' else -np.inf
            hi=float(l.get('upper','inf')) if l is not None and k!='continuous' else np.inf
            j=Joint(name,e.find('parent').get('link'),e.find('child').get('link'),k,transform(e.find('origin')),axis,lo,hi,float(l.get('velocity','1')) if l is not None else 1.)
            self.joints[name]=j; self.children.setdefault(j.parent,[]).append(j); self.parent[j.child]=j
        for l in self.root.findall('link'):
            name=l.get('name')
            for i,e in enumerate(l.findall('collision')):
                s=self.parse_shape(e,name,name+':'+str(i)); self.shapes.append(s); self.shapes_by_link.setdefault(name,[]).append(s)
        # Preserve immutable audit geometry before Leg installs planning envelopes.
        self.raw_shapes=tuple(self.shapes)
        self.raw_local_boxes=tuple(s.bounding_box() for s in self.raw_shapes)
        self.legs=[Leg(self,p,self.fixture) for p in PREFIXES]
        self.local_boxes=[s.bounding_box() for s in self.shapes]
        self.arm=[self.joints['piper_joint'+str(i)] for i in range(1,7)]
        self.nominal_h=float(np.median([l.nominal_height for l in self.legs]))
        self.arm_limits=np.array([[j.lo,j.hi] for j in self.arm]); self.arm_velocity=np.array([j.velocity for j in self.arm])
        self.fixed_locomotion_values={}
        for leg in self.legs:
            fixed=leg.solve(np.eye(3),self.nominal_h)
            if fixed is None:raise ValueError('Cannot construct fixed locomotion envelope')
            self.fixed_locomotion_values.update({j.name:float(a) for j,a in zip(leg.j,fixed)})
            if not self.fixture:self.fixed_locomotion_values[leg.end.name]=0.0
        self.root_to_body=np.eye(4); name=self.body
        while name!=self.root_link:
            j=self.parent[name]
            if j.kind!='fixed': raise ValueError('Body must be fixed to root')
            self.root_to_body=j.T@self.root_to_body; name=j.parent
        self.excluded=self._adjacent_pairs()
        self.wheel_links={l.end.child for l in self.legs}
        self.body_bounds=np.array([[max(.15,self.nominal_h-.13),self.nominal_h+.09],[-.30,.30],[-.30,.30]])
    def parse_shape(self,e,owner,name):
        g=e.find('geometry'); v=list(g)[0]; kind=v.tag; mesh=None; fn=None
        if kind=='box': a=xyz(v.get('size'))
        elif kind=='sphere': a=np.array([float(v.get('radius'))])
        elif kind=='cylinder': a=np.array([float(v.get('radius')),float(v.get('length'))])
        elif kind=='mesh':
            fn=(self.path.parent/v.get('filename')).resolve(); scale=xyz(v.get('scale'),'1 1 1'); key=(str(fn),tuple(scale))
            if key not in self.mesh_cache:
                m=load_mesh(fn)
                if m.is_empty: raise ValueError('Empty mesh '+str(fn))
                m.apply_scale(scale); self.mesh_cache[key]=m
            mesh=self.mesh_cache[key]; a=np.array([])
        else: raise ValueError('Unsupported collision geometry '+kind)
        return Shape(name,owner,transform(e.find('origin')),kind,a,mesh,fn)
    def _adjacent_pairs(self):
        # Collapse fixed components; adjacent moving components may overlap at joints.
        def group(l):
            while l in self.parent and self.parent[l].kind=='fixed': l=self.parent[l].parent
            return l
        self.groups={l:group(l) for l in self.link_names}
        adj={frozenset((group(j.parent),group(j.child))) for j in self.joints.values() if j.kind!='fixed'}
        return {frozenset((a,b)) for a in self.link_names for b in self.link_names if group(a)==group(b) or frozenset((group(a),group(b))) in adj}
    def state(self,xyyaw=(0,0,0),arm=None):
        # Collision-checked default carrying posture.  The visually simple
        # [0,1.2,-1.4,0,0,0] pose makes the original Piper base/link2 meshes
        # overlap and is therefore unsuitable as a trusted nominal state.
        nominal=np.array([.94643168,3.03798056,-2.00027616,-.45209563,-.07428382,-1.30074237])
        return np.r_[xyyaw,self.nominal_h,0.,0.,nominal if arm is None else arm]
    def mobile_state(self,xyyaw=(0,0,0),arm=None):
        """Return the strict 9-D state used by the SCAN/coupled stack."""
        nominal=np.array([.94643168,3.03798056,-2.00027616,-.45209563,-.07428382,-1.30074237])
        q=np.r_[xyyaw,nominal if arm is None else arm].astype(float)
        if q.shape!=(9,) or not np.all(np.isfinite(q)):raise ValueError('Expected finite 9-D mobile state')
        return q
    def mobile_values(self,q):
        """Joint values for visualization/collision without solving leg IK."""
        q=np.asarray(q,float)
        if q.shape!=(9,) or not np.all(np.isfinite(q)):return None
        if np.any(q[3:]<self.arm_limits[:,0]-1e-9) or np.any(q[3:]>self.arm_limits[:,1]+1e-9):return None
        values=dict(self.fixed_locomotion_values)
        values.update({j.name:float(a) for j,a in zip(self.arm,q[3:])})
        return values
    def mobile_fk(self,q,terrain=None):
        """FK for 9-D planning state; z/roll/pitch come from terrain."""
        from .terrain import TerrainPose
        q=np.asarray(q,float);values=self.mobile_values(q)
        if values is None:return None
        terrain=TerrainPose() if terrain is None else terrain
        Tbody=pose([q[0],q[1],terrain.z+self.nominal_h],[terrain.roll,terrain.pitch,q[2]])
        frames={self.root_link:Tbody@np.linalg.inv(self.root_to_body)};stack=[self.root_link]
        while stack:
            parent=stack.pop()
            for joint in self.children.get(parent,[]):
                frames[joint.child]=frames[parent]@joint.T
                if joint.kind!='fixed':frames[joint.child]=frames[joint.child]@rot(joint.axis,values[joint.name])
                stack.append(joint.child)
        return frames,values
    def values(self,q,wheel_angles=None):
        q=np.asarray(q,float)
        if q.shape!=(12,) or not np.all(np.isfinite(q)): return None
        if np.any(q[6:]<self.arm_limits[:,0]-1e-9) or np.any(q[6:]>self.arm_limits[:,1]+1e-9): return None
        R=rotation_matrix(Rotation.from_euler('xyz',[q[4],q[5],0])); vals={j.name:float(a) for j,a in zip(self.arm,q[6:])}
        for i,l in enumerate(self.legs):
            v=l.solve(R,q[3]);
            if v is None: return None
            vals.update({j.name:float(a) for j,a in zip(l.j,v)})
            if not self.fixture: vals[l.end.name]=0. if wheel_angles is None else float(wheel_angles[i])
        return vals
    def fk(self,q,wheel_angles=None):
        vals=self.values(q,wheel_angles)
        if vals is None: return None
        Tbody=pose([q[0],q[1],q[3]],[q[4],q[5],q[2]]); frames={self.root_link:Tbody@np.linalg.inv(self.root_to_body)}
        stack=[self.root_link]
        while stack:
            p=stack.pop()
            for j in self.children.get(p,[]):
                frames[j.child]=frames[p]@j.T
                if j.kind!='fixed': frames[j.child]=frames[j.child]@rot(j.axis,vals[j.name])
                stack.append(j.child)
        return frames,vals
    def xml_absolute(self):
        root=ET.parse(str(self.path)).getroot()
        for m in root.findall('.//mesh'): m.set('filename','file://'+str((self.path.parent/m.get('filename')).resolve()))
        return ET.tostring(root,encoding='unicode')
