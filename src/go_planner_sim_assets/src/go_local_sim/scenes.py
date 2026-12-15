"""Locked task variants used by simulation and offline evaluation."""
import copy, hashlib, json, math
import yaml, numpy as np
from go_local_core.geometry import box, sat_gap
from go_local_core.payloads import payload_load
from go_local_core.scene import Payload, Scene
from .paths import scenario_root

SCENE_SCHEMA=4

def _hash(value):
    return hashlib.sha256(json.dumps(value,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def _deep_merge(base,override):
    """Merge dictionaries recursively; lists/scalars are intentionally replaced."""
    out=copy.deepcopy(base)
    for key,value in override.items():
        if isinstance(value,dict) and isinstance(out.get(key),dict):out[key]=_deep_merge(out[key],value)
        else:out[key]=copy.deepcopy(value)
    return out


def _event_clear_of_static(event,obstacles):
    if event is None:return
    candidate=event_box(event)
    for obstacle in obstacles:
        if obstacle.name.startswith('boundary_'):continue
        if sat_gap(candidate,obstacle)<=0:raise ValueError('Online event overlaps static obstacle: '+obstacle.name)


def build_scene(task='00',difficulty='normal',seed=42):
    raw=str(task).strip()
    exact=scenario_root()/raw
    if exact.is_dir() and (exact/'scene.yaml').is_file():
        matches=[exact];key=raw
    else:
        key=raw.zfill(2);matches=list(scenario_root().glob('task'+key+'_*'))
    if len(matches)!=1:raise ValueError('Expected one split scenario for task '+key)
    scene_doc=yaml.safe_load((matches[0]/'scene.yaml').read_text())
    difficulty_doc=yaml.safe_load((matches[0]/'difficulties.yaml').read_text())
    if scene_doc.get('schema_version')!=SCENE_SCHEMA:raise ValueError('Unsupported scene schema')
    if difficulty not in ('easy','normal','hard'):raise ValueError('Unknown difficulty')
    doc_tid=str(scene_doc.get('task_id'))
    if doc_tid!=key and doc_tid.zfill(2)!=key:raise ValueError('Scenario task id mismatch')
    base=copy.deepcopy(scene_doc['scene']);variants=difficulty_doc.get('variants')
    if not isinstance(variants,dict) or set(variants)!=set(('easy','normal','hard')):raise ValueError('Task '+key+' must define all difficulty variants')
    d=_deep_merge(base,variants[difficulty]);d.update({'difficulty':difficulty,'task':key,'seed':int(seed)})
    for required in ('name','bounds','start','goal','payload'):
        if required not in d:raise ValueError('Task '+key+' missing '+required)
    bounds=np.array(d['bounds'],float)
    if bounds.shape!=(2,2) or np.any(bounds[:,1]<=bounds[:,0]):raise ValueError('Invalid scene bounds')
    obstacles=[]
    def add(name,center,size,rpy=(0,0,0)):
        size=np.asarray(size,float)
        if size.shape!=(3,) or np.any(size<=0):raise ValueError('Invalid obstacle size for '+name)
        obstacles.append(box(name,center,size,rpy))
    x0,x1=bounds[0];y0,y1=bounds[1];dx=x1-x0;dy=y1-y0;xc=(x0+x1)/2;yc=(y0+y1)/2
    add('boundary_xmin',[x0-.1,yc,1.5],[.2,dy+.4,3.]);add('boundary_xmax',[x1+.1,yc,1.5],[.2,dy+.4,3.])
    add('boundary_ymin',[xc,y0-.1,1.5],[dx,.2,3.]);add('boundary_ymax',[xc,y1+.1,1.5],[dx,.2,3.])
    def gate(x,y,w,thick=.18,height=2.6):
        for lo,hi in ((y0,y-w/2),(y+w/2,y1)):
            if hi>lo:add('gate_'+str(len(obstacles)),[x,(lo+hi)/2,height/2],[thick,hi-lo,height])
    def beam(x,y,depth,width,h,roll=0,pitch=0):
        add('beam_'+str(len(obstacles)),[x,y,h+.15],[depth,width,.3],[roll,pitch,0])
    for o in d.get('boxes',[]):add(o['name'],o['center'],o['size'],o.get('rpy',[0,0,0]))
    for o in d.get('gates',[]):gate(**o)
    for o in d.get('beams',[]):beam(**o)
    for group in ('hanging_obstacles','platform_obstacles'):
        for o in d.get(group,[]):add(o['name'],o['center'],o['size'],o.get('rpy',[0,0,0]))
    for o in d.get('columns',[]):
        radius=float(o.get('radius',.09));height=float(o.get('height',2.5))
        add(o['name'],[o['center'][0],o['center'][1],height/2.],[2*radius,2*radius,height])
    if 'task15_limits' in d:
        width=float(d['task15_limits']['l_corridor_width'])
        for side in (-1.,1.):
            add('l_corridor_wall_'+('west' if side<0 else 'east'),
                [-2.4+side*(width/2.+.15),-1.4,1.4],[.30,2.0,2.8])
    for rail in d.get('railings',[]):
        if 'center' in rail:
            add(rail['name'],rail['center'],rail['size'],rail.get('rpy',[0,0,0]));continue
        start=np.asarray(rail['start'],float);axis=np.asarray(rail.get('axis',[1.,0.]),float);axis/=np.linalg.norm(axis)
        lateral=np.array([-axis[1],axis[0]]);steps=int(rail['steps']);tread=float(rail['tread']);rise=float(rail['rise'])
        width=float(rail['width']);side=float(rail['side']);top=float(rail.get('top_z',steps*rise));direction=rail.get('direction','up')
        yaw=math.atan2(axis[1],axis[0]);height=float(rail.get('height',.9));thickness=float(rail.get('thickness',.08))
        for index in range(steps):
            ground=(index+1)*rise if direction=='up' else top-(index+1)*rise
            xy=start+axis*((index+.5)*tread)+lateral*side*width/2.
            add(rail['name']+'_'+str(index),[xy[0],xy[1],ground+height/2.],[tread,thickness,height],[0,0,yaw])
    event=d.get('event');checkpoints=[np.asarray(p,float) for p in d.get('checkpoints',[])]
    if any(p.shape!=(2,) for p in checkpoints):raise ValueError('Checkpoints must be XY points')
    if 'forest' in d:
        rng=np.random.default_rng(seed);spec=d['forest'];n=int(spec['count'])
        lo=np.array(spec['region'],float)[:,0];hi=np.array(spec['region'],float)[:,1];placed=[]
        reserved=[np.asarray(d['start'][:2],float),np.asarray(d['goal'][:2],float)]+checkpoints
        event_center=np.asarray(event['center'][:2],float) if event else None;event_half=np.asarray(event['size'][:2],float)/2 if event else None
        for _ in range(10000):
            if len(placed)>=n:break
            p=rng.uniform(lo,hi)
            if any(np.linalg.norm(p-z)<.9 for z in reserved):continue
            if any(rect[0][0]<=p[0]<=rect[0][1] and rect[1][0]<=p[1]<=rect[1][1] for rect in d.get('forest_reservations',[])):continue
            if event is not None and np.all(np.abs(p-event_center)<=event_half+.18):continue
            if any(np.linalg.norm(p-q)<.45 for q in placed):continue
            placed.append(p);add('column_'+str(len(placed)),[*p,1.25],[.16,.16,2.5])
        if len(placed)<n:raise RuntimeError('Cannot generate specified forest density')
    _event_clear_of_static(event,obstacles)
    return Scene(key+'_'+d['name'],bounds,np.array(d['start'],float),np.array(d['goal'],float),obstacles,d['payload'],event,d.get('note',''),checkpoints,_hash(d),d)


def event_box(event):
    return box(event['name'],event['center'],event['size'],event.get('rpy',[0,0,0]))
