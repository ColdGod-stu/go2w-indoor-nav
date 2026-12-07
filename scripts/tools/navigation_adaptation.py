"""ROS-free event policy and conservative, ray-cleared surface memory."""
import math
import time
import numpy as np
from robot_geometry import XMIN,XMAX,YMIN,YMAX

def timestamp_fresh(age,past_limit=.5):
    """Match existing Nav2 .5s TF future tolerance; do not extend past-data age."""
    return math.isfinite(age) and -.5<=age<=past_limit

class SurfaceMemory:
    def __init__(self,resolution=.1,clear_confirmations=2,max_cells=20000):
        self.resolution=resolution;self.clear_confirmations=clear_confirmations
        self.max_cells=max_cells;self.cells={};self.clear_counts={}
        self.last_seen = {}
    def expire(self, now):
        for key, seen in list(self.last_seen.items()):
            if now - seen >= 15.0:
                self.cells.pop(key, None)
                self.clear_counts.pop(key, None)
                del self.last_seen[key]
    def keys(self,p):return np.floor(np.asarray(p)/self.resolution).astype(np.int64)
    def observe(self,endpoints,origin,obstacle_mask,now=None):
        now = time.monotonic() if now is None else now
        self.expire(now)
        endpoints=np.asarray(endpoints,float).reshape(-1,3);origin=np.asarray(origin,float)
        occupied=endpoints[np.asarray(obstacle_mask,bool)]
        hits={tuple(k):(p.copy(),origin.copy()) for k,p in zip(self.keys(occupied),occupied)}
        free=set()
        # Bound CPU cost; unexamined rays cannot clear remembered obstacles.
        sample=endpoints[::max(1,math.ceil(len(endpoints)/600))]
        for end in sample:
            delta=end-origin;distance=float(np.linalg.norm(delta))
            if distance<=.22:continue
            steps=np.arange(.10,min(distance-.12,4.),self.resolution/2)
            if len(steps):free.update(map(tuple,self.keys(origin+steps[:,None]*delta/distance)))
        for key in list(self.cells):
            if key in hits:self.clear_counts.pop(key,None)
            elif key in free:
                count=self.clear_counts.get(key,0)+1;self.clear_counts[key]=count
                if count>=self.clear_confirmations:
                    del self.cells[key];self.clear_counts.pop(key,None)
                    self.last_seen.pop(key,None)
        self.cells.update(hits)
        self.last_seen.update(dict.fromkeys(hits, now))
        if len(self.cells)>self.max_cells:raise RuntimeError('obstacle memory capacity exceeded')
    def projected(self,shadow_depth=.2):
        """Observed surfaces plus explicitly provisional occlusion depth reserve."""
        if not self.cells:return np.empty((0,2))
        values=list(self.cells.values());p=np.array([v[0][:2] for v in values]);o=np.array([v[1][:2] for v in values])
        direction=p-o;norm=np.linalg.norm(direction,axis=1);direction/=np.maximum(norm[:,None],1e-9)
        depths=np.arange(0,shadow_depth+.001,.05)
        out=(p[:,None,:]+direction[:,None,:]*depths[None,:,None]).reshape(-1,2)
        _,idx=np.unique(np.floor(out/.05).astype(np.int64),axis=0,return_index=True)
        return out[idx]

def path_distance(pose,path,start=0):
    if not path:return float('inf'),start
    best=(float('inf'),start)
    for i in range(start,max(start,len(path)-1)):
        a=np.asarray(path[i][:2]);b=np.asarray(path[i+1][:2]);d=b-a
        t=float(np.clip(np.dot(np.asarray(pose[:2])-a,d)/max(np.dot(d,d),1e-12),0,1))
        value=float(np.linalg.norm(np.asarray(pose[:2])-a-t*d))
        if value<best[0]:best=(value,i)
    return best

def path_conflict(path,points,start=0,margin=.10):
    """Sample full asymmetric footprint using path tangent, not default quaternions."""
    points=np.asarray(points,float).reshape(-1,2)
    if len(points)==0:return False
    radius=max(math.hypot(x,y) for x in [XMIN,XMAX] for y in [YMIN,YMAX])
    previous=None
    for i in range(start,len(path)-1):
        x,y=path[i][:2];nx,ny=path[i+1][:2];yaw=math.atan2(ny-y,nx-x)
        if math.hypot(nx-x,ny-y)<1e-8:continue
        if previous is None:previous=yaw
        turn=math.atan2(math.sin(yaw-previous),math.cos(yaw-previous))
        steps=max(1,math.ceil(math.hypot(nx-x,ny-y)/.02),math.ceil(abs(turn)/.025))
        reserve=margin+.01+radius*.0125
        for k in range(steps+1):
            f=k/steps;a=previous+turn*f;c,s=math.cos(a),math.sin(a)
            dx=points[:,0]-(x+(nx-x)*f);dy=points[:,1]-(y+(ny-y)*f)
            bx=c*dx+s*dy;by=-s*dx+c*dy
            if np.any((bx>=XMIN-reserve)&(bx<=XMAX+reserve)&(by>=YMIN-reserve)&(by<=YMAX+reserve)):return True
        previous=yaw
    return False

class ReplanPolicy:
    def __init__(self,cross_track_m=.15,confirm_s=.4,max_replans=3):
        self.cross_track_m=cross_track_m;self.confirm_s=confirm_s;self.max_replans=max_replans
        self.pending=None;self.since=0.;self.replans=0
    def reason(self,now,*,valid,cross_track,guard):
        if guard in ['STOP_NAV_POSE_STALE','STOP_NAV_GLOBAL_POSE_STALE','STOP_NAV_MONITOR_LOST',
                     'STOP_LOCALIZATION','STOP_SCAN_STALE','STOP_L1_STALE','STOP_MEMORY_STALE']:
            return 'ABORT_'+guard
        reason='PATH_INVALID' if not valid else ('TRACKING_ERROR' if cross_track>self.cross_track_m else
               ('BLOCKED' if guard in ['STOP_COLLISION','STOP_L1_NEAR'] else None))
        if reason is None:self.pending=None;return None
        if reason!=self.pending:self.pending=reason;self.since=now
        # A path known to be invalid stops immediately; noisy tracking/blocking confirms briefly.
        if reason!='PATH_INVALID' and now-self.since<self.confirm_s:return None
        return reason
    def changed(self):
        if self.replans>=self.max_replans:raise RuntimeError('replan limit reached; remain stopped')
        self.replans+=1;self.pending=None
