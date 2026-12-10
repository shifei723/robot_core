"""ID-isolated motion estimates and bounded prediction lifecycle, without ROS."""
from dataclasses import dataclass, field
import math
import numpy as np

@dataclass
class Observation:
    id: str
    stamp: float
    position: np.ndarray
    velocity: np.ndarray
    size: np.ndarray
    dynamic: bool
    coast: bool = False
    semantic: int = -1
    last_observed: float = -1.
    covariance: object = None

@dataclass
class Config:
    coast_seconds: float = .8
    unknown_seconds: float = .3
    handover_seconds: float = 1.
    handover_distance: float = .55
    motion_hold: float = .6
    stop_confirm: float = .6
    max_source_age: float = .65
    health_timeout: float = .8
    acceleration_sigma: float = .2
    use_tracker_covariance: bool = False

@dataclass
class Track:
    id: str
    stamp: float = -1.
    position: np.ndarray = field(default_factory=lambda: np.zeros(3))
    velocity: np.ndarray = field(default_factory=lambda: np.zeros(2))
    size: np.ndarray = field(default_factory=lambda: np.ones(3)*.3)
    covariance: np.ndarray = field(default_factory=lambda: np.diag([.0025,.0025,.0064,.0064]))
    last_real: float = -1.
    last_motion: float = -1.
    last_source: float = -1.
    previous_real_position: object = None
    previous_real_stamp: float = -1.
    active: bool = False
    ever_active: bool = False
    stationary_since: float = -1.
    stationary_latched: bool = False
    unknown: bool = False
    frozen: object = None
    last_semantic: int = -1
    handover_from: str = ''
    handover_hits: int = 0
    handover_stamp: float = -1.

class BridgeCore:
    def __init__(self, config=None):
        self.config=config or Config();self.tracks={};self.just_observed=set()
        self.last_clock=-1.;self.frame_stamp=-1.;self.frame_receipt=-1.;self.epoch=1
        self.events=[];self.retired_before={}

    def project(self, track, time):
        dt=max(0.,time-track.stamp);F=np.eye(4);F[0,2]=F[1,3]=dt
        G=np.array([[.5*dt*dt,0],[0,.5*dt*dt],[dt,0],[0,dt]])
        P=F@track.covariance@F.T+self.config.acceleration_sigma**2*(G@G.T)
        p=track.position.copy();p[:2]+=track.velocity*dt
        return p,.5*(P+P.T)

    def process(self, observations, now, frame_stamp=None):
        if self.last_clock>=0 and now<self.last_clock-.05:
            self.tracks.clear();self.retired_before.clear();self.epoch+=1;self.frame_stamp=self.frame_receipt=-1.
            self.events.append(dict(event='clock_reset',time=now))
        self.last_clock=now;self.just_observed=set();changed=False
        if frame_stamp is not None and math.isfinite(frame_stamp) and frame_stamp<=now+.05 and frame_stamp>self.frame_stamp+1e-6:
            self.frame_stamp=frame_stamp;self.frame_receipt=now;changed=True
        valid=[]
        for o in observations:
            if o.stamp<=self.retired_before.get(o.id,-1.)+1e-6:continue
            if not math.isfinite(o.stamp) or o.stamp>now+.05 or now-o.stamp>self.config.max_source_age:continue
            if not np.isfinite(o.position).all() or not np.isfinite(o.velocity).all() or not np.isfinite(o.size).all() or np.linalg.norm(o.velocity)>4.:continue
            if min(o.size)<=0:continue
            if self.config.use_tracker_covariance and o.covariance is not None:
                try:
                    P=np.asarray(o.covariance,float).reshape(4,4);P=.5*(P+P.T)
                    if not np.isfinite(P).all() or np.linalg.eigvalsh(P).min() < -1e-9:continue
                except (ValueError,np.linalg.LinAlgError):continue
            valid.append(o)
        # Only a genuinely supported current observation prevents handover of its ID.
        trusted={o.id for o in valid if not o.coast and (o.semantic!=0 or o.dynamic) and (frame_stamp is None or frame_stamp-o.stamp<=.05)}
        incoming={o.id:o for o in valid}
        for o in valid:
            t=self.tracks.get(o.id)
            if t is None:
                if not o.dynamic and o.semantic!=1:continue
                t=self.tracks[o.id]=Track(o.id)
            if o.stamp<=t.last_source+1e-6:continue
            changed=True;t.last_source=o.stamp;t.last_semantic=o.semantic
            real=not o.coast and (o.semantic!=0 or o.dynamic)
            if not real:
                # Keep the last actual state and age it once. A KF coast is not a measurement.
                continue
            previous=t.previous_real_position;previous_time=t.previous_real_stamp
            dt=o.stamp-previous_time if previous_time>=0 else 0.
            displacement_speed=np.linalg.norm(o.position[:2]-previous[:2])/dt if previous is not None and .02<=dt<=.6 else 0.
            moving=np.linalg.norm(o.velocity)>=.12 or displacement_speed>=.12
            stationary=np.linalg.norm(o.velocity)<.08 and displacement_speed<.08 and previous is not None
            velocity=o.velocity.copy()
            if t.stamp>=0 and previous_time>=0 and .02<=dt<=.6:
                alpha=1-math.exp(-dt/.12)
                if velocity@t.velocity<-.02:
                    supported=previous is not None and ((o.position[:2]-previous[:2])@velocity)>0 and np.linalg.norm(o.position[:2]-previous[:2])>=.03
                    alpha=max(alpha,.85 if supported else .35)
                velocity=alpha*velocity+(1-alpha)*t.velocity
            # New IDs ALWAYS start with their own velocity; handover never copies motion history.
            t.position=o.position.copy();t.velocity=velocity;t.size=o.size.copy();t.stamp=o.stamp
            t.last_real=o.last_observed if 0<=o.last_observed<=o.stamp else o.stamp
            t.previous_real_position=o.position.copy();t.previous_real_stamp=o.stamp
            if self.config.use_tracker_covariance and o.covariance is not None:
                P=np.asarray(o.covariance,float).reshape(4,4);P=.5*(P+P.T)
                if np.isfinite(P).all() and np.linalg.eigvalsh(P).min()>=-1e-9:t.covariance=P
                else:continue
            else:t.covariance=np.diag([.0025,.0025,.0064,.0064])
            if moving:t.last_motion=o.stamp;t.stationary_since=-1.;t.stationary_latched=False
            elif stationary:
                if t.stationary_since<0:t.stationary_since=o.stamp
                if o.stamp-t.stationary_since>=self.config.stop_confirm:
                    t.active=False;t.unknown=False;t.frozen=None;t.stationary_latched=True
            else:t.stationary_since=-1.
            if o.dynamic and not t.stationary_latched:
                t.active=t.ever_active=True
                if t.last_motion<0:t.last_motion=o.stamp
            if t.ever_active and not t.stationary_latched and (moving or (t.last_motion>=0 and o.stamp-t.last_motion<=self.config.motion_hold)):
                t.active=True
            if t.active:
                t.unknown=False;t.frozen=None
            self.just_observed.add(o.id)
        # Unique, twice-confirmed lifecycle handover. Never merge two visible people.
        proposals={}
        for o in valid:
            new=self.tracks.get(o.id)
            if new is None or o.coast or o.semantic!=1 or o.id not in self.just_observed:continue
            old_candidates=[]
            for old in self.tracks.values():
                if old.id==o.id or not old.ever_active or old.stationary_latched or old.id in trusted:continue
                gap=o.stamp-old.last_real
                if not 0<=gap<=self.config.handover_seconds:continue
                p,_=self.project(old,min(o.stamp,old.last_real+self.config.coast_seconds))
                if np.linalg.norm(p[:2]-o.position[:2])>self.config.handover_distance or abs(p[2]-o.position[2])>.5:continue
                ratio=max(.1,o.size[2])/max(.1,old.size[2])
                if .45<=ratio<=2.2:old_candidates.append(old.id)
            if len(old_candidates)==1:proposals[o.id]=old_candidates[0]
        retiring=set()
        for new_id,old_id in proposals.items():
            if sum(v==old_id for v in proposals.values())!=1:continue
            t=self.tracks[new_id]
            if t.handover_from==old_id and 0<t.stamp-t.handover_stamp<=.4:t.handover_hits+=1
            else:t.handover_from=old_id;t.handover_hits=1
            t.handover_stamp=t.stamp
            if t.handover_hits>=2:
                t.active=t.ever_active=True;t.last_motion=t.stamp;t.stationary_latched=False;t.unknown=False;t.frozen=None
                retiring.add(old_id);self.events.append(dict(event='confirmed_handover',old=old_id,new=new_id,time=now))
        for ident in retiring:
            old=self.tracks.pop(ident,None)
            if old:self.retired_before[ident]=max(old.last_source,self.frame_stamp)
        # Unconfirmed targets have no indefinitely growing cache.
        for ident,t in list(self.tracks.items()):
            if not t.active and now-t.last_source>2.:self.tracks.pop(ident)
        if self.expire_unknown(now):changed=True
        self.retired_before={k:v for k,v in self.retired_before.items() if now-v<=2.}
        return changed

    def expire_unknown(self, now):
        retired=[]
        for ident,t in list(self.tracks.items()):
            if t.active and now-t.last_real>=self.config.coast_seconds+self.config.unknown_seconds-1e-9:
                del self.tracks[ident];self.retired_before[ident]=now;retired.append(ident)
                self.events.append(dict(event='unknown_timeout_retired',id=ident,time=now))
        return retired

    def snapshot(self, now):
        self.expire_unknown(now)
        result=[]
        for t in self.tracks.values():
            if not t.active or t.stationary_latched:continue
            age=now-t.last_real
            if age>self.config.coast_seconds and not t.unknown:
                p,P=self.project(t,max(t.stamp,t.last_real+self.config.coast_seconds));t.frozen=(p,P);t.unknown=True
                self.events.append(dict(event='trusted_coast_expired',id=t.id,time=now))
            if t.unknown:
                p,P=t.frozen;v=np.zeros(2);observed=False;state=3
            else:
                p,P=self.project(t,now);v=t.velocity.copy();observed=t.id in self.just_observed;state=1 if observed else 2
            result.append(dict(id=t.id,state=state,observed=observed,last_observed=t.last_real,position=p.copy(),velocity=v,covariance=P.copy(),radius=max(.15,.5*np.linalg.norm(t.size[:2])),size=t.size.copy()))
        self.just_observed=set()
        return result

    def clear_unknown(self, ids, now):
        for ident in ids:
            if ident in self.tracks and self.tracks[ident].unknown:
                del self.tracks[ident];self.retired_before[ident]=now;self.events.append(dict(event='free_space_cleared',id=ident,time=now))

    def healthy(self,now):
        return self.frame_stamp>=0 and 0<=now-self.frame_stamp<=self.config.health_timeout


def free_space_report(depth,K,camera_from_world,position,size,margin=.1):
    """Whole-envelope visibility and positive free-depth evidence, with rejection reasons."""
    p=np.asarray(position,float);size=np.asarray(size,float);T=np.asarray(camera_from_world,float)
    k=np.asarray(K,float);depth=np.asarray(depth)
    report=dict(clear=False,reason='invalid_geometry',valid_fraction=0.,free_fraction=0.)
    if p.shape!=(3,) or size.shape!=(3,) or T.shape!=(4,4) or k.shape!=(4,) or depth.ndim!=2 or not depth.size:return report
    if not np.isfinite(p).all() or not np.isfinite(size).all() or not np.isfinite(T).all() or not np.isfinite(k).all() or np.any(size<=0) or k[0]<=0 or k[1]<=0:return report
    h=size/2+np.array([margin,margin,margin])
    corners=np.array([p+h*[x,y,z] for x in [-1,1] for y in [-1,1] for z in [-1,1]])
    q=corners@T[:3,:3].T+T[:3,3]
    if not np.isfinite(q).all() or q[:,2].min()<=.1:return dict(report,reason='behind_camera')
    fx,fy,cx,cy=k;uv=np.column_stack([fx*q[:,0]/q[:,2]+cx,fy*q[:,1]/q[:,2]+cy]);lo=np.floor(uv.min(0)).astype(int);hi=np.ceil(uv.max(0)).astype(int)
    if lo[0]<0 or lo[1]<0 or hi[0]>=depth.shape[1] or hi[1]>=depth.shape[0]:return dict(report,reason='outside_view')
    if np.any(hi-lo<3):return dict(report,reason='insufficient_projection')
    patch=depth[lo[1]:hi[1]+1:2,lo[0]:hi[0]+1:2];valid=np.isfinite(patch)&(patch>.3)&(patch<8.)
    report['valid_fraction']=float(valid.mean())
    if report['valid_fraction']<.8:return dict(report,reason='invalid_depth')
    report['free_fraction']=float((patch[valid]>q[:,2].max()+margin).mean())
    if report['free_fraction']<.95:return dict(report,reason='occupied_or_occluded')
    return dict(report,clear=True,reason='free_space')


def free_space_evidence(depth,K,camera_from_world,position,size,margin=.1):
    return free_space_report(depth,K,camera_from_world,position,size,margin)['clear']


def observation_from_data(ident, stamp, text, points, offset=(0,0,0), scale=(.3,.3,.3)):
    import re
    number=r'([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)'
    velocity=re.search(r'Vx\s+'+number+r'\s+Vy\s+'+number,text or '')
    if velocity is None:return None
    flags={k:int(v) for k,v in re.findall(r'(coast|sem|dyn|fg)\s+(-?\d+)',text or '')}
    state=re.search(r'\bst\s+'+number,text or '');last=re.search(r'\bot\s+'+number,text or '')
    if state:stamp=float(state[1])
    P=np.asarray(points,float)
    if len(P):lo=P.min(0);hi=P.max(0);center=(lo+hi)/2+np.asarray(offset);size=np.maximum(.01,hi-lo)
    else:center=np.asarray(offset,float);size=np.maximum(.01,np.asarray(scale,float))
    covariance=None;cp=re.search(r'\bcov\s+([0-9eE.,+-]+)',text or '')
    if cp:
        values=[float(v) for v in cp[1].split(',')]
        if len(values)==16:covariance=np.array(values).reshape(4,4)
    return Observation(str(ident),stamp,center,np.array([float(velocity[1]),float(velocity[2])]),size,bool(flags.get('dyn',0)),bool(flags.get('coast',0)),flags.get('sem',-1),float(last[1]) if last else (-1. if flags.get('coast',0) else stamp),covariance)


def observation_identity(marker_id,text):
    import re
    match=re.search(r'\buid\s+([A-Za-z0-9_]+)',text or '')
    short='onboard_'+str(int(marker_id))
    return short+'@'+match[1] if match else short


def display_identity(identity):
    return identity.split('@',1)[0]
