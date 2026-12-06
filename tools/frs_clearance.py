"""Bounded discrete pose selection for depth-space clearance. No interpolation."""
from dataclasses import dataclass
from bisect import bisect_left
import math
import numpy as np


def pose_matrix(position, quaternion):
    p=np.asarray(position,float);q=np.asarray(quaternion,float)
    if p.shape!=(3,) or q.shape!=(4,) or not np.isfinite(p).all() or not np.isfinite(q).all():
        raise ValueError('Non-finite pose')
    norm=np.linalg.norm(q)
    if abs(norm-1.)>.05:raise ValueError('Invalid orientation')
    x,y,z,w=q/norm
    T=np.eye(4);T[:3,3]=p
    T[:3,:3]=[[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]
    return T


@dataclass
class PoseSample:
    stamp: float
    position: tuple
    quaternion: tuple


class NearestPoseCache:
    def __init__(self, frame='world', child='base_link', max_delta=.01):
        self.frame=frame;self.child=child;self.max_delta=max_delta;self.samples=[]

    def clear(self):self.samples.clear()

    def add(self, stamp, position, quaternion, frame, child, now):
        if frame!=self.frame or child!=self.child or not math.isfinite(stamp) or stamp<0 or stamp>now+.05:return False
        try:pose_matrix(position,quaternion)
        except ValueError:return False
        if self.samples and stamp<self.samples[-1].stamp-2.:return False
        sample=PoseSample(stamp,tuple(position),tuple(quaternion))
        i=bisect_left([p.stamp for p in self.samples],stamp)
        if i<len(self.samples) and abs(self.samples[i].stamp-stamp)<1e-7:self.samples[i]=sample
        else:self.samples.insert(i,sample)
        while len(self.samples)>512 or self.samples[-1].stamp-self.samples[0].stamp>2.:self.samples.pop(0)
        return True

    def nearest(self, stamp):
        if not math.isfinite(stamp) or not self.samples:return None
        i=bisect_left([p.stamp for p in self.samples],stamp)
        choices=self.samples[max(0,i-1):min(len(self.samples),i+1)]
        p=min(choices,key=lambda p:(abs(p.stamp-stamp),p.stamp))
        if abs(p.stamp-stamp)>self.max_delta+1e-7:return None
        return pose_matrix(p.position,p.quaternion),p.stamp-stamp


def camera_from_world(world_from_base, base_from_camera):
    """Both transforms map child coordinates into their parent's coordinates."""
    T=world_from_base @ base_from_camera
    inverse=np.eye(4);inverse[:3,:3]=T[:3,:3].T
    inverse[:3,3]=-T[:3,:3].T@T[:3,3]
    return inverse
