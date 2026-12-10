"""Rigid sensor/robot geometry shared by live 336L mapping and navigation.

T_base_camera is the measured mounting pose of camera_link in robot base_link.
The driver's calibration report stores T_camera_imu and T_camera_optical.
VINS reports T_world_imu, so T_world_base = T_world_imu inv(T_base_imu).
base_state returns world velocity; the ROS adapter rotates it into base_link.
"""
import json,hashlib
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def rigid(matrix):
    t=np.asarray(matrix,dtype=float).reshape(4,4)
    if not np.isfinite(t).all() or not np.allclose(t[3],[0,0,0,1],atol=1e-7):
        raise ValueError('Invalid rigid transform')
    if not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-5) or abs(np.linalg.det(t[:3,:3])-1)>1e-5:
        raise ValueError('Invalid transform rotation')
    return t


def mounting(xyz=(.096,0,.290),quaternion=(0,0,0,1)):
    xyz=np.asarray(xyz,float);q=np.asarray(quaternion,float)
    if xyz.shape!=(3,) or q.shape!=(4,) or not np.isfinite(xyz).all() or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1)>.01:
        raise ValueError('Mount must contain finite xyz and a unit xyzw quaternion')
    t=np.eye(4);t[:3,:3]=Rotation.from_quat(q).as_matrix();t[:3,3]=xyz
    return t


class Geometry:
    def __init__(self,report,base_camera):
        self.report=report
        self.base_camera=rigid(base_camera)
        if not report.get('body_T_imu'):raise ValueError('336L IMU calibration is missing')
        self.base_imu=rigid(self.base_camera@rigid(report['body_T_imu']))
        self.imu_base=np.linalg.inv(self.base_imu)
        self.base_depth=rigid(self.base_camera@rigid(report['transforms']['depth']))
        self.base_color=rigid(self.base_camera@rigid(report['transforms']['color']))

    @classmethod
    def load(cls,path,xyz=(.096,0,.290),quaternion=(0,0,0,1)):
        return cls(json.loads(Path(path).read_text()),mounting(xyz,quaternion))

    @property
    def identity(self):
        return {'version':2,'serial':self.report.get('camera_serial'),'mount':self.base_camera.tolist(),
                'imu':self.base_imu.tolist(),'depth':self.base_depth.tolist(),'color':self.base_color.tolist()}

    @property
    def signature(self):
        return hashlib.sha256(json.dumps(self.identity,sort_keys=True).encode()).hexdigest()

    def base_state(self,position,quaternion,world_velocity,imu_omega):
        twi=np.eye(4);twi[:3,:3]=Rotation.from_quat(quaternion).as_matrix();twi[:3,3]=position
        twb=twi@self.imu_base
        # Velocity of the displaced base origin, not the IMU origin.
        v=np.asarray(world_velocity,float)+twi[:3,:3]@np.cross(imu_omega,self.imu_base[:3,3])
        w=self.base_imu[:3,:3]@np.asarray(imu_omega,float)
        return twb,v,w

    def velocity_jacobian(self,imu_quaternion):
        ri=Rotation.from_quat(imu_quaternion).as_matrix();p=self.imu_base[:3,3]
        skew=np.array([[0,-p[2],p[1]],[p[2],0,-p[0]],[-p[1],p[0],0]])
        j=np.zeros((6,6));j[:3,:3]=np.eye(3);j[:3,3:]=-ri@skew;j[3:,3:]=self.base_imu[:3,:3]
        return j

    def base_velocity_jacobian(self,imu_quaternion):
        j=self.velocity_jacobian(imu_quaternion)
        r_world_base=Rotation.from_quat(imu_quaternion).as_matrix()@self.imu_base[:3,:3]
        j[:3,:]=r_world_base.T@j[:3,:]
        return j

    def pose_jacobian(self,imu_quaternion):
        ri=Rotation.from_quat(imu_quaternion).as_matrix();arm=ri@self.imu_base[:3,3]
        skew=np.array([[0,-arm[2],arm[1]],[arm[2],0,-arm[0]],[-arm[1],arm[0],0]])
        j=np.eye(6);j[:3,3:]=-skew
        return j
