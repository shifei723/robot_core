"""Simulator-only geometry. Never imported by localization, mapping or planning."""
from dataclasses import dataclass
import cv2
import numpy as np
from surface_textures import make_texture

from calibration import WIDTH,HEIGHT,FX,CX,CY,BASELINE,R_BC,LEFT,RIGHT

@dataclass
class Plane:
    origin: np.ndarray
    u: np.ndarray
    v: np.ndarray
    texture: np.ndarray

class Scene:
    def __init__(self,beam_clearance=.61,style="indoor"):
        self.style=style
        self.planes=[]
        self.add([-1.2,-1.4,0],[7.,0,0],[0,2.8,0],1)
        self.add([-1.2,-1.4,2.4],[7.,0,0],[0,2.8,0],2)
        self.add([-1.2,-1.4,0],[7.,0,0],[0,0,2.4],3)
        self.add([-1.2,1.4,0],[7.,0,0],[0,0,2.4],4)
        self.add([-1.2,-1.4,0],[0,2.8,0],[0,0,2.4],5)
        self.add([5.8,-1.4,0],[0,2.8,0],[0,0,2.4],6)
        self.boxes=[(np.array([2.5,-1.4,beam_clearance]),np.array([3.2,1.4,beam_clearance+.16]))]
        for lo,hi in self.boxes:self.box(lo,hi,10)
        u,v=np.meshgrid(np.arange(WIDTH),np.arange(HEIGHT))
        self.rays=np.c_[((u-CX)/FX).ravel(),((v-CY)/FX).ravel(),np.ones(WIDTH*HEIGHT)]
    def add(self,p,u,v,seed):
        rng=np.random.default_rng(seed)
        shape=(max(64,int(np.linalg.norm(v)*180)),max(64,int(np.linalg.norm(u)*180)))
        if self.style=='indoor':
            kind='wood' if seed>=10 else ('floor' if seed==1 else ('ceiling' if seed==2 else 'wall'))
            image=make_texture(kind,*shape,seed)
        else:
            gray=cv2.GaussianBlur(rng.integers(60,210,shape,dtype=np.uint8),(5,5),0)
            image=np.repeat(gray[:,:,None],3,axis=2)
            for i in range(max(100,shape[0]*shape[1]//1000)):
                x,y=rng.integers([2,2],[shape[1]-3,shape[0]-3]);c=tuple(int(z) for z in rng.integers(20,235,3))
                cv2.rectangle(image,(int(x),int(y)),(int(x)+int(rng.integers(2,12)),int(y)+int(rng.integers(2,12))),c,-1)
            for y in range(30,shape[0],100):
                for x in range(20,shape[1],130):
                    cv2.putText(image,f'{seed}:{x//130}-{y//100}',(x,y),cv2.FONT_HERSHEY_SIMPLEX,.35,(35,35,35),1,cv2.LINE_AA)
        self.planes.append(Plane(np.array(p,float),np.array(u,float),np.array(v,float),image))
    def box(self,lo,hi,seed):
        for axis in range(3):
            for side in (0,1):
                p=lo.copy();p[axis]=(hi if side else lo)[axis]
                axes=[i for i in range(3) if i!=axis];u=np.zeros(3);v=np.zeros(3)
                u[axes[0]]=hi[axes[0]]-lo[axes[0]];v[axes[1]]=hi[axes[1]]-lo[axes[1]]
                self.add(p,u,v,seed+axis*2+side)
    def render(self,position,yaw,right=False,rotation=None):
        c,s=np.cos(yaw),np.sin(yaw);r=np.array([[c,-s,0],[s,c,0],[0,0,1.]])
        if rotation is not None:r=np.asarray(rotation).reshape(3,3)
        center=position+r@(RIGHT if right else LEFT);rays=self.rays@(r@R_BC).T
        depth=np.full(WIDTH*HEIGHT,8.,np.float64);rgb=np.full((WIDTH*HEIGHT,3),220,np.uint8)
        for plane in self.planes:
            n=np.cross(plane.u,plane.v);den=rays@n
            t=np.divide(np.dot(plane.origin-center,n),den,out=np.full_like(den,np.inf),where=np.abs(den)>1e-9)
            base=center-plane.origin
            pu=(base@plane.u+t*(rays@plane.u))/np.dot(plane.u,plane.u)
            pv=(base@plane.v+t*(rays@plane.v))/np.dot(plane.v,plane.v)
            valid=(t>.08)&(t<depth)&(pu>=0)&(pu<1)&(pv>=0)&(pv<1)
            ids=np.flatnonzero(valid)
            if len(ids):
                ix=np.minimum((pu[ids]*plane.texture.shape[1]).astype(int),plane.texture.shape[1]-1)
                iy=np.minimum((pv[ids]*plane.texture.shape[0]).astype(int),plane.texture.shape[0]-1)
                rgb[ids]=plane.texture[iy,ix];depth[ids]=t[ids]
        depth=depth.reshape(HEIGHT,WIDTH);depth[depth>=6.]=0
        return rgb.reshape(HEIGHT,WIDTH,3),depth
    def collision(self,x,y,base_z):
        if x-.43 < -1.2 or x+.43 > 5.8 or abs(y)+.43>1.4:return True
        return any(x+.43>lo[0] and x-.43<hi[0] and y+.43>lo[1] and y-.43<hi[1] and base_z+.340>lo[2] for lo,hi in self.boxes)
