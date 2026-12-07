"""Deterministic visual materials shared by the sensor renderer and MuJoCo replay.
Only appearance is generated here; no object pose, sensor measurement or planner input.
"""
import cv2
import numpy as np

def make_texture(kind,height,width,seed=1):
    rng=np.random.default_rng(seed);h,w=int(height),int(width)
    y,x=np.mgrid[0:h,0:w].astype(float)
    if kind=='wood':
        # Oak-like longitudinal fibres and gently warped growth rings.
        coarse=cv2.resize(rng.normal(0,1,(max(4,h//40),max(4,w//180))).astype('float32'),(w,h),interpolation=cv2.INTER_CUBIC)
        warp=4*np.sin(x/130.)+2*np.sin(x/43.)+coarse*2
        grain=8*np.sin(y*.42+warp)+3*np.sin(y*1.65+warp)+coarse*7+rng.normal(0,1.5,(h,w))
        image=np.array([166.,112.,65.])+grain[:,:,None]*np.array([1.,.82,.55])
        for cy,cx in [(h*.35,w*.32),(h*.73,w*.79)]:
            ring=np.sqrt(((x-cx)/3.5)**2+(y-cy)**2)
            weight=np.exp(-(((x-cx)/(w*.16))**2+((y-cy)/(h*.13))**2)*2)
            image-=((np.sin(ring*.9)*5+9)*weight)[:,:,None]*np.array([1.,.8,.6])
    elif kind=='floor':
        # Warm grey ceramic tiles: grout and fine mineral speckle provide normal indoor texture.
        tile=80;tx=(x//tile).astype(int);ty=(y//tile).astype(int)
        variations=rng.uniform(-8,8,(h//tile+2,w//tile+2));noise=rng.normal(0,2.8,(h,w))
        image=np.array([177.,170.,157.])+(variations[ty,tx]+noise)[:,:,None]
        grout=(x%tile<2)|(y%tile<2);image[grout]=[121,118,109]
        image[(x%tile==3)|(y%tile==3)]=[194,187,174]
    elif kind=='wall':
        fine=rng.normal(0,2.5,(h,w));coarse=cv2.resize(rng.normal(0,2,(max(4,h//45),max(4,w//45))).astype('float32'),(w,h),interpolation=cv2.INTER_CUBIC)
        image=np.array([232.,226.,214.])+(fine+coarse)[:,:,None]
        # Painted skirting board, normal framed prints. No random calibration numbers/coloured confetti.
        image[:max(8,h//24)]=np.array([173,166,153])+fine[:max(8,h//24),:,None]*.5
        image=np.clip(image,0,255).astype('uint8')
        for cx in range(90,w-50,240):
            top,bottom=int(h*.43),int(h*.77);left,right=max(0,cx-38),min(w-1,cx+38)
            cv2.rectangle(image,(left,top),(right,bottom),(89,78,64),-1)
            cv2.rectangle(image,(left+3,top+3),(right-3,bottom-3),(245,238,220),-1)
            # Botanical-style framed print, reproducible feature locations.
            for j in range(9):
                xx=int(rng.integers(left+8,right-7));yy=int(rng.integers(top+8,bottom-7))
                cv2.ellipse(image,(xx,yy),(int(rng.integers(3,9)),int(rng.integers(5,15))),int(rng.integers(0,180)),0,360,(75+j*6,111+j*5,78+j*4),-1)
        return image
    elif kind=='ceiling':
        image=np.array([242.,239.,229.])+rng.normal(0,1.5,(h,w,1))
    else:raise ValueError(kind)
    return np.clip(image,0,255).astype('uint8')
