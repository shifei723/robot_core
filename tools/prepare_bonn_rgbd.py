#!/usr/bin/env python3
"""Read Bonn/TUM RGB-D with official intrinsics and camera GT; no person GT.
Prepare registered/rectified frames, exact per-depth camera pose and first-frame
measured ground prior. World alignment is fixed once, never per-frame recentered.
"""
import argparse,json,zipfile
from pathlib import Path
import cv2,numpy as np
from scipy.spatial.transform import Rotation,Slerp
from scipy.spatial import cKDTree
K=np.array([[542.822841,0,315.593520],[0,542.576870,237.756098],[0,0,1]],float)
D=np.array([.039903,-.099343,-.000730,-.000144,0.])
RBC=np.array([[0.,0.,1.],[-1.,0.,0.],[0.,-1.,0.]])
def read_table(p):return [line.split() for line in p.read_text().splitlines() if line.strip() and not line.startswith('#')]
def cloud(depth,step=5,scale=5000.):
 v,u=np.mgrid[0:depth.shape[0]:step,0:depth.shape[1]:step];z=depth[::step,::step]/scale;valid=(z>.3)&(z<6.)
 return np.c_[((u-K[0,2])*z/K[0,0])[valid],((v-K[1,2])*z/K[1,1])[valid],z[valid]],u[valid],v[valid]
def floor(points,u,v):
 p=points[(v>330)&(u>25)&(u<615)];rng=np.random.default_rng(43);best=None
 for _ in range(500):
  a,b,c=p[rng.choice(len(p),3,replace=False)];n=np.cross(b-a,c-a);norm=np.linalg.norm(n)
  if norm<1e-8:continue
  n/=norm
  if n[1]>0:n=-n
  if -n[1]<.55:continue
  d=-n@a
  if not .65<d<2.5:continue
  mask=np.abs(p@n+d)<.025
  if best is None or mask.sum()>best[0]:best=(int(mask.sum()),n,d,mask)
 if best is None or best[0]<100:raise ValueError('cannot establish first-frame floor')
 q=p[best[3]];center=q.mean(axis=0);_,_,V=np.linalg.svd(q-center,full_matrices=False);n=V[-1]
 if n[1]>0:n=-n
 d=-n@center
 mask=np.abs(points@n+d)<.025
 return n,float(d),points[mask]
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path('/data/robot_core/data/perception_exp/data_set'));ap.add_argument('--hz',type=float,default=10.);a=ap.parse_args();maps=cv2.initUndistortRectifyMap(K,D,None,K,(640,480),cv2.CV_32FC1)
 S=np.array([[-1.,0,0],[0,0,1],[0,1,0]])
 Tm=np.array([[1.0157,.1828,-.2389,.0113],[.0009,-.8431,-.6413,-.0098],[-.3009,.6147,-.8085,.0111],[0,0,0,1.]])
 U,sigma,V=np.linalg.svd(Tm[:3,:3]);calibration_scale=float(sigma.mean());Rm=U@V;effective_scale=5000./calibration_scale
 for archive in sorted(a.root.glob('rgbd_bonn_person_tracking*.zip')):
  raw=a.root/'extracted'
  folder=raw/archive.stem
  if not folder.exists():
   raw.mkdir(exist_ok=True)
   with zipfile.ZipFile(archive) as z:
    for n in z.namelist():
     if not (raw/n).resolve().is_relative_to(raw.resolve()):raise ValueError('unsafe archive member')
    z.extractall(raw)
  rgb=read_table(folder/'rgb.txt');dep=read_table(folder/'depth.txt');missing_references=[name for rows in (rgb,dep) for _,name in rows if not (folder/name).is_file()];gt=np.array(read_table(folder/'groundtruth.txt'),float)
  rt=np.array([float(x[0]) for x in rgb]);dt=np.array([float(x[0]) for x in dep]);rot=Slerp(gt[:,0],Rotation.from_quat(gt[:,4:8]))
  begin=max(dt[0],rt[0],gt[0,0]);end=min(dt[-1],rt[-1],gt[-1,0]);frames=[];used=set()
  for time in np.arange(begin,end,1/a.hz):
   i=int(np.argmin(abs(dt-time)));j=int(np.argmin(abs(rt-dt[i])))
   if i in used or abs(rt[j]-dt[i])>.02 or not gt[0,0]<=dt[i]<=gt[-1,0]:continue
   if not (folder/dep[i][1]).is_file() or not (folder/rgb[j][1]).is_file():continue
   used.add(i);frames.append(dict(t=float(dt[i]),rgb_time=float(rt[j]),depth_path=dep[i][1],rgb_path=rgb[j][1]))
  out=a.root/'prepared'/archive.stem;out.mkdir(parents=True,exist_ok=True)
  first=cv2.remap(cv2.imread(str(folder/frames[0]['depth_path']),-1),*maps,cv2.INTER_NEAREST);points,u,v=cloud(first,scale=effective_scale);n,height,ground=floor(points,u,v)
  t0=frames[0]['t'];Rgt0=rot(t0).as_matrix();R0=S.T@Rgt0@S@Rm;p0=S.T@(np.array([np.interp(t0,gt[:,0],gt[:,k]) for k in (1,2,3)])+Rgt0@S@Tm[:3,3])
  up=R0@n;forward=R0[:,2]-up*(up@R0[:,2]);forward/=np.linalg.norm(forward);left=np.cross(up,forward);A=np.vstack([forward,left,up]);shift=np.array([0.,0.,height])-A@p0
  ground_world=(ground@R0.T+p0)@A.T+shift;np.save(out/'ground_world.npy',ground_world)
  pfirst=(points@R0.T+p0)@A.T+shift;tree=cKDTree(pfirst);registration=[]
  for k,f in enumerate(frames):
   t=f['t'];Rgt=rot(t).as_matrix();Rc=A@S.T@Rgt@S@Rm;pc=A@S.T@(np.array([np.interp(t,gt[:,0],gt[:,j]) for j in (1,2,3)])+Rgt@S@Tm[:3,3])+shift
   f.update(camera_position=pc.tolist(),camera_quaternion=Rotation.from_matrix(Rc).as_quat().tolist(),body_quaternion=Rotation.from_matrix(Rc@RBC.T).as_quat().tolist(),body_position=pc.tolist())
   if k in (1,10,20,40,80,120,160):
    clouds=[]
    for ff in (frames[k-1],f):
     tt=ff['t'];rr=rot(tt).as_matrix();r=A@S.T@rr@S@Rm;pp=A@S.T@(np.array([np.interp(tt,gt[:,0],gt[:,j]) for j in (1,2,3)])+rr@S@Tm[:3,3])+shift
     image=cv2.remap(cv2.imread(str(folder/ff['depth_path']),-1),*maps,cv2.INTER_NEAREST);pts,_,_=cloud(image,scale=effective_scale);clouds.append(pts@r.T+pp)
    dist,_=cKDTree(clouds[0]).query(clouds[1]);registration.append(dict(time=t-t0,median_nearest_m=float(np.median(dist)),fraction_below_5cm=float(np.mean(dist<.05))))

  report=dict(sequence=archive.stem,missing_referenced_files=missing_references,archive=str(archive),raw_folder=str(folder),frames=frames,duration_s=end-begin,sample_hz=a.hz,intrinsics=K.tolist(),distortion=D.tolist(),depth_scale=effective_scale,raw_png_scale=5000.,official_Tm=Tm.tolist(),official_TROS=S.tolist(),official_calibration_scale=calibration_scale,pose_conversion="T_optical = T_ROS^-1 * T_GT * T_ROS * T_m; uniform scale applied to depth",preprocess='RGB bilinear/depth nearest common undistortion',ground_source='first observed depth frame, robust lower-image plane inliers only; not RTAB map or target GT',ground_points=len(ground_world),first_camera_height=height,alignment_R=A.tolist(),alignment_translation=shift.tolist(),body_to_camera=np.block([[RBC,np.zeros((3,1))],[np.zeros((1,3)),np.ones((1,1))]]).tolist(),registration_check=registration,pose_source='groundtruth.txt with official T_ROS and T_m; no VINS or pedestrian GT')
  (out/'manifest.json').write_text(json.dumps(report,indent=2));print(archive.stem,len(frames),'duration',end-begin,'height',height,'ground',len(ground_world),'registration',registration,flush=True)
  rgbfirst=cv2.remap(cv2.imread(str(folder/frames[0]['rgb_path'])),*maps,cv2.INTER_LINEAR);cv2.imwrite(str(out/'first_rgb.png'),rgbfirst)
if __name__=='__main__':main()
