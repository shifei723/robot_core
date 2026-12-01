#!/usr/bin/env python3
"""Read-only rosbag2 keyframe export; no ROS nodes, playback or robot commands.
RGB/depth are original recordings. YOLO boxes and point clouds are OFFLINE
reconstructions, not recorded detector outputs. Every asset carries provenance.
"""
import argparse,csv,hashlib,importlib.util,json,sqlite3,sys
from pathlib import Path
import numpy as np
import cv2
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image


def image_array(m):
    dtype=np.dtype('>u2' if m.is_bigendian else '<u2') if m.encoding in ['16UC1','mono16'] else np.dtype('uint8')
    a=np.frombuffer(m.data,dtype=dtype).reshape(m.height,m.step//dtype.itemsize)
    channels=3 if m.encoding in ['rgb8','bgr8'] else 1
    a=a[:,:m.width*channels].reshape(m.height,m.width,channels).copy()
    if channels==1:return a[:,:,0]
    return cv2.cvtColor(a,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else a


def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9


def nearest_image(con,topic,t):
    index=con.execute('SELECT id FROM topics WHERE name=?',(topic,)).fetchone()
    if index is None:raise ValueError('Missing '+topic)
    # Inspect source stamps as well as storage timestamps, avoiding offset bias.
    best=None
    for data, in con.execute('SELECT data FROM messages WHERE topic_id=? ORDER BY ABS(timestamp-?) LIMIT 18',(index[0],int(t*1e9))):
        m=deserialize_message(data,Image)
        if best is None or abs(stamp(m)-t)<abs(stamp(best)-t):best=m
    return best


def rotation(q):
    x,y,z,w=np.asarray(q)/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
        [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
        [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def pose_at(p,t):
    a=np.genfromtxt(p,delimiter=',',names=True);times=a['t_msg'];r={k:float(np.interp(t,times,a[k])) for k in ['x','y','z','qx','qy','qz','qw']}
    return r


def cluster_points(points,target):
    if len(points)<20:return np.arange(len(points))
    # Deterministic connected components after voxelization, solely for illustration.
    _,ix=np.unique(np.floor(points/.025).astype(int),axis=0,return_index=True)
    p=points[np.sort(ix)]
    pairs=cKDTree(p).query_pairs(.12,output_type='ndarray')
    if len(pairs):
        edges=coo_matrix((np.ones(2*len(pairs)),(np.r_[pairs[:,0],pairs[:,1]],np.r_[pairs[:,1],pairs[:,0]])),shape=(len(p),len(p)))
        _,labels=connected_components(edges,directed=False)
    else:labels=np.arange(len(p))
    candidates=[i for i in np.unique(labels) if (labels==i).sum()>=20]
    if not candidates:return np.arange(len(points))
    chosen=min(candidates,key=lambda i:np.linalg.norm(np.median(p[labels==i,:2],axis=0)-target))
    distance,_=cKDTree(p[labels==chosen]).query(points)
    return np.flatnonzero(distance<.07)


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root',type=Path,default=Path('/data/robot_core'))
    ap.add_argument('--out-dir',type=Path)
    ap.add_argument('--no-inference',action='store_true',help='Export raw images only; no invented detection boxes')
    args=ap.parse_args();root=args.root;exps=root/'data/perception_exp';out=args.out_dir or exps/'keyframes_v5';out.mkdir(parents=True,exist_ok=True)
    cal=json.loads((root/'perception/visual_dynamic_perception/runtime/336l/calibration.json').read_text())
    detector=None;backend='none'
    if not args.no_inference:
        path=root/'perception/visual_dynamic_perception/scripts/yolo_semantics.py'
        spec=importlib.util.spec_from_file_location('offline_yolo',path);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
        if Path(mod.DEFAULT_HBM_MODEL).exists():
            detector=mod.BPUYOLO11(mod.DEFAULT_HBM_MODEL);backend='YOLO11n-BPU offline re-inference'
        else:detector=mod.YOLOSemantics(root/'perception/visual_dynamic_perception/models/yolox_tiny.onnx');backend='YOLOX-tiny CPU offline re-inference'
    manifest={'provenance':'Original RGB/depth; offline inference and depth reconstruction, not original detector clusters', 'calibration':cal,'keyframes':[]}
    # Source-relative times, within confirmed estimated reversal windows.
    for scene,relative in [('S1',[1.8,3.4]),('S2',[2.15,4.20])]:
        experiment=sorted(exps.glob(scene+'_*/raw_bag'))[0];con=sqlite3.connect(next(experiment.glob('*.db3')).resolve().as_uri()+'?mode=ro',uri=True)
        ours=sorted((exps/('ablation_'+scene)).glob('*Ours*/frames.csv'))[-1]
        with ours.open() as f:rows=[{k:float(v) for k,v in r.items()} for r in csv.DictReader(f)]
        origin=min(r['t_msg'] for r in rows)
        tf=json.loads((experiment.parent/'analysis_inputs/static_transforms.json').read_text())
        ext=next(t for t in tf if t['parent']=='base_link' and t['child']=='camera_link')
        Tbc=np.eye(4);Tbc[:3,:3]=rotation(ext['quaternion']);Tbc[:3,3]=ext['translation']
        Td=np.array(cal['transforms']['depth']);Tc=np.array(cal['transforms']['color'])
        for index,rel in enumerate(relative,1):
            target_time=origin+rel;dm=nearest_image(con,'/camera/depth/image_raw',target_time);rm=nearest_image(con,'/camera/color/image_raw',stamp(dm))
            if abs(stamp(dm)-target_time)>.18 or abs(stamp(rm)-stamp(dm))>.10:raise ValueError('No synchronized keyframe near requested time')
            prefix=scene+'_t'+str(index);rgb=image_array(rm);depth=image_array(dm)
            cv2.imwrite(str(out/(prefix+'_rgb.png')),rgb);cv2.imwrite(str(out/(prefix+'_depth.png')),depth)
            poses=pose_at(experiment.parent/'analysis_inputs/base_poses.csv',stamp(dm));R=rotation([poses[k] for k in ['qx','qy','qz','qw']]);Tob=np.eye(4);Tob[:3,:3]=R;Tob[:3,3]=[poses[k] for k in ['x','y','z']]
            nearest=min(rows,key=lambda r:abs(r['t_msg']-stamp(dm))+ (0 if r['track_id']==6 else 100))
            target_xy=np.array([nearest['obs_x'],nearest['obs_y']])
            vv,uu=np.mgrid[0:depth.shape[0]:2,0:depth.shape[1]:2];zz=depth[::2,::2].astype(float)/1000
            fx,fy,cx,cy=cal['depth_intrinsics'];pd=np.c_[(uu.ravel()-cx)*zz.ravel()/fx,(vv.ravel()-cy)*zz.ravel()/fy,zz.ravel()]
            good=(pd[:,2]>.3)&(pd[:,2]<4)&np.isfinite(pd).all(axis=1);pd=pd[good]
            ph=np.c_[pd,np.ones(len(pd))];pw=(Tob@Tbc@Td@ph.T).T[:,:3];pc=(np.linalg.inv(Tc)@Td@ph.T).T[:,:3]
            fx,fy,cx,cy=cal['color_intrinsics'];K=np.array([[fx,0,cx],[0,fy,cy],[0,0,1.]])
            uv,_=cv2.projectPoints(pc,np.zeros(3),np.zeros(3),K,np.array(cal['color_distortion']));uv=uv.reshape(-1,2)
            detections=detector.infer(rgb) if detector else [];persons=[d for d in detections if int(d[4])==0]
            choice=None
            if persons:
                candidates=[]
                for d in persons:
                    x1,y1,x2,y2=d[:4];inside=(uv[:,0]>=x1)&(uv[:,0]<=x2)&(uv[:,1]>=y1)&(uv[:,1]<=y2)&(pc[:,2]>.1)
                    distance=np.linalg.norm(np.median(pw[inside,:2],axis=0)-target_xy) if inside.any() else 100
                    candidates.append(distance)
                choice=persons[int(np.argmin(candidates))]
            selected=np.zeros(len(pw),bool);core=np.zeros(len(pw),bool);gate=np.nan;low=high=np.nan;center=np.full(3,np.nan)
            if choice is not None:
                x1,y1,x2,y2=choice[:4];dx=.05*(x2-x1);dy=.05*(y2-y1)
                outer=(uv[:,0]>=x1)&(uv[:,0]<=x2)&(uv[:,1]>=y1)&(uv[:,1]<=y2)&(pc[:,2]>.1)
                inner=(uv[:,0]>=x1+dx)&(uv[:,0]<=x2-dx)&(uv[:,1]>=y1+dy)&(uv[:,1]<=y2-dy)&(pc[:,2]>.1)
                if inner.sum()>=20:
                    gate=float(np.quantile(pc[inner,2],.25));front=outer & (abs(pc[:,2]-gate)<=.5)
                    ids=np.flatnonzero(front)
                    if len(ids):selected[ids[cluster_points(pw[ids],target_xy)]]=True
                    if selected.sum()>=6:
                        zs=np.sort(pw[selected,2]);low=float(zs[int(.35*(len(zs)-1))]);high=float(zs[int(.85*(len(zs)-1))])
                        core=selected&(pw[:,2]>=low)&(pw[:,2]<=high);center=np.median(pw[core],axis=0)
            # No points or events are fabricated when a detection is unavailable.
            np.savez_compressed(out/(prefix+'_cloud.npz'),points_world=pw,selected=selected,core=core,
                                uv=uv,points_depth=pd,center_world=center,height_bounds=[low,high])
            entry=dict(scene=scene,label='t'+str(index),requested_t=rel,t_msg=stamp(dm),t_rel=stamp(dm)-origin,
                rgb_stamp=stamp(rm),depth_stamp=stamp(dm),rgb_depth_skew_s=abs(stamp(rm)-stamp(dm)),
                rgb_image_path=prefix+'_rgb.png',depth_image_path=prefix+'_depth.png',cloud_path=prefix+'_cloud.npz',
                detector_backend=backend,bbox_xyxy=list(map(float,choice[:4])) if choice else None,
                detection_score=float(choice[5]) if choice else None,foreground_depth_m=gate,
                target_id=int(nearest['track_id']),target_dynamic=bool(nearest['is_dynamic']),
                base_pose=poses,base_camera_extrinsic=ext,selected_points=int(selected.sum()),core_points=int(core.sum()),
                height_quantiles=[.35,.85],height_bounds=[low,high],reconstruction_eps_m=.12,
                rgb_sha256=hashlib.sha256((out/(prefix+'_rgb.png')).read_bytes()).hexdigest(),
                depth_sha256=hashlib.sha256((out/(prefix+'_depth.png')).read_bytes()).hexdigest())
            manifest['keyframes'].append(entry);print(prefix,'box',entry['bbox_xyxy'],'points',entry['selected_points'],'core',entry['core_points'],flush=True)
        con.close()
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
    print('Output',out,flush=True)

if __name__=='__main__':main()
