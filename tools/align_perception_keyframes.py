#!/usr/bin/env python3
"""Align extracted RGB/depth to the actual published detector cloud stamp.
Read-only access to source bags. Derived assets are backed up before refresh.
"""
import argparse,csv,hashlib,importlib.util,json,shutil,sqlite3
from pathlib import Path
import numpy as np
import cv2
from export_perception_keyframes import nearest_image,image_array,stamp,pose_at


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--root',type=Path,default=Path('/data/robot_core'));args=ap.parse_args();root=args.root
    assets=root/'data/perception_exp/keyframes_v5';manifest=json.loads((assets/'manifest.json').read_text());archive=assets/'before_stamp_alignment';archive.mkdir(exist_ok=True)
    shutil.copy2(assets/'manifest.json',archive/'manifest.json')
    spec=importlib.util.spec_from_file_location('yolo_offline',root/'perception/visual_dynamic_perception/scripts/yolo_semantics.py');mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    detector=mod.BPUYOLO11(mod.DEFAULT_HBM_MODEL) if Path(mod.DEFAULT_HBM_MODEL).exists() else mod.YOLOSemantics(root/'perception/visual_dynamic_perception/models/yolox_tiny.onnx')
    for e in manifest['keyframes']:
        publication=e.get('replay_outputs',{}).get('dynamic')
        if publication is None:continue
        requested=e['t_msg'];t=publication['stamp'];scene=e['scene']
        pose_file=sorted((root/'data/perception_exp').glob(scene+'_*/analysis_inputs/base_poses.csv'))[0]
        e['base_pose']=pose_at(pose_file,t)
        bag=sorted((root/'data/perception_exp').glob(scene+'_*/raw_bag/*.db3'))[0]
        con=sqlite3.connect(bag.resolve().as_uri()+'?mode=ro',uri=True)
        dm=nearest_image(con,'/camera/depth/image_raw',t);rm=nearest_image(con,'/camera/color/image_raw',stamp(dm));con.close()
        if abs(stamp(dm)-t)>.05:raise RuntimeError('Cannot align depth to published point-cloud timestamp')
        rgb=image_array(rm);depth=image_array(dm)
        for key,image in [('rgb_image_path',rgb),('depth_image_path',depth)]:
            p=assets/e[key];shutil.copy2(p,archive/p.name);cv2.imwrite(str(p),image)
        candidates=[d for d in detector.infer(rgb) if int(d[4])==0]
        if candidates:
            old=np.array(e['bbox_xyxy']);choice=min(candidates,key=lambda d:np.linalg.norm(np.array(d[:4])-old));e['bbox_xyxy']=list(map(float,choice[:4]));e['detection_score']=float(choice[5])
        else:e['bbox_xyxy']=None;e['detection_score']=None
        csvpath=sorted((root/'data/perception_exp'/('ablation_'+scene)).glob('*Ours*/frames.csv'))[-1]
        with csvpath.open() as f:rows=list(csv.DictReader(f))
        origin=min(float(r['t_msg']) for r in rows);candidates=[r for r in rows if int(float(r['track_id']))==e['target_id']]
        if candidates:
            r=min(candidates,key=lambda r:abs(float(r['t_msg'])-t));e['target_obs_xy']=[float(r['obs_x']),float(r['obs_y'])]
        e['requested_t_msg_before_alignment']=requested;e['t_msg']=t;e['t_rel']=t-origin;e['rgb_stamp']=stamp(rm);e['depth_stamp']=stamp(dm)
        e['rgb_depth_skew_s']=abs(stamp(rm)-stamp(dm));e['rgb_cloud_skew_s']=abs(stamp(rm)-t);e['depth_cloud_skew_s']=abs(stamp(dm)-t)
        e['original_reconstruction_cloud_path']=e.pop('cloud_path',None)
        e['foreground_depth_m']=None # This unlogged online gate must not be inferred from a different frame.
        e['rgb_sha256']=hashlib.sha256((assets/e['rgb_image_path']).read_bytes()).hexdigest();e['depth_sha256']=hashlib.sha256((assets/e['depth_image_path']).read_bytes()).hexdigest()
        print(scene,e['label'],'t_rel',e['t_rel'],'RGB skew',e['rgb_cloud_skew_s'],'depth skew',e['depth_cloud_skew_s'],flush=True)
    (assets/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))

if __name__=='__main__':main()
