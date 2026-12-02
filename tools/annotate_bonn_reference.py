#!/usr/bin/env python3
"""Annotate operational visibility from cached YOLO + measured depth, not GT labels."""
import argparse,json
from pathlib import Path
import cv2,numpy as np

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path('/data/robot_core'));ap.add_argument('--output-root',type=Path);a=ap.parse_args()
 for seqdir in (a.output_root or a.root/'output/bonn_perception_validation').glob('rgbd_bonn_person*'):
  manifest=json.loads((a.root/'data/perception_exp/data_set/prepared'/seqdir.name/'manifest.json').read_text());K=np.array(manifest['intrinsics']);D=np.array(manifest['distortion']);maps=cv2.initUndistortRectifyMap(K,D,None,K,(640,480),cv2.CV_32FC1);raw=Path(manifest['raw_folder'])
  valid={}
  for method in ('baseline','ours'):
   path=seqdir/method/'records.json'
   if not path.exists():continue
   records=json.loads(path.read_text())
   for r in records:
    boxes=[b for b in r['yolo'] if b['class']=='person' and b['score']>=.45]
    r['reference_bbox']=max(boxes,key=lambda b:b['w']*b['h']) if boxes else None;r['reference_eligible']=False
    if not boxes:continue
    b=r['reference_bbox'];key=r['index']
    if key not in valid:
     im=cv2.remap(cv2.imread(str(raw/manifest['frames'][key]['depth_path']),-1),*maps,cv2.INTER_NEAREST)
     x1,x2=np.clip([int(b['cx']-.3*b['w']),int(b['cx']+.3*b['w'])],0,640);y1,y2=np.clip([int(b['cy']-.3*b['h']),int(b['cy']+.3*b['h'])],0,480);roi=im[y1:y2,x1:x2];z=roi[roi>0]/manifest['depth_scale'];valid[key]=(float(len(z)/max(1,roi.size)),float(np.median(z)) if len(z) else None)
    fraction,median=valid[key];r['reference_depth_valid_fraction']=fraction;r['reference_depth_median_m']=median;r['reference_eligible']=bool(fraction>=.2 and median is not None and .3<=median<=4.)
   path.write_text(json.dumps(records));print(seqdir.name,method,'frames',len(records),'eligible',sum(r['reference_eligible'] for r in records),flush=True)
if __name__=='__main__':main()
