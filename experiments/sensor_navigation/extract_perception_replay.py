#!/usr/bin/env python3
"""Extract synchronized *recorded* RGB-D/IR frames and CameraInfo; no rerendering."""
import argparse,json
from pathlib import Path
import cv2,numpy as np,yaml,rosbag2_py
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Image,CameraInfo
ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);ap.add_argument('--step',type=float,default=.3);ap.add_argument('--start',type=float,default=8.);ap.add_argument('--end',type=float);a=ap.parse_args()
summary=json.loads((a.run/'summary.json').read_text());rows=json.loads((a.run/'observations.json').read_text());end=max(r['t']-1 for r in rows)
if a.end is not None:end=min(end,a.end)
targets=np.arange(a.start,end,a.step);bag=a.run/'sensors_bag';meta=yaml.safe_load((bag/'metadata.yaml').read_text())['rosbag2_bagfile_information']
reader=rosbag2_py.SequentialReader();reader.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id=meta['storage_identifier']),rosbag2_py.ConverterOptions('',''))
topics={f'/camera/{name}/image_raw':name for name in ['left_ir','right_ir','depth','color']};info_topics=['/camera/depth/camera_info','/camera/color/camera_info'];info_used=None;reader.set_filter(rosbag2_py.StorageFilter(topics=list(topics)+info_topics));best={};K=None
while reader.has_next():
 topic,raw,_=reader.read_next()
 if topic in info_topics:
  if K is None or topic==info_topics[0]:
   msg=deserialize_message(raw,CameraInfo);K=np.asarray(msg.k).reshape(3,3);info_used=topic
  continue
 msg=deserialize_message(raw,Image);t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9-1
 index=int(np.argmin(abs(targets-t)));error=abs(targets[index]-t);key=(topics[topic],index)
 if error>best.get(key,(1e9,None,None))[0]:continue
 bytes_rows=np.frombuffer(msg.data,'u1').reshape(msg.height,msg.step)
 if msg.encoding=='rgb8':array=bytes_rows[:,:msg.width*3].copy().reshape(msg.height,msg.width,3)
 elif msg.encoding=='16UC1':array=bytes_rows[:,:msg.width*2].copy().view('>u2' if msg.is_bigendian else '<u2').reshape(msg.height,msg.width)
 else:array=bytes_rows[:,:msg.width].copy()
 best[key]=(error,array,t)
valid=[i for i in range(len(targets)) if all((name,i)in best and best[name,i][0]<.05 for name in topics.values())]
if K is None or not valid:raise RuntimeError('No valid synchronized recorded RGB-D frames / CameraInfo')
if info_used!='/camera/depth/camera_info':
 # The historical bag omitted depth CameraInfo. Allow color fallback only
 # after matching the recorded simulated camera model and both image sizes.
 fs=cv2.FileStorage(str(a.run/'config/cam0.yaml'),cv2.FILE_STORAGE_READ);proj=fs.getNode('projection_parameters')
 expected=np.array([[proj.getNode('fx').real(),0.,proj.getNode('cx').real()],[0.,proj.getNode('fy').real(),proj.getNode('cy').real()],[0.,0.,1.]])
 w=int(fs.getNode('image_width').real());h=int(fs.getNode('image_height').real());fs.release()
 if not np.allclose(K,expected) or any(best[name,i][1].shape[:2]!=(h,w) for i in valid for name in ['depth','color']):raise RuntimeError('Color CameraInfo cannot be used for unaligned depth; provide its recorded CameraInfo')
arrays={name:np.stack([best[name,i][1] for i in valid]) for name in topics.values()};arrays['times']=np.array([best['depth',i][2] for i in valid]);arrays['K']=K
out=a.run/'report';out.mkdir(exist_ok=True);np.savez_compressed(out/'perception_replay_frames.npz',**arrays)
(out/'perception_replay_frames.json').write_text(json.dumps({'source_bag':str(bag),'camera_info_topic':info_used,'calibration_note':'This simulator renders color and depth aligned with identical intrinsics; color CameraInfo is a valid fallback only under that recorded configuration','frames':len(valid),'display_window_s':[float(targets[valid[0]]),float(targets[valid[-1]])],'maximum_channel_timestamp_difference_s':max(abs(best[name,i][2]-best['depth',i][2]) for i in valid for name in topics.values()),'method':'original rosbag Image / CameraInfo deserialization; point clouds are offline depth backprojections, not recorded detector outputs'},indent=2))
print('Extracted',len(valid),'frames; K=',K.tolist())
