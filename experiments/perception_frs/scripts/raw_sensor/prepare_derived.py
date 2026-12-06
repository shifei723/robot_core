import sqlite3,struct,json,math,hashlib
from pathlib import Path
import numpy as np
import rosbag2_py
from rclpy.serialization import serialize_message,deserialize_message
from nav_msgs.msg import Odometry
from common import ROOT,OUT,SCENES
def quat_mul(a,b):
 x,y,z,w=a;X,Y,Z,W=b;return [w*X+x*W+y*Z-z*Y,w*Y-x*Z+y*W+z*X,w*Z+x*Y-y*X+z*W,w*W-x*X-y*Y-z*Z]
for name,folder in SCENES.items():
 scene=OUT/name;first=scene/'firstpass';raw_files=sorted((Path(folder)/'raw_bag').glob('*.db3'));assert len(raw_files)==1,'Expected one SQLite3 storage file; split/MCAP bags require an adapter';raw=sqlite3.connect(raw_files[0].resolve().as_uri()+'?mode=ro',uri=True)
 outputs=sqlite3.connect((first/'outputs.sqlite').resolve().as_uri()+'?mode=ro',uri=True);p=json.load(open(first/'poses.json'));assert len(p['/imu_propagate'])>20 and p['/odometry'],'VINS did not initialize'
 offset=.2822-p['/odometry'][0]['position'][2]
 topics={r[0]:dict(name=r[1],type=r[2],serialization_format=r[3],offered_qos_profiles=r[4]) for r in raw.execute('select id,name,type,serialization_format,offered_qos_profiles from topics')}
 selected={'/camera/color/image_raw','/camera/color/camera_info','/camera/depth/image_raw','/camera/depth/camera_info','/camera/left_ir/image_raw','/camera/left_ir/camera_info','/tf_static'}
 rawindex=[];audit={};original_origin=raw.execute('select min(timestamp) from messages').fetchone()[0]
 for tid,meta in topics.items():
  if meta['name'] not in selected:continue
  stamps=[];ages=[]
  for rid,receipt,header in raw.execute('select id,timestamp,substr(data,1,12) from messages where topic_id=? order by timestamp',(tid,)):
   if meta['name']=='/tf_static':stamp=original_origin
   else:
    sec,nano=struct.unpack_from('<iI',header,4);stamp=sec*1000000000+nano;stamps.append(stamp);ages.append((receipt-stamp)/1e6)
   rawindex.append((stamp,0 if meta['name']=='/tf_static' else 2,'raw',rid,tid))
  if stamps:audit[meta['name']]=dict(count=len(stamps),source_hz=(len(stamps)-1)/((stamps[-1]-stamps[0])/1e9),max_source_gap_ms=max(np.diff(stamps))/1e6,median_store_age_ms=float(np.median(ages)))
 extras=[];poses={'/odometry_base':[],'/odometry_imu_base':[]}
 for topic,stamp,received,cdr in outputs.execute('select topic,source_ns,received_ros_ns,cdr from outputs'):
  if topic=='/detection/semantic_boxes':extras.append((stamp,1,'extra',len(extras),topic,cdr));continue
  if topic not in ['/odometry','/imu_propagate']:continue
  m=deserialize_message(cdr,Odometry);p0=m.pose.pose.position;q=m.pose.pose.orientation;qm=quat_mul([q.x,q.y,q.z,q.w],[.5,-.5,.5,.5]);m.header.frame_id='world';m.child_frame_id='base_link';p0.z+=offset;q.x,q.y,q.z,q.w=qm
  if not np.isfinite([p0.x,p0.y,p0.z,*qm]).all():raise ValueError('nonfinite VINS pose')
  target='/odometry_base' if topic=='/odometry' else '/odometry_imu_base';poses[target].append(dict(time=stamp*1e-9,position=[p0.x,p0.y,p0.z],quaternion=qm));extras.append((stamp,1,'extra',len(extras),target,serialize_message(m)))
 writer=rosbag2_py.SequentialWriter();bag=scene/'derived_bag';assert not bag.exists(),'keep prior derived bag instead of overwriting';writer.open(rosbag2_py.StorageOptions(uri=str(bag),storage_id='sqlite3'),rosbag2_py.ConverterOptions('',''))
 for meta in topics.values():
  if meta['name'] in selected:writer.create_topic(rosbag2_py.TopicMetadata(**meta))
 for name2,type2 in [('/odometry_base','nav_msgs/msg/Odometry'),('/odometry_imu_base','nav_msgs/msg/Odometry'),('/detection/semantic_boxes','vision_msgs/msg/Detection2DArray')]:writer.create_topic(rosbag2_py.TopicMetadata(name=name2,type=type2,serialization_format='cdr'))
 # Offline quality evaluation: derived estimates are scheduled by their SOURCE
 # stamp, not by the first-pass compute completion time. This is not a latency test.
 order=[(r[0],r[1],0,k) for k,r in enumerate(rawindex)]+[(r[0],r[1],1,k) for k,r in enumerate(extras)];order.sort()
 for stamp,priority,kind,index in order:
  if kind==0:
   r=rawindex[index];blob=raw.execute('select data from messages where id=?',(r[3],)).fetchone()[0];topic=topics[r[4]]['name']
  else:r=extras[index];topic=r[4];blob=r[5]
  writer.write(topic,blob,int(stamp))
 del writer
 for rr in poses.values():rr.sort(key=lambda r:r['time'])
 (scene/'poses_base.json').write_text(json.dumps(poses));(scene/'input_audit.json').write_text(json.dumps(dict(recording=Path(folder).name,topics=audit,body_z_offset=offset,body_z_anchor_note='same 0.2822m platform coordinate convention; not measured camera height',derived_schedule='source timestamps; first-pass compute delay excluded',pose_interpolation=False),indent=2));raw.close();outputs.close();print(name,'derived ready',len(order),'poses',len(poses['/odometry_imu_base']),flush=True)
