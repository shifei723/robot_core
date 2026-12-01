#!/usr/bin/env python3
"""Controlled synthetic RGB-D/semantic/odom A/B, no hardware or navigation.
Not a real-person accuracy benchmark. No YOLO inference is exercised.
"""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import yaml

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path('/data/robot_core'));a=ap.parse_args();root=a.root
 os.environ['ROS_DOMAIN_ID']='80'
 for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ[key]=str(root/'scripts/config/fastdds_navigation_udp.xml')
 import rclpy
 from sensor_msgs.msg import Image
 from nav_msgs.msg import Odometry
 from vision_msgs.msg import Detection2DArray,Detection2D,ObjectHypothesisWithPose
 from visualization_msgs.msg import MarkerArray
 rclpy.init();node=rclpy.create_node('person_motion_ab_test')
 dp=node.create_publisher(Image,'/person_motion_test/depth',5);op=node.create_publisher(Odometry,'/person_motion_test/odom',5);sp=node.create_publisher(Detection2DArray,'/detection/semantic_boxes',5)
 frames={}
 def callback(m):
  for box in m.markers:
   stamp=box.header.stamp.sec+box.header.stamp.nanosec*1e-9
   frames.setdefault(stamp,[]).append(dict(id=box.id,text=box.text))
 sub=node.create_subscription(MarkerArray,'/onboard_detector/tracked_bboxes',callback,10)
 out=root/'output/person_motion_validation';out.mkdir(exist_ok=True)
 base=yaml.safe_load((root/'perception/visual_dynamic_perception/runtime/336l/detector.yaml').read_text());p=base['/dynamic_detector']['ros__parameters']['onboard_detector']
 p.update(depth_image_topic='/person_motion_test/depth',aligned_depth_image_topic='/person_motion_test/depth',odom_topic='/person_motion_test/odom',image_cols=160,image_rows=120,depth_intrinsics=[80.,80.,80.,60.],color_intrinsics=[80.,80.,80.,60.],depth_filter_margin=1,depth_skip_pixel=1,exact_depth_odom_sync=False,ground_filter_enabled=False,geometry_motion_classifier=True,semantic_assist=True,require_semantic_support=True,require_uv_confirmation=False,dbscan_min_points_cluster=4,voxel_occupied_thresh=1)
 p['body_to_camera']=[0.,0.,1.,0.,-1.,0.,0.,0.,0.,-1.,0.,0.,0.,0.,0.,1.]
 p['body_to_camera_color']=list(p['body_to_camera'])
 # Match actual parameter name (read below if package uses it).
 config=out/'config.yaml';binary=root/'install/person_motion_check/onboard_detector/lib/onboard_detector/detector_node';process=None;log=None;results={}
 def stop():
  nonlocal process,log
  if process and process.poll() is None:
   os.killpg(process.pid,signal.SIGINT)
   try:process.wait(timeout=4)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
  if log:log.close()
  process=None
 def run(name,enabled):
  nonlocal process,log
  stop();frames.clear();p['core_motion_enabled']=enabled;config.write_text(yaml.safe_dump(base,sort_keys=False));log=(out/(name+('_new' if enabled else '_old')+'.log')).open('w')
  process=subprocess.Popen([str(binary),'--ros-args','--params-file',str(config)],env=os.environ.copy(),stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  end=time.monotonic()+2.
  while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.03)
  if process.poll() is not None:raise RuntimeError('detector failed')
  stamps=[]
  for k in range(25):
   t=k*.11
   # World lateral translation; symmetric arm extension opposes one outer bound.
   shift=(.25*t if name!='stationary_arm_swing' else 0.)
   half=(.23+.36*t if name!='rigid_translation' else .36)
   cx=80+int(round(shift*40));hw=int(round(half*40));depth=np.zeros((120,160),dtype='<u2')
   depth[25:94,max(1,cx-8):min(159,cx+9)]=2000
   depth[48:64,max(1,cx-hw):min(159,cx+hw+1)]=2000
   stamp=node.get_clock().now().to_msg();stamps.append(stamp.sec+stamp.nanosec*1e-9)
   im=Image();im.header.stamp=stamp;im.header.frame_id='test_depth';im.height=120;im.width=160;im.encoding='16UC1';im.step=320;im.data=depth.tobytes()
   od=Odometry();od.header.stamp=stamp;od.header.frame_id='world';od.child_frame_id='base_link';od.pose.pose.orientation.w=1.
   sem=Detection2DArray();sem.header.stamp=stamp;sem.header.frame_id='test_color';d=Detection2D();d.bbox.center.position.x=float(cx);d.bbox.center.position.y=60.;d.bbox.size_x=float(2*hw+2);d.bbox.size_y=72.;h=ObjectHypothesisWithPose();h.hypothesis.class_id='person';h.hypothesis.score=.99;d.results=[h];sem.detections=[d]
   sp.publish(sem);op.publish(od);dp.publish(im)
   end=time.monotonic()+.11
   while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.005)
  end=time.monotonic()+.2
  while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
  # Deduplicate repeated visualization messages; only evaluate post warm-up observations.
  sample=[]
  for stamp in sorted(frames):
   if stamp<stamps[9]-.001:continue
   unique={r['id']:r for r in frames[stamp]};sample.append(list(unique.values()))
  result=dict(frames=len(sample),dynamic_frames=sum(any(' dyn 1' in r['text'] for r in rows) for rows in sample),semantic_frames=sum(any(' sem 1' in r['text'] for r in rows) for rows in sample),ids=sorted({r['id'] for rows in sample for r in rows}),records=sample)
  result['dynamic_fraction']=result['dynamic_frames']/max(1,result['frames']);results[name+('_new' if enabled else '_old')]=result
  print(name,enabled,{k:v for k,v in result.items() if k!='records'},flush=True)
  assert result['frames']>=10,'insufficient observations'
  assert result['semantic_frames']>=10,'semantic input did not align'
 try:
  for name in ('rigid_translation','walking_with_shape_change','stationary_arm_swing'):
   for enabled in (False,True):run(name,enabled)
  (out/'results.json').write_text(json.dumps(results,indent=2))
  assert results['walking_with_shape_change_new']['dynamic_fraction']>results['walking_with_shape_change_old']['dynamic_fraction']+.2,'no nonrigid gain'
  assert results['rigid_translation_new']['dynamic_fraction']>.5,'rigid regression'
  assert results['stationary_arm_swing_new']['dynamic_fraction']<.1,'stationary false dynamic'
  print('PASS ROS motion A/B',flush=True)
 finally:stop();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
