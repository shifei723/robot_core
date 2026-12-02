#!/usr/bin/env python3
"""Synthetic depth motion -> stop + in-place arm extension, isolated domain 86."""
import argparse,json,os,re,signal,subprocess,time
from pathlib import Path
import numpy as np,yaml
ROOT=Path('/data/robot_core')
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--static',action='store_true');ap.add_argument('--with-wall',action='store_true');args=ap.parse_args()
 os.environ['ROS_DOMAIN_ID']='88'
 for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ[key]=str(ROOT/'scripts/config/fastdds_navigation_udp.xml')
 import rclpy
 from sensor_msgs.msg import Image
 from nav_msgs.msg import Odometry
 from vision_msgs.msg import Detection2DArray,Detection2D,ObjectHypothesisWithPose
 from visualization_msgs.msg import MarkerArray
 rclpy.init();node=rclpy.create_node('semantic_hold_stop_test');dp=node.create_publisher(Image,'/hold_stop/depth',5);op=node.create_publisher(Odometry,'/hold_stop/odom',5);sp=node.create_publisher(Detection2DArray,'/detection/semantic_boxes',10)
 out=ROOT/'output/semantic_foreground_validation/stop_test';out=out/('static' if args.static else 'moving')/('wall' if args.with_wall else 'isolated');out.mkdir(parents=True,exist_ok=True);processes=[];logs=[];rows={'base':[],'foreground':[]};subs=[];stamps=[]
 pattern=re.compile(r'coast\s+(\d+)\s+sem\s+(-?\d+)\s+dyn\s+(\d+)')
 def callback(m,name):
  for box in m.markers:
   match=pattern.search(box.text)
   if match:rows[name].append(dict(time=box.header.stamp.sec+box.header.stamp.nanosec*1e-9,id=box.id,dynamic=int(match.group(3))))
 def spin(s):
  until=time.monotonic()+s
  while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.005)
 try:
  for name,enabled in [('base',False),('foreground',True)]:
   cfg=yaml.safe_load((ROOT/'perception/visual_dynamic_perception/runtime/336l/detector.yaml').read_text());p=cfg['/dynamic_detector']['ros__parameters'];p['onboard_detector'].update(depth_image_topic='/hold_stop/depth',aligned_depth_image_topic='/hold_stop/depth',odom_topic='/hold_stop/odom',semantic_hold_enabled=True,semantic_foreground_enabled=enabled, image_cols=160, image_rows=120, depth_intrinsics=[80.,80.,80.,60.], color_intrinsics=[80.,80.,80.,60.], depth_filter_margin=1, depth_skip_pixel=1, exact_depth_odom_sync=False, ground_filter_enabled=False, geometry_motion_classifier=True, semantic_assist=True, require_semantic_support=True, require_uv_confirmation=False, dbscan_min_points_cluster=4, voxel_occupied_thresh=1)
   optical=[0.,0.,1.,0.,-1.,0.,0.,0.,0.,-1.,0.,0.,0.,0.,0.,1.]
   p['onboard_detector']['body_to_camera']=list(optical);p['onboard_detector']['body_to_camera_color']=list(optical)
   f=out/(name+'.yaml');f.write_text(yaml.safe_dump({'/**':{'ros__parameters':p}},sort_keys=False));log=(out/(name+'.log')).open('w');logs.append(log)
   processes.append(subprocess.Popen([str(ROOT/'install/semantic_foreground_check/onboard_detector/lib/onboard_detector/detector_node'),'--ros-args','--params-file',str(f),'-r',f'__ns:=/{name}'],env=os.environ.copy(),stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
   subs.append(node.create_subscription(MarkerArray,f'/{name}/onboard_detector/tracked_bboxes',lambda m,n=name:callback(m,n),10))
  spin(2.);assert all(p.poll() is None for p in processes)
  for k in range(70):
   t=.11*k;cx=55+int(round((0. if args.static else .25)*min(t,3.3)*40));hw=12 if k<30 else int(round(12+5*np.sin(k*.7)))
   depth=np.full((120,160),4000 if args.with_wall else 0,dtype='<u2');depth[25:94,cx-8:cx+9]=2000;depth[48:64,cx-hw:cx+hw+1]=2000
   stamp=node.get_clock().now().to_msg();stamps.append(stamp.sec+stamp.nanosec*1e-9)
   im=Image();im.header.stamp=stamp;im.header.frame_id='depth';im.height=120;im.width=160;im.encoding='16UC1';im.step=320;im.data=depth.tobytes()
   od=Odometry();od.header.stamp=stamp;od.header.frame_id='world';od.pose.pose.orientation.w=1.
   sem=Detection2DArray();sem.header.stamp=stamp;sem.header.frame_id='color';d=Detection2D();d.bbox.center.position.x=float(cx);d.bbox.center.position.y=60.;d.bbox.size_x=float(2*hw+4);d.bbox.size_y=72.;h=ObjectHypothesisWithPose();h.hypothesis.class_id='person';h.hypothesis.score=.99;d.results=[h];sem.detections=[d]
   if 15<=k<=18:sem.detections=[]
   sp.publish(sem);op.publish(od);dp.publish(im);spin(.11)
  spin(.3);summary={}
  for name in rows:
   samples=sorted({(r['time'],r['id']):r for r in rows[name]}.values(),key=lambda r:r['time']);moving=[r for r in samples if stamps[10]<=r['time']<stamps[30]];late=[r for r in samples if r['time']>=stamps[50]]
   if args.static:assert not any(r['dynamic'] for r in samples),'static object initiated dynamic track'
   elif name=='foreground' or not args.with_wall:assert moving and any(r['dynamic'] for r in moving),'moving target not classified'
   assert len(late)>5 and not any(r['dynamic'] for r in late),'stopped arm-swing target stayed dynamic'
   dyn=[r for r in samples if r['dynamic']]
   summary[name]=dict(moving_samples=len(moving),moving_dynamic=sum(r['dynamic'] for r in moving),late_stationary_samples=len(late),late_stationary_dynamic=sum(r['dynamic'] for r in late),last_dynamic_after_stop_s=max((r['time'] for r in dyn),default=stamps[30])-stamps[30],records=samples)
  (out/'results.json').write_text(json.dumps(summary,indent=2));print({k:{f:v for f,v in s.items() if f!='records'} for k,s in summary.items()},flush=True);print('PASS foreground motion -> semantic dropout -> stop + arm swing')
 finally:
  for p in processes:
   if p.poll() is None:os.killpg(p.pid,signal.SIGINT)
  for p in processes:
   try:p.wait(timeout=4)
   except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait()
  for f in logs:f.close()
  node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
