#!/usr/bin/env python3
"""Isolated ROS integration: real depth->voxel->ground filter->DBSCAN path."""
import argparse,json,os,signal,subprocess,time
from pathlib import Path
import numpy as np
import yaml

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path('/data/robot_core'));ap.add_argument('--binary',type=Path);args=ap.parse_args();root=args.root
 os.environ['ROS_DOMAIN_ID']='79';os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']=str(root/'scripts/config/fastdds_navigation_udp.xml');os.environ['FASTDDS_DEFAULT_PROFILES_FILE']=os.environ['FASTRTPS_DEFAULT_PROFILES_FILE']
 import rclpy
 from sensor_msgs.msg import Image,PointCloud2
 from nav_msgs.msg import Odometry
 from std_msgs.msg import Header
 from diagnostic_msgs.msg import DiagnosticArray
 from visualization_msgs.msg import MarkerArray
 from geometry_msgs.msg import TransformStamped
 from tf2_ros import StaticTransformBroadcaster,TransformBroadcaster
 from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
 from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
 rclpy.init();node=rclpy.create_node('ground_prior_integration_test')
 depth_pub=node.create_publisher(Image,'/ground_prior_test/depth',5);odom_pub=node.create_publisher(Odometry,'/ground_prior_test/odom',5)
 ground_pub=node.create_publisher(PointCloud2,'/ground_prior_test/map',QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
 tf_static=StaticTransformBroadcaster(node);tf_dynamic=TransformBroadcaster(node)
 latest={};timings=[]
 def callback(msg,name):
  latest[name]=msg
  if name=='status' and msg.status:
   values={kv.key:kv.value for kv in msg.status[0].values}
   if 'filter_ms' in values:timings.append(float(values['filter_ms']))
 subscriptions=[node.create_subscription(PointCloud2,'/onboard_detector/filtered_depth_cloud',lambda m:callback(m,'filtered'),qos_profile_sensor_data),
  node.create_subscription(PointCloud2,'/onboard_detector/ground_points',lambda m:callback(m,'removed'),qos_profile_sensor_data),
  node.create_subscription(DiagnosticArray,'/onboard_detector/ground_filter/status',lambda m:callback(m,'status'),10),
  node.create_subscription(MarkerArray,'/onboard_detector/dbscan_bboxes',lambda m:callback(m,'clusters'),10)]
 out=root/'output/ground_prior_validation';out.mkdir(exist_ok=True)
 base=yaml.safe_load((root/'perception/visual_dynamic_perception/runtime/336l/detector.yaml').read_text())
 p=base['/dynamic_detector']['ros__parameters']['onboard_detector']
 p.update(depth_image_topic='/ground_prior_test/depth',aligned_depth_image_topic='/ground_prior_test/depth',odom_topic='/ground_prior_test/odom',
  image_cols=80,image_rows=60,depth_intrinsics=[40.,40.,40.,30.],depth_filter_margin=1,depth_skip_pixel=1,
  exact_depth_odom_sync=False,ground_filter_enabled=True,ground_filter_mode='map_prior',ground_map_topic='/ground_prior_test/map',
  ground_map_distance=.04,ground_fit_radius=.9,ground_min_points=24,ground_max_slope=25.,ground_support_distance=.18,ground_tf_max_age=3.,
  geometry_motion_classifier=True,semantic_assist=False,require_semantic_support=False,require_uv_confirmation=False,
  ground_height=-5.0,dbscan_min_points_cluster=4,voxel_occupied_thresh=1)
 # Optical +Z is forward, optical +Y is down. World camera z=.3; ground z=-.7.
 p['body_to_camera']=[0.,0.,1.,0.,-1.,0.,0.,0.,0.,-1.,0.,0.,0.,0.,0.,1.]
 config=out/'detector_test.yaml'
 binary=args.binary or root/'install/ground_prior_check/onboard_detector/lib/onboard_detector/detector_node'
 process=None;log=None;results={}
 def stop():
  nonlocal process,log
  if process and process.poll() is None:
   os.killpg(process.pid,signal.SIGINT)
   try:process.wait(timeout=4)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
  if log:log.close()
  process=None
 def start(enabled):
  nonlocal process,log
  stop();latest.clear();p['ground_filter_enabled']=enabled;config.write_text(yaml.safe_dump(base,sort_keys=False))
  log=(out/('enabled.log' if enabled else 'disabled.log')).open('w')
  process=subprocess.Popen([str(binary),'--ros-args','--params-file',str(config)],env=os.environ.copy(),stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True)
  deadline=time.monotonic()+2.5
  while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
  if process.poll() is not None:raise RuntimeError('detector startup failed')
 def transform():
  t=TransformStamped();t.header.frame_id='test_map';t.child_frame_id='test_world';t.header.stamp=node.get_clock().now().to_msg();t.transform.translation.x=3.;t.transform.translation.y=-1.;t.transform.translation.z=.6;t.transform.rotation.z=2**-.5;t.transform.rotation.w=2**-.5;tf_static.sendTransform(t)
 def map_cloud(frame='test_map',empty=False,far=False):
  pts=[]
  if not empty:
   for x in np.arange(.3,4.6,.1):
    for y in np.arange(-5.,5.1,.1):pts.append([3.-y+(20 if far else 0),-1.+x,-.1])
  h=Header();h.frame_id=frame;h.stamp=node.get_clock().now().to_msg();ground_pub.publish(create_cloud_xyz32(h,pts))
 def inputs():
  v,u=np.mgrid[0:60,0:80];depth=np.zeros((60,80),dtype='<u2')
  mask=v>40;depth[mask]=np.round(40000/(v[mask]-30)).astype(np.uint16)
  depth[16:51,35:46]=2000
  stamp=node.get_clock().now().to_msg();image=Image();image.header.stamp=stamp;image.header.frame_id='test_depth_optical';image.height=60;image.width=80;image.encoding='16UC1';image.step=160;image.data=depth.tobytes()
  odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='test_world';odom.child_frame_id='base_link';odom.pose.pose.position.z=.3;odom.pose.pose.orientation.w=1.
  odom_pub.publish(odom);depth_pub.publish(image)
 def points(msg):
  if msg is None or not msg.width:return np.empty((0,3))
  fields={f.name:f.offset for f in msg.fields};dtype=np.dtype(dict(names=['x','y','z'],formats=['<f4']*3,offsets=[fields[k] for k in ['x','y','z']],itemsize=msg.point_step));a=np.frombuffer(msg.data,dtype=dtype,count=msg.width*msg.height)
  return np.c_[a['x'],a['y'],a['z']]
 def phase(name,frame='test_map',empty=False,far=False,expected=None):
  latest.clear();timings.clear();map_cloud(frame,empty,far);last=0.;end=time.monotonic()+2.8
  while time.monotonic()<end:
   if time.monotonic()-last>.07:inputs();last=time.monotonic()
   rclpy.spin_once(node,timeout_sec=.02)
  if 'status' not in latest:raise AssertionError(name+': no diagnostics')
  status=latest['status'].status[0];d={kv.key:kv.value for kv in status.values}
  a=points(latest.get('filtered'));removed=points(latest.get('removed'))
  result=dict(status=status.message,diagnostics=d,kept=len(a),removed=len(removed),remaining_floor=int(np.sum(abs(a[:,2]+.7)<.05)) if len(a) else 0,body=int(np.sum(a[:,2]>-.45)) if len(a) else 0)
  boxes=[]
  for m in getattr(latest.get('clusters'),'markers',[]):
   vertices=np.array([[v.x,v.y,v.z] for v in m.points[-24:]])
   if len(vertices):boxes.append((vertices.max(axis=0)-vertices.min(axis=0)).tolist())
  result['cluster_extents']=boxes
  result['filter_ms_p95']=float(np.percentile(timings,95)) if timings else None
  result['filter_ms_max']=max(timings) if timings else None
  results[name]=result;print(name,result,flush=True)
  if expected and status.message!=expected:raise AssertionError(name+': wrong state '+status.message)
  if name in ('valid_map','recovered'):
   assert len(removed)>30,'floor not removed'
   assert result['remaining_floor']==0,'floor leaked'
   assert result['body']>10,'body removed'
   assert np.max(abs(removed[:,2]+.7))<.041,'above-ground points removed'
  else:assert result['remaining_floor']>30,name+': must preserve unknown/disabled floor'
 try:
  start(True);transform();phase('valid_map',expected='ready')
  phase('no_map',empty=True,expected='waiting_ground_map')
  phase('no_tf',frame='test_unconnected',expected='waiting_ground_tf')
  t=TransformStamped();t.header.frame_id='test_stale';t.child_frame_id='test_map';t.header.stamp=(node.get_clock().now()-rclpy.duration.Duration(seconds=10)).to_msg();t.transform.rotation.w=1.;tf_dynamic.sendTransform(t)
  phase('stale_tf',frame='test_stale',expected='stale_ground_tf')
  phase('unmapped_area',far=True,expected='no_local_ground_support')
  phase('recovered',expected='ready')
 finally:
  stop()
 # Disabled master switch is a separate process so initialization semantics are exercised.
 try:
  start(False);phase('disabled',expected='disabled')
  (out/'integration_results.json').write_text(json.dumps(results,indent=2))
  print('PASS integration',flush=True)
 finally:
  stop();node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
