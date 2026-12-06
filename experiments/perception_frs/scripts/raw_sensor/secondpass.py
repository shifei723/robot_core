#!/usr/bin/env python3
"""Raw-sensor replay: high-rate VINS pose, detector, causal ground map and FRS.
Isolated domain. No synthetic misses, controller or hardware nodes.
"""
import argparse,hashlib,json,os,re,signal,subprocess,time
from pathlib import Path
import numpy as np
import sys
from common import ROOT,OUT,SCENES,RATE,DOMAIN_SECOND
sys.path.insert(0,str(Path(__file__).resolve().parent/'code'))

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=ROOT);ap.add_argument('--rate',type=float,default=RATE);ap.add_argument('--scenes',nargs='+',default=list(SCENES));a=ap.parse_args();root=a.root
 os.environ['ROS_DOMAIN_ID']=str(DOMAIN_SECOND);os.environ['PERSON_ONLY']='1'
 for k in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ[k]=str(root/'scripts/config/fastdds_navigation_udp.xml')
 import yaml,rclpy,cv2
 from rclpy.parameter import Parameter
 from sensor_msgs.msg import PointCloud2,Image
 from rclpy.qos import QoSProfile,DurabilityPolicy
 from rclpy.serialization import deserialize_message
 import sqlite3
 from nav_msgs.msg import Odometry
 from geometry_msgs.msg import TransformStamped
 from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
 from visualization_msgs.msg import MarkerArray,Marker
 from vision_msgs.msg import Detection2DArray
 from diagnostic_msgs.msg import DiagnosticArray
 from haven_planner_msgs.msg import DynamicObstacleArray
 from rclpy.qos import qos_profile_sensor_data
 from capture_perception_replay import xyz,seconds
 rclpy.init();owned=[];logs=[];outroot=OUT;outroot.mkdir(parents=True,exist_ok=True)
 binary=root/'install/ws_perception/onboard_detector/lib/onboard_detector/detector_node'
 pattern=re.compile(r'Vx\s+([+-]?[\d.]+)\s+Vy\s+([+-]?[\d.]+).*?coast\s+(\d+)\s+sem\s+(-?\d+)\s+dyn\s+(\d+)(?:\s+grace\s+(\d+))?(?:\s+fg\s+(\d+))?')
 ground_pub=None
 def launch(cmd,path):
  log=path.open('w');logs.append(log);p=subprocess.Popen(cmd,env=os.environ.copy(),stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True);owned.append(p);return p
 def stop():
  for p in owned:
   if p.poll() is None:
    try:os.killpg(p.pid,signal.SIGINT)
    except ProcessLookupError:pass
  deadline=time.monotonic()+4
  while any(p.poll() is None for p in owned) and time.monotonic()<deadline:time.sleep(.05)
  for p in owned:
   if p.poll() is None:os.killpg(p.pid,signal.SIGKILL)
   p.wait(timeout=3)
  owned.clear()
  for f in logs:f.close()
  logs.clear()
 try:
  for scene in a.scenes:
   out=outroot/scene/'secondpass'
   if out.exists():raise RuntimeError('Refusing to overwrite secondpass: '+str(out))
   out.mkdir();node=rclpy.create_node('foreground_bag_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
   tfpub=TransformBroadcaster(node);statictf=StaticTransformBroadcaster(node);static=TransformStamped();static.header.frame_id='base_link';static.child_frame_id='camera_link';static.transform.translation.x=.014248;static.transform.translation.y=.007886;static.transform.translation.z=.001086;static.transform.rotation.w=1.;statictf.sendTransform(static)
   def high_tf(m):
    t=TransformStamped();t.header=m.header;t.child_frame_id=m.child_frame_id;t.transform.translation.x=m.pose.pose.position.x;t.transform.translation.y=m.pose.pose.position.y;t.transform.translation.z=m.pose.pose.position.z;t.transform.rotation=m.pose.pose.orientation;tfpub.sendTransform(t)
   data={n:dict(tracked={},frs={},filtered={},dynamic={},foreground={},ground={},timing={},snapshots={},events={}) for n in ('ours',)};semantics={};rgb={};odom={};subs=[]
   def sem_cb(m):
    semantics[seconds(m.header.stamp)]=[dict(cx=d.bbox.center.position.x,cy=d.bbox.center.position.y,w=d.bbox.size_x,h=d.bbox.size_y,score=d.results[0].hypothesis.score,**{'class':d.results[0].hypothesis.class_id}) for d in m.detections if d.results]
   def image_cb(m):
    t=seconds(m.header.stamp)
    if rgb and t-max(rgb)<.25:return
    arr=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3).copy()
    if m.encoding=='rgb8':arr=arr[:,:,::-1]
    rgb[t]=arr
   def odom_cb(m):
    p=m.pose.pose.position;q=m.pose.pose.orientation;odom[seconds(m.header.stamp)]=dict(position=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w])
   def cloud_cb(m,n,k):
    t=seconds(m.header.stamp);d=data[n][k]
    if d and t-max(d)<.25:return
    d[t]=xyz(m)
   def track_cb(m,n):
    data[n]['snapshots'][node.get_clock().now().nanoseconds*1e-9]=dict(processed_stamp=max([seconds(b.header.stamp) for b in m.markers if b.action==Marker.DELETEALL],default=0),count=sum(b.action==Marker.ADD and 'Vx' in b.text for b in m.markers))
    for box in m.markers:
     mt=pattern.search(box.text)
     if box.action!=Marker.ADD or not mt or not box.points:continue
     t=seconds(box.header.stamp);v=np.array([[p.x,p.y,p.z] for p in box.points[-24:]]);lo,hi=v.min(0),v.max(0);vx,vy,coast,sem,dyn,grace,fg=mt.groups()
     data[n]['tracked'].setdefault(t,{})[box.id]=dict(id=box.id,center=((lo+hi)/2).tolist(),size=(hi-lo).tolist(),velocity=[float(vx),float(vy)],coast=int(coast),semantic=int(sem),dynamic=int(dyn),grace=int(grace or 0),foreground=int(fg or 0),text=box.text)
   def frs_cb(m,n):
    data[n]['frs'][seconds(m.header.stamp)]=dict(epoch=m.epoch,healthy=m.healthy,status=m.status,obstacles=[dict(id=o.id,state=o.state,observed=o.observed,last_observed=seconds(o.last_observed),position=[o.position.x,o.position.y,o.position.z],velocity=[o.velocity.x,o.velocity.y],radius=o.radius,covariance=list(o.covariance)) for o in m.obstacles])
   def timing_cb(m,n):
    data[n]['timing'][seconds(m.header.stamp)]=[dict(message=s.message,values={kv.key:kv.value for kv in s.values}) for s in m.status]
   def ground_cb(m,n):
    if m.status:data[n]['ground'][m.status[0].message]=data[n]['ground'].get(m.status[0].message,0)+1
   subs.append(node.create_subscription(Odometry,'/odometry_imu_base',high_tf,200))
   subs+=[node.create_subscription(Detection2DArray,'/detection/semantic_boxes',sem_cb,10),node.create_subscription(Image,'/camera/color/image_raw',image_cb,qos_profile_sensor_data),node.create_subscription(Odometry,'/odometry_base',odom_cb,qos_profile_sensor_data)]
   for name,enabled in [('ours',True)]:
    folder=out/name;folder.mkdir(exist_ok=True);cfg=yaml.safe_load((root/'output/raw_sensor_eval_20261204'/scene/'firstpass/config/detector.yaml').read_text());params=cfg['/dynamic_detector']['ros__parameters'];params['onboard_detector'].update(odom_topic='/odometry_imu_base',buffered_depth_odom_sync=enabled,exact_depth_odom_sync=False,pose_allow_interpolation=False,pose_match_tolerance=.01,depth_pose_max_wait=.28,max_observation_age=.3,semantic_time_cache=True,person_aware_association=True,recent_motion_resume=True)
    config=folder/'detector.yaml';config.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}},sort_keys=False))
    for key,topic in [('filtered','filtered_depth_cloud'),('dynamic','dynamic_point_cloud'),('foreground','semantic_foreground_cloud')]:subs.append(node.create_subscription(PointCloud2,f'/{name}/onboard_detector/{topic}',lambda m,n=name,k=key:cloud_cb(m,n,k),qos_profile_sensor_data))
    subs.append(node.create_subscription(MarkerArray,f'/{name}/onboard_detector/tracked_bboxes',lambda m,n=name:track_cb(m,n),10))
    subs.append(node.create_subscription(DynamicObstacleArray,f'/foreground_compare/{name}/tracks',lambda m,n=name:frs_cb(m,n),10))
    subs.append(node.create_subscription(DiagnosticArray,f'/{name}/onboard_detector/timing/status',lambda m,n=name:timing_cb(m,n),10))
    subs.append(node.create_subscription(DiagnosticArray,f'/{name}/onboard_detector/timing/events',lambda m,n=name:data[n]['events'].setdefault(str(len(data[n]['events'])),dict(time=seconds(m.header.stamp),statuses=[dict(message=s.message,values={kv.key:kv.value for kv in s.values}) for s in m.status])),200))
    subs.append(node.create_subscription(DiagnosticArray,f'/{name}/onboard_detector/ground_filter/status',lambda m,n=name:ground_cb(m,n),10))
    launch([str(binary),'--ros-args','--params-file',str(config),'-p','use_sim_time:=true','-r',f'__ns:=/{name}'],folder/'detector.log')
    launch(['/usr/bin/python3',str(Path(__file__).resolve().parent/'code/onboard_to_frs_bridge.py'),'--ros-args','-p','use_sim_time:=true','-p','unknown_seconds:=0.3','-p','free_space_pose_source:=high_rate','-p','clear_pose_topic:=/odometry_imu_base','-r',f'__node:=foreground_frs_{name}','-r',f'/onboard_detector/dynamic_bboxes:=/{name}/onboard_detector/dynamic_bboxes','-r',f'/onboard_detector/tracked_bboxes:=/{name}/onboard_detector/tracked_bboxes','-r',f'/dynamic_obstacles/tracks:=/foreground_compare/{name}/tracks','-r',f'/onboard_detector/dynamic_velocity_markers:=/foreground_compare/{name}/velocity'],folder/'bridge.log')
   # Use only recorded semantic detections: same source stream for both methods.

   def spin(s):
    until=time.monotonic()+s
    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
   if (out/'offline_map.db').exists():
    raise RuntimeError('Refusing to reuse a previous mapping database; choose a fresh output directory for a causal replay.')
   mapper_cfg=out/'mapper.ini'
   mapper_cfg.write_text('[Core]\nGrid\\3D=true\nGrid\\RayTracing=true\nGrid\\CellSize=0.05\nGrid\\RangeMax=8.0\nGrid\\NormalsSegmentation=true\nGrid\\MaxGroundHeight=0.10\nGrid\\MaxObstacleHeight=2.0\nGrid\\MaxGroundAngle=45\nGrid\\MinClusterSize=10\nGrid\\NormalK=20\nGrid\\MapFrameProjection=true\nMem\\IncrementalMemory=true\nMem\\LocalizationReadOnly=false\nRtabmap\\DetectionRate=2.0\n')
   launch([str(root/'install/rtabmap/rtabmap_slam/lib/rtabmap_slam/rtabmap'),'--ros-args','-p','use_sim_time:=true','-p','frame_id:=base_link','-p','odom_frame_id:=world','-p','map_frame_id:=map','-p','subscribe_depth:=true','-p','approx_sync:=true','-p','wait_for_transform:=0.2','-p','cloud_output_voxelized:=true','-p','database_path:='+str(out/'offline_map.db'),'-p','config_path:='+str(mapper_cfg),'-r','odom:=/odometry_base','-r','rgb/image:=/camera/left_ir/image_raw','-r','depth/image:=/camera/depth/image_raw','-r','rgb/camera_info:=/camera/left_ir/camera_info'],out/'mapper.log')
   spin(5);assert all(p.poll() is None for p in owned),'startup failed'
   duration=yaml.safe_load((outroot/scene/'derived_bag/metadata.yaml').read_text())['rosbag2_bagfile_information']['duration']['nanoseconds']*1e-9
   bag=outroot/scene/'derived_bag';player=launch(['ros2','bag','play',str(bag),'--clock','100','--rate',str(a.rate),'--topics','/camera/left_ir/image_raw','/camera/left_ir/camera_info','/camera/depth/image_raw','/camera/color/image_raw','/camera/depth/camera_info','/camera/color/camera_info','/odometry_base','/odometry_imu_base','/detection/semantic_boxes','/cloud_ground','/tf','/tf_static'],out/'player.log');deadline=time.monotonic()+max(90,duration/a.rate+30)
   while player.poll() is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
   assert player.poll()==0,'bag playback failed or timed out';spin(.5)
   for name,d in data.items():
    folder=out/name
    for key in ('tracked','frs','ground','timing','snapshots','events'):
     val={str(t):list(v.values()) for t,v in d[key].items()} if key=='tracked' else d[key]
     (folder/(key+'.json')).write_text(json.dumps(val))
    assets=folder/'frames';assets.mkdir(exist_ok=True);frames=[]
    for i,t in enumerate(sorted(d['filtered'])):
     pts={};offsets={}
     for key in ('filtered','dynamic','foreground'):
      vals=d[key];nearest=min(vals,key=lambda k:abs(k-t)) if vals else None;dt=abs(nearest-t) if nearest is not None else None
      pts[key]=vals[nearest] if dt is not None and dt<=.15 else np.empty((0,3));offsets[key]=dt
     np.savez_compressed(assets/f'{i:04d}.npz',**pts)
     rt=min(rgb,key=lambda k:abs(k-t)) if rgb else None
     if rt is not None and abs(rt-t)<=.2:cv2.imwrite(str(assets/f'{i:04d}.jpg'),rgb[rt],[cv2.IMWRITE_JPEG_QUALITY,90])
     frames.append(dict(index=i,time=t,rgb_time=rt,time_offsets=offsets))
    (folder/'frames.json').write_text(json.dumps(frames));assert len(d['frs'])>10,'insufficient FRS heartbeat messages' # zero tracks is a valid input-chain failure
   for n in ('ours',):
    modes={v['message'] for a in data[n]['timing'].values() for v in a}
    assert modes=={'buffered_nearest_actual_pose'},f'Unexpected sync mode: {n} {modes}'
    assert data[n]['events'],f'Missing per-depth audit events: {n}'
   (out/'semantics.json').write_text(json.dumps(semantics));(out/'odom.json').write_text(json.dumps(odom));audit=dict(scene=scene,bag=str(bag),rate=a.rate,domain=DOMAIN_SECOND,binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),pose_source='actual VINS stereo-IMU first-pass estimates; REP103 conversion; original source timestamps; no interpolation',semantic_source='actual YOLO11n BPU first pass on every recorded RGB frame',derived_scheduling='source timestamps for offline quality evaluation, excludes first-pass compute waiting',ground_prior='causal RTAB-Map reconstruction within this clip; no prebuilt ground recorded',real_time_claim=False,semantics=len(semantics),counts={n:{k:len(v) for k,v in d.items()} for n,d in data.items()});(out/'audit.json').write_text(json.dumps(audit,indent=2));print(json.dumps(audit),flush=True)
   node.destroy_node();stop()
 finally:stop();rclpy.shutdown()
if __name__=='__main__':main()
