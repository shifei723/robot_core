#!/usr/bin/env python3
"""Lockstep Bonn RGB-D -> production detector/legacy FRS bridge, domain 87.
GT camera compensation, official calibration. No hardware/VINS/controller.
YOLO detections from baseline are cached and reused verbatim for Ours.
"""
import argparse,copy,hashlib,json,os,re,signal,subprocess,time
from pathlib import Path
import cv2,numpy as np,yaml

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path('/data/robot_core'));ap.add_argument('--methods',nargs='+',choices=['baseline','ours'],default=['baseline','ours']);ap.add_argument('--sequences',nargs='+',default=['rgbd_bonn_person_tracking','rgbd_bonn_person_tracking2']);ap.add_argument('--max-frames',type=int,default=0);ap.add_argument('--output-root',type=Path);ap.add_argument('--detector-binary',type=Path);ap.add_argument('--foreground-comparison',action='store_true');a=ap.parse_args();root=a.root;binary=a.detector_binary or root/'install/ws_perception/onboard_detector/lib/onboard_detector/detector_node'
 os.environ['ROS_DOMAIN_ID']='87';os.environ['PERSON_ONLY']='1';os.environ['YOLO_UNDISTORT']='0'
 for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ[key]=str(root/'scripts/config/fastdds_navigation_udp.xml')
 import rclpy
 from rclpy.parameter import Parameter
 from rosgraph_msgs.msg import Clock
 from sensor_msgs.msg import Image,PointCloud2
 from nav_msgs.msg import Odometry
 from std_msgs.msg import Header
 from diagnostic_msgs.msg import DiagnosticArray
 from visualization_msgs.msg import MarkerArray
 from vision_msgs.msg import Detection2DArray,Detection2D,ObjectHypothesisWithPose
 from haven_planner_msgs.msg import DynamicObstacleArray
 from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy,qos_profile_sensor_data
 from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
 rclpy.init();owned=[];logs=[];outroot=a.output_root or root/'output/bonn_perception_validation';outroot.mkdir(exist_ok=True)
 pattern=re.compile(r'Vx\s+([+-]?[\d.]+)\s+Vy\s+([+-]?[\d.]+).*?coast\s+(\d+)\s+sem\s+(-?\d+)\s+dyn\s+(\d+)(?:\s+grace\s+(\d+))?(?:\s+fg\s+(\d+))?')
 def launch(cmd,path):
  log=path.open('w');logs.append(log);p=subprocess.Popen(cmd,env=os.environ.copy(),stdout=log,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True);owned.append(p);return p
 def stop():
  for p in owned:
   if p.poll() is None:
    try:os.killpg(p.pid,signal.SIGINT)
    except ProcessLookupError:pass
  until=time.monotonic()+4
  while any(p.poll() is None for p in owned) and time.monotonic()<until:time.sleep(.05)
  for p in owned:
   if p.poll() is None:os.killpg(p.pid,signal.SIGKILL)
   p.wait(timeout=3)
  owned.clear()
  for f in logs:f.close()
  logs.clear()
 def stamp_value(t):return t.sec+t.nanosec*1e-9
 def stamp_msg(t):
  from builtin_interfaces.msg import Time
  ns=int(round(t*1e9));return Time(sec=ns//1000000000,nanosec=ns%1000000000)
 def points(m):
  if not m or not m.width:return np.empty((0,3))
  fields={f.name:f.offset for f in m.fields};dtype=np.dtype(dict(names=['x','y','z'],formats=['<f4']*3,offsets=[fields[k] for k in ('x','y','z')],itemsize=m.point_step));arr=np.frombuffer(m.data,dtype=dtype);return np.c_[arr['x'],arr['y'],arr['z']]
 try:
  for sequence in a.sequences:
   prepared=root/'data/perception_exp/data_set/prepared'/sequence;manifest=json.loads((prepared/'manifest.json').read_text());raw=Path(manifest['raw_folder']);K=np.array(manifest['intrinsics']);D=np.array(manifest['distortion']);maps=cv2.initUndistortRectifyMap(K,D,None,K,(640,480),cv2.CV_32FC1)
   frames=manifest['frames'][:a.max_frames or None];assert all((raw/f['rgb_path']).is_file() and (raw/f['depth_path']).is_file() for f in frames),'missing indexed image; rerun preparation';seqout=outroot/sequence;seqout.mkdir(exist_ok=True);cache_path=seqout/'semantic_cache.json';cache=json.loads(cache_path.read_text()) if cache_path.exists() else {}
   for method in a.methods:
    stop();out=seqout/method;out.mkdir(exist_ok=True);node=rclpy.create_node('bonn_perception_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
    clock=node.create_publisher(Clock,'/clock',10);rgb_pub=node.create_publisher(Image,'/camera/color/image_raw',5);depth_pub=node.create_publisher(Image,'/camera/depth/image_raw',5);odom_pub=node.create_publisher(Odometry,'/odometry_base',5);sem_pub=node.create_publisher(Detection2DArray,'/detection/semantic_boxes',10)
    ground_pub=node.create_publisher(PointCloud2,'/bonn/ground',QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL))
    latest={};counts={};semantic={};records=[];wall_start=time.monotonic()
    def receive(m,key):latest[key]=m;counts[key]=counts.get(key,0)+1
    def semantic_cb(m):semantic[round(stamp_value(m.header.stamp),5)]=m
    subs=[node.create_subscription(PointCloud2,'/onboard_detector/filtered_depth_cloud',lambda m:receive(m,'filtered'),qos_profile_sensor_data),node.create_subscription(PointCloud2,'/onboard_detector/semantic_foreground_cloud',lambda m:receive(m,'foreground'),qos_profile_sensor_data),node.create_subscription(PointCloud2,'/onboard_detector/dynamic_point_cloud',lambda m:receive(m,'dynamic_cloud'),qos_profile_sensor_data),node.create_subscription(MarkerArray,'/onboard_detector/tracked_bboxes',lambda m:receive(m,'tracked'),10),node.create_subscription(DynamicObstacleArray,'/dynamic_obstacles/tracks',lambda m:receive(m,'frs'),10),node.create_subscription(Detection2DArray,'/detection/semantic_boxes',semantic_cb,10),node.create_subscription(DiagnosticArray,'/onboard_detector/ground_filter/status',lambda m:receive(m,'ground_status'),10)]
    def spin(s):
     until=time.monotonic()+s
     while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
    cfg=yaml.safe_load((root/'perception/visual_dynamic_perception/runtime/336l/detector.yaml').read_text());p=cfg['/dynamic_detector']['ros__parameters']['onboard_detector'];p.update(depth_image_topic='/camera/depth/image_raw',aligned_depth_image_topic='/camera/depth/image_raw',odom_topic='/odometry_base',image_cols=640,image_rows=480,depth_intrinsics=[float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2])],color_intrinsics=[float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2])],depth_scale_factor=manifest['depth_scale'],body_to_camera=np.array(manifest['body_to_camera']).reshape(-1).tolist(),body_to_camera_color=np.array(manifest['body_to_camera']).reshape(-1).tolist(),exact_depth_odom_sync=True,ground_filter_enabled=True,ground_filter_mode='map_prior',ground_map_topic='/bonn/ground',geometry_motion_classifier=True,semantic_assist=True,require_semantic_support=True,semantic_hold_enabled=(a.foreground_comparison or method=='ours'),semantic_foreground_enabled=(method=='ours') if a.foreground_comparison else False)
    config=out/'detector.yaml';config.write_text(yaml.safe_dump(cfg,sort_keys=False));calib=out/'calibration.json';calib.write_text(json.dumps(dict(color_intrinsics=p['color_intrinsics'],color_distortion=[0.]*5,color_size=[640,480])))
    detector=launch([str(binary),'--ros-args','--params-file',str(config),'-p','use_sim_time:=true'],out/'detector.log')
    bridge=launch(['/usr/bin/python3',str(root/'tools/onboard_to_frs_bridge.py'),'--ros-args','-p','use_sim_time:=true'],out/'bridge.log')
    use_cache=method=='ours' and all(str(i) in cache for i in range(len(frames)))
    if not use_cache:launch(['/usr/bin/python3',str(root/'perception/visual_dynamic_perception/scripts/yolo_semantics.py'),'--calibration',str(calib),'--ros-args','-p','use_sim_time:=true'],out/'yolo.log')
    spin(4.);assert all(p.poll() is None for p in owned),'startup failed'
    ground=np.load(prepared/'ground_world.npy');h=Header();h.frame_id='world';h.stamp=stamp_msg(frames[0]['t']);ground_pub.publish(create_cloud_xyz32(h,ground.tolist()));spin(.2)
    try:
     for i,f in enumerate(frames):
      t=f['t'];ts=stamp_msg(t);clock.publish(Clock(clock=ts));spin(.02)
      rgb_raw=cv2.imread(str(raw/f['rgb_path']));depth_raw=cv2.imread(str(raw/f['depth_path']),-1)
      assert rgb_raw is not None and depth_raw is not None,f'unreadable image frame {i}'
      rgb=cv2.remap(rgb_raw,*maps,cv2.INTER_LINEAR);depth=cv2.remap(depth_raw,*maps,cv2.INTER_NEAREST)
      im=Image();im.header.stamp=stamp_msg(f['rgb_time']);im.header.frame_id='bonn_color_optical';im.height=480;im.width=640;im.encoding='bgr8';im.step=1920;im.data=rgb.tobytes();rgb_pub.publish(im)
      if use_cache:
       sem=Detection2DArray();sem.header=im.header
       for item in cache[str(i)]:
        d=Detection2D();d.header=im.header;d.bbox.center.position.x=item['cx'];d.bbox.center.position.y=item['cy'];d.bbox.size_x=item['w'];d.bbox.size_y=item['h'];hyp=ObjectHypothesisWithPose();hyp.hypothesis.class_id=item['class'];hyp.hypothesis.score=item['score'];d.results=[hyp];sem.detections.append(d)
       sem_pub.publish(sem)
      until=time.monotonic()+4;key=round(f['rgb_time'],5)
      while key not in semantic and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.02)
      assert key in semantic,f'missing semantic processing frame {i}'
      sem=semantic.pop(key);boxes=[dict(cx=d.bbox.center.position.x,cy=d.bbox.center.position.y,w=d.bbox.size_x,h=d.bbox.size_y,score=d.results[0].hypothesis.score,**{'class':d.results[0].hypothesis.class_id}) for d in sem.detections if d.results]
      if not use_cache:cache[str(i)]=boxes
      spin(.02)
      od=Odometry();od.header.stamp=ts;od.header.frame_id='world';od.child_frame_id='bonn_body';od.pose.pose.position.x,od.pose.pose.position.y,od.pose.pose.position.z=f['body_position'];q=f['body_quaternion'];od.pose.pose.orientation.x,od.pose.pose.orientation.y,od.pose.pose.orientation.z,od.pose.pose.orientation.w=q
      dm=Image();dm.header.stamp=ts;dm.header.frame_id='bonn_color_optical';dm.height=480;dm.width=640;dm.encoding='16UC1';dm.step=1280;dm.data=depth.astype('<u2').tobytes();start=time.monotonic();odom_pub.publish(od);depth_pub.publish(dm)
      until=time.monotonic()+6
      while ('filtered' not in latest or abs(stamp_value(latest['filtered'].header.stamp)-t)>1e-5) and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
      assert 'filtered' in latest and abs(stamp_value(latest['filtered'].header.stamp)-t)<1e-5,f'detector no ack {i}'
      ack_ms=(time.monotonic()-start)*1000;counter=counts.get('frs',0);until=time.monotonic()+.6
      while counts.get('frs',0)<=counter and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
      spin(.02)
      tracks=[]
      for m in getattr(latest.get('tracked'),'markers',[]):
       match=pattern.search(m.text)
       if not match or abs(stamp_value(m.header.stamp)-t)>1e-5:continue
       xyz=np.array([[v.x,v.y,v.z] for v in m.points[-24:]])
       if not len(xyz):continue
       lo,hi=xyz.min(axis=0),xyz.max(axis=0);vx,vy,coast,sem_support,dyn,grace,fg=match.groups();tracks.append(dict(id=m.id,center=((lo+hi)/2).tolist(),size=(hi-lo).tolist(),velocity=[float(vx),float(vy)],coast=int(coast),semantic=int(sem_support),dynamic=int(dyn),grace=int(grace or 0),foreground=int(fg or 0)))
      fm=latest.get('frs');frs=[]
      if fm and abs(stamp_value(fm.header.stamp)-t)<1e-5:
       frs=[dict(id=o.id,position=[o.position.x,o.position.y,o.position.z],velocity=[o.velocity.x,o.velocity.y],radius=o.radius,covariance=list(o.covariance),observed=o.observed,last_observed=stamp_value(o.last_observed),state=o.state) for o in fm.obstacles]
      gs=latest.get('ground_status');ground_state=gs.status[0].message if gs and gs.status else 'unavailable';details={v.key:v.value for v in gs.status[0].values} if gs and gs.status else {}
      record=dict(index=i,time=t,relative_time=t-frames[0]['t'],rgb_time=f['rgb_time'],camera_position=f['camera_position'],camera_quaternion=f['camera_quaternion'],yolo=boxes,tracks=tracks,frs=frs,frs_epoch=fm.epoch if fm else 0,ground_status=ground_state,ground_details=details,detector_ack_wall_ms=ack_ms)
      records.append(record)
      if method=='ours' and (i%3==0 or i==len(frames)-1):
       assets=out/'frames';assets.mkdir(exist_ok=True);cv2.imwrite(str(assets/f'{i:04d}.jpg'),rgb,[cv2.IMWRITE_JPEG_QUALITY,90]);np.savez_compressed(assets/f'{i:04d}_cloud.npz',filtered=points(latest.get('filtered')),dynamic=points(latest.get('dynamic_cloud')),foreground=points(latest.get('foreground')))
      if i%25==0:print(sequence,method,i,'YOLO',len(boxes),'tracks',len(tracks),'dynamic',sum(x['dynamic'] for x in tracks),'FRS',len(frs),'ground',ground_state,flush=True)
    finally:
     (out/'records.json').write_text(json.dumps(records));cache_path.write_text(json.dumps(cache));audit=dict(sequence=sequence,method=method,frames_requested=len(frames),frames_processed=len(records),lockstep=True,real_time_claim=False,semantic_cache_reused=use_cache,sample_hz=manifest['sample_hz'],wall_seconds=time.monotonic()-wall_start,detector_parameters=p,calibration_manifest=str(prepared/'manifest.json'),detector_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),pose_source=manifest['pose_source'],ground_source=manifest['ground_source']);(out/'audit.json').write_text(json.dumps(audit,indent=2));node.destroy_node();stop()
    print('FINISHED',sequence,method,len(records),'wall_s',audit['wall_seconds'],flush=True)
 finally:stop();rclpy.shutdown()
if __name__=='__main__':main()
