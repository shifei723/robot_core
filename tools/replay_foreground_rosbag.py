#!/usr/bin/env python3
"""Natural S1/S2 replay, identical live YOLO stream, foreground off/on.
Isolated domain. No synthetic misses, controller or hardware nodes.
"""
import argparse,hashlib,json,os,re,signal,subprocess,time
from pathlib import Path
import numpy as np

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path('/data/robot_core'));ap.add_argument('--rate',type=float,default=.2);ap.add_argument('--scenes',nargs='+',default=['S1','S2']);a=ap.parse_args();root=a.root
 os.environ['ROS_DOMAIN_ID']='89';os.environ['PERSON_ONLY']='1'
 for k in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ[k]=str(root/'scripts/config/fastdds_navigation_udp.xml')
 import yaml,rclpy,cv2
 from rclpy.parameter import Parameter
 from sensor_msgs.msg import PointCloud2,Image
 from nav_msgs.msg import Odometry
 from visualization_msgs.msg import MarkerArray,Marker
 from vision_msgs.msg import Detection2DArray
 from diagnostic_msgs.msg import DiagnosticArray
 from haven_planner_msgs.msg import DynamicObstacleArray
 from rclpy.qos import qos_profile_sensor_data
 from capture_perception_replay import xyz,seconds
 rclpy.init();owned=[];logs=[];outroot=root/'output/foreground_rosbag_20261202';outroot.mkdir(exist_ok=True)
 binary=root/'install/ws_perception/onboard_detector/lib/onboard_detector/detector_node'
 pattern=re.compile(r'Vx\s+([+-]?[\d.]+)\s+Vy\s+([+-]?[\d.]+).*?coast\s+(\d+)\s+sem\s+(-?\d+)\s+dyn\s+(\d+)(?:\s+grace\s+(\d+))?(?:\s+fg\s+(\d+))?')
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
   out=outroot/scene;out.mkdir(exist_ok=True);node=rclpy.create_node('foreground_bag_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
   data={n:dict(tracked={},frs={},filtered={},dynamic={},foreground={},ground={}) for n in ('baseline','ours')};semantics={};rgb={};odom={};subs=[]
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
    for box in m.markers:
     mt=pattern.search(box.text)
     if box.action!=Marker.ADD or not mt or not box.points:continue
     t=seconds(box.header.stamp);v=np.array([[p.x,p.y,p.z] for p in box.points[-24:]]);lo,hi=v.min(0),v.max(0);vx,vy,coast,sem,dyn,grace,fg=mt.groups()
     data[n]['tracked'].setdefault(t,{})[box.id]=dict(id=box.id,center=((lo+hi)/2).tolist(),size=(hi-lo).tolist(),velocity=[float(vx),float(vy)],coast=int(coast),semantic=int(sem),dynamic=int(dyn),grace=int(grace or 0),foreground=int(fg or 0))
   def frs_cb(m,n):
    data[n]['frs'][seconds(m.header.stamp)]=dict(epoch=m.epoch,healthy=m.healthy,obstacles=[dict(id=o.id,state=o.state,observed=o.observed,last_observed=seconds(o.last_observed),position=[o.position.x,o.position.y,o.position.z],velocity=[o.velocity.x,o.velocity.y],radius=o.radius,covariance=list(o.covariance)) for o in m.obstacles])
   def ground_cb(m,n):
    if m.status:data[n]['ground'][m.status[0].message]=data[n]['ground'].get(m.status[0].message,0)+1
   subs+=[node.create_subscription(Detection2DArray,'/detection/semantic_boxes',sem_cb,10),node.create_subscription(Image,'/camera/color/image_raw',image_cb,qos_profile_sensor_data),node.create_subscription(Odometry,'/odometry_base',odom_cb,qos_profile_sensor_data)]
   for name,enabled in [('baseline',False),('ours',True)]:
    folder=out/name;folder.mkdir(exist_ok=True);cfg=yaml.safe_load((root/'perception/visual_dynamic_perception/runtime/336l/detector.yaml').read_text());params=cfg['/dynamic_detector']['ros__parameters'];params['onboard_detector'].update(odom_topic='/odometry_base',semantic_foreground_enabled=enabled,semantic_hold_enabled=True,geometry_motion_classifier=True,semantic_assist=True,require_semantic_support=True)
    config=folder/'detector.yaml';config.write_text(yaml.safe_dump({'/**':{'ros__parameters':params}},sort_keys=False))
    for key,topic in [('filtered','filtered_depth_cloud'),('dynamic','dynamic_point_cloud'),('foreground','semantic_foreground_cloud')]:subs.append(node.create_subscription(PointCloud2,f'/{name}/onboard_detector/{topic}',lambda m,n=name,k=key:cloud_cb(m,n,k),qos_profile_sensor_data))
    subs.append(node.create_subscription(MarkerArray,f'/{name}/onboard_detector/tracked_bboxes',lambda m,n=name:track_cb(m,n),10))
    subs.append(node.create_subscription(DynamicObstacleArray,f'/foreground_compare/{name}/tracks',lambda m,n=name:frs_cb(m,n),10))
    subs.append(node.create_subscription(DiagnosticArray,f'/{name}/onboard_detector/ground_filter/status',lambda m,n=name:ground_cb(m,n),10))
    launch([str(binary),'--ros-args','--params-file',str(config),'-p','use_sim_time:=true','-r',f'__ns:=/{name}'],folder/'detector.log')
    launch(['/usr/bin/python3',str(root/'tools/onboard_to_frs_bridge.py'),'--ros-args','-p','use_sim_time:=true','-r',f'__node:=foreground_frs_{name}','-r',f'/onboard_detector/dynamic_bboxes:=/{name}/onboard_detector/dynamic_bboxes','-r',f'/dynamic_obstacles/tracks:=/foreground_compare/{name}/tracks','-r',f'/onboard_detector/dynamic_velocity_markers:=/foreground_compare/{name}/velocity'],folder/'bridge.log')
   launch(['/usr/bin/python3',str(root/'perception/visual_dynamic_perception/scripts/yolo_semantics.py'),'--calibration',str(root/'perception/visual_dynamic_perception/runtime/336l/calibration.json'),'--ros-args','-p','use_sim_time:=true'],out/'yolo.log')
   def spin(s):
    until=time.monotonic()+s
    while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.01)
   spin(5);assert all(p.poll() is None for p in owned),'startup failed'
   bag=sorted((root/'data/perception_exp').glob(scene+'_*/raw_bag'))[0];player=launch(['ros2','bag','play',str(bag),'--clock','100','--rate',str(a.rate)],out/'player.log');deadline=time.monotonic()+max(90,25/a.rate)
   while player.poll() is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
   assert player.poll()==0,'bag playback failed or timed out';spin(.5)
   for name,d in data.items():
    folder=out/name
    for key in ('tracked','frs','ground'):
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
    (folder/'frames.json').write_text(json.dumps(frames));assert len(d['tracked'])>10 and len(d['frs'])>10,'insufficient detector/FRS messages'
   (out/'semantics.json').write_text(json.dumps(semantics));(out/'odom.json').write_text(json.dumps(odom));audit=dict(scene=scene,bag=str(bag),rate=a.rate,domain=89,binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),same_yolo_stream=True,ground_prior_in_bag=False,ground_note='No cloud_ground recorded; unchanged map-prior filter reports missing ground map. No future/synthetic ground added.',pose_source='recorded /odometry_base; no replacement',real_time_claim=False,semantics=len(semantics),counts={n:{k:len(v) for k,v in d.items()} for n,d in data.items()});(out/'audit.json').write_text(json.dumps(audit,indent=2));print(json.dumps(audit),flush=True)
   node.destroy_node();stop()
 finally:stop();rclpy.shutdown()
if __name__=='__main__':main()
