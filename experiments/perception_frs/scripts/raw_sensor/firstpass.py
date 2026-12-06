#!/usr/bin/env python3
import os,time,json,signal,subprocess,sqlite3,re,hashlib,shutil
from pathlib import Path
import numpy as np
import yaml
from common import ROOT,OUT,SCENES,RATE,DOMAIN_FIRST
OUT.mkdir(parents=True,exist_ok=True)
os.environ['ROS_DOMAIN_ID']=str(DOMAIN_FIRST);os.environ['PERSON_ONLY']='1';os.environ['YOLO_BACKEND']='bpu'
for key in ['FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE']:os.environ[key]=str(ROOT/'scripts/config/fastdds_navigation_udp.xml')
import rclpy,cv2
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry
from vision_msgs.msg import Detection2DArray
from std_msgs.msg import String
def ns(stamp):return stamp.sec*1000000000+stamp.nanosec
def state(m):
 p=m.pose.pose.position;q=m.pose.pose.orientation;v=m.twist.twist.linear
 return dict(time=ns(m.header.stamp)*1e-9,frame=m.header.frame_id,child=m.child_frame_id,position=[p.x,p.y,p.z],quaternion=[q.x,q.y,q.z,q.w],velocity=[v.x,v.y,v.z])
rclpy.init();owned=[];logs=[]
def start(cmd,path):
 f=path.open('w');logs.append(f);p=subprocess.Popen(cmd,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT,env=os.environ.copy(),start_new_session=True);owned.append(p);return p
def stop():
 for p in owned:
  if p.poll() is None:
   try:os.killpg(p.pid,signal.SIGINT)
   except ProcessLookupError:pass
 deadline=time.monotonic()+5
 while time.monotonic()<deadline and any(p.poll() is None for p in owned):time.sleep(.05)
 for p in owned:
  if p.poll() is None:os.killpg(p.pid,signal.SIGKILL)
  p.wait(timeout=3)
 owned.clear()
 for f in logs:f.close()
 logs.clear()
try:
 for name,folder in SCENES.items():
  if (OUT/name/'firstpass').exists():raise RuntimeError('Refusing to overwrite firstpass: '+str(OUT/name/'firstpass'))
  scene=OUT/name;scene.mkdir(exist_ok=True);out=scene/'firstpass';out.mkdir(exist_ok=True);(out/'rgb').mkdir(exist_ok=True);src=ROOT/'data/perception_exp'/folder;cfg=out/'config';shutil.copytree(src/'config_snapshot',cfg,dirs_exist_ok=True)
  text=(cfg/'vins.yaml').read_text()
  changes={'world_frame_id':'world','body_frame_id':'body','estimate_td':'1','show_track':'0','max_cnt':'100','freq':'20','max_num_iterations':'6','output_path':str(out/'vins_output')+'/'}
  (out/'vins_output').mkdir(exist_ok=True)
  for k,v in changes.items():text=re.sub(r'^'+re.escape(k)+r':.*$',k+': '+v,text,flags=re.M)
  (cfg/'vins.yaml').write_text(text)
  node=rclpy.create_node('raw_sensor_offline_firstpass',parameter_overrides=[Parameter('use_sim_time',value=True)]);records=[];poses={'/odometry':[],'/imu_propagate':[]};sem=[];images=[];status=[];subs=[]
  def odom_cb(m,topic):
   poses[topic].append(state(m));records.append((topic,ns(m.header.stamp),node.get_clock().now().nanoseconds,serialize_message(m)))
  def sem_cb(m):
   t=ns(m.header.stamp);sem.append(dict(time=t*1e-9,boxes=[dict(class_id=d.results[0].hypothesis.class_id,score=d.results[0].hypothesis.score,cx=d.bbox.center.position.x,cy=d.bbox.center.position.y,w=d.bbox.size_x,h=d.bbox.size_y) for d in m.detections if d.results]));records.append(('/detection/semantic_boxes',t,node.get_clock().now().nanoseconds,serialize_message(m)))
  def image_cb(m):
   t=ns(m.header.stamp)*1e-9
   if images and t-images[-1]['time']<.19:return
   a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
   if m.encoding=='rgb8':a=a[:,:,::-1]
   fn=f'rgb/{len(images):04d}.jpg';cv2.imwrite(str(out/fn),a,[cv2.IMWRITE_JPEG_QUALITY,90]);images.append(dict(time=t,path=fn))
  for topic in poses:subs.append(node.create_subscription(Odometry,topic,lambda m,t=topic:odom_cb(m,t),200))
  subs.append(node.create_subscription(Detection2DArray,'/detection/semantic_boxes',sem_cb,50));subs.append(node.create_subscription(Image,'/camera/color/image_raw',image_cb,qos_profile_sensor_data));subs.append(node.create_subscription(String,'/detection/semantic_status',lambda m:status.append(dict(time=node.get_clock().now().nanoseconds*1e-9,data=m.data)),10))
  vins=start([str(ROOT/'install/ws_perception/vins/lib/vins/vins_node'),str(cfg/'vins.yaml'),'--ros-args','-p','use_sim_time:=true'],out/'vins.log')
  yolo=start(['/usr/bin/python3',str(ROOT/'perception/visual_dynamic_perception/scripts/yolo_semantics.py'),'--calibration',str(cfg/'calibration.json'),'--ros-args','-p','use_sim_time:=true'],out/'yolo.log')
  def spin(seconds):
   end=time.monotonic()+seconds
   while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
  spin(5);assert all(p.poll() is None for p in [vins,yolo]),'first-pass startup failed; see logs'
  duration=yaml.safe_load((src/'raw_bag/metadata.yaml').read_text())['rosbag2_bagfile_information']['duration']['nanoseconds']*1e-9
  player=start(['ros2','bag','play',str(src/'raw_bag'),'--clock','100','--rate',str(RATE)],out/'player.log');deadline=time.monotonic()+max(100,duration/RATE+30)
  while player.poll() is None and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.01)
  assert player.poll()==0,'raw playback failed or timed out';spin(3);stop()
  db=sqlite3.connect(out/'outputs.sqlite');db.execute('create table if not exists outputs(topic text,source_ns integer,received_ros_ns integer,cdr blob)');db.execute('delete from outputs');db.executemany('insert into outputs values(?,?,?,?)',records);db.commit();db.close()
  for fn,value in [('poses.json',poses),('semantics.json',sem),('rgb.json',images),('semantic_status.json',status)]: (out/fn).write_text(json.dumps(value))
  summary=dict(scene=name,input=folder,rate=RATE,domain=DOMAIN_FIRST,pose_messages={t:len(r) for t,r in poses.items()},semantic_frames=len(sem),person_frames=sum(bool(r['boxes']) for r in sem),rgb_frames=len(images),vins_parameter_overrides=changes,ground_map_recorded=False,live_pipeline_untouched=True,real_time_claim=False)
  (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2));print(json.dumps(summary),flush=True);node.destroy_node()
finally:stop();rclpy.shutdown()
