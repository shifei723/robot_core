#!/usr/bin/env python3
"""Same S1 bag/YOLO stream -> concurrent old-policy/new-policy detectors + legacy FRS bridges.
Runs natural replay, then a clearly-labelled 0.45s controlled semantic miss.
"""
import argparse,copy,json,os,re,signal,subprocess,time
from pathlib import Path

def main():
 ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,default=Path('/data/robot_core'));ap.add_argument('--rate',type=float,default=.2);ap.add_argument('--method',choices=['base','hold','both'],default='both');a=ap.parse_args();root=a.root
 os.environ['ROS_DOMAIN_ID']='85';os.environ['PERSON_ONLY']='1'
 for key in ('FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE'):os.environ[key]=str(root/'scripts/config/fastdds_navigation_udp.xml')
 import rclpy,yaml
 from rclpy.parameter import Parameter
 from visualization_msgs.msg import MarkerArray,Marker
 from vision_msgs.msg import Detection2DArray
 from haven_planner_msgs.msg import DynamicObstacleArray
 rclpy.init();owned=[];logs=[];outroot=root/'output/semantic_hold_validation_serial';outroot.mkdir(exist_ok=True)
 bag=root/'data/perception_exp/S1_20261201_123301/raw_bag';origin=json.loads((root/'data/perception_exp/report_v5/manifest.json').read_text())['selection']['S1']['origin']
 pattern=re.compile(r'Vx\s+([+-]?[\d.]+)\s+Vy\s+([+-]?[\d.]+).*?coast\s+(\d+)\s+sem\s+(-?\d+)\s+dyn\s+(\d+)(?:\s+grace\s+(\d+))?')
 def sec(t):return t.sec+t.nanosec*1e-9
 def launch(cmd,path):
  f=path.open('w');logs.append(f);p=subprocess.Popen(cmd,env=os.environ.copy(),stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True);owned.append(p);return p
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
 try:
  for experiment in ('natural','controlled_semantic_miss'):
   out=outroot/experiment;out.mkdir(exist_ok=True);node=rclpy.create_node('semantic_hold_capture',parameter_overrides=[Parameter('use_sim_time',value=True)])
   rows={'base':[],'hold':[]};frs={'base':[],'hold':[]};sem_counts={'forwarded':0,'masked':0};window=[origin+3.1,origin+3.55]
   sem_pub=node.create_publisher(Detection2DArray,'/semantic_hold/semantic_boxes',10)
   def relay(m):
    msg=copy.deepcopy(m)
    if experiment=='controlled_semantic_miss' and window[0]<=sec(m.header.stamp)<=window[1]:msg.detections=[];sem_counts['masked']+=1
    sem_counts['forwarded']+=1;sem_pub.publish(msg)
   def tracked(m,name):
    for box in m.markers:
     if box.action!=Marker.ADD:continue
     match=pattern.search(box.text)
     if match:
      vx,vy,coast,sem,dyn,grace=match.groups();rows[name].append(dict(time=sec(box.header.stamp),relative_time=sec(box.header.stamp)-origin,id=box.id,kf_vx=float(vx),kf_vy=float(vy),coast=int(coast),semantic=int(sem),dynamic=int(dyn),grace=int(grace or 0)))
   def receive_frs(m,name):frs[name].append(dict(time=sec(m.header.stamp),relative_time=sec(m.header.stamp)-origin,healthy=m.healthy,ids=[o.id for o in m.obstacles],velocities=[[o.velocity.x,o.velocity.y] for o in m.obstacles]))
   subs=[node.create_subscription(Detection2DArray,'/detection/semantic_boxes',relay,10)]
   selected=[(n,v) for n,v in [('base',False),('hold',True)] if a.method=='both' or a.method==n]
   for name,enabled in selected:
    cfg=yaml.safe_load((root/'perception/visual_dynamic_perception/runtime/336l/detector.yaml').read_text());p=cfg['/dynamic_detector']['ros__parameters'];p['onboard_detector'].update(odom_topic='/odometry_base',geometry_motion_classifier=True,semantic_assist=True,require_semantic_support=True,semantic_hold_enabled=enabled)
    config=out/(name+'.yaml');config.write_text(yaml.safe_dump({'/**':{'ros__parameters':p}},sort_keys=False))
    subs.append(node.create_subscription(MarkerArray,f'/{name}/onboard_detector/tracked_bboxes',lambda m,n=name:tracked(m,n),10))
    subs.append(node.create_subscription(DynamicObstacleArray,f'/semantic_hold/{name}/tracks',lambda m,n=name:receive_frs(m,n),10))
    launch([str(root/'install/semantic_hold_check/onboard_detector/lib/onboard_detector/detector_node'),'--ros-args','--params-file',str(config),'-p','use_sim_time:=true','-r',f'__ns:=/{name}','-r','/detection/semantic_boxes:=/semantic_hold/semantic_boxes'],out/(name+'_detector.log'))
    launch(['/usr/bin/python3',str(root/'tools/onboard_to_frs_bridge.py'),'--ros-args','-p','use_sim_time:=true','-r',f'__node:=frs_{name}','-r',f'/onboard_detector/dynamic_bboxes:=/{name}/onboard_detector/dynamic_bboxes','-r',f'/dynamic_obstacles/tracks:=/semantic_hold/{name}/tracks','-r',f'/onboard_detector/dynamic_velocity_markers:=/semantic_hold/{name}/velocity'],out/(name+'_bridge.log'))
   launch(['/usr/bin/python3',str(root/'perception/visual_dynamic_perception/scripts/yolo_semantics.py'),'--calibration',str(root/'perception/visual_dynamic_perception/runtime/336l/calibration.json'),'--ros-args','-p','use_sim_time:=true'],out/'yolo.log')
   until=time.monotonic()+5
   while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.05)
   assert all(p.poll() is None for p in owned),'frontend startup failed'
   player=launch(['ros2','bag','play',str(bag),'--clock','100','--rate',str(a.rate)],out/'player.log')
   until=time.monotonic()+max(60,20/a.rate)
   while player.poll() is None and time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.03)
   assert player.poll()==0,'playback failed'
   until=time.monotonic()+.5
   while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=.03)
   for name,_ in selected:
    (out/(name+'_tracked.json')).write_text(json.dumps(rows[name]));(out/(name+'_frs.json')).write_text(json.dumps(frs[name]))
   audit=dict(bag=str(bag),rate=a.rate,origin=origin,experiment=experiment,masked_window_relative_s=[3.1,3.55] if experiment!='natural' else None,semantics=sem_counts,rows={k:len(v) for k,v in rows.items()},frs_snapshots={k:len(v) for k,v in frs.items()})
   (out/('audit_'+a.method+'.json')).write_text(json.dumps(audit,indent=2));print(audit,flush=True)
   assert all(len(rows[n])>10 and len(frs[n])>10 for n,_ in selected),'insufficient messages'
   node.destroy_node();stop()
 finally:stop();rclpy.shutdown()
if __name__=='__main__':main()
