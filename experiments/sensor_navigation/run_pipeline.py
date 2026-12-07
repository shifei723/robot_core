#!/usr/bin/env python3
"""Run actual VINS/RTAB-Map and record evidence. Ground truth has no control path."""
import argparse,hashlib,json,os,signal,sqlite3,subprocess,time,shutil
from pathlib import Path
import numpy as np,yaml,rclpy
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32,String
from geometry_msgs.msg import PoseStamped,Twist
from navigation_stack import start_navigation
from rtabmap_msgs.msg import Info
from haven_planner_msgs.msg import Bspline
from tf2_ros import Buffer,TransformListener
from make_config import generate
ROOT=Path(os.environ.get('ROBOT_CORE','/repo'));HERE=Path(__file__).resolve().parent

def pose(m):
 p=m.pose.pose.position;q=m.pose.pose.orientation
 return [p.x,p.y,p.z,q.x,q.y,q.z,q.w]
class Evidence:
 def __init__(self,node):
  self.node=node;self.trajectories=[];self.tracking_rows=[];self.snapshots={};self.rows=[];self.counts={};self.last={};self.map_matches=[];self.frames=[];self.subs=[];self.buffer=Buffer();self.listener=TransformListener(self.buffer,node)
  self.subs.append(node.create_subscription(Odometry,'/odometry_base',self.odom,200))
  for name in ['/cloud_map','/cloud_ground','/cloud_obstacles','/octomap_empty_space','/grid_map/observed_free','/dynamic_obstacles/static_prior','/grid_map/occupancy']:
   self.subs.append(node.create_subscription(PointCloud2,name,lambda m,n=name:self.cloud(m,n),(qos_profile_sensor_data if name=='/grid_map/occupancy' else QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))))
  for topic in ['/robot/leg_height','/realsense/height_above_ground']:
   self.subs.append(node.create_subscription(Float32,topic,lambda m,t=topic:self.last.update({t:float(m.data)}),20))
  self.subs.append(node.create_subscription(Info,'/info',self.info,30))
  self.subs.append(node.create_subscription(String,'/planning/tracking_metrics',self.tracking,30))
  self.subs.append(node.create_subscription(PoseStamped,'/planning/task_goal_reference',lambda m:self.last.update({'canonical_goal_world':[m.pose.position.x,m.pose.position.y,m.pose.position.z]}),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
  self.subs.append(node.create_subscription(PoseStamped,'/planning/task_goal',lambda m:self.last.update({'task_goal_world':[m.pose.position.x,m.pose.position.y,m.pose.position.z]}),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)))
  self.subs.append(node.create_subscription(Bspline,'/planning/bspline',self.trajectory,30))
  self.subs.append(node.create_subscription(String,'/height_control/state',lambda m:self.last.update({'control_state':m.data}),30))
  self.subs.append(node.create_subscription(Twist,'/cmd_vel',lambda m:self.last.update({'cmd_vx':m.linear.x,'cmd_wz':m.angular.z}),30))
  self.subs.append(node.create_subscription(Float32,'/leg_height_cmd',lambda m:self.last.update({'leg_height_cmd':m.data}),30))
  self.subs.append(node.create_subscription(String,'/planning/status',lambda m:self.last.update({'planner_state':m.data}),30))
 def trajectory(self,m):
  self.counts['bsplines']=self.counts.get('bsplines',0)+1
  self.trajectories.append(dict(received=self.node.get_clock().now().nanoseconds*1e-9,traj_id=m.traj_id,order=m.order,start_time=m.start_time.sec+m.start_time.nanosec*1e-9,knots=list(m.knots),points=[[p.x,p.y,p.z] for p in m.pos_pts]))
 def tracking(self,m):
  try:self.tracking_rows.append(json.loads(m.data))
  except (ValueError,TypeError):pass
 def info(self,m):
  self.counts['rtabmap_info']=self.counts.get('rtabmap_info',0)+1
  if m.loop_closure_id>0 or m.proximity_detection_id>0:self.map_matches.append(dict(t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,loop=m.loop_closure_id,proximity=m.proximity_detection_id))
 def cloud(self,m,name):
  if not {'x','y','z'}.issubset({f.name for f in m.fields}):
   key=name+'_invalid_cloud_schema';self.counts[key]=self.counts.get(key,0)+1;return
  self.snapshots[name]=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).copy()
  self.counts[name]=self.counts.get(name,0)+1;self.last[name+'_points']=m.width*m.height
  if name=='/cloud_ground':
   p=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True)
   if len(p):self.last['observed_ground_z']=float(np.median(p[:,2]))
 def odom(self,m):
  t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;self.counts['odometry_base']=self.counts.get('odometry_base',0)+1
  if self.rows and t-self.rows[-1]['t']<.049:return
  row=dict(t=t,world_pose=pose(m),world_velocity=[m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z],measured_yaw_rate=m.twist.twist.angular.z,**self.last)
  try:
   tr=self.buffer.lookup_transform('map','base_link',rclpy.time.Time());p=tr.transform.translation;q=tr.transform.rotation
   row['map_pose']=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
  except Exception:pass
  self.rows.append(row)
 def graph(self):
  return {name:[list(x) for x in self.node.get_subscriber_names_and_types_by_node(name,namespace)] for name,namespace in self.node.get_node_names_and_namespaces() if name not in [self.node.get_name()]}
class Processes:
 def __init__(self,out):self.out=out;self.owned=[]
 def start(self,name,cmd):
  f=(self.out/(name+'.log')).open('w');p=subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT,stdin=subprocess.DEVNULL,start_new_session=True);self.owned.append((name,p,f));return p
 def stop(self):
  for name,p,f in reversed(self.owned):
   if p.poll() is None:
    os.killpg(p.pid,signal.SIGINT)
    try:p.wait(timeout=8)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGKILL);p.wait(timeout=3)
   f.close()
  self.owned.clear()
def main():
 signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
 ap=argparse.ArgumentParser();ap.add_argument('--height-policy',choices=['adaptive','fixed_nominal','fixed_low'],default='adaptive');ap.add_argument('--fixed-leg-height',type=float,default=.18);ap.add_argument('--fixed-height-band',type=float,default=.015);ap.add_argument('--output',type=Path,required=True);ap.add_argument('--phase',choices=['mapping','localization'],default='mapping')
 ap.add_argument('--scene-style',choices=['legacy','indoor']);ap.add_argument('--stop-policy',choices=['supervised','native'],default='supervised');ap.add_argument('--execution-model',choices=['kinematic','dynamics'],default='kinematic');ap.add_argument('--duration',type=float,default=64.);ap.add_argument('--beam-clearance',type=float);ap.add_argument('--nominal-leg-height',type=float);ap.add_argument('--rate',type=float,default=.6);ap.add_argument('--database',type=Path);ap.add_argument('--navigate',action='store_true');ap.add_argument('--goal',type=Path);ap.add_argument('--record',action='store_true');a=ap.parse_args();a.output=a.output.resolve();a.output.mkdir(exist_ok=False,parents=True)
 cfg=a.output/'config';generate(cfg);database=a.output/'map.db'
 if a.beam_clearance is None:
  old_manifest=a.database.parent/'world_manifest.json' if a.database else None
  a.beam_clearance=(json.loads(old_manifest.read_text())['beam_clearance'] if old_manifest and old_manifest.exists() else (.59 if a.phase=='localization' else .61))
 if a.nominal_leg_height is None:
  old_manifest=a.database.parent/'world_manifest.json' if a.database else None
  a.nominal_leg_height=json.loads(old_manifest.read_text()).get('nominal_leg_height',.25) if old_manifest and old_manifest.exists() else .25
 if a.scene_style is None:
  visual_manifest=a.database.parent/'world_manifest.json' if a.database else None
  a.scene_style=json.loads(visual_manifest.read_text()).get('scene_style','legacy') if visual_manifest and visual_manifest.exists() else 'indoor'
 (a.output/'world_manifest.json').write_text(json.dumps({'beam_clearance':a.beam_clearance,'nominal_leg_height':a.nominal_leg_height,'execution_model':a.execution_model,'scene_style':a.scene_style,'height_policy':a.height_policy,'fixed_leg_height':a.fixed_leg_height,'fixed_height_band':a.fixed_height_band,'usage':'simulator configuration only; not loaded by planning or localization'},indent=2))
 if a.phase=='localization' and a.database:
  shutil.copy2(a.database.resolve(),database)
 if a.phase=='localization' and not database.exists():raise RuntimeError('saved mapping database required')
 params=dict(use_sim_time=True,frame_id='base_link',odom_frame_id='world',map_frame_id='map',subscribe_depth=True,approx_sync=True,approx_sync_max_interval=.04,wait_for_transform=.3,database_path=str(database),delete_db_on_start=a.phase=='mapping',cloud_output_voxelized=True)
 for k,v in {'Rtabmap/DetectionRate':'2.0','Grid/3D':'true','Grid/RayTracing':'true','Grid/CellSize':'0.05','Grid/RangeMax':'6.0','Grid/NormalsSegmentation':'true','Grid/MaxGroundHeight':'0.1','Grid/MaxGroundAngle':'30','Grid/MinClusterSize':'10','Grid/NormalK':'20','Grid/MapFrameProjection':'true','Vis/MinInliers':'12','Vis/Iterations':'500','Kp/MaxFeatures':'600','Mem/IncrementalMemory':'true' if a.phase=='mapping' else 'false','Mem/LocalizationReadOnly':'true' if a.phase=='localization' else 'false','Mem/InitWMWithAllNodes':'true','RGBD/LinearUpdate':'0.08','RGBD/AngularUpdate':'0.08','Rtabmap/LoopThr':'0.08'}.items():params[k]=v
 params_file=cfg/'rtabmap.yaml';params_file.write_text(yaml.safe_dump({'rtabmap':{'ros__parameters':params}},sort_keys=False))
 goal=json.loads(a.goal.read_text()) if a.goal else None
 rclpy.init();node=rclpy.create_node('sensor_navigation_evidence',parameter_overrides=[Parameter('use_sim_time',value=True)]);ev=Evidence(node);procs=Processes(a.output)
 try:
  procs.start('vins',[str(ROOT/'install/ws_perception/vins/lib/vins/vins_node'),str(cfg/'vins.yaml'),'--ros-args','-p','use_sim_time:=true'])
  procs.start('pose_bridge',['python3',str(HERE/'pose_bridge.py'),'--ros-args','-p','use_sim_time:=true'])
  procs.start('rtabmap',['ros2','run','rtabmap_slam','rtabmap','--ros-args','--params-file',str(params_file),'-r','odom:=/odometry_base','-r','rgb/image:=/camera/color/image_raw','-r','depth/image:=/camera/depth/image_raw','-r','rgb/camera_info:=/camera/color/camera_info'])
  procs.start('height',['python3',str(ROOT/'tools/ground_anchor.py'),'--ros-args','-p','use_sim_time:=true','-p','current_anchor:=0.2822','-p','write_anchor:=false'])
  if a.record:
   procs.start('bag',['ros2','bag','record','-o',str(a.output/'sensors_bag'),'--topics','/clock','/camera/left_ir/image_raw','/camera/right_ir/image_raw','/camera/depth/image_raw','/camera/color/image_raw','/camera/color/camera_info','/camera/depth/camera_info','/camera/left_ir/camera_info','/camera/right_ir/camera_info','/camera/gyro_accel/sample','/robot/leg_height','/joint_states'])
  if a.phase=='localization':
   procs.start('free_export',['ros2','run','sensor_navigation_map_evidence','map_free_voxels','--ros-args','-p','use_sim_time:=true'])
   procs.start('map_bridge',['python3',str(HERE/'map_bridge.py'),'--ros-args','-p','use_sim_time:=true'])
  mode_pub=node.create_publisher(String,'/sim/mode',10);goal_pub=node.create_publisher(PoseStamped,'/goal_pose',10)
  navigation_started=None;goal_sent=None;arrived=None;aborted=None;motion_seen=False;last_live=-1.
  time.sleep(3)
  sim=procs.start('simulator',['python3',str(HERE/('simulator_dynamics.py' if a.execution_model=='dynamics' else 'simulator.py')),'--scene-style',a.scene_style,'--phase',a.phase,'--output',str(a.output/'simulation'),'--duration',str(a.duration),'--rate',str(a.rate),'--beam-clearance',str(a.beam_clearance),'--nominal-leg-height',str(a.nominal_leg_height)])
  deadline=time.monotonic()+a.duration/max(.1,a.rate)*3+60
  while sim.poll() is None and time.monotonic()<deadline:
   rclpy.spin_once(node,timeout_sec=.02)
   current=node.get_clock().now().nanoseconds*1e-9
   if current-last_live>=1.:
    live=dict(stamp=current,last=ev.last,tracking=ev.tracking_rows[-1] if ev.tracking_rows else None)
    (a.output/'live_status.json').write_text(json.dumps(live,indent=2));last_live=current
   if a.navigate and ev.map_matches and current>8. and navigation_started is None and goal is not None:
    start_navigation(procs,cfg,ev.last.get('observed_ground_z',0.),a.nominal_leg_height,.15 if a.execution_model=='dynamics' else .14,a.height_policy,a.fixed_leg_height,a.fixed_height_band);navigation_started=current
    mode_pub.publish(String(data='navigate'))
    print('RELOCALIZED; navigation started at',current,flush=True)
   if navigation_started is not None and goal_sent is None and current-navigation_started>3.:
    g=PoseStamped();g.header.frame_id='map';g.header.stamp=node.get_clock().now().to_msg();g.pose.position.x=goal['pose'][0];g.pose.position.y=goal['pose'][1];g.pose.orientation.w=1.;goal_pub.publish(g);goal_sent=current
    print('Published map goal from mapping estimate:',goal['pose'][:2],flush=True)
   if goal_sent and ev.rows:
    motion_seen=motion_seen or abs(ev.rows[-1].get('cmd_vx',0))+abs(ev.rows[-1].get('cmd_wz',0))>.01
    if not motion_seen and current-goal_sent>20.:
     aborted='No motion command within 20 seconds of goal';os.killpg(sim.pid,signal.SIGINT);break
   if goal_sent and ev.rows and 'map_pose' in ev.rows[-1]:
    distance=float(np.linalg.norm(np.array(ev.rows[-1]['map_pose'][:2])-goal['pose'][:2]))
    native_stopped=ev.last.get('control_state')=='GOAL_REACHED' and abs(ev.last.get('cmd_vx',1.))<.01 and abs(ev.last.get('cmd_wz',1.))<.01
    if distance<(.25 if a.stop_policy=='native' else .18) and arrived is None and (a.stop_policy!='native' or native_stopped):
     arrived=current
     if a.stop_policy=='supervised':mode_pub.publish(String(data='stop'))
    if arrived and current-arrived>4.:
     os.killpg(sim.pid,signal.SIGINT);break
   failed=[n for n,p,_ in procs.owned if n not in ['simulator','bag'] and p.poll() is not None]
   if failed:raise RuntimeError('process exited: '+str(failed))
  if sim.poll() is None and arrived is None and aborted is None:raise RuntimeError('sensor simulation exceeded deadline')
  if sim.poll() is not None and sim.returncode!=0 and arrived is None and aborted is None:raise RuntimeError('sensor simulator failed')
  graph=ev.graph();bad=[name for name,topics in graph.items() if any(t=='/evaluation/ground_truth' for t,_ in topics)]
  if bad:raise RuntimeError('ground truth subscription violation: '+str(bad))
  np.savez_compressed(a.output/'measured_map_snapshots.npz',**{k.strip('/').replace('/','_'):v for k,v in ev.snapshots.items()})
  (a.output/'tracking_diagnostics.json').write_text(json.dumps(ev.tracking_rows))
  (a.output/'trajectories.json').write_text(json.dumps(ev.trajectories))
  (a.output/'graph_subscriptions.json').write_text(json.dumps(graph,indent=2));(a.output/'observations.json').write_text(json.dumps(ev.rows));(a.output/'map_matches.json').write_text(json.dumps(ev.map_matches,indent=2))
  report=dict(phase=a.phase,execution_model=a.execution_model,stop_policy=a.stop_policy,navigation_started=navigation_started,goal_sent=goal_sent,estimated_arrival=arrived,aborted=aborted,counts=ev.counts,last=ev.last,pose_rows=len(ev.rows),map_matches=len(ev.map_matches),truth_subscribers=bad,completed=False)
  if a.phase=='mapping':
   goal_rows=[r for r in ev.rows if 24.<r['t']<26. and 'map_pose' in r]
   if goal_rows:(a.output/'recorded_goal.json').write_text(json.dumps(dict(frame='map',pose=goal_rows[-1]['map_pose'],source='estimated map-to-base TF at survey far endpoint',source_stamp=goal_rows[-1]['t']),indent=2))
  procs.stop()
  if database.exists():
   db=sqlite3.connect(database);report['database_node_count']=db.execute('select count(*) from Node').fetchone()[0];db.close();report['database_sha256']=hashlib.sha256(database.read_bytes()).hexdigest()
  report['completed']=bool(ev.counts.get('odometry_base',0)>100 and ev.last.get('/cloud_map_points',0)>1000 and ev.last.get('/cloud_ground_points',0)>200 and (report.get('database_node_count',0)>10))
  if a.navigate:report['completed']=bool(report['completed'] and arrived is not None and ev.map_matches)
  (a.output/'summary.json').write_text(json.dumps(report,indent=2));print(json.dumps(report,indent=2),flush=True)
  if not report['completed']:raise RuntimeError('phase evidence requirements were not met; inspect saved summary and logs')
 finally:
  procs.stop();node.destroy_node();rclpy.shutdown()
if __name__=='__main__':main()
