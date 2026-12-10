"""Real compiled controller: RGB-D height safety and FRS terminal completion.
No simulator or hardware; all actuator outputs are isolated test topics.
"""
import os,subprocess,time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Point,PoseStamped,Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2,JointState
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Float32,Header,String
from haven_planner_msgs.msg import Bspline,DynamicObstacleArray
from ament_index_python.packages import get_package_prefix


def test_depth_only_frs_height_profile_stops_on_stale_evidence_and_finishes_task():
 rclpy.init();n=Node('deployment_controller_probe');states=[];commands=[];completed=[]
 exe=os.path.join(get_package_prefix('haven_planner'),'lib','haven_planner','closed_loop_controller')
 process=subprocess.Popen([exe,'--ros-args','-p','height_safety_enabled:=true','-p','height_spatial_tracking:=true',
  '-p','require_leg_feedback:=true','-p','require_stamped_leg_height:=true','-p','expected_odom_frame:=world','-p','max_vy:=0.0','-p','max_vx:=0.3',
  '-p','static_spatial_tracking:=true','-p','dynamic_prediction:=frs','-p','dynamic_input:=array',
  '-p','dynamic_soft_constraint:=true','-p','terminal_stop_enabled:=true','-p','data_timeout:=0.3',
  '-p','map_observation_topic:=/deploy_controller/observation',
  '-r','body_pose:=/deploy_controller/odom','-r','grid_map/occupancy:=/deploy_controller/map',
  '-r','/robot/leg_height:=/deploy_controller/legacy_leg','-r','/robot/leg_height_stamped:=/deploy_controller/leg','-r','/dynamic_obstacles/tracks:=/deploy_controller/tracks',
  '-r','planning/task_goal:=/deploy_controller/goal','-r','planning/bspline:=/deploy_controller/spline',
  '-r','cmd_vel:=/deploy_controller/cmd','-r','leg_height_cmd:=/deploy_controller/height',
  '-r','height_control/state:=/deploy_controller/state','-r','planning/task_completed:=/deploy_controller/completed'],
  stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 od=n.create_publisher(Odometry,'/deploy_controller/odom',5);ob=n.create_publisher(Odometry,'/deploy_controller/observation',5)
 mp=n.create_publisher(PointCloud2,'/deploy_controller/map',5);lp=n.create_publisher(JointState,'/deploy_controller/leg',5);legacy_lp=n.create_publisher(Float32,'/deploy_controller/legacy_leg',5)
 tp=n.create_publisher(DynamicObstacleArray,'/deploy_controller/tracks',5);bp=n.create_publisher(Bspline,'/deploy_controller/spline',5)
 latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 gp=n.create_publisher(PoseStamped,'/deploy_controller/goal',latch)
 n.create_subscription(String,'/deploy_controller/state',lambda m:states.append(m.data),10)
 n.create_subscription(Twist,'/deploy_controller/cmd',lambda m:commands.append((m.linear.x,m.angular.z)),10)
 n.create_subscription(PoseStamped,'/deploy_controller/completed',lambda m:completed.append(m),latch)
 def pump(seconds,stale_depth=False,stale_pose=False,stale_leg=False):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   stamp=n.get_clock().now().to_msg();m=Odometry();m.header.frame_id='world';m.child_frame_id='base_link';m.header.stamp=stamp;m.pose.pose.orientation.w=1.;m.pose.pose.position.z=.2822
   if stale_pose:m.header.stamp.sec-=3
   od.publish(m)
   observation=Odometry();observation.header.frame_id='world';observation.header.stamp=n.get_clock().now().to_msg();observation.pose.pose.orientation.w=1.
   if stale_depth:observation.header.stamp.sec-=3
   ob.publish(observation)
   h=Header();h.stamp=n.get_clock().now().to_msg();h.frame_id='world';mp.publish(point_cloud2.create_cloud_xyz32(h,[]));legacy_lp.publish(Float32(data=.25))
   hs=JointState();hs.header.stamp=n.get_clock().now().to_msg();hs.header.frame_id='base_link';hs.name=['leg_height'];hs.position=[.25]
   if stale_leg:hs.header.stamp.sec-=3
   lp.publish(hs)
   tracks=DynamicObstacleArray();tracks.header=h;tracks.epoch=1;tracks.healthy=True;tp.publish(tracks)
   rclpy.spin_once(n,timeout_sec=.02)
 def task(goal_x,ident):
  goal=PoseStamped();goal.header.frame_id='world';goal.header.stamp=n.get_clock().now().to_msg();goal.pose.position.x=goal_x;goal.pose.orientation.w=1.;gp.publish(goal)
  b=Bspline();b.order=3;b.traj_id=ident;b.pos_pts=[Point(x=goal_x*i/7,y=0.,z=.2822) for i in range(8)];b.knots=[float(i-3)*.4 for i in range(12)];bp.publish(b)
 try:
  pump(.8);task(1.,1);pump(.4)
  assert any(v>.01 for v,w in commands),'RGB-D path incorrectly requires the absent LiDAR cloud'
  pump(.4,stale_depth=True);states.clear();commands.clear();pump(.2,stale_depth=True)
  assert 'WAIT_MAP' in states and commands and all(v==w==0 for v,w in commands)
  pump(.2);commands.clear();pump(.2,stale_pose=True)
  assert 'WAIT_ODOM' in states and commands[-1]==(0.,0.)
  pump(.2);pump(.6,stale_leg=True);states.clear();commands.clear();pump(.2,stale_leg=True)
  assert 'WAIT_LEG_FEEDBACK' in states and commands and all(v==w==0 for v,w in commands),'Legacy Float32 bypassed stale stamped feedback'
  pump(.2);task(.05,2);states.clear();pump(1.2)
  assert 'GOAL_REACHED' in states,'FRS mode did not complete native terminal stopping'
  assert completed and commands[-1]==(0.,0.)
 finally:
  process.terminate()
  try:process.wait(timeout=5)
  except subprocess.TimeoutExpired:process.kill();process.wait()
  n.destroy_node();rclpy.shutdown()
