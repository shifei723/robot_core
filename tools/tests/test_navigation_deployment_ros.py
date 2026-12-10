"""Isolated ROS message contracts. Every actuator output is remapped to test topics."""
import json,os,subprocess,sys,time
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import Twist,TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState,PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Bool,Float32,Header
from tf2_ros import TransformBroadcaster
from std_srvs.srv import Trigger
from scipy.spatial.transform import Rotation
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'tools'))
from navigation_geometry import Geometry,mounting


def finish(process,node):
 process.terminate()
 try:process.wait(timeout=5)
 except subprocess.TimeoutExpired:process.kill();process.wait()
 node.destroy_node();rclpy.shutdown()


def test_calibrated_odometry_uses_robot_origin_and_rejects_late_samples(tmp_path):
 rclpy.init();n=Node('deployment_odom_probe');rows=[]
 path=ROOT/'perception/visual_dynamic_perception/tests/fixtures/gemini336l/calibration.json';g=Geometry(json.loads(path.read_text()),mounting())
 process=subprocess.Popen([sys.executable,str(ROOT/'tools/odom_to_tf.py'),'--ros-args','-p',f'calibration_file:={path}',
  '-p','odom_topic:=/deploy_odom/raw','-p','out_topic:=/deploy_odom/base','-p','publish_tf:=false'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 pub=n.create_publisher(Odometry,'/deploy_odom/raw',1);n.create_subscription(Odometry,'/deploy_odom/base',lambda m:rows.append(m),10)
 base=np.eye(4);base[:3,:3]=Rotation.from_euler('z',.9).as_matrix();base[:3,3]=[1.,2.,.2822];imu=base@g.base_imu
 def pump(seconds,old=False):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   m=Odometry();stamp=n.get_clock().now().to_msg()
   if old:stamp.sec-=10
   m.header.stamp=stamp;m.header.frame_id='world';m.child_frame_id='body'
   m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=map(float,imu[:3,3]);q=Rotation.from_matrix(imu[:3,:3]).as_quat()
   m.pose.pose.orientation.x,m.pose.pose.orientation.y,m.pose.pose.orientation.z,m.pose.pose.orientation.w=map(float,q)
   m.twist.twist.linear.y=.3;pub.publish(m);rclpy.spin_once(n,timeout_sec=.02)
 try:
  pump(1.)
  assert rows,'No calibrated odometry'
  out=rows[-1];p=out.pose.pose.position
  np.testing.assert_allclose([p.x,p.y,p.z],base[:3,3],atol=1e-7)
  assert out.child_frame_id=='base_link'
  np.testing.assert_allclose([out.twist.twist.linear.x,out.twist.twist.linear.y,out.twist.twist.linear.z],base[:3,:3].T@np.array([0,.3,0]),atol=1e-7)
  pump(.15,True);rows.clear();pump(.3,True);assert not rows,'Delayed source refreshed odometry'
 finally:finish(process,n)


def test_gate_stop_priority_timeout_and_posture_hold():
 rclpy.init();n=Node('deployment_gate_probe');commands=[];postures=[]
 script=ROOT/'navigation/HAVEN-Planner/src/planner/plan_manage/scripts/navigation_command_gate.py'
 process=subprocess.Popen([sys.executable,str(script),'--ros-args','-p','require_stamped_leg_height:=true',
  '-r','cmd_vel_in:=/deploy_gate/request','-r','cmd_posture_in:=/deploy_gate/posture_request',
  '-r','cmd_vel_out:=/deploy_gate/out','-r','cmd_posture_out:=/deploy_gate/posture_out',
  '-r','/navigation/chassis_cmd_vel:=/deploy_gate/chassis_vel','-r','/navigation/chassis_cmd_posture:=/deploy_gate/chassis_posture',
  '-r','/navigation/stop:=/deploy_gate/stop_service','-r','/navigation/safety_stop:=/deploy_gate/stop','-r','/robot/leg_height_stamped:=/deploy_gate/leg','-r','body_pose:=/deploy_gate/odom'],
  stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 vel=n.create_publisher(Twist,'/deploy_gate/request',1);post=n.create_publisher(JointState,'/deploy_gate/posture_request',1)
 op=n.create_publisher(Odometry,'/deploy_gate/odom',1);lp=n.create_publisher(JointState,'/deploy_gate/leg',1);sp=n.create_publisher(Bool,'/deploy_gate/stop',1)
 n.create_subscription(Twist,'/deploy_gate/chassis_vel',lambda m:commands.append((m.linear.x,m.angular.z)),10)
 n.create_subscription(JointState,'/deploy_gate/chassis_posture',lambda m:postures.append(m.position[0]),10)
 def pump(seconds,stop=False,old=False,command=True,posture=True):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   m=Odometry();m.header.stamp=n.get_clock().now().to_msg();m.header.frame_id='world';m.child_frame_id='base_link';m.pose.pose.orientation.w=1.
   if old:m.header.stamp.sec-=10
   op.publish(m)
   h=JointState();h.header.stamp=n.get_clock().now().to_msg();h.header.frame_id='base_link';h.name=['leg_height'];h.position=[.2];lp.publish(h);sp.publish(Bool(data=stop))
   if command:
    cmd=Twist();cmd.linear.x=.2;cmd.angular.z=.1;vel.publish(cmd)
   if posture:
    p=JointState();p.name=['joint_height','joint_roll','joint_pitching'];p.position=[.25,0.,0.];post.publish(p)
   rclpy.spin_once(n,timeout_sec=.015)
 try:
  pump(.8);assert commands and any(v>.1 for v,w in commands)
  pump(.15,stop=True);commands.clear();pump(.15,stop=True)
  assert commands and all(v==w==0 for v,w in commands),'Watchdog lost priority to continuing commands'
  assert postures and max(postures[-5:])<=.20001,'Fault caused a rise under a beam'
  pump(.2);assert commands[-1][0]>.1
  pump(.15,old=True);commands.clear();pump(.15,old=True);assert commands and all(v==w==0 for v,w in commands)
  pump(.2);pump(.3,command=False,posture=False);commands.clear();pump(.2,command=False,posture=False)
  assert commands and all(v==w==0 for v,w in commands)
  assert postures[-1]<=.20001,'Lost command must hold low posture'
  pump(.2);client=n.create_client(Trigger,'/deploy_gate/stop_service')
  assert client.wait_for_service(timeout_sec=2.)
  future=client.call_async(Trigger.Request());pump(.2)
  assert future.done() and future.result().success
  commands.clear();pump(.2)
  assert commands and all(v==w==0 for v,w in commands),'Manual stop did not remain latched against healthy upstream commands'

 finally:finish(process,n)


def test_static_prior_refreshes_transform_but_not_expired_tf():
 rclpy.init();n=Node('deployment_prior_probe');rows=[];broadcaster=TransformBroadcaster(n)
 process=subprocess.Popen([sys.executable,str(ROOT/'navigation/HAVEN-Planner/src/planner/plan_manage/scripts/navigation_prior_bridge.py'),
  '--ros-args','-p','source_topic:=/deploy_prior/input','-r','/dynamic_obstacles/static_prior:=/deploy_prior/output'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
 pub=n.create_publisher(PointCloud2,'/deploy_prior/input',qos);n.create_subscription(PointCloud2,'/deploy_prior/output',lambda m:rows.append(m),qos)
 def pump(seconds,x=1.,transmit=True):
  end=time.monotonic()+seconds
  while time.monotonic()<end:
   if transmit:
    t=TransformStamped();t.header.stamp=(n.get_clock().now()+Duration(seconds=.1)).to_msg();t.header.frame_id='world';t.child_frame_id='deploy_map';t.transform.rotation.w=1.;t.transform.translation.x=x;broadcaster.sendTransform(t)
   rclpy.spin_once(n,timeout_sec=.02)
 try:
  pub.publish(point_cloud2.create_cloud_xyz32(Header(frame_id='deploy_map'),[[2.,0.,.6]]));pump(1.2)
  assert rows,'Prebuilt map not transformed'
  a=point_cloud2.read_points_numpy(rows[-1],field_names=('x','y','z'));np.testing.assert_allclose(a[0],[3,0,.6],atol=1e-6)
  pump(.5,x=1.5);a=point_cloud2.read_points_numpy(rows[-1],field_names=('x','y','z'));np.testing.assert_allclose(a[0],[3.5,0,.6],atol=1e-6)
  pump(.7,transmit=False);rows.clear();pump(.4,transmit=False);assert not rows,'Stale TF created fresh map evidence'
 finally:finish(process,n)
