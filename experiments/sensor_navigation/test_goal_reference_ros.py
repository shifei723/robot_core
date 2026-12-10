"""ROS integration: a changing map/world TF must update one task, not create new tasks."""
import os,signal,subprocess,sys,time,unittest
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from geometry_msgs.msg import PoseStamped,TransformStamped
from tf2_ros import TransformBroadcaster

class GoalReference(unittest.TestCase):
 def test_current_transform_stable_identity_completion_and_next_task(self):
  rclpy.init();node=rclpy.create_node('goal_reference_regression');root=Path(__file__).resolve().parents[2]
  log=open('/tmp/goal_reference_bridge_test.log','w');process=subprocess.Popen([sys.executable,str(root/'navigation/HAVEN-Planner/src/planner/plan_manage/scripts/goal_frame_bridge.py'),'--ros-args','-p','track_goal_transform:=true','-p','enable_watchdog:=false','-p','goal_refresh_period:=0.05','-p','goal_replan_period:=0.1','-p','goal_refresh_threshold:=0.02'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  broadcaster=TransformBroadcaster(node);offset=0.;goals=[];refs=[];latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
  pub=node.create_publisher(PoseStamped,'goal_in',10);done=node.create_publisher(PoseStamped,'planning/task_completed',latch)
  node.create_subscription(PoseStamped,'goal_out',lambda m:goals.append(m),10)
  node.create_subscription(PoseStamped,'planning/task_goal_reference',lambda m:refs.append(m),latch)
  def tick():
   tf=TransformStamped();tf.header.frame_id='world';tf.child_frame_id='map';tf.header.stamp=node.get_clock().now().to_msg();tf.transform.translation.x=offset;tf.transform.rotation.w=1.;broadcaster.sendTransform(tf);rclpy.spin_once(node,timeout_sec=.02)
  def until(check,seconds=6):
   end=time.monotonic()+seconds
   while not check() and time.monotonic()<end:tick()
   self.assertTrue(check())
  def spin(seconds):
   end=time.monotonic()+seconds
   while time.monotonic()<end:tick()
  try:
   until(lambda:pub.get_subscription_count()>0);spin(.3)
   goal=PoseStamped();goal.header.frame_id='map';goal.header.stamp.sec=max(1,int(time.time())-20);goal.pose.position.x=4.;goal.pose.orientation.w=1.;pub.publish(goal)
   until(lambda:len(goals)>0);identity=goals[-1].header.stamp
   self.assertAlmostEqual(goals[-1].pose.position.x,4.,places=3)
   offset=.12;until(lambda:goals and abs(goals[-1].pose.position.x-4.12)<.001)
   self.assertEqual(goals[-1].header.stamp,identity);self.assertEqual(refs[-1].header.stamp,identity)
   stop=PoseStamped();stop.header.frame_id='world';stop.header.stamp=identity;done.publish(stop);spin(.3);count=len(goals);reference_count=len(refs)
   offset=.25;spin(.4);self.assertEqual(len(goals),count);self.assertEqual(len(refs),reference_count)
   goal.pose.position.x=5.;pub.publish(goal);until(lambda:abs(goals[-1].pose.position.x-5.25)<.001)
   self.assertNotEqual(goals[-1].header.stamp,identity)
  finally:
   os.killpg(process.pid,signal.SIGINT)
   try:process.wait(timeout=5)
   except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
   log.close();node.destroy_node();rclpy.shutdown()
class OdomWatchdog(unittest.TestCase):
 def test_small_estimator_correction_is_not_a_fatal_jump_but_large_step_is(self):
  import importlib.util
  from nav_msgs.msg import Odometry
  root=Path(__file__).resolve().parents[2]
  spec=importlib.util.spec_from_file_location('tested_goal_bridge',root/'navigation/HAVEN-Planner/src/planner/plan_manage/scripts/goal_frame_bridge.py');module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
  rclpy.init();node=module.GoalFrameBridge()
  # Use a controlled ROS clock: synthetic sample times must not bypass the new age guard.
  from types import SimpleNamespace
  clock_now=[rclpy.time.Time(seconds=100)]
  node.get_clock=lambda:SimpleNamespace(now=lambda:clock_now[0])
  def sample(sec,nanosec,x):
   clock_now[0]=rclpy.time.Time(seconds=sec,nanoseconds=nanosec)
   m=Odometry();m.header.stamp.sec=sec;m.header.stamp.nanosec=nanosec;m.pose.pose.position.x=x;node._odom_callback(m)
  try:
   sample(100,0,0.);sample(100,4000000,.03);self.assertFalse(node.diverged)
   sample(100,105000000,.05);self.assertFalse(node.diverged)
   sample(100,109000000,1.);self.assertTrue(node.diverged);self.assertTrue(node.latched)
  finally:node.destroy_node();rclpy.shutdown()
if __name__=='__main__':unittest.main()
