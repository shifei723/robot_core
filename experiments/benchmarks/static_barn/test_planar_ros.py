"""The real planner/controller must navigate a plane without any leg input/output."""
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from ament_index_python.packages import get_package_prefix,get_package_share_directory
from geometry_msgs.msg import PoseStamped,Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32


def test_planar_goal_initialization_and_disabled_height_command(tmp_path):
    rclpy.init();node=rclpy.create_node('planar_regression_fixture');processes=[];logs=[]
    prefix=Path(get_package_prefix('haven_planner'))/'lib/haven_planner'
    config=Path(get_package_share_directory('haven_planner'))/'config/planner.yaml'
    common=['--ros-args']
    commands=[
      [str(prefix/'haven_planner_node'),*common,'--params-file',str(config),'-p','use_sim_time:=false','-p','manager.wheel_grid_trajectory:=true','-p','manager.execution_height_min:=0.249','-p','manager.execution_height_max:=0.251','-p','grid_map.height_min:=0.249','-p','grid_map.height_max:=0.251','-p','optimization.height_nominal:=0.25','-p','grid_map.world_bound_enable:=false'],
      [str(prefix/'closed_loop_controller'),*common,'-p','height_command_enabled:=false','-p','height_safety_enabled:=false','-p','dynamic_prediction:="off"','-p','static_spatial_tracking:=false','-p','max_vy:=0.0']]
    goals=[];height=[];velocity=[]
    latch=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(PoseStamped,'/planning/task_goal',goals.append,latch)
    node.create_subscription(Float32,'/leg_height_cmd',height.append,10)
    node.create_subscription(Twist,'/cmd_vel',velocity.append,10)
    odom=node.create_publisher(Odometry,'/body_pose',10)
    goal=node.create_publisher(PoseStamped,'/move_base_simple/goal',10)
    try:
        for i,command in enumerate(commands):
            log=(tmp_path/f'node_{i}.log').open('w');logs.append(log)
            processes.append(subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        begin=time.monotonic();sent=False
        while time.monotonic()-begin<7:
            assert all(p.poll() is None for p in processes),'planner/controller exited'
            stamp=node.get_clock().now().to_msg();m=Odometry();m.header.stamp=stamp;m.header.frame_id='world';m.pose.pose.position.z=.25;m.pose.pose.orientation.w=1.;odom.publish(m)
            if time.monotonic()-begin>1.5 and goal.get_subscription_count()>0 and not sent:
                m=PoseStamped();m.header.stamp=stamp;m.header.frame_id='world';m.pose.position.x=1.;m.pose.orientation.w=1.;goal.publish(m);sent=True
            rclpy.spin_once(node,timeout_sec=.02)
            if goals and any(v.linear.x>.01 for v in velocity) and time.monotonic()-begin>3:break
        assert goals,'No canonical task goal was published'
        assert abs(goals[-1].pose.position.z-.25)<1e-6,'Goal must inherit the fixed measured base height without leg feedback'
        assert any(v.linear.x>.01 for v in velocity),'Planar motion must work with height commands disabled'
        assert not height,'A planar benchmark must not emit leg commands'
    finally:
        for process in processes:
            if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
        for process in processes:
            try:process.wait(timeout=4)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()
