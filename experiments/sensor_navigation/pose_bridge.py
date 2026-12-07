#!/usr/bin/env python3
"""FLU-IMU VINS adapter for the simulated calibration, using joint encoders only for initial z origin."""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Float32
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster,StaticTransformBroadcaster
from scipy.spatial.transform import Rotation
from calibration import R_BC,LEFT,RIGHT
class Bridge(Node):
    def __init__(self):
        super().__init__('sensor_sim_vio_bridge');self.leg=None;self.offset=None;self.reference=None;self.count=0
        self.pub=self.create_publisher(Odometry,'/odometry_base',100);self.tf=TransformBroadcaster(self);self.static=StaticTransformBroadcaster(self)
        self.create_subscription(Float32,'/robot/leg_height',lambda m:setattr(self,'leg',float(m.data)),20)
        self.create_subscription(Odometry,'/imu_propagate',self.pose,400)
        transforms=[]
        for name,position in [('camera_left_optical',LEFT),('camera_right_optical',RIGHT)]:
            t=TransformStamped();t.header.frame_id='base_link';t.child_frame_id=name;t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=map(float,position)
            q=Rotation.from_matrix(R_BC).as_quat();t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=map(float,q);transforms.append(t)
        self.static.sendTransform(transforms)
    def pose(self,m):
        if self.leg is None:return
        p=m.pose.pose.position;t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if not all(math.isfinite(v) for v in [p.x,p.y,p.z]):return
        if self.reference and t-self.reference[0]>=.1:
            if math.dist([p.x,p.y,p.z],self.reference[1:])/(t-self.reference[0])>5.:
                self.get_logger().error('VIO motion exceeded guard; rejecting pose');return
            self.reference=(t,p.x,p.y,p.z)
        if self.reference is None:self.reference=(t,p.x,p.y,p.z)
        if self.offset is None:
            self.offset=self.leg+.0322-p.z;self.get_logger().info(f'Initial z frame anchored by joint FK, offset={self.offset:.4f}')
        m.header.frame_id='world';m.child_frame_id='base_link';m.pose.pose.position.z+=self.offset;self.pub.publish(m)
        tr=TransformStamped();tr.header=m.header;tr.child_frame_id='base_link';tr.transform.translation.x=p.x;tr.transform.translation.y=p.y;tr.transform.translation.z=p.z;tr.transform.rotation=m.pose.pose.orientation;self.tf.sendTransform(tr);self.count+=1
rclpy.init();n=Bridge()
try:rclpy.spin(n)
finally:n.destroy_node();rclpy.shutdown()
