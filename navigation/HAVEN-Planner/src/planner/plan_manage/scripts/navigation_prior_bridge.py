#!/usr/bin/env python3
"""Transform a prebuilt obstacle map into the continuous planning frame.

Map updates and current map/world TF are handled independently of dynamic
candidate detection. Cached geometry is reused; an old/unavailable dynamic TF
never receives a fresh application heartbeat.
"""
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile,DurabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from scipy.spatial.transform import Rotation
from tf2_ros import Buffer,TransformListener

class PriorBridge(Node):
    def __init__(self):
        super().__init__('navigation_prior_bridge')
        self.target=self.declare_parameter('target_frame','world').value
        self.future_tolerance=float(self.declare_parameter('map_tf_future_tolerance',.2).value)
        if not 0<=self.future_tolerance<=.5:raise ValueError('Invalid map TF tolerance')
        source=self.declare_parameter('source_topic','/cloud_obstacles').value
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.points=None;self.source=None;self.cached=None;self.last_transform=None
        self.qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub=self.create_publisher(PointCloud2,'/dynamic_obstacles/static_prior',self.qos)
        self.sub=self.create_subscription(PointCloud2,source,self.cloud,self.qos)
        self.timer=self.create_timer(.25,self.tick)
    def cloud(self,m):
        if not m.header.frame_id or m.width*m.height>2000000:return
        try:
            a=point_cloud2.read_points_numpy(m,field_names=('x','y','z'),skip_nans=True).reshape(-1,3)
            if not len(a):return
            self.points=a.copy();self.source=m.header.frame_id;self.cached=None
        except (ValueError,AssertionError):return
    def tick(self):
        if self.points is None:return
        t=np.eye(4)
        if self.source!=self.target:
            try:
                transform=self.buffer.lookup_transform(self.target,self.source,Time())
                stamp=transform.header.stamp.sec+transform.header.stamp.nanosec*1e-9
                age=self.get_clock().now().nanoseconds*1e-9-stamp
                if stamp!=0 and not -self.future_tolerance<=age<=.5:return
                q=transform.transform.rotation;p=transform.transform.translation
                v=np.array([q.x,q.y,q.z,q.w,p.x,p.y,p.z])
                if not np.isfinite(v).all() or abs(np.linalg.norm(v[:4])-1)>.01:return
                t[:3,:3]=Rotation.from_quat(v[:4]).as_matrix();t[:3,3]=v[4:]
            except Exception:return
        if self.cached is None or not np.allclose(t,self.last_transform,atol=1e-6,rtol=0):
            points=self.points@t[:3,:3].T+t[:3,3]
            self.cached=point_cloud2.create_cloud_xyz32(Header(frame_id=self.target),points.astype(np.float32))
            self.last_transform=t
        self.cached.header.stamp=self.get_clock().now().to_msg();self.pub.publish(self.cached)

def main():
    rclpy.init();n=PriorBridge()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
