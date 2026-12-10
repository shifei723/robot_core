#!/usr/bin/env python3
"""VINS IMU propagation -> REP-103 perception odometry, with no TF publisher.
Align z to the existing /odometry -> /odometry_base constant anchor using a
same-timestamp pair. Never re-anchor height on a new, possibly displaced frame.
"""
import math
import rclpy
from nav_msgs.msg import Odometry
from odom_to_tf import OdomToTf

class PerceptionImuBase(OdomToTf):
    def __init__(self):
        super().__init__(node_name='perception_imu_base',default_odom_topic='/imu_propagate',
                         default_out_topic='/odometry_imu_base',default_publish_tf=False)
        if self.publish_tf or self.pub is None:
            raise ValueError('Perception IMU bridge must publish odometry only, without TF')
        self.z_offset=None;self.reference_frame=None;self.reference_raw={};self.reference_base={}
        self.reference_raw_topic=self.declare_parameter('reference_raw_topic','/odometry').value
        self.reference_base_topic=self.declare_parameter('reference_base_topic','/odometry_base').value
        self.raw_reference_sub=self.create_subscription(Odometry,self.reference_raw_topic,lambda m:self.reference(m,False),20)
        self.base_reference_sub=self.create_subscription(Odometry,self.reference_base_topic,lambda m:self.reference(m,True),20)
        self.get_logger().info('Perception input: VINS /imu_propagate; direct timestamp matching; no TF published')

    def reference(self,msg,is_base):
        stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        cache=self.reference_base if is_base else self.reference_raw
        z=msg.pose.pose.position.z
        if not is_base and self.geometry is not None:
            p=msg.pose.pose.position;q=msg.pose.pose.orientation
            try:
                pose,_,_=self.geometry.base_state((p.x,p.y,p.z),(q.x,q.y,q.z,q.w),(0,0,0),(0,0,0))
                z=float(pose[2,3])
            except ValueError:return
        cache[stamp]=(msg.header.frame_id,z)
        for old in sorted(cache)[:-32]:del cache[old]
        if stamp not in self.reference_raw or stamp not in self.reference_base:return
        raw_frame,z_raw=self.reference_raw[stamp];base_frame,z_base=self.reference_base[stamp]
        offset=z_base-z_raw
        if raw_frame!=base_frame or not math.isfinite(offset):return
        first=self.z_offset is None;self.z_offset=offset;self.reference_frame=raw_frame
        if first:self.get_logger().info(f'Aligned perception height to existing base anchor: z_offset={offset:.9f} m')

    def cb(self,msg):
        if self.z_offset is None or msg.header.frame_id!=self.reference_frame:return
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        if not all(math.isfinite(v) for v in [p.x,p.y,p.z,q.x,q.y,q.z,q.w]):return
        if abs(math.sqrt(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w)-1.)>.05:return
        self.output_z_offset=self.z_offset
        super().cb(msg)

def main():
    rclpy.init();node=PerceptionImuBase()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
