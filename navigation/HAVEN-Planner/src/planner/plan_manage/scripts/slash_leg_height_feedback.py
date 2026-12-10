#!/usr/bin/env python3
"""Authoritative FK height from fresh chassis encoders, independent of visualization."""
import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float32
from leg_height_control import measure_leg_height

class HeightFeedback(Node):
    def __init__(self):
        super().__init__('slash_leg_height_feedback');self.last_stamp=-1.
        self.pub=self.create_publisher(Float32,'/robot/leg_height',1)
        self.stamped_pub=self.create_publisher(JointState,'/robot/leg_height_stamped',1)
        self.sub=self.create_subscription(JointState,'/robot_joint_states',self.receive,5)
    def receive(self,m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9;now=self.get_clock().now().nanoseconds*1e-9
        if stamp<=self.last_stamp or not -.05<=now-stamp<=.3:return
        idx={name:i for i,name in enumerate(m.name)}
        names=['left_front_joint_link','left_back_joint_link','right_front_joint_link','right_back_joint_link']
        if not all(n in idx and idx[n]<len(m.position) for n in names):return
        values=[m.position[idx[n]] for n in names]
        if not all(math.isfinite(v) for v in values):return
        height=measure_leg_height(*[math.degrees(v) for v in values])
        if not math.isfinite(height) or not .08<=height<=.45:return
        self.last_stamp=stamp;self.pub.publish(Float32(data=float(height)))
        state=JointState();state.header=m.header;state.header.frame_id='base_link'
        state.name=['leg_height'];state.position=[float(height)];self.stamped_pub.publish(state)

def main():
    rclpy.init();n=HeightFeedback()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
