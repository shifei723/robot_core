#!/usr/bin/env python3
"""Single navigation actuator outlet. Input requests never go directly to the chassis.

The watchdog heartbeat must be fresh and false; odometry must be fresh by source
and receipt time. A fault stops translation/turning and retains the lower of the
last commanded posture and the latest measured height. It never requests a blind
rise on timeout. No ROS node is constructed on import, so GateState can be tested.
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool,Float32,String
from std_srvs.srv import Trigger


class GateState:
    def __init__(self,require_leg=True):
        self.require_leg=require_leg;self.odom_source=self.odom_receipt=-math.inf
        self.watchdog_time=self.cmd_time=self.leg_time=-math.inf
        self.stop=True;self.v=self.w=0.;self.height=None;self.measured_height=None
        self.last_clock=None;self.hold_height=None

    def odometry(self,stamp,now,frame,finite=True):
        if not finite or frame!='world' or not math.isfinite(stamp) or not -.05<=now-stamp<=.5:
            self.odom_receipt=-math.inf;return
        if stamp<=self.odom_source:return
        self.odom_source=stamp;self.odom_receipt=now

    def command(self,v,w,now):
        if not math.isfinite(v) or not math.isfinite(w):
            self.cmd_time=-math.inf;return
        self.v=v;self.w=w;self.cmd_time=now

    def state(self,now):
        if self.last_clock is not None and now<self.last_clock-.05:
            self.odom_source=self.odom_receipt=self.watchdog_time=self.cmd_time=self.leg_time=-math.inf
            self.stop=True
        self.last_clock=now
        if self.stop or not 0<=now-self.watchdog_time<=.3:return 'WATCHDOG_STOP'
        if not (0<=now-self.odom_receipt<=.5 and -.05<=now-self.odom_source<=.5):return 'WAIT_ODOM'
        if self.require_leg and not 0<=now-self.leg_time<=.5:return 'WAIT_LEG_FEEDBACK'
        if not 0<=now-self.cmd_time<=.2:return 'COMMAND_TIMEOUT'
        return 'READY'

    def output(self,now):
        state=self.state(now);height=self.height
        if state=='READY':self.hold_height=None
        elif height is not None:
            if self.hold_height is None:
                self.hold_height=max(.14,min(height,self.measured_height)) if self.measured_height is not None else height
            height=self.hold_height
        return (self.v,self.w,height,state) if state=='READY' else (0.,0.,height,state)


class NavigationCommandGate(Node):
    def __init__(self):
        super().__init__('navigation_command_gate')
        self.core=GateState(self.declare_parameter('require_leg_feedback',True).value)
        self.manual_stop=False
        self.stamped_leg=self.declare_parameter('require_stamped_leg_height',False).value
        self.stop_service=self.create_service(Trigger,'/navigation/stop',self.stop_navigation)
        self.max_v=float(self.declare_parameter('max_vx',.3).value)
        self.max_w=float(self.declare_parameter('max_vyaw',.5).value)
        if not 0<self.max_v<=1 or not 0<self.max_w<=2:raise ValueError('Invalid actuator limits')
        self.vel=self.create_publisher(Twist,'cmd_vel_out',1)
        self.chassis_vel=self.create_publisher(Twist,'/navigation/chassis_cmd_vel',1)
        self.posture=self.create_publisher(JointState,'cmd_posture_out',1)
        self.chassis_posture=self.create_publisher(JointState,'/navigation/chassis_cmd_posture',1)
        self.status=self.create_publisher(String,'/navigation/command_gate/state',1)
        self.create_subscription(Twist,'cmd_vel_in',self.command,1)
        self.create_subscription(JointState,'cmd_posture_in',self.posture_command,1)
        self.create_subscription(Bool,'/navigation/safety_stop',self.watchdog,1)
        self.create_subscription(Odometry,'body_pose',self.odometry,qos_profile_sensor_data)
        self.create_subscription(JointState,'/robot/leg_height_stamped',self.stamped_height,1) if self.stamped_leg else self.create_subscription(Float32,'/robot/leg_height',self.leg,1)
        self.timer=self.create_timer(.02,self.tick)

    def seconds(self):return self.get_clock().now().nanoseconds*1e-9
    def command(self,m):
        if not math.isfinite(m.linear.x) or not math.isfinite(m.angular.z):
            self.core.command(math.nan,math.nan,self.seconds());return
        self.core.command(max(0.,min(m.linear.x,self.max_v)),max(-self.max_w,min(m.angular.z,self.max_w)),self.seconds())
    def stop_navigation(self,request,response):
        self.manual_stop=True;self.core.stop=True;self.tick()
        response.success=True;response.message='Navigation stopped; posture held. Restart the navigation gate to resume.'
        return response
    def watchdog(self,m):self.core.stop=m.data or self.manual_stop;self.core.watchdog_time=self.seconds()
    def odometry(self,m):
        p=m.pose.pose.position;q=m.pose.pose.orientation
        finite=all(math.isfinite(v) for v in [p.x,p.y,p.z,q.x,q.y,q.z,q.w]) and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.1
        self.core.odometry(m.header.stamp.sec+m.header.stamp.nanosec*1e-9,self.seconds(),m.header.frame_id,finite)
    def stamped_height(self,m):
        source=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if m.header.frame_id!='base_link' or m.name!=['leg_height'] or len(m.position)!=1 or not -.05<=self.seconds()-source<=.3 or source<=self.core.leg_time:return
        if math.isfinite(m.position[0]) and .08<=m.position[0]<=.45:
            self.core.measured_height=m.position[0];self.core.leg_time=source
    def leg(self,m):
        if math.isfinite(m.data) and .08<=m.data<=.45:
            self.core.measured_height=float(m.data);self.core.leg_time=self.seconds()
    def posture_command(self,m):
        if len(m.name)!=len(m.position):return
        values=dict(zip(m.name,m.position))
        if not all(k in values and math.isfinite(values[k]) for k in ['joint_height','joint_roll','joint_pitching']):return
        self.core.height=max(.14,min(.36,values['joint_height']))
    def tick(self):
        v,w,h,state=self.core.output(self.seconds());msg=Twist();msg.linear.x=v;msg.angular.z=w;self.vel.publish(msg);self.chassis_vel.publish(msg)
        if h is not None:
            p=JointState();p.header.stamp=self.get_clock().now().to_msg();p.name=['joint_height','joint_roll','joint_pitching'];p.position=[h,0.,0.];self.posture.publish(p);self.chassis_posture.publish(p)
        self.status.publish(String(data=state))


def main():
    rclpy.init();n=NavigationCommandGate()
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    finally:
        try:
            n.vel.publish(Twist());n.chassis_vel.publish(Twist())
        except Exception:pass # The chassis has a separate navigation-command timeout.
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
