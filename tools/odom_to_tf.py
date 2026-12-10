#!/usr/bin/env python3
"""VINS IMU odometry -> physical robot base odometry and TF.

With calibration_file, compose the complete IMU/camera/robot SE(3), including
mounting translation, lever-arm velocity and covariance. The calibrated output
follows ROS Odometry: both linear and angular twist are expressed in base_link.
Only the legacy rotation-only adapter retains world-linear compatibility.

Without calibration_file the historical rotation-only adapter remains available
for old camera-only experiments. The 336L mapping/navigation entry points always
provide a serial-checked calibration and a shared physical mount configuration.

Reject stale/reordered source timestamps. Initial z may be anchored once from
fresh joint FK; subsequent VINS vertical motion is preserved. No ground truth or
commanded height is substituted for physical measurements.
"""
import math
import copy
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster
import numpy as np
from scipy.spatial.transform import Rotation
from navigation_geometry import Geometry
from input_freshness import FreshInput

# body(光学系 x右 y下 z前) → base_link(REP-103 x前 y左 z上) 的纯旋转:
# base 的三轴在 body 中依次是 z、-x、-y。四元数按 (x,y,z,w) 排列。
Q_BODY_BASE = (0.5, -0.5, 0.5, 0.5)


def quat_mul(a, b):
    """四元数乘 a⊗b，分量顺序均为 (x,y,z,w)。"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def body_twist_to_base(twist):
    """Keep legacy world-linear velocity; rotate body angular velocity/cross covariance.

    Base axes in optical body coordinates are (z, -x, -y). The origins
    coincide, so no lever-arm term is needed. Do not mutate input messages.
    """
    out = copy.deepcopy(twist)
    omega = twist.twist.angular
    out.twist.angular.x, out.twist.angular.y, out.twist.angular.z = omega.z, -omega.x, -omega.y
    indices, signs = (0, 1, 2, 5, 3, 4), (1, 1, 1, 1, -1, -1)
    out.covariance = [signs[i]*signs[j]*twist.covariance[6*indices[i]+indices[j]]
                      for i in range(6) for j in range(6)]
    return out


class OdomToTf(Node):
    def __init__(self, node_name="odom_to_tf", default_odom_topic="/odometry",
                 default_out_topic="/odometry_base", default_publish_tf=True):
        super().__init__(node_name)
        topic = self.declare_parameter('odom_topic', default_odom_topic).value
        # 置空则不做重定向，退回“原样转发 body”的行为
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        out_topic = self.declare_parameter('out_topic', default_out_topic).value
        calibration = self.declare_parameter('calibration_file', '').value
        self.geometry = None
        if calibration:
            xyz = self.declare_parameter('base_camera_xyz', [.096, 0., .290]).value
            q = self.declare_parameter('base_camera_quaternion', [0., 0., 0., 1.]).value
            self.geometry = Geometry.load(calibration, xyz, q)
            signature=self.declare_parameter('geometry_signature',self.geometry.signature).value
            if signature!=self.geometry.signature:raise ValueError('Calibration/mount changed: regenerate geometry parameters')
        self.input_guard = FreshInput(self.declare_parameter('max_source_age', .3).value)
        # 手持步行 < 2 m/s，快跑 ~4 m/s；取 5 m/s 作为“物理上不可能”的判定线
        self.max_speed = self.declare_parameter('max_speed', 5.0).value
        # 发散判定的最小评估时间窗(s)。高频里程计(如 200Hz 的 /imu_propagate)下
        # 逐帧 dt≈5ms，优化修正的 mm~cm 级微跳会把瞬时速度冲破阈值造成误判发散；
        # 累计到该窗口再评估速度，可避免误锁又不削弱对真实发散(持续高速)的保护。
        self.min_speed_dt = self.declare_parameter('min_speed_dt', 0.05).value
        # VINS 的 world 原点位于启动时的 IMU，z≈0；导航规划器则要求
        # base_link.z 表示相对地面的机体高度。正值时把首帧 z 锚定到该高度，
        # 仅改变坐标原点，不改变后续垂向位移；负值保持原始行为。
        self.initial_base_height = self.declare_parameter(
            'initial_base_height', -1.0).value
        self.leg_height_topic = self.declare_parameter(
            'leg_height_topic', '/robot/leg_height').value
        self.base_wheel_offset = float(self.declare_parameter(
            'base_wheel_offset', 0.0322).value)
        # 默认严格使用 VINS 的真实 z（悬空调腿或上下坡时不歪曲相机与点云空间位置）；
        # 仅在平地落地需要用底盘腿高消除 VIO 垂直漂移时，才动态设为 true。
        self.use_leg_height_z = bool(self.declare_parameter(
            'use_leg_height_z', False).value)
        self.add_on_set_parameters_callback(self._on_param_set)
        self.anchor_from_leg_height = bool(self.declare_parameter('anchor_from_leg_height', False).value)
        self.use_stamped_leg_height = bool(self.declare_parameter('use_stamped_leg_height',False).value)
        self.latest_leg_height = None
        self.latest_leg_height_time = 0.0
        self.initial_input_z = None
        self.output_z_offset = None
        self.publish_tf = self.declare_parameter("publish_tf", default_publish_tf).value
        self.br = TransformBroadcaster(self) if self.publish_tf else None
        # VINS 用默认 QoS(reliable) 发布；队列给大些防丢
        qos = QoSProfile(depth=50,
                         reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.pub = (self.create_publisher(Odometry, out_topic, qos)
                    if self.base_frame else None)
        self.create_subscription(Odometry, topic, self.cb, qos)
        if self.use_stamped_leg_height:
            self.create_subscription(JointState,'/robot/leg_height_stamped',self._stamped_leg_height_cb,1)
        elif self.base_frame and self.leg_height_topic:
            self.create_subscription(
                Float32, self.leg_height_topic, self._leg_height_cb, 10)
        self.count = 0
        self.prev = None      # (t, x, y, z)
        self.diverged = False
        if self.base_frame:
            self.get_logger().info(
                f'odom_to_tf: {topic} → TF + {out_topic}'
                f' (base={self.base_frame}, 姿态已转成 REP-103;'
                f' 发散阈值 {self.max_speed} m/s;'
                f' 初始高度 {self.initial_base_height if self.initial_base_height >= 0 else "原始z"})')
        else:
            self.get_logger().info(f'odom_to_tf: {topic} → TF 原样转发'
                                  f' (发散阈值 {self.max_speed} m/s)')

    def _on_param_set(self, params):
        from rcl_interfaces.msg import SetParametersResult
        for p in params:
            if p.name == 'use_leg_height_z':
                self.use_leg_height_z = bool(p.value)
        return SetParametersResult(successful=True)

    def _stamped_leg_height_cb(self,msg):
        if msg.header.frame_id!='base_link' or msg.name!=['leg_height'] or len(msg.position)!=1:return
        source=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        age=self.get_clock().now().nanoseconds*1e-9-source
        h=float(msg.position[0])
        if not -.05<=age<=.3 or not math.isfinite(h) or not .08<=h<=.45:return
        self.latest_leg_height=h;self.latest_leg_height_time=time.monotonic()-max(0.,age)

    def _leg_height_cb(self, msg):
        h = float(msg.data)
        if math.isfinite(h) and 0.08 <= h <= 0.45:
            self.latest_leg_height = h
            self.latest_leg_height_time = time.monotonic()

    def cb(self, msg):
        if self.diverged:
            return
        if self.anchor_from_leg_height and self.initial_input_z is None:
            if self.latest_leg_height is None or time.monotonic()-self.latest_leg_height_time>.5:return
            self.initial_base_height=self.latest_leg_height+self.base_wheel_offset
        # Reject delayed/reordered poses before refreshing any state or TF.
        t_source = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if not self.input_guard.accept(t_source, self.get_clock().now().nanoseconds*1e-9):
            return
        qin = msg.pose.pose.orientation
        pin = msg.pose.pose.position
        if not all(math.isfinite(v) for v in (pin.x,pin.y,pin.z,qin.x,qin.y,qin.z,qin.w)) or abs(math.sqrt(qin.x**2+qin.y**2+qin.z**2+qin.w**2)-1.)>.05:
            return
        if self.geometry is not None:
            source_q = (qin.x,qin.y,qin.z,qin.w)
            lin=msg.twist.twist.linear;ang=msg.twist.twist.angular
            twb,velocity,omega=self.geometry.base_state((pin.x,pin.y,pin.z),source_q,
                (lin.x,lin.y,lin.z),(ang.x,ang.y,ang.z))
            if not np.isfinite(velocity).all() or not np.isfinite(omega).all():return
            msg=copy.deepcopy(msg)
            msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=map(float,twb[:3,3])
            qq=Rotation.from_matrix(twb[:3,:3]).as_quat()
            msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=map(float,qq)
            velocity=twb[:3,:3].T@velocity
            msg.twist.twist.linear.x,msg.twist.twist.linear.y,msg.twist.twist.linear.z=map(float,velocity)
            msg.twist.twist.angular.x,msg.twist.twist.angular.y,msg.twist.twist.angular.z=map(float,omega)
            for field,jac in [('pose',self.geometry.pose_jacobian(source_q)),('twist',self.geometry.base_velocity_jacobian(source_q))]:
                value=getattr(msg,field)
                cov=np.asarray(value.covariance).reshape(6,6)
                value.covariance=list(map(float,(jac@cov@jac.T).ravel()))
        p = msg.pose.pose.position
        t_now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.initial_input_z is None:
            self.initial_input_z = p.z
        if (self.use_leg_height_z and self.base_frame
                and self.latest_leg_height is not None
                and (time.monotonic() - self.latest_leg_height_time) < 0.5):
            out_z = self.latest_leg_height + self.base_wheel_offset
        else:
            out_z = (p.z + self.output_z_offset if self.output_z_offset is not None else
                     (p.z - self.initial_input_z + self.initial_base_height
                      if self.initial_base_height >= 0.0 else p.z))
        if self.max_speed > 0:
            if self.prev is None:
                self.prev = (t_now, p.x, p.y, p.z)
            else:
                dt = t_now - self.prev[0]
                # 仅在累计时间窗 >= min_speed_dt 时评估一次速度并推进参考点，
                # 避免高频输入下单帧微跳被误判为发散（见 min_speed_dt 说明）。
                if dt >= self.min_speed_dt:
                    dist = math.dist((p.x, p.y, p.z), self.prev[1:])
                    if dist / dt > self.max_speed:
                        self.diverged = True
                        self.get_logger().error(
                            f'里程计已发散: {dist / dt:.1f} m/s '
                            f'(位置 {p.x:.1f},{p.y:.1f},{p.z:.1f})。'
                            f'停止转发 TF 以保护下游建图。'
                            f'原因通常是相机长时间静止（VIO 无零速约束），'
                            f'请重启并全程手持移动。')
                        return
                    self.prev = (t_now, p.x, p.y, p.z)

        q = msg.pose.pose.orientation
        child, quat = msg.child_frame_id, (q.x, q.y, q.z, q.w)
        if self.base_frame:
            # 与 body 同原点，所以只右乘旋转、平移保持不变
            child, quat = self.base_frame, (quat if self.geometry is not None else quat_mul(quat, Q_BODY_BASE))

        t = TransformStamped()
        t.header = msg.header
        t.child_frame_id = child
        t.transform.translation.x = p.x
        t.transform.translation.y = p.y
        t.transform.translation.z = out_z
        t.transform.rotation.x = quat[0]
        t.transform.rotation.y = quat[1]
        t.transform.rotation.z = quat[2]
        t.transform.rotation.w = quat[3]
        if self.br is not None:
            self.br.sendTransform(t)

        if self.pub is not None:
            out = Odometry()
            out.header = msg.header
            out.child_frame_id = child
            out.pose.pose.position.x = p.x
            out.pose.pose.position.y = p.y
            out.pose.pose.position.z = out_z
            out.pose.pose.orientation = t.transform.rotation
            out.pose.covariance = msg.pose.covariance
            out.twist = msg.twist if self.geometry is not None else body_twist_to_base(msg.twist)  # calibrated: both base; legacy: world linear / base angular
            self.pub.publish(out)

        self.count += 1
        if self.count == 1:
            self.get_logger().info(
                f'首帧已转发: {msg.header.frame_id} → {child}'
                f' (输入z={p.z:.3f}, 输出z={out_z:.3f})')


def main():
    rclpy.init()
    node = OdomToTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
