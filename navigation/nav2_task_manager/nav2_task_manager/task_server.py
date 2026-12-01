import math
import os
import threading
import time
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger
import tf2_geometry_msgs  # noqa: F401
from tf2_ros import Buffer, TransformListener
from zone_interfaces.srv import GoToZone


class ZoneTaskServer(Node):
    def __init__(self):
        super().__init__('zone_task_server')

        # 多线程回调组：保证阻塞等待导航完成时仍能响应 /cancel_nav、里程计和 TF
        self.cb_group = ReentrantCallbackGroup()

        _robot_core = os.environ.get('ROBOT_CORE', '/data/robot_core')
        default_yaml = os.path.join(_robot_core, 'navigation', 'rviz2_zone_plugin', 'locations.yaml')
        self.declare_parameter('yaml_path', default_yaml)
        self.declare_parameter('nav_backend', 'auto')  # auto | haven | nav2
        self.declare_parameter('haven_goal_topic', '/goal_pose')
        self.declare_parameter('haven_odom_topic', '/odometry_base')
        self.declare_parameter('haven_world_frame', 'world')
        self.declare_parameter('arrival_radius', 0.40)
        self.declare_parameter('arrival_speed', 0.25)
        self.declare_parameter('haven_timeout', 300.0)

        self.yaml_path = self.get_parameter('yaml_path').value
        self.nav_backend = self.get_parameter('nav_backend').value
        self.haven_goal_topic = self.get_parameter('haven_goal_topic').value
        self.haven_odom_topic = self.get_parameter('haven_odom_topic').value
        self.haven_world_frame = self.get_parameter('haven_world_frame').value
        self.arrival_radius = float(self.get_parameter('arrival_radius').value)
        self.arrival_speed = float(self.get_parameter('arrival_speed').value)
        self.haven_timeout = float(self.get_parameter('haven_timeout').value)

        # 服务：/go_to_zone 与 /cancel_nav
        self.srv = self.create_service(
            GoToZone, 'go_to_zone', self.execute_nav_task, callback_group=self.cb_group)
        self.cancel_srv = self.create_service(
            Trigger, 'cancel_nav', self.handle_cancel_nav, callback_group=self.cb_group)

        # HAVEN-Planner 接口（目标点发布、里程计到达判定、TF 转换、零速急停）
        self.goal_pub = self.create_publisher(PoseStamped, self.haven_goal_topic, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._odom_lock = threading.Lock()
        self._last_odom = None
        self.create_subscription(
            Odometry, self.haven_odom_topic, self._on_odom, 10, callback_group=self.cb_group)

        # Nav2 检测/客户端（按需使用，不在 auto 模式下阻塞启动）
        self._nav2_probe = ActionClient(
            self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group)
        self.navigator = None
        if self.nav_backend == 'nav2':
            self.navigator = BasicNavigator()
            self.get_logger().info('等待 Nav2 激活...')
            self.navigator.waitUntilNav2Active(localizer='bt_navigator')

        self._cancel_event = threading.Event()
        self._active_mode = None

        self.get_logger().info(
            f'=== 区域导航服务已就绪 (backend={self.nav_backend}, yaml={self.yaml_path}) ===')

    def _on_odom(self, msg: Odometry):
        with self._odom_lock:
            self._last_odom = msg

    def _get_odom(self):
        with self._odom_lock:
            return self._last_odom

    def load_locations(self):
        if not os.path.exists(self.yaml_path):
            self.get_logger().error(f'找不到 YAML 文件: {self.yaml_path}')
            return {}
        with open(self.yaml_path, 'r') as f:
            data = yaml.safe_load(f)
            return data.get('zones', {}) if data else {}

    def _select_backend(self):
        if self.nav_backend in ('haven', 'nav2'):
            return self.nav_backend
        if self._nav2_probe.server_is_ready():
            return 'nav2'
        return 'haven'

    def _stop_haven(self):
        odom = self._get_odom()
        if odom is not None:
            stop_goal = PoseStamped()
            stop_goal.header.stamp = self.get_clock().now().to_msg()
            stop_goal.header.frame_id = odom.header.frame_id or self.haven_world_frame
            stop_goal.pose = odom.pose.pose
            stop_goal.pose.position.z = 0.0
            self.goal_pub.publish(stop_goal)
        self.cmd_vel_pub.publish(Twist())

    def handle_cancel_nav(self, request, response):
        del request
        self._cancel_event.set()
        if self._active_mode == 'nav2' and self.navigator is not None:
            try:
                self.navigator.cancelTask()
            except Exception as exc:
                self.get_logger().warn(f'Nav2 取消异常: {exc}')
        else:
            self._stop_haven()
        response.success = True
        response.message = '已发送导航取消指令'
        self.get_logger().info('==> 收到 /cancel_nav，已中止当前导航')
        return response

    def execute_nav_task(self, request, response):
        zone_name = request.zone_name
        self.get_logger().info(f'==> 收到任务：前往 [{zone_name}]')
        self._cancel_event.clear()

        locations = self.load_locations()
        if zone_name not in locations:
            response.success = False
            response.message = f"错误：地图数据库中不存在区域 '{zone_name}'"
            self.get_logger().warn(response.message)
            return response

        pose_data = locations[zone_name]
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = float(pose_data['x'])
        goal_pose.pose.position.y = float(pose_data['y'])
        goal_pose.pose.position.z = 0.0
        goal_pose.pose.orientation.z = float(pose_data['z'])
        goal_pose.pose.orientation.w = float(pose_data['w'])

        mode = self._select_backend()
        self._active_mode = mode
        if mode == 'nav2':
            return self._execute_nav2(zone_name, goal_pose, response)
        return self._execute_haven(zone_name, goal_pose, response)

    def _execute_haven(self, zone_name: str, goal_pose: PoseStamped, response):
        if self._get_odom() is None:
            response.success = False
            response.message = f'失败：HAVEN 里程计 {self.haven_odom_topic} 尚未就绪'
            self.get_logger().error(response.message)
            return response

        # 发到 /goal_pose，由 HAVEN-Planner 的 goal_frame_bridge.py 转成 world 并喂给规划器
        self.goal_pub.publish(goal_pose)

        # 本地也算一份 world 系坐标用于到达判据
        gx, gy = goal_pose.pose.position.x, goal_pose.pose.position.y
        try:
            tf_goal = self.tf_buffer.transform(
                goal_pose, self.haven_world_frame, timeout=Duration(seconds=0.3))
            gx = tf_goal.pose.position.x
            gy = tf_goal.pose.position.y
        except Exception as exc:
            self.get_logger().warn(
                f'map->{self.haven_world_frame} TF 不可用 ({exc})，按原坐标监控到达')

        self.get_logger().info(
            f'HAVEN-Planner 导航中: [{zone_name}] -> {self.haven_world_frame}({gx:.2f}, {gy:.2f})')

        deadline = time.time() + self.haven_timeout
        while rclpy.ok():
            if self._cancel_event.is_set():
                self._stop_haven()
                response.success = False
                response.message = f'已取消前往 [{zone_name}]'
                return response

            odom = self._get_odom()
            if odom is not None:
                dx = odom.pose.pose.position.x - gx
                dy = odom.pose.pose.position.y - gy
                dist = math.hypot(dx, dy)
                vx = odom.twist.twist.linear.x
                vy = odom.twist.twist.linear.y
                speed = math.hypot(vx, vy)
                if dist <= self.arrival_radius and speed <= self.arrival_speed:
                    response.success = True
                    response.message = f'成功：机器人已到达 [{zone_name}]'
                    return response

            if time.time() > deadline:
                self._stop_haven()
                response.success = False
                response.message = f'失败：前往 [{zone_name}] 超时'
                return response

            time.sleep(0.1)

        response.success = False
        response.message = '节点退出，导航中止'
        return response

    def _execute_nav2(self, zone_name: str, goal_pose: PoseStamped, response):
        if self.navigator is None:
            self.navigator = BasicNavigator()
        self.navigator.goToPose(goal_pose)

        while not self.navigator.isTaskComplete():
            if self._cancel_event.is_set():
                self.navigator.cancelTask()
                response.success = False
                response.message = f'已取消前往 [{zone_name}]'
                return response
            time.sleep(0.1)

        result = self.navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            response.success = True
            response.message = f'成功：机器人已到达 [{zone_name}]'
        elif result == TaskResult.CANCELED:
            response.success = False
            response.message = f'警告：前往 [{zone_name}] 的任务被强行取消'
        elif result == TaskResult.FAILED:
            response.success = False
            response.message = f'失败：无法到达 [{zone_name}] (可能遇到死胡同或被卡死)'
        else:
            response.success = False
            response.message = '未知错误'
        return response


def main(args=None):
    rclpy.init(args=args)
    node = ZoneTaskServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
