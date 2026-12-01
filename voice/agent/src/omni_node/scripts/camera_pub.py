#!/usr/bin/env python3
"""
相机图像发布节点

功能：
1. auto 模式下优先检测 /camera/color/image_raw 是否已有发布者（如 orbbec_camera）；
   若存在则直接订阅并按 fps 限频、转为 rgb8（宽高偶数）转发到 /vision/image，避免抢占 USB 设备。
2. 若无 ROS 图像源，则回退通过 OpenCV 打开 USB 相机（/dev/video0）采集并发布到 /vision/image。
"""

import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from sensor_msgs.msg import Image


class CameraPubNode(Node):
    """相机图像采集或话题转发节点，发布 /vision/image（rgb8，宽高偶数）。"""

    def __init__(self):
        super().__init__("camera_pub_node")

        self.declare_parameter("image_topic", "/vision/image")
        self.declare_parameter("source_mode", "auto")  # auto | ros | uvc
        self.declare_parameter("source_topic", "/camera/color/image_raw")
        self.declare_parameter("camera_index", 0)
        self.declare_parameter("width", 640)
        self.declare_parameter("height", 480)
        self.declare_parameter("fps", 2.0)

        self.image_topic = self.get_parameter("image_topic").value
        self.source_mode = self.get_parameter("source_mode").value
        self.source_topic = self.get_parameter("source_topic").value
        self.camera_index = self.get_parameter("camera_index").value
        self.width = self.get_parameter("width").value
        self.height = self.get_parameter("height").value
        self.fps = float(self.get_parameter("fps").value)

        img_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
            depth=1,
        )
        self.image_pub = self.create_publisher(Image, self.image_topic, img_qos)
        self.cap = None
        self.sub = None
        self.frame_count = 0
        self._min_interval = 1.0 / max(0.1, self.fps)
        self._last_pub_time = 0.0

        use_ros = self.source_mode == "ros"
        if self.source_mode == "auto":
            # 给 DDS 一点发现时间，检测 orbbec_camera 是否已在发布
            deadline = time.monotonic() + 1.5
            while time.monotonic() < deadline:
                if self.count_publishers(self.source_topic) > 0:
                    use_ros = True
                    break
                time.sleep(0.1)

        if use_ros:
            self.sub = self.create_subscription(
                Image, self.source_topic, self._on_ros_image, img_qos)
            self.get_logger().info(
                f"CameraPub ready (ROS relay) | {self.source_topic} "
                f"@{self.fps}Hz -> {self.image_topic}"
            )
        else:
            self.cap = cv2.VideoCapture(self.camera_index)
            if not self.cap.isOpened():
                raise RuntimeError(f"无法打开相机 /dev/video{self.camera_index}")
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
            self.timer = self.create_timer(self._min_interval, self._capture_and_publish)
            self.get_logger().info(
                f"CameraPub ready (UVC) | /dev/video{self.camera_index} "
                f"{self.width}x{self.height} @{self.fps}Hz -> {self.image_topic}"
            )

    def _publish_rgb_frame(self, rgb_frame: np.ndarray):
        h, w = rgb_frame.shape[:2]
        w -= w % 2
        h -= h % 2
        if w <= 0 or h <= 0:
            return
        rgb_frame = np.ascontiguousarray(rgb_frame[:h, :w])

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "camera"
        msg.width = w
        msg.height = h
        msg.encoding = "rgb8"
        msg.is_bigendian = 0
        msg.step = w * 3
        msg.data = rgb_frame.tobytes()
        self.image_pub.publish(msg)

        self.frame_count += 1
        if self.frame_count % 20 == 1:
            self.get_logger().info(f"已发布 {self.frame_count} 帧 ({w}x{h})")

    def _on_ros_image(self, msg: Image):
        now = time.monotonic()
        if now - self._last_pub_time < self._min_interval:
            return
        enc = (msg.encoding or "").lower()
        h, w = int(msg.height), int(msg.width)
        if h <= 0 or w <= 0:
            return

        if enc == "rgb8":
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, msg.step // 3, 3))[:, :w, :]
            rgb = arr
        elif enc == "bgr8":
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, msg.step // 3, 3))[:, :w, :]
            rgb = cv2.cvtColor(arr, cv2.COLOR_BGR2RGB)
        elif enc in ("mono8", "8uc1"):
            arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, msg.step))[:, :w]
            rgb = cv2.cvtColor(arr, cv2.COLOR_GRAY2RGB)
        else:
            self.get_logger().warn(f"不支持的图像编码: {msg.encoding}")
            return

        self._last_pub_time = now
        self._publish_rgb_frame(rgb)

    def _capture_and_publish(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn("相机读帧失败")
            return
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        self._publish_rgb_frame(rgb)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = CameraPubNode()
    except RuntimeError as e:
        print(f"[ERROR] {e}")
        rclpy.shutdown()
        return
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("CameraPub 退出")
    finally:
        if node.cap is not None:
            node.cap.release()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
