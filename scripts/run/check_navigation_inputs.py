#!/usr/bin/env python3
"""Read-only startup gate: require fresh depth and base odometry, not just topic names."""
import time
import sys
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from nav_msgs.msg import Odometry

def main():
    rclpy.init()
    node = rclpy.create_node("navigation_input_check")
    depth_topic = sys.argv[1] if len(sys.argv) > 1 else "/camera/depth/image_raw"
    pending = {"/odometry_base", depth_topic}
    subscriptions = []
    def receive(topic, message):
        stamp = message.header.stamp
        age = node.get_clock().now().nanoseconds / 1e9 - (stamp.sec + stamp.nanosec / 1e9)
        if -1.0 <= age <= 3.0:
            pending.discard(topic)
    for topic, message_type in (("/odometry_base", Odometry), (depth_topic, Image)):
        subscriptions.append(node.create_subscription(
            message_type, topic, lambda m, t=topic: receive(t, m), qos_profile_sensor_data))
    deadline = time.monotonic() + 12
    try:
        while pending and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        if pending:
            print("[失败] 未收到新鲜导航输入: " + ", ".join(sorted(pending)), flush=True)
            return 1
        print("[输入就绪] 深度图与底盘里程计消息均已接收", flush=True)
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    raise SystemExit(main())
