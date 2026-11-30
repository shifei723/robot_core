#!/usr/bin/env python3
"""Bridge /onboard_detector/dynamic_bboxes (MarkerArray) to /dynamic_obstacles/tracks (DynamicObstacleArray) for HAVEN-Planner FRS."""
import math
import re
import time

import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from haven_planner_msgs.msg import DynamicObstacle, DynamicObstacleArray

_VEL_TEXT_RE = re.compile(r'Vx\s+([+-]?\d+(?:\.\d+)?)\s+Vy\s+([+-]?\d+(?:\.\d+)?)')


class OnboardToFrsBridge(Node):
    def __init__(self):
        super().__init__('onboard_to_frs_bridge')
        self.epoch = time.time_ns()
        self.prev_tracks = []  # list of (t_sec, x, y, vx, vy, rev_count)
        self.pub = self.create_publisher(DynamicObstacleArray, '/dynamic_obstacles/tracks', 10)
        self.vel_pub = self.create_publisher(
            MarkerArray, '/onboard_detector/dynamic_velocity_markers', 10)
        self.sub = self.create_subscription(
            MarkerArray, '/onboard_detector/dynamic_bboxes', self.on_markers, 10)
        self.get_logger().info('Bridging /onboard_detector/dynamic_bboxes -> /dynamic_obstacles/tracks for FRS')

    def on_markers(self, msg: MarkerArray):
        out = DynamicObstacleArray()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'world'
        out.epoch = self.epoch
        out.healthy = True
        out.status = 'ok'

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        new_tracks = []
        seen_ids = set()
        vel_markers = MarkerArray()
        clear_m = Marker()
        clear_m.header.stamp = out.header.stamp
        clear_m.header.frame_id = 'world'
        clear_m.action = Marker.DELETEALL
        vel_markers.markers.append(clear_m)
        marker_id = 1

        for idx, m in enumerate(msg.markers):
            if m.action == Marker.DELETEALL or m.action == Marker.DELETE:
                continue
            if not out.header.frame_id and m.header.frame_id:
                out.header.frame_id = m.header.frame_id
            if m.points:
                xs = [p.x for p in m.points]
                ys = [p.y for p in m.points]
                zs = [p.z for p in m.points]
                min_x, max_x = min(xs), max(xs)
                min_y, max_y = min(ys), max(ys)
                min_z, max_z = min(zs), max(zs)
                x = float(m.pose.position.x) + 0.5 * (min_x + max_x)
                y = float(m.pose.position.y) + 0.5 * (min_y + max_y)
                z = float(m.pose.position.z) + 0.5 * (min_z + max_z)
                z_top = float(m.pose.position.z) + max_z
                dx = max_x - min_x
                dy = max_y - min_y
                radius = max(0.15, 0.5 * math.hypot(dx, dy))
            else:
                x = float(m.pose.position.x)
                y = float(m.pose.position.y)
                z = float(m.pose.position.z)
                z_top = z + 0.5 * float(m.scale.z)
                radius = max(0.15, 0.5 * math.hypot(float(m.scale.x), float(m.scale.y)))

            kf_vx, kf_vy = 0.0, 0.0
            has_kf = False
            if m.text:
                match = _VEL_TEXT_RE.search(m.text)
                if match:
                    kf_vx = float(match.group(1))
                    kf_vy = float(match.group(2))
                    has_kf = True

            vx, vy = kf_vx, kf_vy
            rev_count = 0
            best_dist = 0.8
            for pt, px, py, pvx, pvy, prev_rev in self.prev_tracks:
                dt = now_sec - pt
                if 0.02 <= dt <= 0.6:
                    d = math.hypot(x - px, y - py)
                    if d < best_dist:
                        best_dist = d
                        if has_kf:
                            raw_vx = max(-2.0, min(2.0, kf_vx))
                            raw_vy = max(-2.0, min(2.0, kf_vy))
                        else:
                            raw_vx = max(-2.0, min(2.0, (x - px) / dt))
                            raw_vy = max(-2.0, min(2.0, (y - py) / dt))
                        prev_speed = math.hypot(pvx, pvy)
                        dot = raw_vx * pvx + raw_vy * pvy
                        if prev_speed >= 0.15 and dot < -0.02:
                            rev_count = prev_rev + 1
                            # Suppress 1-frame reversal glitch; allow confirmed 2+ frame turnaround.
                            alpha = 0.08 if rev_count < 2 else 0.45
                        else:
                            rev_count = 0
                            alpha = 0.30
                        vx = alpha * raw_vx + (1.0 - alpha) * pvx
                        vy = alpha * raw_vy + (1.0 - alpha) * pvy

            new_tracks.append((now_sec, x, y, vx, vy, rev_count))
            item = DynamicObstacle()
            base_id = f'onboard_{m.id if m.id else idx}'
            if base_id in seen_ids:
                base_id = f'onboard_{m.id}_{idx}'
            seen_ids.add(base_id)
            item.id = base_id
            item.state = DynamicObstacle.DYNAMIC
            item.observed = True
            item.last_observed = out.header.stamp
            item.position.x = x
            item.position.y = y
            item.position.z = z
            item.velocity.x = vx
            item.velocity.y = vy
            item.radius = radius
            item.covariance = [0.0025, 0.0, 0.0, 0.0,
                               0.0, 0.0025, 0.0, 0.0,
                               0.0, 0.0, 0.0064, 0.0,
                               0.0, 0.0, 0.0, 0.0064]
            out.obstacles.append(item)

            frs_speed = math.hypot(vx, vy)
            kf_speed = math.hypot(kf_vx, kf_vy)
            if has_kf and kf_speed >= 0.03:
                vel_markers.markers.append(self._make_arrow(
                    marker_id, out.header.stamp, 'kf_vel',
                    x, y, z + 0.15, kf_vx, kf_vy, (0.0, 0.85, 1.0, 0.95)))
                marker_id += 1
            if frs_speed >= 0.03:
                vel_markers.markers.append(self._make_arrow(
                    marker_id, out.header.stamp, 'frs_vel',
                    x, y, z, vx, vy, (1.0, 0.55, 0.0, 0.95)))
                marker_id += 1

            label = f'KF:{kf_speed:.2f}m/s | FRS:{frs_speed:.2f}m/s' if has_kf else f'FRS:{frs_speed:.2f}m/s'
            vel_markers.markers.append(self._make_text(
                marker_id, out.header.stamp, x, y, z_top + 0.25, label))
            marker_id += 1

        self.prev_tracks = new_tracks
        self.pub.publish(out)
        self.vel_pub.publish(vel_markers)

    @staticmethod
    def _make_arrow(mid, stamp, ns, x, y, z, vx, vy, rgba):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'world'
        m.ns = ns
        m.id = mid
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.points = [Point(x=x, y=y, z=z), Point(x=x + vx, y=y + vy, z=z)]
        m.scale.x = 0.05  # shaft diameter
        m.scale.y = 0.10  # head diameter
        m.scale.z = 0.12  # head length
        m.color.r, m.color.g, m.color.b, m.color.a = rgba
        m.lifetime = Duration(sec=0, nanosec=300000000)
        return m

    @staticmethod
    def _make_text(mid, stamp, x, y, z, text):
        m = Marker()
        m.header.stamp = stamp
        m.header.frame_id = 'world'
        m.ns = 'vel_text'
        m.id = mid
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.scale.z = 0.16
        m.color.r, m.color.g, m.color.b, m.color.a = (1.0, 0.95, 0.3, 1.0)
        m.text = text
        m.lifetime = Duration(sec=0, nanosec=300000000)
        return m


def main():
    rclpy.init()
    node = OnboardToFrsBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
