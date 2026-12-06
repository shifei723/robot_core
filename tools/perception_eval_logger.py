#!/usr/bin/env python3
"""
ROS 2 动态感知与 FRS 预测在线实验记录节点（带交互式 Web 控制台）。

用法:
    python3 /data/robot_core/tools/perception_eval_logger.py
    # 浏览器打开 http://<RDK_IP>:8765 即可修改实验名称、开始/停止录制、查看实时状态与历史记录
"""

import argparse
import csv
import datetime
import html
import hashlib
import json
import math
import os
import re
import signal
import shutil
import uuid
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray
from vision_msgs.msg import Detection2DArray
from haven_planner_msgs.msg import DynamicObstacleArray
from frs_bridge_core import observation_identity

_TEXT_RE = re.compile(
    r'Vx\s+([+-]?\d+(?:\.\d+)?)\s+Vy\s+([+-]?\d+(?:\.\d+)?)'
    r'(?:\s+obs\s+([+-]?\d+(?:\.\d+)?)\s+([+-]?\d+(?:\.\d+)?)'
    r'\s+coast\s+(\d+)\s+sem\s+(-?\d+)\s+dyn\s+(\d+))?'
)

FRAME_HEADER = [
    't_wall', 't_msg', 'latency_ms',
    'track_id', 'is_dynamic', 'is_coast', 'semantic_support',
    'raw_box_x', 'raw_box_y', 'obs_x', 'obs_y',
    'kf_vx', 'kf_vy', 'kf_speed',
    'frs_vx', 'frs_vy', 'frs_speed',
    'frs_horizon_1_5s_hx', 'frs_horizon_1_5s_hy', 'track_uid',
]
SYS_HEADER = ['t_wall', 'depth_fps', 'yolo_fps', 'cpu_percent', 'mem_used_mb']

BAG_TOPICS = [
    # Ground prior and outputs required for faithful replay.
    '/cloud_ground',
    '/onboard_detector/ground_filter/status',
    '/onboard_detector/ground_points',
    '/onboard_detector/filtered_depth_cloud',
    '/onboard_detector/dynamic_point_cloud',
    '/onboard_detector/tracked_bboxes',
    '/onboard_detector/dynamic_bboxes',
    '/detection/semantic_boxes',
    '/dynamic_obstacles/tracks',
    '/planning/frs_markers',
    '/camera/depth/image_raw',
    '/camera/depth/camera_info',
    '/camera/color/image_raw',
    '/camera/color/camera_info',
    '/odometry_base',
    '/odometry',
    '/imu_propagate',
    '/odometry_imu_base',
    '/camera/gyro_accel/sample',
    '/onboard_detector/timing/status',
    '/onboard_detector/timing/events',
    '/onboard_detector/semantic_foreground_cloud',
    '/tf',
    '/tf_static',
]


# Optional full VINS reprocessing input; off by default to limit image-recording load.
if os.environ.get('PERCEPTION_RECORD_VIO_INPUTS', '0').lower() in ('1', 'true', 'yes'):
    BAG_TOPICS += ['/camera/left_ir/image_raw', '/camera/right_ir/image_raw',
                   '/camera/left_ir/camera_info', '/camera/right_ir/camera_info']

# Keep the legacy full profile, with explicit replay scope for lighter recordings.
LIGHT_BAG_TOPICS = [
    '/onboard_detector/ground_filter/status',
    '/onboard_detector/tracked_bboxes',
    '/onboard_detector/dynamic_bboxes',
    '/detection/semantic_boxes',
    '/dynamic_obstacles/tracks',
    '/planning/frs_markers',
    '/camera/depth/camera_info',
    '/camera/color/camera_info',
    '/odometry_base', '/odometry', '/imu_propagate', '/odometry_imu_base',
    '/camera/gyro_accel/sample',
    '/onboard_detector/timing/status', '/onboard_detector/timing/events',
    '/tf', '/tf_static',
]
DENSE_OUTPUT_TOPICS = [
    '/onboard_detector/ground_points',
    '/onboard_detector/filtered_depth_cloud',
    '/onboard_detector/dynamic_point_cloud',
    '/onboard_detector/semantic_foreground_cloud',
]
CAPTURE_BAG_TOPICS = [
    '/camera/color/image_raw', '/camera/color/camera_info',
    '/camera/depth/image_raw', '/camera/depth/camera_info',
    '/camera/left_ir/image_raw', '/camera/left_ir/camera_info',
    '/camera/right_ir/image_raw', '/camera/right_ir/camera_info',
    '/camera/gyro_accel/sample', '/tf_static',
]
RECORD_PROFILE_LABELS = {
    'light': '轻量结果', 'rgbd': 'RGB-D 回放', 'full': '完整诊断', 'capture': '原始传感器采集',
}

def recording_topics(profile):
    if profile == 'capture':
        return list(CAPTURE_BAG_TOPICS)
    if profile == 'light':
        return list(LIGHT_BAG_TOPICS)
    if profile == 'rgbd':
        return [topic for topic in BAG_TOPICS if topic not in DENSE_OUTPUT_TOPICS]
    if profile == 'full':
        return list(BAG_TOPICS)
    raise ValueError('无效的录制档位')


def recording_scope(profile, with_bag):
    if not with_bag:
        return 'csv_only'
    return {'light': 'tracks_and_frs', 'rgbd': 'rgbd_perception',
            'full': 'complete_debug', 'capture': 'raw_sensor_inputs'}[profile]


def save_recording_configs(active_dir):
    root = os.environ.get('ROBOT_CORE', '/data/robot_core')
    source = os.path.join(root, 'perception/visual_dynamic_perception/runtime/336l')
    saved, missing = [], []
    for name in ['calibration.json', 'left.yaml', 'right.yaml', 'vins.yaml', 'detector.yaml']:
        src = os.path.join(source, name)
        if not os.path.isfile(src):
            missing.append(name)
            continue
        target = os.path.join(active_dir, 'config_snapshot')
        os.makedirs(target, exist_ok=True)
        dst = os.path.join(target, name)
        shutil.copy2(src, dst)
        with open(dst, 'rb') as fp:
            digest = hashlib.sha256(fp.read()).hexdigest()
        saved.append({'source': src, 'saved_as': 'config_snapshot/' + name, 'sha256': digest})
    return {'saved': saved, 'missing': missing}


def bag_record_command(bag_dir, topics):
    # Give live localization/perception scheduling priority under contention.
    # This does not guarantee lossless recording when the machine is overloaded.
    return ['nice', '-n', '5', 'ros2', 'bag', 'record', '-o', str(bag_dir)] + list(topics)


def _read_proc_cpu():
    try:
        with open('/proc/stat', 'r') as f:
            parts = f.readline().split()[1:]
        vals = [int(x) for x in parts[:8]]
        idle = vals[3] + vals[4]
        total = sum(vals)
        return idle, total
    except Exception:
        return 0, 0


def _read_proc_mem_mb():
    try:
        info = {}
        with open('/proc/meminfo', 'r') as f:
            for line in f:
                k, v = line.split(':', 1)
                info[k.strip()] = int(v.strip().split()[0])
        total_kb = info.get('MemTotal', 0)
        avail_kb = info.get('MemAvailable', info.get('MemFree', 0))
        return round((total_kb - avail_kb) / 1024.0, 1)
    except Exception:
        return 0.0


def _sanitize_name(name: str) -> str:
    cleaned = re.sub(r'[^a-zA-Z0-9_\-\u4e00-\u9fff]+', '_', (name or '').strip())
    return cleaned.strip('_') or 'exp'


class PerceptionEvalLogger(Node):
    def __init__(self, out_root: str):
        super().__init__('perception_eval_logger')
        self.out_root = out_root
        os.makedirs(self.out_root, exist_ok=True)

        self._lock = threading.Lock()
        self.recording = False
        self._finalizing_dirs = set()
        self.exp_name = 'S1_ours'
        self.active_dir = ''
        self.start_wall = 0.0
        self.frame_rows = 0
        self.sys_rows = 0
        self._frames_fp = None
        self._frames_writer = None
        self._sys_fp = None
        self._sys_writer = None
        self._bag_proc = None
        self.record_bag = False
        self.record_profile = 'light'

        # 最新下游状态缓存
        self._frs_tracks = {}  # id_suffix -> (vx, vy, speed)
        self._frs_1_5s = {}    # track_idx -> (hx, hy)
        self._latest_status = {
            'tracks': 0, 'kf_speed': 0.0, 'frs_speed': 0.0,
            'depth_fps': 0.0, 'yolo_fps': 0.0, 'cpu_percent': 0.0, 'mem_used_mb': 0.0,
        }

        self._depth_count = 0
        self._yolo_count = 0
        self._prev_cpu = _read_proc_cpu()

        self.create_subscription(
            MarkerArray, '/onboard_detector/tracked_bboxes', self._on_tracked_bboxes, 20)
        self.create_subscription(
            DynamicObstacleArray, '/dynamic_obstacles/tracks', self._on_frs_tracks, 20)
        self.create_subscription(
            MarkerArray, '/planning/frs_markers', self._on_frs_markers, 20)
        self.create_subscription(
            Detection2DArray, '/detection/semantic_boxes', self._on_yolo, 20)
        self.create_timer(1.0, self._on_sys_timer)

        self.get_logger().info(f'PerceptionEvalLogger ready | output root: {self.out_root}')

    def start_recording(self, name: str, with_bag: bool = False, profile: str = 'light') -> dict:
        with self._lock:
            if self.recording:
                return {'ok': False, 'error': '已经在录制中'}
            if self._finalizing_dirs:
                return {'ok': False, 'error': '录包正在写入收尾，请稍后再开始'}
            try:
                topics = recording_topics(profile)
            except ValueError as exc:
                return {'ok': False, 'error': str(exc)}
            self.record_profile = profile
            self.exp_name = _sanitize_name(name)
            ts = datetime.datetime.now().strftime('%Y%m%d_%H%M%S')
            folder = f'{self.exp_name}_{ts}'
            self.active_dir = os.path.join(self.out_root, folder)
            os.makedirs(self.active_dir, exist_ok=True)
            self._frames_fp = open(os.path.join(self.active_dir, 'frames.csv'), 'w', newline='')
            self._frames_writer = csv.writer(self._frames_fp)
            self._frames_writer.writerow(FRAME_HEADER)
            self._sys_fp = open(os.path.join(self.active_dir, 'sys_perf.csv'), 'w', newline='')
            self._sys_writer = csv.writer(self._sys_fp)
            self._sys_writer.writerow(SYS_HEADER)
            self.start_wall = time.time()
            self.frame_rows = 0
            self.sys_rows = 0
            self.record_bag = bool(with_bag)
            configs = save_recording_configs(self.active_dir)
            with open(os.path.join(self.active_dir, 'capture_manifest.json'), 'w') as manifest:
                json.dump({'requested_topics': topics if self.record_bag else [],
                           'record_profile': profile, 'record_profile_label': RECORD_PROFILE_LABELS[profile],
                           'has_rgbd_inputs': self.record_bag and profile != 'light',
                           'replay_scope': recording_scope(profile, self.record_bag),
                           'requires_offline_localization': profile == 'capture',
                           'config_snapshot': configs,
                           'recorder_nice_increment': 5,
                           'high_rate_pose_topic': '/odometry_imu_base' if '/odometry_imu_base' in topics else None,
                           'pose_interpolation': False, 'raw_vio_images_requested':
                           self.record_bag and '/camera/left_ir/image_raw' in topics}, manifest, indent=2)
            if self.record_bag:
                bag_dir = os.path.join(self.active_dir, 'raw_bag')
                cmd = bag_record_command(bag_dir, topics)
                with open(os.path.join(self.active_dir, 'bag_record.log'), 'w') as bag_log:
                    self._bag_proc = subprocess.Popen(
                        cmd, stdout=bag_log, stderr=subprocess.STDOUT, start_new_session=True)
            self.recording = True
            self.get_logger().info(f'开始录制实验: {self.active_dir} (bag={self.record_bag})')
            return {'ok': True, 'dir': folder, 'bag': self.record_bag, 'profile': profile, 'replay_scope': recording_scope(profile, self.record_bag)}

    def stop_recording(self) -> dict:
        bag_proc = None
        with self._lock:
            if not self.recording:
                return {'ok': False, 'error': '当前未在录制'}
            self.recording = False
            for fp in (self._frames_fp, self._sys_fp):
                if fp is not None:
                    fp.flush()
                    fp.close()
            self._frames_fp = None
            self._frames_writer = None
            self._sys_fp = None
            self._sys_writer = None
            bag_proc = self._bag_proc
            self._bag_proc = None
            self.record_bag = False
            saved = os.path.basename(self.active_dir)
            self._finalizing_dirs.add(saved)
            rows = self.frame_rows
        if bag_proc is not None and bag_proc.poll() is None:
            try:
                os.killpg(os.getpgid(bag_proc.pid), signal.SIGINT)
                bag_proc.wait(timeout=6.0)
            except Exception:
                try:
                    os.killpg(os.getpgid(bag_proc.pid), signal.SIGKILL)
                    bag_proc.wait(timeout=2.0)
                except Exception:
                    pass
        with self._lock:
            if bag_proc is None or bag_proc.poll() is not None:
                self._finalizing_dirs.discard(saved)
            else:
                return {'ok': False, 'error': '录包进程仍未退出，已禁止删除该实验'}
        self.get_logger().info(f'停止录制: {saved} ({rows} 行)')
        return {'ok': True, 'dir': saved, 'rows': rows}

    def rename_experiment(self, old_folder: str, new_name: str) -> dict:
        if not isinstance(old_folder, str) or not old_folder or old_folder.startswith('.') or any(c in old_folder for c in ('/', '\\', '\x00')):
            return {'ok': False, 'error': '实验目录名称无效'}
        with self._lock:
            if self.recording and os.path.basename(self.active_dir) == old_folder:
                return {'ok': False, 'error': '不能重命名正在录制的目录'}
            if old_folder in self._finalizing_dirs:
                return {'ok': False, 'error': '录包正在写入收尾，不能重命名'}
            old_path = os.path.join(os.path.realpath(self.out_root), old_folder)
            if os.path.islink(old_path) or os.path.realpath(old_path) != old_path:
                return {'ok': False, 'error': '不允许重命名链接目录'}
            if not os.path.isdir(old_path):
                return {'ok': False, 'error': '目录不存在'}
            clean = _sanitize_name(new_name)
            new_path = os.path.join(self.out_root, clean)
            if os.path.exists(new_path):
                return {'ok': False, 'error': f'目标名称 {clean} 已存在'}
            os.rename(old_path, new_path)
            return {'ok': True, 'new_folder': clean}

    def delete_experiment(self, folder: str) -> dict:
        # Validate an exact direct child: never accept a basename-stripped path,
        # symlink, output root itself, or a directory not listed as an experiment.
        if not isinstance(folder, str) or not folder or folder.startswith('.') or any(c in folder for c in ('/', '\\', '\x00')):
            return {'ok': False, 'error': '实验目录名称无效'}
        with self._lock:
            if (self.recording and os.path.basename(self.active_dir) == folder) or folder in self._finalizing_dirs:
                return {'ok': False, 'error': '不能删除正在录制或写入收尾的实验'}
            root = os.path.realpath(self.out_root)
            path = os.path.join(root, folder)
            if os.path.islink(path) or os.path.realpath(path) != path:
                return {'ok': False, 'error': '不允许删除链接目录'}
            frames = os.path.join(path, 'frames.csv')
            if not os.path.isdir(path) or not os.path.isfile(frames) or os.path.islink(frames):
                return {'ok': False, 'error': '实验不存在或不是有效的录制目录'}
            # Atomically detach this directory before unlocking. Slow filesystem
            # deletion must not block ROS callbacks or status requests.
            staging = os.path.join(root, '.deleting-' + uuid.uuid4().hex)
            try:
                os.rename(path, staging)
            except OSError:
                return {'ok': False, 'error': '无法删除实验，请检查目录权限后重试'}
        try:
            shutil.rmtree(staging)
        except OSError:
            # Preserve the remaining files under their original name if possible.
            with self._lock:
                if not os.path.lexists(path):
                    try:
                        os.rename(staging, path)
                    except OSError:
                        pass
            return {'ok': False, 'error': '删除未完成；请检查磁盘权限，剩余数据已保留'}
        self.get_logger().info(f'删除录制实验: {folder}')
        return {'ok': True, 'deleted_folder': folder}

    def get_status(self) -> dict:
        with self._lock:
            elapsed = (time.time() - self.start_wall) if self.recording else 0.0
            exps = []
            if os.path.isdir(self.out_root):
                for entry in sorted(os.listdir(self.out_root), reverse=True):
                    if entry.startswith('.'):
                        continue
                    p = os.path.join(self.out_root, entry)
                    fcsv = os.path.join(p, 'frames.csv')
                    if not os.path.islink(p) and os.path.isdir(p) and os.path.isfile(fcsv) and not os.path.islink(fcsv):
                        size_kb = round(os.path.getsize(fcsv) / 1024.0, 1)
                        bag_dir = os.path.join(p, 'raw_bag')
                        bag_mb = 0.0
                        if os.path.isdir(bag_dir):
                            bag_bytes = sum(
                                os.path.getsize(os.path.join(bag_dir, f))
                                for f in os.listdir(bag_dir)
                                if os.path.isfile(os.path.join(bag_dir, f))
                            )
                            bag_mb = round(bag_bytes / (1024.0 * 1024.0), 1)
                        busy = (self.recording and os.path.basename(self.active_dir) == entry) or entry in self._finalizing_dirs
                        exps.append({'folder': entry, 'size_kb': size_kb, 'bag_mb': bag_mb, 'deletable': not busy, 'busy': busy})
            return {
                'recording': self.recording,
                'record_bag': self.record_bag,
                'record_profile': getattr(self, 'record_profile', 'light'),
                'record_profile_label': RECORD_PROFILE_LABELS[getattr(self, 'record_profile', 'light')],
                'exp_name': self.exp_name,
                'active_folder': os.path.basename(self.active_dir) if self.recording else '',
                'elapsed_s': round(elapsed, 1),
                'frame_rows': self.frame_rows,
                'sys_rows': self.sys_rows,
                'live': dict(self._latest_status),
                'experiments': exps[:30],
            }

    def _on_yolo(self, _msg: Detection2DArray):
        with self._lock:
            self._yolo_count += 1

    def _on_frs_tracks(self, msg: DynamicObstacleArray):
        tracks = {}
        for o in msg.obstacles:
            vx = float(o.velocity.x)
            vy = float(o.velocity.y)
            tracks[o.id] = (vx, vy, math.hypot(vx, vy))
        with self._lock:
            self._frs_tracks = tracks

    def _on_frs_markers(self, msg: MarkerArray):
        cylinders = [m for m in msg.markers if m.type == Marker.CYLINDER and m.action == Marker.ADD]
        # closed_loop_controller 每条轨迹按 k=0..3 (0.0, 0.5, 1.0, 1.5s) 发布 4 个 CYLINDER
        horizons = {}
        for idx in range(3, len(cylinders), 4):
            m = cylinders[idx]
            horizons[idx // 4] = (0.5 * float(m.scale.x), 0.5 * float(m.scale.y))
        with self._lock:
            self._frs_1_5s = horizons

    def _on_tracked_bboxes(self, msg: MarkerArray):
        t_wall = time.time()
        with self._lock:
            self._depth_count += 1
            frs_tracks = dict(self._frs_tracks)
            frs_1_5s = dict(self._frs_1_5s)

            dyn_idx = 0
            max_kf = 0.0
            max_frs = 0.0
            valid_markers = 0

            for idx, m in enumerate(msg.markers):
                if m.action in (Marker.DELETE, Marker.DELETEALL):
                    continue
                valid_markers += 1
                t_msg = float(m.header.stamp.sec) + float(m.header.stamp.nanosec) * 1e-9
                latency_ms = (t_wall - t_msg) * 1000.0 if t_msg > 0 else 0.0

                if m.points:
                    xs = [p.x for p in m.points]
                    ys = [p.y for p in m.points]
                    raw_x = float(m.pose.position.x) + 0.5 * (min(xs) + max(xs))
                    raw_y = float(m.pose.position.y) + 0.5 * (min(ys) + max(ys))
                else:
                    raw_x = float(m.pose.position.x)
                    raw_y = float(m.pose.position.y)

                kf_vx = kf_vy = 0.0
                obs_x, obs_y = raw_x, raw_y
                is_coast, sem_support, is_dyn = 0, -1, 0
                match = _TEXT_RE.search(m.text or '')
                if match:
                    kf_vx = float(match.group(1))
                    kf_vy = float(match.group(2))
                    if match.group(3) is not None:
                        obs_x = float(match.group(3))
                        obs_y = float(match.group(4))
                        is_coast = int(match.group(5))
                        sem_support = int(match.group(6))
                        is_dyn = int(match.group(7))
                kf_speed = math.hypot(kf_vx, kf_vy)
                max_kf = max(max_kf, kf_speed)

                frs_vx = frs_vy = frs_speed = 0.0
                hx = hy = 0.0
                key1 = observation_identity(m.id, m.text)
                key2 = f'onboard_{m.id}_{idx}'
                if key1 in frs_tracks:
                    frs_vx, frs_vy, frs_speed = frs_tracks[key1]
                elif key2 in frs_tracks:
                    frs_vx, frs_vy, frs_speed = frs_tracks[key2]
                if is_dyn == 1:
                    if dyn_idx in frs_1_5s:
                        hx, hy = frs_1_5s[dyn_idx]
                    dyn_idx += 1
                max_frs = max(max_frs, frs_speed)

                if self.recording and self._frames_writer is not None:
                    self._frames_writer.writerow([
                        f'{t_wall:.6f}', f'{t_msg:.6f}', f'{latency_ms:.2f}',
                        int(m.id), is_dyn, is_coast, sem_support,
                        f'{raw_x:.4f}', f'{raw_y:.4f}', f'{obs_x:.4f}', f'{obs_y:.4f}',
                        f'{kf_vx:.4f}', f'{kf_vy:.4f}', f'{kf_speed:.4f}',
                        f'{frs_vx:.4f}', f'{frs_vy:.4f}', f'{frs_speed:.4f}',
                        f'{hx:.4f}', f'{hy:.4f}', key1,
                    ])
                    self.frame_rows += 1

            self._latest_status['tracks'] = valid_markers
            self._latest_status['kf_speed'] = round(max_kf, 3)
            self._latest_status['frs_speed'] = round(max_frs, 3)

    def _on_sys_timer(self):
        t_wall = time.time()
        cur_idle, cur_total = _read_proc_cpu()
        mem_mb = _read_proc_mem_mb()
        with self._lock:
            d_fps = float(self._depth_count)
            y_fps = float(self._yolo_count)
            self._depth_count = 0
            self._yolo_count = 0

            d_total = cur_total - self._prev_cpu[1]
            d_idle = cur_idle - self._prev_cpu[0]
            self._prev_cpu = (cur_idle, cur_total)
            cpu_pct = round(100.0 * (d_total - d_idle) / d_total, 1) if d_total > 0 else 0.0

            self._latest_status['depth_fps'] = d_fps
            self._latest_status['yolo_fps'] = y_fps
            self._latest_status['cpu_percent'] = cpu_pct
            self._latest_status['mem_used_mb'] = mem_mb

            if self.recording and self._sys_writer is not None:
                self._sys_writer.writerow([f'{t_wall:.3f}', d_fps, y_fps, cpu_pct, mem_mb])
                self._sys_fp.flush()
                self._frames_fp.flush()
                self.sys_rows += 1


HTML_PAGE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>感知实验数据录制控制台</title>
<style>
  body { font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif; max-width: 760px; margin: 24px auto; padding: 0 16px; background: #f5f7fa; color: #1f2937; }
  .card { background: #fff; border-radius: 12px; padding: 20px; margin-bottom: 16px; box-shadow: 0 2px 8px rgba(0,0,0,0.06); }
  h2 { margin-top: 0; font-size: 1.25rem; }
  .row { display: flex; gap: 10px; flex-wrap: wrap; align-items: center; }
  select { padding: 8px; border: 1px solid #d1d5db; border-radius: 6px; background: white; }
  input[type=text] { flex: 1; min-width: 200px; padding: 10px 12px; border: 1px solid #d1d5db; border-radius: 8px; font-size: 1rem; }
  button { padding: 10px 18px; border: none; border-radius: 8px; font-size: 1rem; cursor: pointer; font-weight: 600; }
  .btn-start { background: #16a34a; color: #fff; }
  .btn-stop { background: #dc2626; color: #fff; }
  .btn-ren { background: #2563eb; color: #fff; padding: 6px 12px; font-size: 0.85rem; }
  .btn-del { background: #b91c1c; color: #fff; padding: 6px 12px; font-size: 0.85rem; margin-left: 6px; }
  button:disabled { opacity: 0.45; cursor: not-allowed; }
  .badge { display: inline-block; padding: 4px 10px; border-radius: 999px; font-size: 0.85rem; font-weight: 600; }
  .rec { background: #fee2e2; color: #b91c1c; }
  .idle { background: #e5e7eb; color: #374151; }
  .grid { display: grid; grid-template-columns: repeat(auto-fit, minmax(140px, 1fr)); gap: 10px; margin-top: 12px; }
  .metric { background: #f9fafb; border-radius: 8px; padding: 10px; }
  .metric .label { font-size: 0.8rem; color: #6b7280; }
  .metric .val { font-size: 1.2rem; font-weight: 700; margin-top: 2px; }
  table { width: 100%; border-collapse: collapse; margin-top: 8px; font-size: 0.9rem; }
  th, td { text-align: left; padding: 8px 6px; border-bottom: 1px solid #e5e7eb; }
</style>
</head>
<body>
  <div class="card">
    <h2>感知实验数据录制控制台</h2>
    <div class="row">
      <input id="expName" type="text" value="S1_ours" placeholder="输入实验名称（如 S1_baseline / S2_ours）">
      <button id="btnStart" class="btn-start" onclick="startRec()">开始录制</button>
      <button id="btnStop" class="btn-stop" onclick="stopRec()">停止录制</button>
    </div>
    <div style="margin-top:10px">
      <label style="cursor:pointer;font-size:0.95rem;color:#374151">
        <input id="withBag" type="checkbox" checked onchange="updateProfileHint()">
        同时录制 <code>ros2 bag</code>
      </label>
      <select id="bagProfile" onchange="updateProfileHint()" aria-label="录包档位">
        <option value="light" selected>轻量结果（在线默认）</option>
        <option value="capture">原始传感器采集（含双目 IR）</option>
        <option value="rgbd">RGB-D 回放（负载较高）</option>
        <option value="full">完整诊断（负载最高）</option>
      </select>
      <p id="profileHint" style="font-size:0.9rem;color:#6b7280;margin-bottom:0"></p>
    </div>
    <p style="margin-top:12px">
      状态：<span id="statusBadge" class="badge idle">空闲</span>
      <span id="activeInfo" style="margin-left:10px;color:#4b5563"></span>
    </p>
    <div class="grid">
      <div class="metric"><div class="label">已录帧行数</div><div id="mRows" class="val">0</div></div>
      <div class="metric"><div class="label">当前目标数</div><div id="mTracks" class="val">0</div></div>
      <div class="metric"><div class="label">KF 速度 (m/s)</div><div id="mKf" class="val">0.00</div></div>
      <div class="metric"><div class="label">FRS 速度 (m/s)</div><div id="mFrs" class="val">0.00</div></div>
      <div class="metric"><div class="label">深度聚类 FPS</div><div id="mDepth" class="val">0</div></div>
      <div class="metric"><div class="label">YOLO-BPU FPS</div><div id="mYolo" class="val">0</div></div>
      <div class="metric"><div class="label">整机 CPU (%)</div><div id="mCpu" class="val">0%</div></div>
      <div class="metric"><div class="label">内存占用 (MB)</div><div id="mMem" class="val">0</div></div>
    </div>
  </div>

  <div class="card">
    <h2>已录制实验列表（不进 Git 管理）</h2>
    <table>
      <thead><tr><th>实验目录</th><th>CSV 大小</th><th>原始 Bag</th><th>操作</th></tr></thead>
      <tbody id="expList"></tbody>
    </table>
    <p id="listNotice" role="status" style="font-size:0.9rem;color:#6b7280"></p>
  </div>

<script>
const deletingFolders = new Set();
function updateProfileHint() {
  const enabled = document.getElementById('withBag').checked;
  const select = document.getElementById('bagProfile');
  select.disabled = !enabled;
  const hints = {
    capture: '用于仅启动相机时的离线采集：保存 RGB-D、左右 IR、IMU、CameraInfo 和静态 TF，并归档标定配置。选择此档不会自动停止现有算法。',
    light: '保存位姿、检测框、FRS、TF 和诊断；可回放结果，不含 RGB-D 图像，不能重跑前端感知。',
    rgbd: '保存原始 RGB-D、标定、位姿、语义及必要地图；支持重跑感知，录制开销仍然较高。',
    full: '保存原来的全部话题，含原始图像和多路点云；用于短时完整诊断。'
  };
  document.getElementById('profileHint').textContent = enabled ? hints[select.value] : '仅保存 CSV 统计，不启动 rosbag 录制。';
}
async function startRec() {
  const name = document.getElementById('expName').value;
  const bag = document.getElementById('withBag').checked ? '1' : '0';
  const profile = document.getElementById('bagProfile').value;
  const r = await fetch('/api/start?name=' + encodeURIComponent(name) + '&bag=' + bag + '&profile=' + encodeURIComponent(profile), {method: 'POST'});
  const j = await r.json();
  if (!j.ok) alert(j.error);
  refresh();
}
async function stopRec() {
  const r = await fetch('/api/stop', {method: 'POST'});
  const j = await r.json();
  if (!j.ok) alert(j.error);
  refresh();
}
async function renameExp(oldName) {
  const newName = prompt('输入新的实验名称:', oldName);
  if (!newName || newName === oldName) return;
  const r = await fetch('/api/rename?old=' + encodeURIComponent(oldName) + '&new=' + encodeURIComponent(newName), {method: 'POST'});
  const j = await r.json();
  if (!j.ok) alert(j.error);
  refresh();
}
async function deleteExp(folder) {
  if (deletingFolders.has(folder)) return;
  if (!confirm(`确定永久删除实验“${folder}”？
将删除该实验的 CSV、原始 rosbag 和相关记录，删除后无法恢复。`)) return;
  deletingFolders.add(folder);
  refresh();
  const notice = document.getElementById('listNotice');
  notice.textContent = '正在删除：' + folder;
  try {
    const r = await fetch('/api/delete', {
      method: 'POST',
      headers: {'Content-Type': 'application/json'},
      body: JSON.stringify({folder: folder, confirm: folder})
    });
    const j = await r.json();
    notice.textContent = j.ok ? ('已删除：' + folder) : ('删除失败：' + j.error);
  } catch (e) {
    notice.textContent = '请求未完成，请刷新列表确认实验是否仍存在。';
  } finally {
    deletingFolders.delete(folder);
    refresh();
  }
}
async function refresh() {
  try {
    const r = await fetch('/api/status');
    const s = await r.json();
    const badge = document.getElementById('statusBadge');
    badge.className = 'badge ' + (s.recording ? 'rec' : 'idle');
    badge.textContent = s.recording ? ('录制中 ' + s.elapsed_s + 's' + (s.record_bag ? (' / ' + s.record_profile_label) : ' / CSV')) : '空闲';
    document.getElementById('withBag').disabled = s.recording;
    document.getElementById('bagProfile').disabled = s.recording || !document.getElementById('withBag').checked;
    document.getElementById('btnStart').disabled = s.recording;
    document.getElementById('btnStop').disabled = !s.recording;
    document.getElementById('activeInfo').textContent = s.recording ? s.active_folder : '';
    document.getElementById('mRows').textContent = s.frame_rows;
    document.getElementById('mTracks').textContent = s.live.tracks;
    document.getElementById('mKf').textContent = s.live.kf_speed.toFixed(2);
    document.getElementById('mFrs').textContent = s.live.frs_speed.toFixed(2);
    document.getElementById('mDepth').textContent = s.live.depth_fps;
    document.getElementById('mYolo').textContent = s.live.yolo_fps;
    document.getElementById('mCpu').textContent = s.live.cpu_percent + '%';
    document.getElementById('mMem').textContent = s.live.mem_used_mb;

    const tb = document.getElementById('expList');
    tb.replaceChildren();
    for (const e of s.experiments) {
      const row = document.createElement('tr');
      for (const text of [e.folder, e.size_kb + ' KB', e.bag_mb > 0 ? (e.bag_mb + ' MB') : '-']) {
        const cell = document.createElement('td');
        cell.textContent = text;
        row.appendChild(cell);
      }
      const actions = document.createElement('td');
      actions.style.whiteSpace = 'nowrap';
      const rename = document.createElement('button');
      rename.className = 'btn-ren';
      rename.textContent = '重命名';
      rename.disabled = !!e.busy || deletingFolders.has(e.folder);
      rename.addEventListener('click', () => renameExp(e.folder));
      const del = document.createElement('button');
      del.className = 'btn-del';
      del.textContent = deletingFolders.has(e.folder) ? '删除中' : '删除';
      del.disabled = e.deletable === false || deletingFolders.has(e.folder);
      del.title = e.deletable === false ? '录制或收尾期间不能删除' : '永久删除此实验及原始 Bag';
      del.addEventListener('click', () => deleteExp(e.folder));
      actions.append(rename, del);
      row.appendChild(actions);
      tb.appendChild(row);
    }
  } catch (e) {}
}
setInterval(refresh, 1000);
const initialProfile = new URLSearchParams(window.location.search).get('profile');
if (['light', 'rgbd', 'full', 'capture'].includes(initialProfile)) document.getElementById('bagProfile').value = initialProfile;
updateProfileHint();
refresh();
</script>
</body>
</html>
"""


def make_handler(node: PerceptionEvalLogger):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            return

        def _send_json(self, obj, code=200):
            body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            parsed = urlparse(self.path)
            if parsed.path == '/api/status':
                self._send_json(node.get_status())
                return
            body = HTML_PAGE.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            parsed = urlparse(self.path)
            qs = parse_qs(parsed.query)
            if parsed.path == '/api/start':
                name = qs.get('name', ['exp'])[0]
                bag = qs.get('bag', ['0'])[0] == '1'
                profile = qs.get('profile', ['light'])[0]
                self._send_json(node.start_recording(name, with_bag=bag, profile=profile))
            elif parsed.path == '/api/stop':
                self._send_json(node.stop_recording())
            elif parsed.path == '/api/delete':
                # JSON + same-origin check prevents a cross-site HTML form from
                # causing a destructive request to this LAN control console.
                origin = self.headers.get('Origin')
                if origin and urlparse(origin).netloc.lower() != self.headers.get('Host', '').lower():
                    self._send_json({'ok': False, 'error': '拒绝跨站删除请求'}, code=403)
                    return
                if self.headers.get('Content-Type', '').split(';')[0].strip().lower() != 'application/json':
                    self._send_json({'ok': False, 'error': '删除接口要求 JSON 请求'}, code=400)
                    return
                try:
                    length = int(self.headers.get('Content-Length', '0'))
                    if length <= 0 or length > 4096:
                        raise ValueError('invalid request size')
                    body = json.loads(self.rfile.read(length))
                    folder = body.get('folder')
                    if not isinstance(folder, str) or body.get('confirm') != folder:
                        raise ValueError('missing exact confirmation')
                except (ValueError, TypeError, AttributeError):
                    self._send_json({'ok': False, 'error': '删除参数或确认内容无效'}, code=400)
                    return
                result = node.delete_experiment(folder)
                self._send_json(result, code=200 if result['ok'] else 400)
            elif parsed.path == '/api/rename':
                old = qs.get('old', [''])[0]
                new = qs.get('new', [''])[0]
                self._send_json(node.rename_experiment(old, new))
            else:
                self._send_json({'ok': False, 'error': 'unknown endpoint'}, code=404)

    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        '--out-dir',
        default=os.path.join(os.environ.get('ROBOT_CORE', '/data/robot_core'), 'data', 'perception_exp'))
    parser.add_argument('--port', type=int, default=8765)
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = PerceptionEvalLogger(args.out_dir)
    server = ThreadingHTTPServer(('0.0.0.0', args.port), make_handler(node))
    web_thread = threading.Thread(target=server.serve_forever, daemon=True)
    web_thread.start()
    node.get_logger().info(f'Web 控制台已启动: http://0.0.0.0:{args.port}')

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.recording:
            node.stop_recording()
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
