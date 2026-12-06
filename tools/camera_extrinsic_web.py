#!/usr/bin/env python3
"""
camera_extrinsic_web.py — 336L 相机与机器人 base_link 相对外参交互标定网页

功能:
  1. 提供离线可用的 Web 交互界面 (3D 透视 + 侧视 X-Z + 俯视 X-Y 联动视图)，
     可拖动滑块或输入精确数值调整 camera 相对 base_link 的 (x, y, z, roll, pitch, yaw)
     及整机顶部偏移 body_top_offset。
  2. 实时计算四元数 (qx, qy, qz, qw) 与 4x4 齐次变换矩阵 T_{base<-cam}。
  3. 一键保存至:
     - scripts/config/camera_base_extrinsic.json (独立外参配置文件)
     - 可选同步写入 planner.yaml (源码与 install 目录，无需重编译)
     - 可选同步写入 run_336l_vins_localization.sh / run_336l_vins_mapping.sh 的 B2C_XYZ / B2C_QUAT
  4. 若当前环境有 rclpy，可开启「实时发布 TF」开关直接把调整中的 base_link -> camera_link
     发到 ROS2 /tf 供 RViz2/Foxglove 实时对照点云。

用法:
  python3 /data/robot_core/tools/camera_extrinsic_web.py --port 8765
"""

import argparse
import http.server
import json
import math
import os
import re
import socketserver
import struct
import threading
from pathlib import Path

ROBOT_CORE = Path(__file__).resolve().parent.parent
BODY_STL_PATHS = (
    ROBOT_CORE / "install" / "ws_nav" / "slash_description" / "share" / "slash_description" / "meshes" / "base_link.STL",
    ROBOT_CORE / "navigation" / "HAVEN-Planner" / "src" / "simulator" / "Utils" / "slash_description" / "meshes" / "base_link.STL",
)
CONFIG_JSON = ROBOT_CORE / "scripts" / "config" / "camera_base_extrinsic.json"
PLANNER_SRC_YAML = (
    ROBOT_CORE / "navigation" / "HAVEN-Planner" / "src" / "planner" / "plan_manage" / "config" / "planner.yaml"
)
PLANNER_INST_YAML = (
    ROBOT_CORE / "install" / "ws_nav" / "haven_planner" / "share" / "haven_planner" / "config" / "planner.yaml"
)
LOC_SH = ROBOT_CORE / "scripts" / "run" / "run_336l_vins_localization.sh"
MAP_SH = ROBOT_CORE / "scripts" / "run" / "run_336l_vins_mapping.sh"


def load_body_mesh(max_tris: int = 2800):
    """读取 base_link.STL 并按 base_rotation (0,0,-90°) 转到 base_link 系后均匀抽样。"""
    stl_path = next((p for p in BODY_STL_PATHS if p.exists()), None)
    if stl_path is None:
        return {"tris": [], "bounds": None}
    tris = []
    min_pt = [1e9, 1e9, 1e9]
    max_pt = [-1e9, -1e9, -1e9]
    with stl_path.open("rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        step = max(1, n // max_tris)
        for i in range(n):
            rec = f.read(50)
            if len(rec) < 50:
                break
            if i % step != 0:
                continue
            vals = struct.unpack("<12fH", rec)
            nx, ny, nz = vals[1], -vals[0], vals[2]
            # 简单方向光强度 [0.35, 1.0]
            shade = round(max(0.35, min(1.0, 0.55 + 0.3 * nz + 0.15 * nx - 0.1 * ny)), 2)
            tri = []
            for k in (3, 6, 9):
                vx, vy, vz = round(vals[k + 1], 4), round(-vals[k], 4), round(vals[k + 2], 4)
                tri.extend((vx, vy, vz))
                for idx, val in enumerate((vx, vy, vz)):
                    if val < min_pt[idx]:
                        min_pt[idx] = val
                    if val > max_pt[idx]:
                        max_pt[idx] = val
            tri.append(shade)
            tris.append(tri)
    return {"tris": tris, "bounds": {"min": min_pt, "max": max_pt}}


BODY_MESH_CACHE = load_body_mesh()


def rpy_deg_to_quat(roll_deg: float, pitch_deg: float, yaw_deg: float):
    """ZYX (yaw-pitch-roll) 欧拉角 (度) -> 四元数 (qx, qy, qz, qw)。"""
    r = math.radians(roll_deg) * 0.5
    p = math.radians(pitch_deg) * 0.5
    y = math.radians(yaw_deg) * 0.5
    cr, sr = math.cos(r), math.sin(r)
    cp, sp = math.cos(p), math.sin(p)
    cy, sy = math.cos(y), math.sin(y)
    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy
    return (qx, qy, qz, qw)


def quat_to_rpy_deg(qx: float, qy: float, qz: float, qw: float):
    """四元数 (qx, qy, qz, qw) -> (roll_deg, pitch_deg, yaw_deg)。"""
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return (math.degrees(roll), math.degrees(pitch), math.degrees(yaw))


def read_initial_config():
    """优先读取已保存的 JSON，否则从 planner.yaml 读取当前值。"""
    cfg = {
        "x": -0.1517,
        "y": 0.0,
        "z": 0.0751,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": 0.0,
        "body_top_offset": 0.328,
    }
    if PLANNER_SRC_YAML.exists():
        txt = PLANNER_SRC_YAML.read_text(encoding="utf-8", errors="ignore")
        m_xyz = re.search(r"grid_map\.depth_extrinsic_xyz:\s*\[([^\]]+)\]", txt)
        if m_xyz:
            vals = [float(v.strip()) for v in m_xyz.group(1).split(",")]
            if len(vals) == 3:
                cfg["x"], cfg["y"], cfg["z"] = vals
        m_rpy = re.search(r"grid_map\.depth_extrinsic_rpy:\s*\[([^\]]+)\]", txt)
        if m_rpy:
            vals = [float(v.strip()) for v in m_rpy.group(1).split(",")]
            if len(vals) == 3:
                cfg["roll"], cfg["pitch"], cfg["yaw"] = vals
        m_top = re.search(r"grid_map\.body_top_offset:\s*([0-9.\-]+)", txt)
        if m_top:
            cfg["body_top_offset"] = float(m_top.group(1))

    if CONFIG_JSON.exists():
        try:
            saved = json.loads(CONFIG_JSON.read_text(encoding="utf-8"))
            for k in cfg:
                if k in saved:
                    cfg[k] = float(saved[k])
        except Exception:
            pass
    return cfg


def save_config(payload: dict):
    """保存 JSON 并按需同步到 planner.yaml 与 336L 启动脚本（统一使用同一套外参）。"""
    keys = ("x", "y", "z", "roll", "pitch", "yaw", "body_top_offset")
    cfg = {k: round(float(payload[k]), 6) for k in keys if k in payload}
    qx, qy, qz, qw = rpy_deg_to_quat(cfg["roll"], cfg["pitch"], cfg["yaw"])
    cfg["quat_xyzw"] = [round(qx, 6), round(qy, 6), round(qz, 6), round(qw, 6)]

    CONFIG_JSON.parent.mkdir(parents=True, exist_ok=True)
    CONFIG_JSON.write_text(json.dumps(cfg, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    updated_files = [str(CONFIG_JSON)]

    if payload.get("sync_planner", True):
        for yaml_path in (PLANNER_SRC_YAML, PLANNER_INST_YAML):
            if yaml_path.exists():
                txt = yaml_path.read_text(encoding="utf-8")
                txt = re.sub(
                    r"(grid_map\.depth_extrinsic_xyz:\s*)\[[^\]]+\]",
                    rf"\g<1>[{cfg['x']:.4f}, {cfg['y']:.4f}, {cfg['z']:.4f}]",
                    txt,
                )
                txt = re.sub(
                    r"(grid_map\.depth_extrinsic_rpy:\s*)\[[^\]]+\]",
                    rf"\g<1>[{cfg['roll']:.2f}, {cfg['pitch']:.2f}, {cfg['yaw']:.2f}]",
                    txt,
                )
                txt = re.sub(
                    r"(grid_map\.body_top_offset:\s*)[0-9.\-]+",
                    rf"\g<1>{cfg['body_top_offset']:.4f}",
                    txt,
                )
                txt = re.sub(
                    r"(optimization\.body_top_offset:\s*)[0-9.\-]+",
                    rf"\g<1>{cfg['body_top_offset']:.4f}",
                    txt,
                )
                yaml_path.write_text(txt, encoding="utf-8")
                updated_files.append(str(yaml_path))

    if payload.get("sync_scripts", True):
        xyz_str = f'--x {cfg["x"]:.6f} --y {cfg["y"]:.6f} --z {cfg["z"]:.6f}'
        quat_str = f'--qx {qx:.6f} --qy {qy:.6f} --qz {qz:.6f} --qw {qw:.6f}'
        for sh_path in (LOC_SH, MAP_SH):
            if sh_path.exists():
                txt = sh_path.read_text(encoding="utf-8")
                txt = re.sub(r'B2C_XYZ="[^"]+"', f'B2C_XYZ="{xyz_str}"', txt)
                txt = re.sub(r'B2C_QUAT="[^"]+"', f'B2C_QUAT="{quat_str}"', txt)
                sh_path.write_text(txt, encoding="utf-8")
                updated_files.append(str(sh_path))

    return cfg, updated_files


class OptionalRosTfBroadcaster:
    """可选的 ROS2 TF 实时预览广播器（不依赖也能正常运行网页）。"""

    def __init__(self):
        self.available = False
        self.enabled = False
        self._lock = threading.Lock()
        self._cfg = read_initial_config()
        try:
            import rclpy
            from geometry_msgs.msg import TransformStamped
            from tf2_ros import TransformBroadcaster

            self._rclpy = rclpy
            self._TransformStamped = TransformStamped
            rclpy.init()
            self._node = rclpy.create_node("camera_extrinsic_web_tf")
            self._br = TransformBroadcaster(self._node)
            self.available = True
            self._thread = threading.Thread(target=self._spin_loop, daemon=True)
            self._thread.start()
        except Exception:
            self.available = False

    def update(self, cfg: dict, enabled: bool):
        with self._lock:
            self._cfg.update(cfg)
            self.enabled = bool(enabled) and self.available

    def _spin_loop(self):
        import time

        while self._rclpy.ok():
            with self._lock:
                enabled = self.enabled
                cfg = dict(self._cfg)
            if enabled:
                qx, qy, qz, qw = rpy_deg_to_quat(cfg["roll"], cfg["pitch"], cfg["yaw"])
                t = self._TransformStamped()
                t.header.stamp = self._node.get_clock().now().to_msg()
                t.header.frame_id = "base_link"
                t.child_frame_id = "camera_link_preview"
                t.transform.translation.x = float(cfg["x"])
                t.transform.translation.y = float(cfg["y"])
                t.transform.translation.z = float(cfg["z"])
                t.transform.rotation.x = qx
                t.transform.rotation.y = qy
                t.transform.rotation.z = qz
                t.transform.rotation.w = qw
                self._br.sendTransform(t)
            self._rclpy.spin_once(self._node, timeout_sec=0.05)
            time.sleep(0.05)


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>336L 相机 ↔ base_link 外参标定工具</title>
<style>
  :root {
    --bg: #0f172a;
    --panel: #1e293b;
    --border: #334155;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
  }
  * { box-sizing: border-box; }
  body {
    margin: 0; font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    background: var(--bg); color: var(--text); display: flex; flex-direction: column; height: 100vh;
  }
  header {
    padding: 12px 20px; border-bottom: 1px solid var(--border);
    display: flex; align-items: center; justify-content: space-between; background: #111827;
  }
  header h1 { margin: 0; font-size: 17px; font-weight: 600; }
  header .sub { font-size: 12px; color: var(--muted); }
  main { flex: 1; display: grid; grid-template-columns: 1fr 410px; min-height: 0; }
  .views { display: grid; grid-template-rows: 1.35fr 1fr; gap: 10px; padding: 12px; min-height: 0; }
  .sub-views { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; min-height: 0; }
  .card {
    background: var(--panel); border: 1px solid var(--border); border-radius: 10px;
    display: flex; flex-direction: column; overflow: hidden; min-height: 0;
  }
  .card-title {
    padding: 7px 12px; font-size: 12px; font-weight: 600; color: var(--muted);
    border-bottom: 1px solid var(--border); display: flex; justify-content: space-between;
  }
  canvas { width: 100%; height: 100%; display: block; cursor: grab; }
  canvas:active { cursor: grabbing; }
  .controls {
    border-left: 1px solid var(--border); padding: 14px 16px; overflow-y: auto;
    display: flex; flex-direction: column; gap: 12px; background: #111827;
  }
  .group {
    background: var(--panel); border: 1px solid var(--border); border-radius: 8px; padding: 10px 12px;
  }
  .group h2 { margin: 0 0 8px 0; font-size: 13px; color: var(--accent); }
  .row { display: grid; grid-template-columns: 92px 1fr 78px; align-items: center; gap: 8px; margin-bottom: 6px; }
  .row label { font-size: 12px; color: var(--text); }
  input[type=range] { width: 100%; accent-color: var(--accent); }
  input[type=number] {
    width: 100%; background: #0f172a; color: var(--text); border: 1px solid var(--border);
    border-radius: 5px; padding: 4px 6px; font-size: 12px; font-family: monospace;
  }
  .check { display: flex; align-items: center; gap: 8px; font-size: 12px; margin: 5px 0; cursor: pointer; }
  .btns { display: flex; gap: 8px; }
  button {
    flex: 1; padding: 9px 12px; border: none; border-radius: 7px; font-size: 13px;
    font-weight: 600; cursor: pointer; transition: opacity .15s;
  }
  button:hover { opacity: 0.9; }
  .btn-save { background: var(--ok); color: #052e16; }
  .btn-reset { background: #334155; color: var(--text); flex: 0.55; }
  pre {
    margin: 0; padding: 8px; background: #0f172a; border-radius: 6px; font-size: 11px;
    color: #cbd5e1; overflow-x: auto; line-height: 1.45;
  }
  .toast {
    padding: 8px 10px; border-radius: 6px; font-size: 12px; display: none;
    background: rgba(34,197,94,0.16); border: 1px solid var(--ok); color: #bbf7d0;
  }
  .warn-box {
    padding: 7px 9px; border-radius: 6px; font-size: 11px; display: none;
    background: rgba(245,158,11,0.15); border: 1px solid var(--warn); color: #fde68a;
  }
</style>
</head>
<body>
<header>
  <div>
    <h1>336L 相机 ↔ base_link 相对外参交互标定</h1>
    <div class="sub">坐标系约定: REP-103 (+X 前 / +Y 左 / +Z 上) · 左侧 3D 视图可鼠标左键旋转、滚轮缩放</div>
  </div>
  <div id="rosBadge" class="sub">ROS2 TF 预览: 检测中...</div>
</header>

<main>
  <div class="views">
    <div class="card">
      <div class="card-title"><span>3D 交互视图（拖动旋转 / 滚轮缩放）</span><span>红:+X前 · 绿:+Y左 · 蓝:+Z上</span></div>
      <canvas id="c3d"></canvas>
    </div>
    <div class="sub-views">
      <div class="card">
        <div class="card-title"><span>侧视图 (X-Z 矢状面)</span><span>机身离地与相机高度/俯仰</span></div>
        <canvas id="cSide"></canvas>
      </div>
      <div class="card">
        <div class="card-title"><span>俯视图 (X-Y 水平面)</span><span>前后/左右与偏航对齐</span></div>
        <canvas id="cTop"></canvas>
      </div>
    </div>
  </div>

  <div class="controls">
    <div class="group">
      <h2>深度相机外参 (base_link → depth_sensor)</h2>
      <div class="row"><label>X 前后 (m)</label><input id="rx" type="range" min="-0.6" max="0.6" step="0.002" /><input id="nx" type="number" step="0.002" /></div>
      <div class="row"><label>Y 左右 (m)</label><input id="ry" type="range" min="-0.4" max="0.4" step="0.002" /><input id="ny" type="number" step="0.002" /></div>
      <div class="row"><label>Z 上下 (m)</label><input id="rz" type="range" min="-0.2" max="0.6" step="0.002" /><input id="nz" type="number" step="0.002" /></div>
      <div class="row"><label>Roll (°)</label><input id="rr" type="range" min="-45" max="45" step="0.5" /><input id="nr" type="number" step="0.5" /></div>
      <div class="row"><label>Pitch (°)</label><input id="rp" type="range" min="-45" max="45" step="0.5" /><input id="np" type="number" step="0.5" /></div>
      <div class="row"><label>Yaw (°)</label><input id="ryaw" type="range" min="-180" max="180" step="0.5" /><input id="nyaw" type="number" step="0.5" /></div>
    </div>

    <div class="group">
      <h2>整机顶部防撞包络</h2>
      <div class="row"><label>body_top (m)</label><input id="rtop" type="range" min="0.15" max="0.8" step="0.005" /><input id="ntop" type="number" step="0.005" /></div>
      <div id="topWarn" class="warn-box"></div>
    </div>

    <div class="group">
      <h2>保存选项</h2>
      <label class="check"><input id="chkPlanner" type="checkbox" checked /> 同步写入 planner.yaml（源码 + install，立即生效）</label>
      <label class="check"><input id="chkScripts" type="checkbox" checked /> 同步写入定位/建图脚本 B2C_XYZ / B2C_QUAT</label>
      <label class="check" id="rosCheckWrap"><input id="chkRos" type="checkbox" /> 实时广播 TF (base_link → camera_link_preview)</label>
      <div class="btns" style="margin-top:8px;">
        <button class="btn-save" id="btnSave">保存外参配置</button>
        <button class="btn-reset" id="btnReset">恢复读取</button>
      </div>
      <div id="toast" class="toast" style="margin-top:8px;"></div>
    </div>

    <div class="group">
      <h2>实时输出参数</h2>
      <pre id="outBox"></pre>
    </div>
  </div>
</main>

<script>
const state = {
  x: -0.1517, y: 0, z: 0.0751, roll: 0, pitch: 0, yaw: 0,
  body_top_offset: 0.328
};
let initialCfg = {...state};
let camOrbit = { yaw: -0.65, pitch: 0.42, scale: 360 };
let bodyMesh = null;

const pairs = [
  ["rx", "nx", "x"], ["ry", "ny", "y"], ["rz", "nz", "z"],
  ["rr", "nr", "roll"], ["rp", "np", "pitch"], ["ryaw", "nyaw", "yaw"],
  ["rtop", "ntop", "body_top_offset"],
];

function syncInputs() {
  for (const [rid, nid, k] of pairs) {
    document.getElementById(rid).value = state[k];
    document.getElementById(nid).value = Number(state[k]).toFixed(3);
  }
}

function rpyToMat(rDeg, pDeg, yDeg) {
  const r = rDeg * Math.PI / 180, p = pDeg * Math.PI / 180, y = yDeg * Math.PI / 180;
  const cr = Math.cos(r), sr = Math.sin(r);
  const cp = Math.cos(p), sp = Math.sin(p);
  const cy = Math.cos(y), sy = Math.sin(y);
  return [
    [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
    [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
    [-sp,   cp*sr,            cp*cr]
  ];
}

function rpyToQuat(rDeg, pDeg, yDeg) {
  const r = rDeg * Math.PI / 360, p = pDeg * Math.PI / 360, y = yDeg * Math.PI / 360;
  const cr = Math.cos(r), sr = Math.sin(r), cp = Math.cos(p), sp = Math.sin(p), cy = Math.cos(y), sy = Math.sin(y);
  return [
    sr*cp*cy - cr*sp*sy,
    cr*sp*cy + sr*cp*sy,
    cr*cp*sy - sr*sp*cy,
    cr*cp*cy + sr*sp*sy
  ];
}

function xformPt(R, t, p) {
  return [
    R[0][0]*p[0] + R[0][1]*p[1] + R[0][2]*p[2] + t[0],
    R[1][0]*p[0] + R[1][1]*p[1] + R[1][2]*p[2] + t[1],
    R[2][0]*p[0] + R[2][1]*p[1] + R[2][2]*p[2] + t[2]
  ];
}

function proj3DDepth(p, w, h) {
  const cy = Math.cos(camOrbit.yaw), sy = Math.sin(camOrbit.yaw);
  const cp = Math.cos(camOrbit.pitch), sp = Math.sin(camOrbit.pitch);
  const x1 = cy * p[0] - sy * p[1];
  const y1 = sy * p[0] + cy * p[1];
  const z1 = p[2] - 0.12;
  const x2 = x1;
  const y2 = cp * y1 - sp * z1;
  const z2 = sp * y1 + cp * z1;
  const depth = 2.6 + y2;
  const s = camOrbit.scale / Math.max(0.5, depth);
  return [w * 0.5 + x2 * s, h * 0.55 - z2 * s, depth];
}

function proj3D(p, w, h) {
  const res = proj3DDepth(p, w, h);
  return [res[0], res[1]];
}

function drawLine3D(ctx, w, h, a, b, color, width=1.5, dash=[]) {
  const pa = proj3D(a, w, h), pb = proj3D(b, w, h);
  ctx.save(); ctx.strokeStyle = color; ctx.lineWidth = width; ctx.setLineDash(dash);
  ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]); ctx.stroke();
  ctx.restore();
}

function drawBox3D(ctx, w, h, R, t, hx, hy, hz, color, dash=[]) {
  const c = [
    [-hx,-hy,-hz],[hx,-hy,-hz],[hx,hy,-hz],[-hx,hy,-hz],
    [-hx,-hy,hz],[hx,-hy,hz],[hx,hy,hz],[-hx,hy,hz]
  ].map(p => xformPt(R, t, p));
  const e = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
  for (const [i,j] of e) drawLine3D(ctx, w, h, c[i], c[j], color, 1.5, dash);
}

function draw3D() {
  const cv = document.getElementById("c3d");
  const dpr = window.devicePixelRatio || 1;
  cv.width = cv.clientWidth * dpr; cv.height = cv.clientHeight * dpr;
  const ctx = cv.getContext("2d"); ctx.scale(dpr, dpr);
  const w = cv.clientWidth, h = cv.clientHeight;
  ctx.clearRect(0, 0, w, h);

  // Ground grid z = -0.2822 (nominal standing)
  const zg = -0.2822;
  for (let i = -5; i <= 5; i++) {
    drawLine3D(ctx, w, h, [i*0.2, -1, zg], [i*0.2, 1, zg], "rgba(148,163,184,0.16)", 1);
    drawLine3D(ctx, w, h, [-1, i*0.2, zg], [1, i*0.2, zg], "rgba(148,163,184,0.16)", 1);
  }

  // Robot base_link mesh (from slash_description/meshes/base_link.STL)
  const I = [[1,0,0],[0,1,0],[0,0,1]];
  if (bodyMesh && bodyMesh.tris && bodyMesh.tris.length > 0) {
    const projected = [];
    for (const tri of bodyMesh.tris) {
      const p0 = proj3DDepth([tri[0], tri[1], tri[2]], w, h);
      const p1 = proj3DDepth([tri[3], tri[4], tri[5]], w, h);
      const p2 = proj3DDepth([tri[6], tri[7], tri[8]], w, h);
      projected.push({
        p0, p1, p2,
        d: (p0[2] + p1[2] + p2[2]) / 3.0,
        shade: tri[9]
      });
    }
    projected.sort((a, b) => b.d - a.d);
    for (const t of projected) {
      const lum = Math.round(110 + 95 * t.shade);
      ctx.fillStyle = `rgba(${lum}, ${lum + 10}, ${lum + 22}, 0.55)`;
      ctx.beginPath();
      ctx.moveTo(t.p0[0], t.p0[1]);
      ctx.lineTo(t.p1[0], t.p1[1]);
      ctx.lineTo(t.p2[0], t.p2[1]);
      ctx.closePath();
      ctx.fill();
    }
  } else {
    drawBox3D(ctx, w, h, I, [0,0,0.12], 0.15, 0.14, 0.12, "#64748b");
  }
  drawBox3D(ctx, w, h, I, [0,0,state.body_top_offset*0.5], 0.24, 0.18, state.body_top_offset*0.5, "rgba(245,158,11,0.45)", [4,4]);

  // base_link axes
  drawLine3D(ctx, w, h, [0,0,0], [0.22,0,0], "#ef4444", 2.5);
  drawLine3D(ctx, w, h, [0,0,0], [0,0.22,0], "#22c55e", 2.5);
  drawLine3D(ctx, w, h, [0,0,0], [0,0,0.22], "#3b82f6", 2.5);

  // Camera box + frustum + axes
  const R = rpyToMat(state.roll, state.pitch, state.yaw);
  const t = [state.x, state.y, state.z];
  drawBox3D(ctx, w, h, R, t, 0.025, 0.06, 0.025, "#38bdf8");
  drawLine3D(ctx, w, h, [0,0,0], t, "#94a3b8", 1.2, [3,3]);

  const camAxes = [[0.14,0,0,"#f87171"],[0,0.14,0,"#4ade80"],[0,0,0.14,"#60a5fa"]];
  for (const [ax,ay,az,col] of camAxes) {
    drawLine3D(ctx, w, h, t, xformPt(R, t, [ax,ay,az]), col, 2);
  }
  const fPts = [[0.45,0.28,0.18],[0.45,-0.28,0.18],[0.45,-0.28,-0.18],[0.45,0.28,-0.18]].map(p => xformPt(R, t, p));
  for (let i=0; i<4; i++) {
    drawLine3D(ctx, w, h, t, fPts[i], "rgba(56,189,248,0.65)", 1.3);
    drawLine3D(ctx, w, h, fPts[i], fPts[(i+1)%4], "rgba(56,189,248,0.5)", 1.2);
  }
}

function draw2D(canvasId, mode) {
  const cv = document.getElementById(canvasId);
  const dpr = window.devicePixelRatio || 1;
  cv.width = cv.clientWidth * dpr; cv.height = cv.clientHeight * dpr;
  const ctx = cv.getContext("2d"); ctx.scale(dpr, dpr);
  const w = cv.clientWidth, h = cv.clientHeight;
  ctx.clearRect(0, 0, w, h);

  const scale = Math.min(w, h) * 0.72;
  const ox = w * 0.45, oy = mode === "side" ? h * 0.62 : h * 0.5;
  const toPx = (u, v) => [ox + u * scale, oy - v * scale];

  ctx.strokeStyle = "rgba(148,163,184,0.2)"; ctx.lineWidth = 1;
  ctx.beginPath(); ctx.moveTo(0, oy); ctx.lineTo(w, oy); ctx.moveTo(ox, 0); ctx.lineTo(ox, h); ctx.stroke();

  if (mode === "side") {
    // ground line
    const [, gy] = toPx(0, -0.2822);
    ctx.strokeStyle = "#475569"; ctx.setLineDash([4,4]);
    ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke(); ctx.setLineDash([]);
    // body mesh projection
    if (bodyMesh && bodyMesh.tris && bodyMesh.tris.length > 0) {
      ctx.fillStyle = "rgba(148,163,184,0.32)";
      for (const tri of bodyMesh.tris) {
        const a = toPx(tri[0], tri[2]), b = toPx(tri[3], tri[5]), c = toPx(tri[6], tri[8]);
        ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.lineTo(c[0], c[1]); ctx.closePath(); ctx.fill();
      }
    }
    const [tx1, ty1] = toPx(-0.24, state.body_top_offset), [tx2, ty2] = toPx(0.24, 0);
    ctx.strokeStyle = "rgba(245,158,11,0.75)"; ctx.setLineDash([4,4]);
    ctx.strokeRect(tx1, ty1, tx2-tx1, ty2-ty1); ctx.setLineDash([]);
  } else {
    if (bodyMesh && bodyMesh.tris && bodyMesh.tris.length > 0) {
      ctx.fillStyle = "rgba(148,163,184,0.32)";
      for (const tri of bodyMesh.tris) {
        const a = toPx(tri[0], tri[1]), b = toPx(tri[3], tri[4]), c = toPx(tri[6], tri[7]);
        ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.lineTo(c[0], c[1]); ctx.closePath(); ctx.fill();
      }
    }
  }

  const R = rpyToMat(state.roll, state.pitch, state.yaw);
  const t = [state.x, state.y, state.z];
  const cu = mode === "side" ? state.x : state.x;
  const cvv = mode === "side" ? state.z : state.y;
  const [cx, cy] = toPx(cu, cvv);
  const tip = xformPt(R, t, [0.42, 0, 0]);
  const [tx, ty] = toPx(tip[0], mode === "side" ? tip[2] : tip[1]);
  ctx.strokeStyle = "#38bdf8"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(cx, cy); ctx.lineTo(tx, ty); ctx.stroke();
  ctx.fillStyle = "#38bdf8"; ctx.beginPath(); ctx.arc(cx, cy, 5, 0, Math.PI*2); ctx.fill();
}

function updateOutput() {
  const q = rpyToQuat(state.roll, state.pitch, state.yaw);
  const warn = document.getElementById("topWarn");
  if (state.z + 0.03 > state.body_top_offset) {
    warn.style.display = "block";
    warn.textContent = `注意: 相机中心 z(${state.z.toFixed(3)}m) 接近或高于 body_top_offset(${state.body_top_offset.toFixed(3)}m)，请适当调大 body_top_offset 以防碰撞。`;
  } else {
    warn.style.display = "none";
  }
  document.getElementById("outBox").textContent =
`depth_extrinsic_xyz: [${state.x.toFixed(4)}, ${state.y.toFixed(4)}, ${state.z.toFixed(4)}]
depth_extrinsic_rpy: [${state.roll.toFixed(2)}, ${state.pitch.toFixed(2)}, ${state.yaw.toFixed(2)}]
quat (xyzw): [${q.map(v => v.toFixed(5)).join(", ")}]
body_top_offset: ${state.body_top_offset.toFixed(4)}
B2C_XYZ: --x ${state.x.toFixed(6)} --y ${state.y.toFixed(6)} --z ${state.z.toFixed(6)}
B2C_QUAT: --qx ${q[0].toFixed(6)} --qy ${q[1].toFixed(6)} --qz ${q[2].toFixed(6)} --qw ${q[3].toFixed(6)}`;
}

let tfTimer = null;
function pushPreviewTf() {
  if (!document.getElementById("chkRos").checked) return;
  if (tfTimer) clearTimeout(tfTimer);
  tfTimer = setTimeout(() => {
    fetch("/api/preview", {
      method: "POST",
      headers: {"Content-Type": "application/json"},
      body: JSON.stringify({ ...state, enabled: true })
    }).catch(() => {});
  }, 50);
}

function renderAll() {
  draw3D(); draw2D("cSide", "side"); draw2D("cTop", "top"); updateOutput(); pushPreviewTf();
}

for (const [rid, nid, k] of pairs) {
  const rEl = document.getElementById(rid), nEl = document.getElementById(nid);
  rEl.addEventListener("input", () => { state[k] = parseFloat(rEl.value); nEl.value = rEl.value; renderAll(); });
  nEl.addEventListener("input", () => {
    const v = parseFloat(nEl.value);
    if (!Number.isNaN(v)) { state[k] = v; rEl.value = v; renderAll(); }
  });
}

document.getElementById("chkRos").addEventListener("change", (e) => {
  fetch("/api/preview", {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify({ ...state, enabled: e.target.checked })
  }).catch(() => {});
});

document.getElementById("btnSave").addEventListener("click", async () => {
  const res = await fetch("/api/save", {
    method: "POST",
    headers: {"Content-Type": "application/json"},
    body: JSON.stringify({
      ...state,
      sync_planner: document.getElementById("chkPlanner").checked,
      sync_scripts: document.getElementById("chkScripts").checked
    })
  });
  const data = await res.json();
  const toast = document.getElementById("toast");
  toast.style.display = "block";
  toast.textContent = "已保存: " + data.updated_files.map(f => f.split("/").slice(-2).join("/")).join(", ");
  setTimeout(() => { toast.style.display = "none"; }, 5000);
});

document.getElementById("btnReset").addEventListener("click", () => {
  Object.assign(state, initialCfg); syncInputs(); renderAll();
});

// 3D canvas orbit mouse interaction
const c3d = document.getElementById("c3d");
let dragging = false, lastX = 0, lastY = 0;
c3d.addEventListener("mousedown", (e) => { dragging = true; lastX = e.clientX; lastY = e.clientY; });
window.addEventListener("mouseup", () => { dragging = false; });
window.addEventListener("mousemove", (e) => {
  if (!dragging) return;
  camOrbit.yaw += (e.clientX - lastX) * 0.008;
  camOrbit.pitch = Math.max(-1.2, Math.min(1.3, camOrbit.pitch + (e.clientY - lastY) * 0.008));
  lastX = e.clientX; lastY = e.clientY;
  draw3D();
});
c3d.addEventListener("wheel", (e) => {
  e.preventDefault();
  camOrbit.scale = Math.max(120, Math.min(900, camOrbit.scale - e.deltaY * 0.35));
  draw3D();
});

window.addEventListener("resize", renderAll);

fetch("/api/mesh").then(r => r.json()).then(mesh => {
  bodyMesh = mesh;
  renderAll();
}).catch(() => {});

fetch("/api/config").then(r => r.json()).then(data => {
  Object.assign(state, data.config);
  initialCfg = {...state};
  const badge = document.getElementById("rosBadge");
  if (data.ros_available) {
    badge.textContent = "ROS2 TF 预览: 可用";
    badge.style.color = "#4ade80";
  } else {
    badge.textContent = "ROS2 TF 预览: 未检测到 rclpy（纯网页模式）";
    document.getElementById("chkRos").disabled = true;
  }
  syncInputs(); renderAll();
});
</script>
</body>
</html>
"""


def make_handler(ros_tf: OptionalRosTfBroadcaster):
    class Handler(http.server.BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _send_json(self, code: int, obj: dict):
            raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Content-Length", str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path == "/" or self.path.startswith("/index"):
                raw = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
            elif self.path == "/api/config":
                self._send_json(200, {
                    "config": read_initial_config(),
                    "ros_available": ros_tf.available,
                })
            elif self.path == "/api/mesh":
                self._send_json(200, BODY_MESH_CACHE)
            else:
                self._send_json(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            if self.path == "/api/save":
                cfg, updated = save_config(body)
                ros_tf.update(cfg, ros_tf.enabled)
                self._send_json(200, {"ok": True, "config": cfg, "updated_files": updated})
            elif self.path == "/api/preview":
                ros_tf.update(body, body.get("enabled", False))
                self._send_json(200, {"ok": True})
            else:
                self._send_json(404, {"error": "not found"})

    return Handler


class ThreadingHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    parser = argparse.ArgumentParser(description="336L 相机与 base_link 相对外参可视化标定网页")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()

    ros_tf = OptionalRosTfBroadcaster()
    server = ThreadingHTTPServer((args.host, args.port), make_handler(ros_tf))
    print(f"[camera_extrinsic_web] 已启动: http://{args.host}:{args.port} (ROS2 TF预览={'可用' if ros_tf.available else '离线模式'})")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
