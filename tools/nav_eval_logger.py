#!/usr/bin/env python3
"""
ROS 2 真机导航全链路实验录制工具（Web 控制台 + ros2 bag + 关键指标 CSV）。

功能:
  1. Web 控制台（默认端口 8766）：实时显示定位、真实腿高、下发腿高、速度指令、
     规划器/控制器状态，支持自定义实验名称一键开始/停止/删除录制。
  2. 支持两种 ros2 bag 录制档位：
     - compact（默认）：TF + 里程计 + 腿高/底盘 + 规划路径/状态 + 占用点云（轻量不掉帧）
     - full：在 compact 基础上增加 /camera/depth/image_raw 等原始传感器用于离线重放
  3. 同步输出 nav_metrics.csv（~20Hz 关键状态时序）和 meta.json，方便事后快速画图分析。

用法:
  source /data/robot_core/setup.sh
  python3 /data/robot_core/tools/nav_eval_logger.py --port 8766
"""

import argparse
import csv
import datetime
import json
import math
import os
import re
import shutil
import signal
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

ROBOT_CORE = Path(__file__).resolve().parent.parent
DEFAULT_OUT_DIR = ROBOT_CORE / "data" / "nav_exp"

TOPICS_COMPACT = [
    "/tf",
    "/tf_static",
    "/odometry_base",
    "/odometry_global",
    "/robot_joint_states",
    "/robot/leg_height",
    "/leg_height_cmd",
    "/cmd_posture",
    "/cmd_vel",
    "/goal_pose",
    "/move_base_simple/goal",
    "/planner/goal_world",
    "/planning/status",
    "/height_control/state",
    "/planning/bspline",
    "/optimal_list",
    "/a_star_list",
    "/self_inflation",
    "/dynamic_obstacles/tracks",
    "/grid_map/occupancy",
    "/grid_map/occupancy_inflate",
]

TOPICS_FULL_EXTRA = [
    "/camera/depth/image_raw",
    "/camera/depth/camera_info",
    "/camera/color/camera_info",
    "/grid_map/depth_cloud",
]

CSV_HEADER = [
    "t_wall",
    "t_rel_s",
    "odom_x",
    "odom_y",
    "odom_z",
    "odom_yaw",
    "h_real",
    "h_cmd",
    "cmd_vx",
    "cmd_wz",
    "h_state",
    "p_state",
]


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _sanitize_name(name: str) -> str:
    cleaned = re.sub(r"[^A-Za-z0-9_\-\u4e00-\u9fff]+", "_", (name or "").strip())
    return cleaned.strip("_") or datetime.datetime.now().strftime("nav_%Y%m%d_%H%M%S")


class NavRecorderManager:
    def __init__(self, out_dir: Path):
        self.out_dir = out_dir
        self.out_dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self.recording = False
        self.exp_name = ""
        self.exp_dir = None
        self.bag_proc = None
        self.csv_file = None
        self.csv_writer = None
        self.start_time = 0.0
        self.sample_count = 0
        self.profile = "compact"
        self.ros_available = False

        self.state = {
            "odom_x": None,
            "odom_y": None,
            "odom_z": None,
            "odom_yaw": None,
            "h_real": None,
            "h_cmd": None,
            "cmd_vx": None,
            "cmd_wz": None,
            "h_state": "",
            "p_state": "",
            "last_odom_t": 0.0,
        }

    def attach_ros(self):
        try:
            import rclpy
            from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            from std_msgs.msg import Float32, String

            self._rclpy = rclpy
            rclpy.init()
            self._node = rclpy.create_node("nav_eval_logger")
            self._node.create_subscription(Odometry, "/odometry_base", self._on_odom, qos_profile_sensor_data)
            self._node.create_subscription(Float32, "/robot/leg_height", self._on_h_real, 10)
            self._node.create_subscription(Float32, "/leg_height_cmd", self._on_h_cmd, 10)
            self._node.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
            self._node.create_subscription(String, "/height_control/state", self._on_h_state, 10)
            self._node.create_subscription(
                String,
                "/planning/status",
                self._on_p_state,
                QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
            )
            self._node.create_timer(0.05, self._on_timer)
            self.ros_available = True
            threading.Thread(target=self._spin_loop, daemon=True).start()
        except Exception:
            self.ros_available = False

    def _spin_loop(self):
        while self._rclpy.ok():
            self._rclpy.spin_once(self._node, timeout_sec=0.05)

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        with self._lock:
            self.state["odom_x"] = round(float(p.x), 4)
            self.state["odom_y"] = round(float(p.y), 4)
            self.state["odom_z"] = round(float(p.z), 4)
            self.state["odom_yaw"] = round(_yaw_from_quat(q.x, q.y, q.z, q.w), 4)
            self.state["last_odom_t"] = time.time()

    def _on_h_real(self, msg):
        with self._lock:
            self.state["h_real"] = round(float(msg.data), 4)

    def _on_h_cmd(self, msg):
        with self._lock:
            self.state["h_cmd"] = round(float(msg.data), 4)

    def _on_cmd_vel(self, msg):
        with self._lock:
            self.state["cmd_vx"] = round(float(msg.linear.x), 4)
            self.state["cmd_wz"] = round(float(msg.angular.z), 4)

    def _on_h_state(self, msg):
        with self._lock:
            self.state["h_state"] = msg.data

    def _on_p_state(self, msg):
        with self._lock:
            self.state["p_state"] = msg.data

    def _on_timer(self):
        with self._lock:
            if not self.recording or self.csv_writer is None:
                return
            now = time.time()
            self.csv_writer.writerow([
                f"{now:.3f}",
                f"{now - self.start_time:.3f}",
                self.state["odom_x"],
                self.state["odom_y"],
                self.state["odom_z"],
                self.state["odom_yaw"],
                self.state["h_real"],
                self.state["h_cmd"],
                self.state["cmd_vx"],
                self.state["cmd_wz"],
                self.state["h_state"],
                self.state["p_state"],
            ])
            self.sample_count += 1
            if self.sample_count % 20 == 0 and self.csv_file is not None:
                self.csv_file.flush()

    def start_recording(self, name: str, profile: str):
        with self._lock:
            if self.recording:
                return False, "当前已在录制中"
            safe = _sanitize_name(name)
            ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
            exp_name = f"{safe}_{ts}" if not safe.endswith(ts) else safe
            exp_dir = self.out_dir / exp_name
            if exp_dir.exists():
                exp_dir = self.out_dir / f"{exp_name}_{int(time.time())}"
            exp_dir.mkdir(parents=True, exist_ok=True)

            bag_dir = exp_dir / "bag"
            topics = list(TOPICS_COMPACT)
            if profile == "full":
                topics.extend(TOPICS_FULL_EXTRA)

            csv_path = exp_dir / "nav_metrics.csv"
            self.csv_file = csv_path.open("w", newline="", encoding="utf-8")
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow(CSV_HEADER)

            bag_log = (exp_dir / "rosbag.log").open("w", encoding="utf-8")
            cmd = ["ros2", "bag", "record", "-o", str(bag_dir), "--"] + topics
            self.bag_proc = subprocess.Popen(
                cmd,
                stdout=bag_log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            (exp_dir / "meta.json").write_text(
                json.dumps(
                    {
                        "name": exp_dir.name,
                        "profile": profile,
                        "topics": topics,
                        "started_at": datetime.datetime.now().isoformat(),
                    },
                    indent=2,
                    ensure_ascii=False,
                )
                + "\n",
                encoding="utf-8",
            )
            self.recording = True
            self.exp_name = exp_dir.name
            self.exp_dir = exp_dir
            self.profile = profile
            self.start_time = time.time()
            self.sample_count = 0
            return True, f"已开始录制: {exp_dir.name} ({profile})"

    def stop_recording(self):
        with self._lock:
            if not self.recording:
                return False, "当前未在录制"
            proc = self.bag_proc
            self.bag_proc = None
            if proc is not None and proc.poll() is None:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGINT)
                    proc.wait(timeout=8)
                except Exception:
                    try:
                        os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                    except Exception:
                        pass
            if self.csv_file is not None:
                self.csv_file.flush()
                self.csv_file.close()
                self.csv_file = None
                self.csv_writer = None
            name = self.exp_name
            self.recording = False
            self.exp_name = ""
            self.exp_dir = None
            return True, f"已停止并保存: {name}"

    def list_recordings(self):
        items = []
        if not self.out_dir.exists():
            return items
        for d in sorted(self.out_dir.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
            if not d.is_dir():
                continue
            size_bytes = sum(f.stat().st_size for f in d.rglob("*") if f.is_file())
            meta = {}
            meta_f = d / "meta.json"
            if meta_f.exists():
                try:
                    meta = json.loads(meta_f.read_text(encoding="utf-8"))
                except Exception:
                    pass
            items.append({
                "name": d.name,
                "profile": meta.get("profile", "unknown"),
                "size_mb": round(size_bytes / (1024 * 1024), 2),
                "has_bag": (d / "bag").exists(),
                "has_csv": (d / "nav_metrics.csv").exists(),
                "active": self.recording and self.exp_name == d.name,
            })
        return items

    def delete_recording(self, name: str):
        with self._lock:
            if self.recording and self.exp_name == name:
                return False, "不能删除正在录制的实验"
            target = (self.out_dir / name).resolve()
            if not str(target).startswith(str(self.out_dir.resolve())) or not target.exists():
                return False, "目录不存在"
            shutil.rmtree(target)
            return True, f"已删除 {name}"

    def get_status(self):
        with self._lock:
            dur = round(time.time() - self.start_time, 1) if self.recording else 0.0
            bag_mb = 0.0
            if self.recording and self.exp_dir is not None and self.exp_dir.exists():
                bag_mb = round(
                    sum(f.stat().st_size for f in self.exp_dir.rglob("*") if f.is_file()) / (1024 * 1024),
                    2,
                )
            return {
                "recording": self.recording,
                "exp_name": self.exp_name,
                "profile": self.profile,
                "duration_s": dur,
                "samples": self.sample_count,
                "bag_mb": bag_mb,
                "ros_available": self.ros_available,
                "state": dict(self.state),
                "recordings": self.list_recordings(),
                "out_dir": str(self.out_dir),
            }


HTML_PAGE = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8" />
<meta name="viewport" content="width=device-width, initial-scale=1.0" />
<title>336L 导航实验录制控制台</title>
<style>
  :root { --bg:#0f172a; --panel:#1e293b; --border:#334155; --text:#e2e8f0; --muted:#94a3b8; --accent:#38bdf8; --ok:#22c55e; --bad:#ef4444; }
  * { box-sizing:border-box; }
  body { margin:0; font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif; background:var(--bg); color:var(--text); padding:20px; }
  .wrap { max-width:980px; margin:0 auto; display:flex; flex-direction:column; gap:14px; }
  .card { background:var(--panel); border:1px solid var(--border); border-radius:10px; padding:14px 16px; }
  h1 { margin:0 0 4px 0; font-size:18px; }
  h2 { margin:0 0 10px 0; font-size:14px; color:var(--accent); }
  .sub { font-size:12px; color:var(--muted); }
  .row { display:flex; gap:10px; flex-wrap:wrap; align-items:center; }
  input[type=text], select {
    background:#0f172a; color:var(--text); border:1px solid var(--border); border-radius:6px; padding:8px 10px; font-size:13px;
  }
  input[type=text] { flex:1; min-width:220px; }
  button { padding:8px 16px; border:none; border-radius:6px; font-size:13px; font-weight:600; cursor:pointer; }
  .btn-start { background:var(--ok); color:#052e16; }
  .btn-stop { background:var(--bad); color:#fff; }
  .btn-del { background:#334155; color:var(--text); padding:4px 10px; font-size:12px; }
  .grid { display:grid; grid-template-columns:repeat(auto-fit, minmax(150px, 1fr)); gap:10px; }
  .kpi { background:#0f172a; border:1px solid var(--border); border-radius:8px; padding:10px; }
  .kpi .k { font-size:11px; color:var(--muted); }
  .kpi .v { font-size:16px; font-weight:600; margin-top:4px; font-family:monospace; }
  table { width:100%; border-collapse:collapse; font-size:12px; }
  th, td { text-align:left; padding:8px; border-bottom:1px solid var(--border); }
  th { color:var(--muted); }
  .badge { display:inline-block; padding:2px 8px; border-radius:999px; font-size:11px; font-weight:600; }
  .rec { background:rgba(239,68,68,0.2); color:#fca5a5; border:1px solid var(--bad); }
  .idle { background:rgba(148,163,184,0.15); color:var(--muted); }
</style>
</head>
<body>
<div class="wrap">
  <div class="card">
    <h1>336L 导航实验录制控制台</h1>
    <div class="sub">保存路径: <span id="outDir"></span> · <span id="rosStatus"></span></div>
  </div>

  <div class="card">
    <h2>录制控制 <span id="recBadge" class="badge idle">待机</span></h2>
    <div class="row">
      <input id="expName" type="text" placeholder="输入实验名称，如 beam_test_01" value="nav_test" />
      <select id="profile">
        <option value="compact">compact（TF+里程计+腿高+规划+占用点云，推荐）</option>
        <option value="full">full（含 /camera/depth/image_raw 原始深度）</option>
      </select>
      <button id="btnStart" class="btn-start">开始录制</button>
      <button id="btnStop" class="btn-stop" disabled>停止录制</button>
    </div>
    <div id="msgLine" class="sub" style="margin-top:8px;"></div>
  </div>

  <div class="card">
    <h2>实时状态遥测</h2>
    <div class="grid">
      <div class="kpi"><div class="k">位置 (x, y, z)</div><div class="v" id="kPose">-</div></div>
      <div class="kpi"><div class="k">真实腿高 / 下发腿高</div><div class="v" id="kLeg">-</div></div>
      <div class="kpi"><div class="k">速度 (vx, wz)</div><div class="v" id="kVel">-</div></div>
      <div class="kpi"><div class="k">控制器状态</div><div class="v" id="kHState">-</div></div>
      <div class="kpi"><div class="k">规划器状态</div><div class="v" id="kPState">-</div></div>
      <div class="kpi"><div class="k">当前录制大小 / 时长</div><div class="v" id="kRec">-</div></div>
    </div>
  </div>

  <div class="card">
    <h2>已录制实验</h2>
    <table>
      <thead><tr><th>实验目录</th><th>档位</th><th>大小 (MB)</th><th>文件</th><th>操作</th></tr></thead>
      <tbody id="recBody"></tbody>
    </table>
  </div>
</div>

<script>
const fmt = v => v === null || v === undefined ? "-" : Number(v).toFixed(3);
async function refresh() {
  const r = await fetch("/api/status");
  const d = await r.json();
  document.getElementById("outDir").textContent = d.out_dir;
  document.getElementById("rosStatus").textContent = d.ros_available ? "ROS2 已连接" : "ROS2 未连接";
  const badge = document.getElementById("recBadge");
  badge.textContent = d.recording ? `录制中: ${d.exp_name}` : "待机";
  badge.className = "badge " + (d.recording ? "rec" : "idle");
  document.getElementById("btnStart").disabled = d.recording;
  document.getElementById("btnStop").disabled = !d.recording;

  const s = d.state;
  document.getElementById("kPose").textContent = `${fmt(s.odom_x)}, ${fmt(s.odom_y)}, ${fmt(s.odom_z)}`;
  document.getElementById("kLeg").textContent = `${fmt(s.h_real)} / ${fmt(s.h_cmd)}`;
  document.getElementById("kVel").textContent = `${fmt(s.cmd_vx)}, ${fmt(s.cmd_wz)}`;
  document.getElementById("kHState").textContent = s.h_state || "-";
  document.getElementById("kPState").textContent = s.p_state || "-";
  document.getElementById("kRec").textContent = d.recording ? `${d.bag_mb} MB / ${d.duration_s}s` : "-";

  const tb = document.getElementById("recBody");
  tb.innerHTML = d.recordings.map(item => `
    <tr>
      <td>${item.name}${item.active ? " (录制中)" : ""}</td>
      <td>${item.profile}</td>
      <td>${item.size_mb}</td>
      <td>${item.has_bag ? "bag " : ""}${item.has_csv ? "csv" : ""}</td>
      <td>${item.active ? "-" : `<button class="btn-del" onclick="delRec('${item.name}')">删除</button>`}</td>
    </tr>`).join("");
}

document.getElementById("btnStart").onclick = async () => {
  const res = await fetch("/api/start", {
    method:"POST", headers:{"Content-Type":"application/json"},
    body:JSON.stringify({name: document.getElementById("expName").value, profile: document.getElementById("profile").value})
  });
  const d = await res.json();
  document.getElementById("msgLine").textContent = d.message;
  refresh();
};

document.getElementById("btnStop").onclick = async () => {
  const res = await fetch("/api/stop", {method:"POST", headers:{"Content-Type":"application/json"}, body:"{}"});
  const d = await res.json();
  document.getElementById("msgLine").textContent = d.message;
  refresh();
};

async function delRec(name) {
  const res = await fetch("/api/delete", {
    method:"POST", headers:{"Content-Type":"application/json"}, body:JSON.stringify({name})
  });
  const d = await res.json();
  document.getElementById("msgLine").textContent = d.message;
  refresh();
}

refresh();
setInterval(refresh, 1000);
</script>
</body>
</html>
"""


def make_handler(mgr: NavRecorderManager):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def _json(self, code: int, obj: dict):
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
            elif self.path == "/api/status":
                self._json(200, mgr.get_status())
            else:
                self._json(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length", "0"))
            body = json.loads(self.rfile.read(n).decode("utf-8") or "{}")
            if self.path == "/api/start":
                ok, msg = mgr.start_recording(body.get("name", "nav_test"), body.get("profile", "compact"))
                self._json(200 if ok else 400, {"ok": ok, "message": msg})
            elif self.path == "/api/stop":
                ok, msg = mgr.stop_recording()
                self._json(200 if ok else 400, {"ok": ok, "message": msg})
            elif self.path == "/api/delete":
                ok, msg = mgr.delete_recording(body.get("name", ""))
                self._json(200 if ok else 400, {"ok": ok, "message": msg})
            else:
                self._json(404, {"error": "not found"})

    return Handler


class ThreadingHTTPServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def main():
    ap = argparse.ArgumentParser(description="336L 导航实验录制工具（Web 控制台 + ros2 bag + CSV）")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8766)
    ap.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR)
    args = ap.parse_args()

    mgr = NavRecorderManager(args.out_dir)
    mgr.attach_ros()
    srv = ThreadingHTTPServer((args.host, args.port), make_handler(mgr))
    print(f"[nav_eval_logger] 已启动: http://{args.host}:{args.port} (输出目录={args.out_dir}, ROS2={'已连接' if mgr.ros_available else '离线模式'})")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if mgr.recording:
            mgr.stop_recording()
        srv.server_close()


if __name__ == "__main__":
    main()
