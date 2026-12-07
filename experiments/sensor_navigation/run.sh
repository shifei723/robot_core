#!/usr/bin/env bash
set -eo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
ROOT=$(cd "$HERE/../.." && pwd)
EXECUTION_MODEL=${EXECUTION_MODEL:-kinematic}
case "$EXECUTION_MODEL" in kinematic|dynamics) ;; *) echo 'EXECUTION_MODEL 必须是 kinematic 或 dynamics';exit 2;; esac
if [[ "$EXECUTION_MODEL" == dynamics ]];then STOP_POLICY=${STOP_POLICY:-native};else STOP_POLICY=${STOP_POLICY:-supervised};fi
DEFAULT_IMAGE=robot-core-sensor-navigation:jazzy
if [[ "$EXECUTION_MODEL" == dynamics ]]; then DEFAULT_IMAGE=robot-core-sensor-navigation-dynamics:jazzy;fi
IMAGE=${SENSOR_NAV_IMAGE:-$DEFAULT_IMAGE}
EXTRA_MOUNTS=()
if [[ "$EXECUTION_MODEL" == dynamics ]]; then
 REFERENCE=${SLASH_ROBOT_REFERENCE:-$ROOT/../slash_robot_control}
 if [[ ! -f "$REFERENCE/assets/mjcf/slash.xml" ]]; then echo '缺少 Slash 动力学模型；设置 SLASH_ROBOT_REFERENCE';exit 2;fi
 EXTRA_MOUNTS=(-v "$REFERENCE:/slash_reference:ro")
fi
DEFAULT_SIM_RATE=.8
if [[ "$EXECUTION_MODEL" == dynamics ]];then DEFAULT_SIM_RATE=.5;fi
DOMAIN=${ROS_DOMAIN_ID:-181}
SCENE_STYLE=${SCENE_STYLE:-indoor}
HEIGHT_POLICY=${HEIGHT_POLICY:-adaptive}
FIXED_LEG_HEIGHT=${FIXED_LEG_HEIGHT:-.18}
PROFILE=${SENSOR_NAV_PROFILE:-main}
case "$PROFILE" in
 main) BEAM=.68;NOMINAL=.32;;
 tight) BEAM=.61;NOMINAL=.25;;
 stress) BEAM=.59;NOMINAL=.25;;
 *) echo "未知 SENSOR_NAV_PROFILE: $PROFILE";exit 2;;
esac
ACTION=${1:-all}
OUT=${2:-output/sensor_navigation_$(date +%Y%m%d_%H%M%S)}
case "$OUT" in /*) ;; *) OUT="$ROOT/$OUT";; esac
case "$OUT" in "$ROOT"/*) ;; *) echo '输出目录必须位于 robot_core 内'; exit 2;; esac
if [[ ! "$DOMAIN" =~ ^[0-9]+$ ]] || ((DOMAIN>232)); then
  echo 'ROS_DOMAIN_ID 必须是 0~232 的整数；建议使用默认独立域 181'; exit 2
fi
if [[ "$ACTION" != build && ! -x "$ROOT/install/ws_perception/vins/lib/vins/vins_node" ]]; then
  echo '缺少 VINS 可执行文件，请先构建 ws_perception；参阅本目录 README.md'; exit 2
fi
mkdir -p "$OUT"
if [[ "$ACTION" == build ]]; then
  if [[ "$EXECUTION_MODEL" == dynamics ]]; then
   docker build -t robot-core-sensor-navigation:jazzy "$HERE"
   docker build -f "$HERE/Dockerfile.dynamics" -t "$IMAGE" "$HERE"
  else docker build -t "$IMAGE" "$HERE";fi
fi
container="robot-core-sensor-nav-$$"
cleanup() { docker rm -f "$container" >/dev/null 2>&1 || true; }
trap cleanup EXIT INT TERM
docker run -d --init --name "$container" --network host --ipc private --shm-size 1g \
 --user "$(id -u):$(id -g)" -e HOME=/tmp/sensor-nav-home -e ROS_DOMAIN_ID="$DOMAIN" -e ROBOT_CORE=/repo \
 -e ROS_LOCALHOST_ONLY=1 -v "$ROOT:/repo" "${EXTRA_MOUNTS[@]}" "$IMAGE" sleep infinity >/dev/null
inside() { docker exec "$container" bash -c 'cd /repo; mkdir -p "$HOME"; source experiments/sensor_navigation/env.sh; exec "$@"' _ "$@"; }
RELPATH=${OUT#"$ROOT"/}
if [[ "$RELPATH" == "$OUT" ]]; then echo '输出目录必须位于 robot_core 内'; exit 2; fi
DEST="/repo/$RELPATH"
case "$ACTION" in
 build)
  inside bash -c 'source /opt/ros/jazzy/setup.bash; CMAKE_BUILD_PARALLEL_LEVEL=3 MAKEFLAGS=-j3 colcon --log-base log/sensor_navigation build --base-paths navigation/HAVEN-Planner experiments/sensor_navigation/map_evidence --build-base build/sensor_navigation --install-base install/sensor_navigation --packages-up-to haven_planner sensor_navigation_map_evidence --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON -DPython3_EXECUTABLE=/usr/bin/python3'
  ;;
 mapping|all)
  inside python3 experiments/sensor_navigation/run_pipeline.py --stop-policy "$STOP_POLICY" --execution-model "$EXECUTION_MODEL" --phase mapping --scene-style "$SCENE_STYLE" --output "$DEST/mapping" --beam-clearance "$BEAM" --nominal-leg-height "$NOMINAL" --duration 64 --rate "${SIM_RATE:-$DEFAULT_SIM_RATE}" --record
  if [[ "$ACTION" == all ]]; then
   inside python3 experiments/sensor_navigation/run_pipeline.py --stop-policy "$STOP_POLICY" --execution-model "$EXECUTION_MODEL" --phase localization --height-policy "$HEIGHT_POLICY" --fixed-leg-height "$FIXED_LEG_HEIGHT" --output "$DEST/navigation" --database "$DEST/mapping/map.db" --goal "$DEST/mapping/recorded_goal.json" --navigate --duration 100 --rate "${SIM_RATE:-$DEFAULT_SIM_RATE}" --record
  fi
  ;;
 navigation|relocalization)
  MAPPING=${MAPPING_DIR:?请设置 MAPPING_DIR 指向已完成的建图结果目录}
  MAPPING=${MAPPING#"$ROOT"/};MAPPING="/repo/${MAPPING#/repo/}"
  EXTRA=();DURATION=18
  if [[ "$ACTION" == navigation ]]; then EXTRA=(--navigate --goal "$MAPPING/recorded_goal.json");DURATION=100;fi
  inside python3 experiments/sensor_navigation/run_pipeline.py --stop-policy "$STOP_POLICY" --execution-model "$EXECUTION_MODEL" --phase localization --height-policy "$HEIGHT_POLICY" --fixed-leg-height "$FIXED_LEG_HEIGHT" --output "$DEST/$ACTION" --database "$MAPPING/map.db" --duration "$DURATION" --rate "${SIM_RATE:-$DEFAULT_SIM_RATE}" --record "${EXTRA[@]}"
  ;;
 *) echo '用法: run.sh build|mapping|relocalization|navigation|all [输出目录]';exit 2;;
esac
