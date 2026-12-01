#!/bin/bash
# 用同一份 raw_bag 自动回放消融实验（Baseline / Ablation / Ours）
# 用法: bash /data/robot_core/tools/run_ablation_replay.sh <bag_dir> <prefix>
# 例:   bash /data/robot_core/tools/run_ablation_replay.sh /data/robot_core/data/perception_exp/S1_20261201_123301/raw_bag S1
set -e

BAG_DIR="${1:?请传入 raw_bag 目录}"
PREFIX="${2:-S1}"
ROBOT_CORE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]:-$0}")")/.." && pwd)"
DETECTOR_YAML_SRC="$ROBOT_CORE/perception/visual_dynamic_perception/runtime/336l/detector.yaml"
CALIB_JSON="$ROBOT_CORE/perception/visual_dynamic_perception/runtime/336l/calibration.json"
DETECTOR_BIN="$ROBOT_CORE/install/ws_perception/onboard_detector/lib/onboard_detector/detector_node"
OUT_ROOT="$ROBOT_CORE/data/perception_exp/ablation_${PREFIX}"
TMP_DIR="/tmp/ablation_${PREFIX}"
mkdir -p "$OUT_ROOT" "$TMP_DIR"

source /opt/ros/humble/setup.bash
source "$ROBOT_CORE/install/ws_nav/setup.bash"
source "$ROBOT_CORE/install/ws_perception/setup.bash" 2>/dev/null || true

cleanup_nodes() {
    pkill -f "detector_node" 2>/dev/null || true
    pkill -f "yolo_semantics.py" 2>/dev/null || true
    pkill -f "onboard_to_frs_bridge.py" 2>/dev/null || true
    pkill -f "perception_eval_logger.py.*8766" 2>/dev/null || true
    pkill -f "ros2 bag play" 2>/dev/null || true
    sleep 1
}
trap cleanup_nodes EXIT

run_case() {
    local name="$1"
    local geom="$2"
    local sem="$3"
    local req_sem="$4"

    echo "=== [$PREFIX] 运行消融组: $name (geom=$geom, sem=$sem, req_sem=$req_sem) ==="
    cleanup_nodes

    local yaml_path="$TMP_DIR/${name}_detector.yaml"
    python3 - "$DETECTOR_YAML_SRC" "$yaml_path" "$geom" "$sem" "$req_sem" <<'PY'
import sys, yaml
src, dst, geom, sem, req = sys.argv[1], sys.argv[2], sys.argv[3] == 'true', sys.argv[4] == 'true', sys.argv[5] == 'true'
cfg = yaml.safe_load(open(src))
p = cfg['/dynamic_detector']['ros__parameters']['onboard_detector']
p['odom_topic'] = '/odometry_base'
p['geometry_motion_classifier'] = geom
p['semantic_assist'] = sem
p['require_semantic_support'] = req
open(dst, 'w').write(yaml.safe_dump(cfg, sort_keys=False))
PY

    if [ "$sem" = "true" ]; then
        PERSON_ONLY=1 python3 "$ROBOT_CORE/perception/visual_dynamic_perception/scripts/yolo_semantics.py" \
            --calibration "$CALIB_JSON" --ros-args -p use_sim_time:=true \
            > "$TMP_DIR/${name}_yolo.log" 2>&1 &
    fi

    "$DETECTOR_BIN" --ros-args --params-file "$yaml_path" -p use_sim_time:=true \
        > "$TMP_DIR/${name}_detector.log" 2>&1 &

    python3 "$ROBOT_CORE/tools/onboard_to_frs_bridge.py" --ros-args -p use_sim_time:=true \
        > "$TMP_DIR/${name}_bridge.log" 2>&1 &

    python3 "$ROBOT_CORE/tools/perception_eval_logger.py" \
        --out-dir "$OUT_ROOT" --port 8766 --ros-args -p use_sim_time:=true \
        > "$TMP_DIR/${name}_logger.log" 2>&1 &

    # 等 Web 控制台与 BPU YOLO 就绪
    for _ in $(seq 1 30); do
        if curl -sf http://127.0.0.1:8766/api/status >/dev/null 2>&1; then
            break
        fi
        sleep 0.5
    done
    sleep 2

    curl -sf -X POST "http://127.0.0.1:8766/api/start?name=${PREFIX}_${name}&bag=0" >/dev/null
    ros2 bag play "$BAG_DIR" --clock > "$TMP_DIR/${name}_play.log" 2>&1
    sleep 1
    curl -sf -X POST "http://127.0.0.1:8766/api/stop" >/dev/null
    echo "=== [$PREFIX] 完成: $name ==="
}

run_case "Baseline" "false" "false" "false"
run_case "Ablation_NoSem" "true" "false" "false"
run_case "Ours" "true" "true" "true"

echo "全部消融回放完成！数据目录: $OUT_ROOT"
ls -la "$OUT_ROOT"
