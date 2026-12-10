#!/bin/bash
# --- robot_core 可移植自定位 ---
ROBOT_CORE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]:-$0}")")/../.." && pwd)"; export ROBOT_CORE
source "$ROBOT_CORE/setup.sh"
# run_336l_vins_navigation.sh — Gemini 336L + VINS + rtabmap 定位 + 动态障碍物感知 + SCAN-Planner 局部导航
#
# 用法:
#   run_336l_vins_navigation.sh                 启动导航(含定位、动态感知与 rviz)
#   run_336l_vins_navigation.sh --no-rviz       纯后台(无 rviz)
#   run_336l_vins_navigation.sh --planner-only  只起规划器(需先起 run_336l_vins_localization.sh)
#   run_336l_vins_navigation.sh status          查看状态
#   run_336l_vins_navigation.sh stop            停止规划器 + 定位
#   run_336l_vins_navigation.sh stop --keep-loc 只停规划器，保留定位
set +u
source "$ROBOT_CORE/scripts/run/navigation_ros_env.sh"

LOG_DIR=/tmp/vins_336l_navigation_logs
source "$ROBOT_CORE/scripts/lib/navigation_processes.sh"
LOC="$ROBOT_CORE/scripts/run/run_336l_vins_localization.sh"
if [ -d "$ROBOT_CORE/install/ws_nav" ]; then
    WS_NAV="$ROBOT_CORE/install/ws_nav"
elif [ -d "$ROBOT_CORE/install/haven" ]; then
    WS_NAV="$ROBOT_CORE/install/haven"
else
    WS_NAV="$ROBOT_CORE/install/ws_nav"
fi
MAP_DIR=${MAP_DIR:-$ROBOT_CORE/data/rtabmap_maps}
NAV_DB=${DB:-$MAP_DIR/rtabmap_336l_vins_v2.db}
RVIZ_CFG=${RVIZ_CFG:-$MAP_DIR/vins_nav.rviz}

ROBOT_MODEL=${ROBOT_MODEL:-slash}
SENSOR_TYPE=${SENSOR_TYPE:-depth}
NAVI_MODE=${NAVI_MODE:-1}
CONTROLLER_MODE=${CONTROLLER_MODE:-closed_loop}
USE_GPU=${USE_GPU:-false}

# 336L 默认使用 onboard_detector + BPU YOLO11n + FRS 桥接（可设 ONBOARD_DETECTOR=false 切回 geometric_obstacles）
ONBOARD_DETECTOR=${ONBOARD_DETECTOR:-true}
if [ "$ONBOARD_DETECTOR" = "true" ]; then
    GEOMETRIC_PERCEPTION=${GEOMETRIC_PERCEPTION:-false}
else
    GEOMETRIC_PERCEPTION=${GEOMETRIC_PERCEPTION:-true}
fi
YOLO_ASSIST=${YOLO_ASSIST:-1}
PERSON_ONLY=${PERSON_ONLY:-0}
GEOMETRIC_GROUND_Z=${GEOMETRIC_GROUND_Z:-0.0}
STATIC_PRIOR=${STATIC_PRIOR:-true}
STATIC_PRIOR_TOPIC=${STATIC_PRIOR_TOPIC:-/cloud_obstacles}
STATIC_PRIOR_PCD=${STATIC_PRIOR_PCD:-}
STATIC_PRIOR_FRAME=${STATIC_PRIOR_FRAME:-map}
STATIC_PRIOR_MATCH_DISTANCE=${STATIC_PRIOR_MATCH_DISTANCE:-0.10}

# 336L 深度内参: 默认 DEPTH_REGISTRATION=false 使用未对齐原始深度 640x400；若设 DEPTH_REGISTRATION=true 则用 Color 640x480 内参
DEPTH_REGISTRATION=${DEPTH_REGISTRATION:-false}
export DEPTH_REGISTRATION
REAL_DEPTH_TOPIC=${REAL_DEPTH_TOPIC:-/camera/depth/image_raw}
if [ "$DEPTH_REGISTRATION" = "true" ]; then
    REAL_CAMERA_INFO=${REAL_CAMERA_INFO:-/camera/color/camera_info}
    REAL_FX=${REAL_FX:-369.56494140625}
    REAL_FY=${REAL_FY:-369.7096862792969}
    REAL_CX=${REAL_CX:-321.9974670410156}
    REAL_CY=${REAL_CY:-240.68682861328125}
else
    REAL_CAMERA_INFO=${REAL_CAMERA_INFO:-/camera/depth/camera_info}
    REAL_FX=${REAL_FX:-311.70135498046875}
    REAL_FY=${REAL_FY:-311.70135498046875}
    REAL_CX=${REAL_CX:-320.5}
    REAL_CY=${REAL_CY:-198.0}
fi

REAL_MAX_VEL=${REAL_MAX_VEL:-0.3}
REAL_MAX_ACC=${REAL_MAX_ACC:-0.3}
REAL_MAX_VYAW=${REAL_MAX_VYAW:-0.5}
KEYPOINTS_FILE=${KEYPOINTS_FILE:-}
ODOM_BASE_TOPIC=/odometry_base
VINS_SRC_CFG=${VINS_CONFIG:-$ROBOT_CORE/perception/visual_dynamic_perception/runtime/336l/vins.yaml}
export CALIBRATION_FILE=${CALIBRATION_FILE:-$(dirname "$VINS_SRC_CFG")/calibration.json}
export SLASH_336L_MOUNT=${SLASH_336L_MOUNT:-$ROBOT_CORE/scripts/config/slash_336l_mount.yaml}
export LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libusb-1.0.so.0

need_source() {
    source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
    _VP_DEPS="$ROBOT_CORE/perception/visual_dynamic_perception/.deps"
    if [ -d "$_VP_DEPS" ]; then
        _VP_PY_VER="$(/usr/bin/python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")' 2>/dev/null || echo "3.10")"
        export AMENT_PREFIX_PATH="$_VP_DEPS/opt/ros/${ROS_DISTRO:-humble}:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$_VP_DEPS/lib:$_VP_DEPS/opt/ros/${ROS_DISTRO:-humble}/lib:${LD_LIBRARY_PATH:-}"
        export PYTHONPATH="$_VP_DEPS/opt/ros/${ROS_DISTRO:-humble}/lib/python${_VP_PY_VER}/site-packages:${PYTHONPATH:-}"
    fi
    if [ -f "$WS_NAV/setup.bash" ]; then
        source "$WS_NAV/setup.bash"
    else
        echo "[错误] $WS_NAV/setup.bash 不存在，请先编译 ws_nav: cd $ROBOT_CORE && ./build.sh ws_nav"
        exit 1
    fi
    source "$ROBOT_CORE/scripts/run/navigation_ros_env.sh"
}

wait_node() {
    local node=$1 deadline=$((SECONDS + $2))
    while [ "$SECONDS" -lt "$deadline" ]; do
        navigation_ros_list node | grep -qx "$node" && return 0
        sleep 0.25
    done
    return 1
}

wait_topic() {
    local topic=$1 deadline=$((SECONDS + $2))
    while [ "$SECONDS" -lt "$deadline" ]; do
        navigation_ros_list topic | grep -qx "$topic" && return 0
        sleep 0.25
    done
    return 1
}

wait_gone() {
    local pat=$1 tmo=$2 i=0
    while [ "$i" -lt "$((tmo*2))" ]; do
        pgrep -f "$pat" >/dev/null 2>&1 || return 0
        sleep 0.5; i=$((i+1))
    done
    return 1
}

loc_running() {
    navigation_ros_list node | grep -qx /rtabmap && navigation_ros_list topic | grep -qx "$ODOM_BASE_TOPIC"
}

NAV_COMPONENTS=(slash_leg_height_feedback.py navigation_command_gate.py navigation_prior_bridge.py perception_imu_base.py yolo_semantics.py detector_node onboard_to_frs_bridge.py navigation_prior_map geometric_obstacles_node "haven_planner run.launch.py" haven_planner_node closed_loop_controller open_loop_controller goal_frame_bridge.py leg_height_to_posture.py slash_leg_controller.py robot_state_publisher "rviz2.*vins_nav.rviz")

case "$1" in
status)
    need_source
    echo "=== 336L 定位链路 ==="
    loc_running && echo "  [运行中] /rtabmap + $ODOM_BASE_TOPIC" || echo "  [未运行] 定位链路未就绪"
    echo ""
    echo "=== 规划与动态感知组件 ==="
    for p in "${NAV_COMPONENTS[@]}"; do
        pid=$(pgrep -f "[${p:0:1}]${p:1}" | head -1)
        [ -n "$pid" ] && echo "  [运行中] $p (pid=$pid)" || echo "  [未运行] $p"
    done
    echo ""
    echo "=== 关键话题 ==="
    for t in "$ODOM_BASE_TOPIC" "$REAL_DEPTH_TOPIC" /dynamic_obstacles/cloud_static /goal_pose /cmd_vel; do
        printf "  %-34s " "$t"
        navigation_ros_list topic | grep -qx "$t" && echo "存在" || echo "缺失"
    done
    exit 0
    ;;
stop)
    KEEP_LOC=0
    for a in "$@"; do [ "$a" = "--keep-loc" ] && KEEP_LOC=1; done
    echo "停止 336L 规划器..."
    # Latch the single actuator outlet before stopping its upstream publishers.
    timeout --signal=TERM --kill-after=1s 3s ros2 service call /navigation/stop std_srvs/srv/Trigger '{}' >/dev/null 2>&1 || true
    managed_nav_stop
    if [ "$KEEP_LOC" = "1" ]; then
        echo "  规划器已停止（定位保留）"
    else
        bash "$LOC" stop
    fi
    echo "底盘保持导航安全输入；切回手动：ros2 param set /wl_base_node command_source manual"
    exit 0
    ;;
esac

USE_RVIZ=1
PLANNER_ONLY=0
for a in "$@"; do
    [ "$a" = "--no-rviz" ] && USE_RVIZ=0
    [ "$a" = "--planner-only" ] && PLANNER_ONLY=1
done

need_source
check_inputs() {
    local args=("$REAL_DEPTH_TOPIC" --camera-info "$REAL_CAMERA_INFO" --require-leg --expected-db "$NAV_DB")
    [ -n "${CALIBRATION_FILE:-}" ] && args+=(--calibration "$CALIBRATION_FILE" --mount "${SLASH_336L_MOUNT:-$ROBOT_CORE/scripts/config/slash_336l_mount.yaml}")
    [ "$DEPTH_REGISTRATION" = true ] && args+=(--registered)
    if [ "${1:-}" = full ]; then
        args+=(--full --odom "${DETECTOR_ODOM_TOPIC:-/odometry_imu_base}")
        [ "$STATIC_PRIOR" = true ] && args+=(--require-prior)
    fi
    timeout --signal=TERM --kill-after=1s 20s /usr/bin/python3 "$ROBOT_CORE/scripts/run/check_navigation_inputs.py" "${args[@]}"
}
# Do not launch a second controller or erase logs on repeated invocations.
if pgrep -f "^$WS_NAV/haven_planner/lib/haven_planner/haven_planner_node( |$)" >/dev/null; then
    if wait_node /haven_planner_node 20 && wait_node /closed_loop_controller 20 && wait_node /goal_frame_bridge 20 && check_inputs full; then
        echo "[已运行] HAVEN-Planner、控制器及目标桥接已就绪，保留现有节点与日志"
        exit 0
    fi
    echo "[失败] 检测到未就绪的导航残留进程，未重复启动；请检查 $LOG_DIR/planner.log"
    exit 1
fi
mkdir -p "$LOG_DIR"
if compgen -G "$LOG_DIR/*.log" >/dev/null; then
    _archive="$LOG_DIR/history/$(date +%Y%m%d_%H%M%S)"
    mkdir -p "$_archive"
    mv "$LOG_DIR"/*.log "$_archive/"
fi

export REQUIRE_LEG_HEIGHT=true
CAMERA_SERIAL=${CAMERA_SERIAL:-CPC87630003A}
VINS_SRC_CFG=${VINS_CONFIG:-$ROBOT_CORE/perception/visual_dynamic_perception/runtime/336l/vins.yaml}
source "$ROBOT_CORE/scripts/lib/navigation_336l_geometry.sh"
if ! prepare_336l_geometry; then
    echo "[失败] 导航标定不存在或与相机序列号不匹配；先生成 336L 标定"
    exit 1
fi
NAV_GEOMETRY_PARAMS="$GEOMETRY_PARAMS"
export CALIBRATION_FILE=${CALIBRATION_FILE:-$(dirname "$VINS_SRC_CFG")/calibration.json}

echo "============================================"
echo " 336L + VINS+rtabmap + 动态感知 + HAVEN-Planner"
echo " 动态感知: onboard=$ONBOARD_DETECTOR geometric=$GEOMETRIC_PERCEPTION | 深度话题: $REAL_DEPTH_TOPIC"
echo " 限速: vel=$REAL_MAX_VEL acc=$REAL_MAX_ACC vyaw=$REAL_MAX_VYAW"
echo " 日志目录: $LOG_DIR"
echo "============================================"

# Publish actual FK before localization can anchor z; no commands are emitted.
if ! wait_node /slash_leg_height_feedback 2; then
    managed_nav_start /usr/bin/python3 "$ROBOT_CORE/navigation/HAVEN-Planner/src/planner/plan_manage/scripts/slash_leg_height_feedback.py" \
        > "$LOG_DIR/leg_height_feedback.log" 2>&1 &
fi

if loc_running; then
    echo "[1/2] 336L 定位链路已在运行，直接复用"
elif [ "$PLANNER_ONLY" = "1" ]; then
    echo "[1/2] [错误] --planner-only 但未检测到定位链路，请先运行: $LOC"
    exit 1
else
    echo "[1/2] 自动拉起 run_336l_vins_localization.sh --no-rviz ..."
    if ! bash "$LOC" --no-rviz; then
        echo "      [失败] 定位链路启动失败，查看 /tmp/vins_336l_localization_logs"
        exit 1
    fi
fi

if ! wait_topic "$ODOM_BASE_TOPIC" 30; then
    echo "      [失败] 30s 内未见 $ODOM_BASE_TOPIC"
    exit 1
fi

if ! check_inputs; then
    echo "[失败] 定位/深度输入未就绪，暂不启动导航控制器"
    exit 1
fi

_SEMANTIC_ASSIST=false
_REQUIRE_SEMANTIC=false
_CALIB_JSON="$ROBOT_CORE/perception/visual_dynamic_perception/runtime/336l/calibration.json"
_DETECTOR_YAML_SRC="$ROBOT_CORE/perception/visual_dynamic_perception/runtime/336l/detector.yaml"
_DETECTOR_BIN="$ROBOT_CORE/install/ws_perception/onboard_detector/lib/onboard_detector/detector_node"
if { [ "$ONBOARD_DETECTOR" = "true" ] || [ "$GEOMETRIC_PERCEPTION" = "true" ]; } && [ "$YOLO_ASSIST" = "1" ] && [ -f "$_CALIB_JSON" ]; then
    echo "[1b/2] 启动 BPU YOLO11n 语义辅助 (PERSON_ONLY=$PERSON_ONLY)..."
    PERSON_ONLY="$PERSON_ONLY" managed_nav_start /usr/bin/python3 -u \
        "$ROBOT_CORE/perception/visual_dynamic_perception/scripts/yolo_semantics.py" \
        --calibration "$_CALIB_JSON" \
        > "$LOG_DIR/yolo.log" 2>&1 &
    _SEMANTIC_ASSIST=true
    if [ "$PERSON_ONLY" = "1" ]; then
        _REQUIRE_SEMANTIC=true
    fi
fi

    _DETECTOR_ODOM_TOPIC="${DETECTOR_ODOM_TOPIC:-/odometry_imu_base}"
    if [ "$_DETECTOR_ODOM_TOPIC" = "/odometry_imu_base" ]; then
        if ! wait_node /perception_imu_base 2; then
            managed_nav_start /usr/bin/python3 "$ROBOT_CORE/tools/perception_imu_base.py" --ros-args \
                -p odom_topic:="${PERCEPTION_IMU_TOPIC:-/imu_propagate}" \
                --params-file "$NAV_GEOMETRY_PARAMS" \
                -p reference_raw_topic:="${ODOM_TOPIC:-/odometry}" \
                -p reference_base_topic:="$ODOM_BASE_TOPIC" \
                > "$LOG_DIR/perception_imu_base.log" 2>&1 &
        fi
        if ! wait_topic "$_DETECTOR_ODOM_TOPIC" 30; then
            echo "[失败] 高频感知里程计未就绪，查看 $LOG_DIR/perception_imu_base.log"
            exit 1
        fi
    fi
    export DETECTOR_ODOM_TOPIC="$_DETECTOR_ODOM_TOPIC"
if [ "$ONBOARD_DETECTOR" = "true" ] && { [ ! -x "$_DETECTOR_BIN" ] || [ ! -f "$_DETECTOR_YAML_SRC" ]; }; then
    echo "[失败] onboard_detector 或实时标定配置缺失，禁止启动导航"; exit 1
fi
if [ "$ONBOARD_DETECTOR" = "true" ] && [ -x "$_DETECTOR_BIN" ] && [ -f "$_DETECTOR_YAML_SRC" ]; then
    echo "[1c/2] 启动 onboard_detector + FRS 桥接 ($_DETECTOR_ODOM_TOPIC -> /dynamic_obstacles/tracks；缓存匹配真实位姿，不插值；语义按源时间对齐)..."
    /usr/bin/python3 - "$_DETECTOR_YAML_SRC" "$LOG_DIR/detector.yaml" "$_SEMANTIC_ASSIST" "$_REQUIRE_SEMANTIC" "$DEPTH_REGISTRATION" <<'PY'
import os, sys, yaml
src, dst, sem, req, reg = sys.argv[1], sys.argv[2], sys.argv[3] == 'true', sys.argv[4] == 'true', sys.argv[5] == 'true'
cfg = yaml.safe_load(open(src))
p = cfg['/dynamic_detector']['ros__parameters']['onboard_detector']
p['odom_topic'] = os.environ.get('DETECTOR_ODOM_TOPIC', '/odometry_imu_base')
p['buffered_depth_odom_sync'] = True
p['pose_allow_interpolation'] = False
p['pose_match_tolerance'] = 0.01
p['depth_pose_max_wait'] = 0.28
p['max_observation_age'] = 0.30
p['semantic_time_cache'] = sem
p['person_aware_association'] = sem
p['recent_motion_resume'] = sem
p['exact_depth_odom_sync'] = False
p['ground_filter_enabled'] = os.environ.get('GROUND_FILTER_ENABLED', 'true').lower() in ('1', 'true', 'yes')
p['ground_filter_mode'] = os.environ.get('GROUND_FILTER_MODE', 'map_prior')
p['ground_map_topic'] = os.environ.get('GROUND_MAP_TOPIC', '/cloud_ground')
if reg:
    p['image_cols'] = 640
    p['image_rows'] = 480
    p['depth_intrinsics'] = list(p['color_intrinsics'])
    p['body_to_camera'] = list(p['body_to_camera_color'])
p['semantic_assist'] = sem
p['require_semantic_support'] = req
open(dst, 'w').write(yaml.safe_dump(cfg, sort_keys=False))
PY
    _geometry_args=(--calibration "$_CALIB_JSON" --mount "$SLASH_336L_MOUNT" --serial "$CAMERA_SERIAL" --output "$NAV_GEOMETRY_PARAMS" --detector "$LOG_DIR/detector.yaml")
    [ "$DEPTH_REGISTRATION" = "true" ] && _geometry_args+=(--registered)
    if ! /usr/bin/python3 "$ROBOT_CORE/tools/prepare_336l_navigation.py" "${_geometry_args[@]}" > "$LOG_DIR/detector_geometry.json"; then
        echo "[失败] 检测与规划外参无法统一"; exit 1
    fi
    echo "      地面过滤：GROUND_FILTER_MODE=map_prior（默认），先验话题 ${GROUND_MAP_TOPIC:-/cloud_ground}"
    managed_nav_start "$_DETECTOR_BIN" --ros-args --params-file "$LOG_DIR/detector.yaml" \
        > "$LOG_DIR/detector.log" 2>&1 &
    managed_nav_start /usr/bin/python3 "$ROBOT_CORE/tools/onboard_to_frs_bridge.py" --ros-args \
        -p unknown_seconds:=0.3 \
        -p depth_topic:="$REAL_DEPTH_TOPIC" -p camera_info_topic:="$REAL_CAMERA_INFO" \
        -p free_space_pose_source:=high_rate \
        -p clear_pose_topic:="$_DETECTOR_ODOM_TOPIC" \
        > "$LOG_DIR/frs_bridge.log" 2>&1 &
fi

echo "[2/2] 启动 HAVEN-Planner (is_real_world:=true, 336L 内参/话题, BPU_YOLO=$_SEMANTIC_ASSIST)..."
LAUNCH_ARGS=(
    ground_filter:="${GRID_GROUND_FILTER:-auto}"
    is_real_world:=true
    robot_model:="$ROBOT_MODEL"
    sensor_type:="$SENSOR_TYPE"
    navi_mode:="$NAVI_MODE"
    controller_mode:="$CONTROLLER_MODE"
    use_gpu:="$USE_GPU"
    geometric_perception:="$GEOMETRIC_PERCEPTION"
    geometric_camera_info:="$REAL_CAMERA_INFO"
    geometric_ground_z:="$GEOMETRIC_GROUND_Z"
    geometric_semantic_assist:="$_SEMANTIC_ASSIST"
    geometric_require_semantic_support:="$_REQUIRE_SEMANTIC"
    real_odometry_topic:="${DETECTOR_ODOM_TOPIC:-/odometry_imu_base}"
    real_geometry_params:="$NAV_GEOMETRY_PARAMS"
    real_camera_info:="$REAL_CAMERA_INFO"
    real_depth_topic:="$REAL_DEPTH_TOPIC"
    real_fx:="$REAL_FX"
    real_fy:="$REAL_FY"
    real_cx:="$REAL_CX"
    real_cy:="$REAL_CY"
    static_prior:="$STATIC_PRIOR"
    static_prior_topic:="$STATIC_PRIOR_TOPIC"
    static_prior_frame:="$STATIC_PRIOR_FRAME"
    static_prior_match_distance:="$STATIC_PRIOR_MATCH_DISTANCE"
    use_sim_time:=false
    real_max_vel:="$REAL_MAX_VEL"
    real_max_acc:="$REAL_MAX_ACC"
    real_max_vyaw:="$REAL_MAX_VYAW"
)
if [ -n "$STATIC_PRIOR_PCD" ]; then
    LAUNCH_ARGS+=(static_prior_pcd:="$STATIC_PRIOR_PCD")
fi
if [ "$ONBOARD_DETECTOR" = "true" ]; then
    LAUNCH_ARGS+=(dynamic_prediction:=frs)
fi
if [ "$NAVI_MODE" = "2" ]; then
    if [ -z "$KEYPOINTS_FILE" ] || [ ! -f "$KEYPOINTS_FILE" ]; then
        echo "      [失败] navi_mode=2 需要 KEYPOINTS_FILE 指向有效的路径点 YAML"
        exit 1
    fi
    LAUNCH_ARGS+=(keypoints_file:="$KEYPOINTS_FILE")
fi

managed_nav_start ros2 launch haven_planner run.launch.py "${LAUNCH_ARGS[@]}" \
    > "$LOG_DIR/planner.log" 2>&1 &

if ! wait_node /haven_planner_node 60; then
    echo "      [失败] haven_planner_node 未就绪，查看 $LOG_DIR/planner.log"
    exit 1
fi
if ! timeout --signal=TERM --kill-after=1s 5s ros2 param set /wl_base_node command_source navigation; then
    echo "[失败] 底盘未支持导航安全出口；需要编译新版 wheeled_legged_pkg 并启动底盘。安全门仍保持停车"; exit 1
fi
if ! check_inputs full; then
    echo "[失败] 导航闭环尚未就绪，命令安全门保持停车；请查看 $LOG_DIR"; exit 1
fi
echo "      规划、感知、地图及底盘安全门已就绪"
wait_topic /planner/goal_world 20 && echo "      目标点桥接就绪：/goal_pose(map) → world" || true

if [ "$USE_RVIZ" = "1" ]; then
    export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
    _disp=""
    for _sock in /tmp/.X11-unix/X*; do
        [ -e "$_sock" ] || continue
        _n=":${_sock##*/X}"
        if DISPLAY="$_n" timeout 3 xset q >/dev/null 2>&1; then _disp="$_n"; break; fi
    done
    export DISPLAY=${_disp:-:0}
    managed_nav_start rviz2 -d "$RVIZ_CFG" > "$LOG_DIR/rviz.log" 2>&1 &
fi

echo ""
echo "336L 导航已就绪! 在 RViz 用 [2D Goal Pose] 点选目标即可开始导航"
echo "  查看状态: $0 status"
echo "  停止:     $0 stop"
