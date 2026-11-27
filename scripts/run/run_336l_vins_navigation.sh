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

LOG_DIR=/tmp/vins_336l_navigation_logs
LOC="$ROBOT_CORE/scripts/run/run_336l_vins_localization.sh"
if [ -d "$ROBOT_CORE/install/ws_nav" ]; then
    WS_NAV="$ROBOT_CORE/install/ws_nav"
elif [ -d "$ROBOT_CORE/install/haven" ]; then
    WS_NAV="$ROBOT_CORE/install/haven"
else
    WS_NAV="$ROBOT_CORE/install/ws_nav"
fi
MAP_DIR=$ROBOT_CORE/data/rtabmap_maps
RVIZ_CFG=${RVIZ_CFG:-$MAP_DIR/vins_nav.rviz}

ROBOT_MODEL=${ROBOT_MODEL:-slash}
SENSOR_TYPE=${SENSOR_TYPE:-depth}
NAVI_MODE=${NAVI_MODE:-1}
CONTROLLER_MODE=${CONTROLLER_MODE:-closed_loop}
USE_GPU=${USE_GPU:-false}

# 336L 默认开启几何动态障碍物感知（可设 GEOMETRIC_PERCEPTION=false 关闭）
GEOMETRIC_PERCEPTION=${GEOMETRIC_PERCEPTION:-true}
GEOMETRIC_GROUND_Z=${GEOMETRIC_GROUND_Z:-0.0}
STATIC_PRIOR=${STATIC_PRIOR:-false}
STATIC_PRIOR_TOPIC=${STATIC_PRIOR_TOPIC:-/cloud_obstacles}
STATIC_PRIOR_PCD=${STATIC_PRIOR_PCD:-}
STATIC_PRIOR_FRAME=${STATIC_PRIOR_FRAME:-map}
STATIC_PRIOR_MATCH_DISTANCE=${STATIC_PRIOR_MATCH_DISTANCE:-0.10}

# 336L 640x480 Color 对齐深度内参 (来自 calibration.json)
REAL_DEPTH_TOPIC=${REAL_DEPTH_TOPIC:-/camera/depth/image_raw}
REAL_CAMERA_INFO=${REAL_CAMERA_INFO:-/camera/color/camera_info}
REAL_FX=${REAL_FX:-369.56494140625}
REAL_FY=${REAL_FY:-369.7096862792969}
REAL_CX=${REAL_CX:-321.9974670410156}
REAL_CY=${REAL_CY:-240.68682861328125}

REAL_MAX_VEL=${REAL_MAX_VEL:-0.3}
REAL_MAX_ACC=${REAL_MAX_ACC:-0.3}
REAL_MAX_VYAW=${REAL_MAX_VYAW:-0.5}
KEYPOINTS_FILE=${KEYPOINTS_FILE:-}
ODOM_BASE_TOPIC=/odometry_base
export LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libusb-1.0.so.0

need_source() {
    source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
    if [ -f "$WS_NAV/setup.bash" ]; then
        source "$WS_NAV/setup.bash"
    else
        echo "[错误] $WS_NAV/setup.bash 不存在，请先编译 ws_nav: cd $ROBOT_CORE && ./build.sh ws_nav"
        exit 1
    fi
}

wait_node() {
    local node=$1 tmo=$2 i=0
    while [ "$i" -lt "$tmo" ]; do
        ros2 node list 2>/dev/null | grep -qx "$node" && return 0
        sleep 0.5; i=$((i+1))
    done
    return 1
}

wait_topic() {
    local t=$1 tmo=$2 i=0
    while [ "$i" -lt "$tmo" ]; do
        ros2 topic list 2>/dev/null | grep -qx "$t" && return 0
        sleep 0.5; i=$((i+1))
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
    ros2 node list 2>/dev/null | grep -qx /rtabmap && \
    ros2 topic list 2>/dev/null | grep -qx "$ODOM_BASE_TOPIC"
}

NAV_COMPONENTS=(navigation_prior_map geometric_obstacles_node "haven_planner run.launch.py" haven_planner_node closed_loop_controller open_loop_controller goal_frame_bridge.py leg_height_to_posture.py robot_state_publisher "rviz2.*vins_nav.rviz")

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
        ros2 topic list 2>/dev/null | grep -qx "$t" && echo "存在" || echo "缺失"
    done
    exit 0
    ;;
stop)
    KEEP_LOC=0
    for a in "$@"; do [ "$a" = "--keep-loc" ] && KEEP_LOC=1; done
    echo "停止 336L 规划器..."
    for pat in "${NAV_COMPONENTS[@]}"; do
        pkill -f "$pat" 2>/dev/null
    done
    for pat in "${NAV_COMPONENTS[@]}"; do
        if ! wait_gone "[${pat:0:1}]${pat:1}" 10; then
            pkill -9 -f "[${pat:0:1}]${pat:1}" 2>/dev/null
        fi
    done
    if [ "$KEEP_LOC" = "1" ]; then
        echo "  规划器已停止（定位保留）"
    else
        bash "$LOC" stop
    fi
    exit 0
    ;;
esac

USE_RVIZ=1
PLANNER_ONLY=0
for a in "$@"; do
    [ "$a" = "--no-rviz" ] && USE_RVIZ=0
    [ "$a" = "--planner-only" ] && PLANNER_ONLY=1
done

mkdir -p "$LOG_DIR"
rm -f "$LOG_DIR"/*.log
need_source

echo "============================================"
echo " 336L + VINS+rtabmap + 动态感知 + HAVEN-Planner"
echo " 动态感知: $GEOMETRIC_PERCEPTION | 深度话题: $REAL_DEPTH_TOPIC"
echo " 限速: vel=$REAL_MAX_VEL acc=$REAL_MAX_ACC vyaw=$REAL_MAX_VYAW"
echo " 日志目录: $LOG_DIR"
echo "============================================"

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

echo "[2/2] 启动 HAVEN-Planner (is_real_world:=true, 336L 内参/话题)..."
LAUNCH_ARGS=(
    is_real_world:=true
    robot_model:="$ROBOT_MODEL"
    sensor_type:="$SENSOR_TYPE"
    navi_mode:="$NAVI_MODE"
    controller_mode:="$CONTROLLER_MODE"
    use_gpu:="$USE_GPU"
    geometric_perception:="$GEOMETRIC_PERCEPTION"
    geometric_camera_info:="$REAL_CAMERA_INFO"
    geometric_ground_z:="$GEOMETRIC_GROUND_Z"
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
if [ "$NAVI_MODE" = "2" ]; then
    if [ -z "$KEYPOINTS_FILE" ] || [ ! -f "$KEYPOINTS_FILE" ]; then
        echo "      [失败] navi_mode=2 需要 KEYPOINTS_FILE 指向有效的路径点 YAML"
        exit 1
    fi
    LAUNCH_ARGS+=(keypoints_file:="$KEYPOINTS_FILE")
fi

nohup ros2 launch haven_planner run.launch.py "${LAUNCH_ARGS[@]}" \
    > "$LOG_DIR/planner.log" 2>&1 &

if ! wait_node /haven_planner_node 40; then
    echo "      [失败] haven_planner_node 未注册，查看 $LOG_DIR/planner.log"
    exit 1
fi
echo "      规划器已启动"
wait_node /goal_frame_bridge 15 && echo "      目标点桥接就绪：/goal_pose(map) → world" || true

if [ "$USE_RVIZ" = "1" ]; then
    export XAUTHORITY=${XAUTHORITY:-$HOME/.Xauthority}
    _disp=""
    for _sock in /tmp/.X11-unix/X*; do
        [ -e "$_sock" ] || continue
        _n=":${_sock##*/X}"
        if DISPLAY="$_n" timeout 3 xset q >/dev/null 2>&1; then _disp="$_n"; break; fi
    done
    export DISPLAY=${_disp:-:0}
    nohup rviz2 -d "$RVIZ_CFG" > "$LOG_DIR/rviz.log" 2>&1 &
fi

echo ""
echo "336L 导航已就绪! 在 RViz 用 [2D Goal Pose] 点选目标即可开始导航"
echo "  查看状态: $0 status"
echo "  停止:     $0 stop"
