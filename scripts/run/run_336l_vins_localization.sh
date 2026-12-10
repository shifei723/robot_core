#!/bin/bash
# --- robot_core 可移植自定位 ---
ROBOT_CORE="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]:-$0}")")/../.." && pwd)"; export ROBOT_CORE
source "$ROBOT_CORE/setup.sh"
# run_336l_vins_localization.sh — Gemini 336L + VINS-Fusion + rtabmap 只读重定位
#
# 用法:
#   run_336l_vins_localization.sh                          启动(带 rviz2)
#   run_336l_vins_localization.sh --no-rviz                纯后台
#   INITIAL_POSE="1.0 0.5 0 0 0 0.5" run_336l_vins_localization.sh
#   run_336l_vins_localization.sh status                   查看状态
#   run_336l_vins_localization.sh stop                     停止
set +u
source "$ROBOT_CORE/scripts/run/navigation_ros_env.sh"

LOG_DIR=/tmp/vins_336l_localization_logs
source "$ROBOT_CORE/scripts/lib/navigation_processes.sh"
MAP_DIR=${MAP_DIR:-$ROBOT_CORE/data/rtabmap_maps}
DB=${DB:-$MAP_DIR/rtabmap_336l_vins_v2.db}
INITIAL_POSE=${INITIAL_POSE:-}
RTABMAP_WS="$ROBOT_CORE/install/rtabmap"
PERCEPTION_WS="$ROBOT_CORE/install/ws_perception"
VINS_SRC_CFG=${VINS_CONFIG:-$ROBOT_CORE/perception/visual_dynamic_perception/runtime/336l/vins.yaml}
RVIZ_CFG=${RVIZ_CFG:-$MAP_DIR/vins_localization.rviz}
CAMERA_SERIAL=${CAMERA_SERIAL:-CPC87630003A}
ENABLE_LASER=${ENABLE_LASER:-true}
DEPTH_REGISTRATION=${DEPTH_REGISTRATION:-false}
export LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libusb-1.0.so.0

CAM_NS=/camera
if [ "$DEPTH_REGISTRATION" = "true" ]; then
    RGB_TOPIC=$CAM_NS/color/image_raw
    INFO_TOPIC=$CAM_NS/color/camera_info
else
    RGB_TOPIC=$CAM_NS/left_ir/image_raw
    INFO_TOPIC=$CAM_NS/left_ir/camera_info
fi
DEPTH_TOPIC=$CAM_NS/depth/image_raw
IR1_TOPIC=$CAM_NS/left_ir/image_raw
IMU_RAW_TOPIC=$CAM_NS/gyro_accel/sample
ODOM_TOPIC=${ODOM_TOPIC:-/odometry}
BODY_FRAME=body
BASE_FRAME=base_link
ODOM_BASE_TOPIC=/odometry_base
CAM_ROOT=camera_link
B2C_XYZ="--x 0.096000 --y 0.000000 --z 0.290000"
B2C_QUAT="--qx 0.000000 --qy 0.000000 --qz 0.000000 --qw 1.000000"
ODOM_TF_NODE=/odom_to_tf
ODOM_TF_PY=$ROBOT_CORE/tools/odom_to_tf.py
ANCHOR_FILE=$ROBOT_CORE/data/rtabmap_maps/ground_anchor.txt
INITIAL_BASE_HEIGHT=${INITIAL_BASE_HEIGHT:--1.0}
TF_ODOM_NODE=/tf_to_odom
TF_ODOM_PY=$ROBOT_CORE/tools/tf_to_odom.py
GLOBAL_ODOM_TOPIC=/odometry_global
PROBE_NODE=/ground_anchor
PROBE_PY=$ROBOT_CORE/tools/ground_anchor.py

need_source() {
    source "/opt/ros/${ROS_DISTRO:-humble}/setup.bash"
    _VP_DEPS="$ROBOT_CORE/perception/visual_dynamic_perception/.deps"
    if [ -d "$_VP_DEPS" ]; then
        export AMENT_PREFIX_PATH="$_VP_DEPS/opt/ros/${ROS_DISTRO:-humble}:${AMENT_PREFIX_PATH:-}"
        export LD_LIBRARY_PATH="$_VP_DEPS/lib:$_VP_DEPS/opt/ros/${ROS_DISTRO:-humble}/lib:${LD_LIBRARY_PATH:-}"
    fi
    if [ -f "$RTABMAP_WS/setup.bash" ]; then
        source "$RTABMAP_WS/setup.bash"
    else
        echo "[错误] $RTABMAP_WS/setup.bash 不存在，请先编译 rtabmap: cd $ROBOT_CORE && ./build.sh rtabmap"
        exit 1
    fi
    if [ -f "$PERCEPTION_WS/local_setup.bash" ]; then
        source "$PERCEPTION_WS/local_setup.bash"
    else
        echo "[错误] $PERCEPTION_WS/local_setup.bash 不存在，请先编译 ws_perception: cd $ROBOT_CORE && bash build.sh ws_perception"
        exit 1
    fi
    source "$ROBOT_CORE/scripts/run/navigation_ros_env.sh"
}

wait_log() {
    local file=$1 pattern=$2 deadline=$((SECONDS + $3))
    while [ "$SECONDS" -lt "$deadline" ]; do
        grep -qE "$pattern" "$file" 2>/dev/null && return 0
        sleep 0.25
    done
    return 1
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

COMPONENTS=("rviz2.*vins_localization.rviz" "rtabmap_slam/rtabmap" ground_anchor.py tf_to_odom.py odom_to_tf.py vins_node static_transform_publisher "orbbec_camera" "camera_container")

case "$1" in
status)
    need_source
    echo "=== 组件状态 (336L 重定位) ==="
    for p in "${COMPONENTS[@]}"; do
        pid=$(pgrep -f "[${p:0:1}]${p:1}" | head -1)
        [ -n "$pid" ] && echo "  [运行中] $p (pid=$pid)" || echo "  [未运行] $p"
    done
    echo ""
    echo "=== TF 树桥接 ==="
    for pair in "world $BASE_FRAME" "$BASE_FRAME camera_link" "map $BASE_FRAME"; do
        set -- $pair
        printf "  %-22s " "$1 → $2"
        if timeout 5 ros2 run tf2_ros tf2_echo "$1" "$2" 2>/dev/null | grep -q "Translation"; then
            echo "OK"
        else
            echo "不连通"
        fi
    done
    echo ""
    echo "=== VINS / rtabmap 状态 ==="
    grep -q "solver costs" "$LOG_DIR/vins.log" 2>/dev/null && echo "  VINS: 已初始化" || echo "  VINS: 未初始化（请手持/移动）"
    grep -E "Localizing|localization|Loop closure|relocalization" "$LOG_DIR/rtabmap.log" 2>/dev/null | tail -3 | sed 's/^/  /'
    echo "地图数据库: $DB"
    [ -f "$DB" ] && echo "  大小: $(du -h "$DB" | cut -f1)"
    exit 0
    ;;
stop)
    echo "停止 336L 重定位..."
    managed_nav_stop
    echo "已停止（地图只读未修改）"
    exit 0
    ;;
esac

if [ ! -f "$DB" ]; then
    echo "[错误] 336L 地图数据库不存在: $DB"
    echo "       请先运行 run_336l_vins_mapping.sh 建图，或通过 DB= 指定已有地图"
    exit 1
fi

USE_RVIZ=1
for a in "$@"; do [ "$a" = "--no-rviz" ] && USE_RVIZ=0; done

mkdir -p "$LOG_DIR" "$ROBOT_CORE/data/vins_output"
if managed_nav_running; then
    echo "[失败] 本启动链路仍有运行中的组件；请先执行本脚本的 stop，不会重复启动或删除日志"
    exit 1
fi
rm -f "$LOG_DIR"/*.log
need_source

if [ ! -f "$VINS_SRC_CFG" ]; then
    echo "[错误] 336L VINS 配置不存在: $VINS_SRC_CFG"
    exit 1
fi

source "$ROBOT_CORE/scripts/lib/navigation_336l_geometry.sh"
if ! prepare_336l_geometry; then
    echo "[失败] 336L 序列号/标定/机器人安装外参校验失败，查看 $LOG_DIR/geometry.json"
    exit 1
fi

_geometry_check=(--calibration "${CALIBRATION_FILE:-$(dirname "$VINS_SRC_CFG")/calibration.json}" --mount "$SLASH_336L_MOUNT" --serial "$CAMERA_SERIAL" --output "$GEOMETRY_PARAMS" --check-map "$DB")
[ "$DEPTH_REGISTRATION" = "true" ] && _geometry_check+=(--registered)
if ! /usr/bin/python3 "$ROBOT_CORE/tools/prepare_336l_navigation.py" "${_geometry_check[@]}" > "$LOG_DIR/map_geometry.json"; then
    echo "[失败] 地图与当前机器人/相机外参不一致，需要用新版建图链路重建；旧地图未修改"; exit 1
fi

VINS_RUNTIME_DIR="$LOG_DIR/vins_cfg"
mkdir -p "$VINS_RUNTIME_DIR"
cp -f "$(dirname "$VINS_SRC_CFG")/left.yaml" "$(dirname "$VINS_SRC_CFG")/right.yaml" "$VINS_RUNTIME_DIR/" 2>/dev/null || true
sed -e 's/^world_frame_id:.*/world_frame_id: world/' \
    -e 's/^body_frame_id:.*/body_frame_id: body/' \
    -e 's/^estimate_td:.*/estimate_td: 1/' \
    -e 's/^show_track:.*/show_track: 0/' \
    -e 's/^max_cnt:.*/max_cnt: 100/' \
    -e 's/^freq:.*/freq: 20/' \
    -e 's/^max_num_iterations:.*/max_num_iterations: 6/' \
    "$VINS_SRC_CFG" > "$VINS_RUNTIME_DIR/vins.yaml"
VINS_CONFIG="$VINS_RUNTIME_DIR/vins.yaml"

echo "============================================"
echo " Gemini 336L + VINS-Fusion + rtabmap 重定位(只读)"
echo " 地图数据库:  $DB"
[ -n "$INITIAL_POSE" ] && echo " 初始位姿:    $INITIAL_POSE"
echo " 日志目录:    $LOG_DIR"
echo "============================================"

# ── 1. 336L 相机 ──
echo "[1/6] 启动 Gemini 336L (serial=$CAMERA_SERIAL)..."
if navigation_ros_list node | grep -qx '/camera/camera'; then
    echo "[失败] 当前ROS域已存在 /camera/camera；请复用已配置的定位链路，或先停止它的拥有者。本脚本不会终止其他相机进程。"
    exit 1
fi
managed_nav_start ros2 launch orbbec_camera gemini_330_series.launch.py \
    camera_name:=camera serial_number:="$CAMERA_SERIAL" \
    depth_registration:="$DEPTH_REGISTRATION" align_mode:=SW \
    depth_width:=640 depth_height:=400 depth_fps:=30 \
    left_ir_width:=640 left_ir_height:=400 left_ir_fps:=30 enable_left_ir:=true \
    right_ir_width:=640 right_ir_height:=400 right_ir_fps:=30 enable_right_ir:=true \
    enable_color:=true color_width:=640 color_height:=480 color_fps:=15 \
    enable_accel:=true enable_gyro:=true enable_sync_output_accel_gyro:=true \
    enable_point_cloud:=false \
    enable_laser:="$ENABLE_LASER" \
    > "$LOG_DIR/camera.log" 2>&1 &

if ! wait_topic "$IMU_RAW_TOPIC" 40 || ! wait_topic "$DEPTH_TOPIC" 20; then
    echo "      [失败] 336L 话题未就绪，查看 $LOG_DIR/camera.log"
    exit 1
fi
echo "      336L 就绪"

# ── 2. static TF: base_link → camera_link ──
echo "[2/6] 发布 static TF: $BASE_FRAME → $CAM_ROOT ..."
managed_nav_start ros2 run tf2_ros static_transform_publisher \
    --frame-id "$BASE_FRAME" --child-frame-id "$CAM_ROOT" \
    $B2C_XYZ $B2C_QUAT \
    --ros-args -r __node:=vins_body_tf \
    > "$LOG_DIR/tf_body.log" 2>&1 &
if ! wait_node /vins_body_tf 15; then
    echo "      [失败] static TF 未就绪"
    exit 1
fi

# ── 3. VINS 里程计 ──
echo "[3/6] 启动 vins_node (336L 双目红外 + IMU)..."
managed_nav_start ros2 run vins vins_node "$VINS_CONFIG" > "$LOG_DIR/vins.log" 2>&1 &
if wait_log "$LOG_DIR/vins.log" "solver costs" 90; then
    echo "      ★ VINS 初始化成功 ($ODOM_TOPIC)"
else
    echo "      [失败] 90 秒内 VINS 未初始化，排查: tail $LOG_DIR/vins.log"
    exit 1
fi

# ── 4. TF 桥接: world → base_link ──
echo "[4/6] 启动 odom→TF 转发 (world → $BASE_FRAME)..."
managed_nav_start python3 "$ODOM_TF_PY" --ros-args \
    -p odom_topic:="$ODOM_TOPIC" \
    --params-file "$GEOMETRY_PARAMS" \
    -p anchor_from_leg_height:="${REQUIRE_LEG_HEIGHT:-false}" \
    -p base_frame:="$BASE_FRAME" \
    -p out_topic:="$ODOM_BASE_TOPIC" \
    -p initial_base_height:="$INITIAL_BASE_HEIGHT" \
    > "$LOG_DIR/odom_tf.log" 2>&1 &
if ! wait_node "$ODOM_TF_NODE" 20 || ! wait_log "$LOG_DIR/odom_tf.log" "首帧已转发" 15; then
    echo "      [失败] odom_to_tf 未就绪，查看 $LOG_DIR/odom_tf.log"
    exit 1
fi

# ── 5. rtabmap 只读定位 ──
cat > "$MAP_DIR/vins_loc_grid_params.ini" <<'EOF'
[Core]
Grid\3D=true
Grid\RayTracing=true
Grid\CellSize=0.05
Grid\RangeMax=8.0
Grid\NormalsSegmentation=true
Grid\MaxGroundHeight=0.10
Grid\MaxObstacleHeight=2.0
Grid\MaxGroundAngle=45
Grid\MinClusterSize=10
Grid\NormalK=20
Grid\MapFrameProjection=true
Mem\IncrementalMemory=false
Mem\LocalizationReadOnly=true
Vis\Iterations=1000
EOF
echo "[5/6] 启动 rtabmap 只读重定位..."
managed_nav_start ros2 run rtabmap_slam rtabmap --ros-args \
    -p frame_id:="$BASE_FRAME" \
    -p subscribe_depth:=true \
    -p approx_sync:=true \
    -p wait_for_transform:=0.3 \
    -p database_path:="$DB" \
    -p config_path:="$MAP_DIR/vins_loc_grid_params.ini" \
    -p "Rtabmap/DetectionRate:='0.5'" \
    -p cloud_output_voxelized:=true \
    -r odom:="$ODOM_BASE_TOPIC" \
    -r rgb/image:=$RGB_TOPIC \
    -r depth/image:=$DEPTH_TOPIC \
    -r rgb/camera_info:=$INFO_TOPIC \
    > "$LOG_DIR/rtabmap.log" 2>&1 &
if ! wait_node /rtabmap 30; then
    echo "      [失败] rtabmap 节点未注册，查看 $LOG_DIR/rtabmap.log"
    exit 1
fi

if [ -n "$INITIAL_POSE" ]; then
    set -- $INITIAL_POSE
    sleep 2
    ros2 service call /rtabmap/reset_odom_to_pose rtabmap_msgs/srv/ResetPose "{x: $1, y: $2, z: $3, roll: $4, pitch: $5, yaw: $6}" >/dev/null 2>&1 || true
fi

# ── 5b. 全局位姿 & 离地高度 ──
managed_nav_start python3 "$TF_ODOM_PY" --ros-args \
    -p map_frame:=map -p base_frame:="$BASE_FRAME" -p out_topic:="$GLOBAL_ODOM_TOPIC" \
    > "$LOG_DIR/tf_odom.log" 2>&1 &
managed_nav_start python3 "$PROBE_PY" --ros-args \
    -p base_frame:="$BASE_FRAME" -p world_frame:=map -p ground_topic:=/cloud_ground \
    -p current_anchor:="$INITIAL_BASE_HEIGHT" -p anchor_file:="$ANCHOR_FILE" -p write_anchor:=false \
    > "$LOG_DIR/probe.log" 2>&1 &

# ── 6. 可视化 ──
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
echo "336L 重定位已启动! 连续局部里程计: $ODOM_BASE_TOPIC | 全局位姿: $GLOBAL_ODOM_TOPIC"
echo "  查看状态: $0 status"
echo "  停止:     $0 stop"
