#!/usr/bin/env bash
# Camera + recording console only; never stops an existing algorithm/control chain.
set -eo pipefail
ROBOT_CORE="${ROBOT_CORE:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}"
export ROBOT_CORE
source "$ROBOT_CORE/setup.sh"
# The Orbbec plugin uses bundled ROS dependencies on this RDK.
_VP_DEPS="$ROBOT_CORE/perception/visual_dynamic_perception/.deps"
if [ -d "$_VP_DEPS" ]; then
    export AMENT_PREFIX_PATH="$_VP_DEPS/opt/ros/${ROS_DISTRO:-humble}:${AMENT_PREFIX_PATH:-}"
    export LD_LIBRARY_PATH="$_VP_DEPS/lib:$_VP_DEPS/opt/ros/${ROS_DISTRO:-humble}/lib:${LD_LIBRARY_PATH:-}"
fi
source "$ROBOT_CORE/install/ws_perception/setup.bash"
source "$ROBOT_CORE/scripts/run/navigation_ros_env.sh"
if pgrep -f '/vins/vins_node|/rtabmap_slam/rtabmap|/haven_planner/haven_planner_node|/onboard_detector/detector_node|/onboard_to_frs_bridge.py|/perception_imu_base.py' >/dev/null; then
    echo '[未启动] 当前算法链路仍在运行。请先按原流程停止导航/感知，再切换独立采集。'
    exit 1
fi
_CAMERA_DRIVER="$ROBOT_CORE/install/ws_perception/orbbec_camera/lib/liborbbec_camera.so"
if [ ! -r "$_CAMERA_DRIVER" ]; then
    echo "[失败] 相机驱动不存在：$_CAMERA_DRIVER"
    exit 1
fi
_MISSING_LIBS="$(ldd "$_CAMERA_DRIVER" | awk '/not found/{print $1}')"
if [ -n "$_MISSING_LIBS" ]; then
    echo "[失败] 相机驱动仍缺少动态库：$_MISSING_LIBS"
    exit 1
fi
CAMERA_SERIAL=${CAMERA_SERIAL:-CPC87630003A}
ENABLE_LASER=${ENABLE_LASER:-true}
export LD_PRELOAD=/usr/lib/aarch64-linux-gnu/libusb-1.0.so.0
if ! curl -fsS --connect-timeout 1 --max-time 2 http://127.0.0.1:8765/api/status >/dev/null; then
    mkdir -p "$ROBOT_CORE/data/perception_exp"
    nohup /usr/bin/python3 "$ROBOT_CORE/tools/perception_eval_logger.py" \
        > /tmp/336l_capture_console.log 2>&1 </dev/null &
fi
echo '仅启动 336L 驱动：RGB-D、左右 IR、同步 IMU；不启动定位、建图、检测或规划。'
echo '网页选择“原始传感器采集”：http://192.168.77.73:8765/?profile=capture'
echo '开始前确认相机已释放；本脚本不会终止任何已有相机进程。'
exec ros2 launch orbbec_camera gemini_330_series.launch.py \
    camera_name:=camera serial_number:="$CAMERA_SERIAL" \
    depth_registration:=false align_mode:=SW \
    depth_width:=640 depth_height:=400 depth_fps:=30 \
    left_ir_width:=640 left_ir_height:=400 left_ir_fps:=30 enable_left_ir:=true \
    right_ir_width:=640 right_ir_height:=400 right_ir_fps:=30 enable_right_ir:=true \
    enable_color:=true color_width:=640 color_height:=480 color_fps:=15 \
    enable_accel:=true enable_gyro:=true enable_sync_output_accel_gyro:=true \
    enable_point_cloud:=false enable_laser:="$ENABLE_LASER"
