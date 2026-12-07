#!/usr/bin/env bash
# Source only this experiment's overlays; do not load unrelated hardware launch chains.
source /opt/ros/jazzy/setup.bash
export ROBOT_CORE=${ROBOT_CORE:-/repo}
export LD_LIBRARY_PATH="$ROBOT_CORE/perception/visual_dynamic_perception/.deps/lib:${LD_LIBRARY_PATH:-}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROBOT_CORE/scripts/config/fastdds_navigation_udp.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-181}
if [[ -f "$ROBOT_CORE/install/sensor_navigation/local_setup.bash" ]]; then source "$ROBOT_CORE/install/sensor_navigation/local_setup.bash"; fi
