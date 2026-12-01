#!/usr/bin/env bash
# Scope transport settings to the 336L localization/navigation launch chain.
# Avoid Fast DDS 2.6 SHM channel initialization hangs on this deployment.
export FASTRTPS_DEFAULT_PROFILES_FILE="$ROBOT_CORE/scripts/config/fastdds_navigation_udp.xml"
export FASTDDS_DEFAULT_PROFILES_FILE="$FASTRTPS_DEFAULT_PROFILES_FILE"
navigation_ros_list() {
    timeout --signal=TERM --kill-after=1s 7s ros2 "$1" list --no-daemon --spin-time 2 2>/dev/null
}
