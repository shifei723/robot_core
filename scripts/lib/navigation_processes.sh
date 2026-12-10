#!/usr/bin/env bash
# Each launch chain owns its process registry, including ROS launch descendants.
managed_nav_start() {
    /usr/bin/python3 "$ROBOT_CORE/tools/managed_navigation_process.py" start "$LOG_DIR/processes" -- "$@"
}
managed_nav_stop() {
    /usr/bin/python3 "$ROBOT_CORE/tools/managed_navigation_process.py" stop "$LOG_DIR/processes"
}
managed_nav_running() {
    /usr/bin/python3 "$ROBOT_CORE/tools/managed_navigation_process.py" running "$LOG_DIR/processes"
}
