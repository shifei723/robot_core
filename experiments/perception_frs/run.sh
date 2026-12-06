#!/usr/bin/env bash
set -eo pipefail
_EXP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
_ROBOT_ROOT="$(cd "$_EXP_DIR/../.." && pwd)"
case "${1:---help}" in
  list|catalog|-h|--help) exec /usr/bin/python3 "$_EXP_DIR/run.py" "$@";;
esac
source "$_ROBOT_ROOT/setup.sh"
source "$_ROBOT_ROOT/install/ws_perception/setup.bash"
_DEPS="$_ROBOT_ROOT/perception/visual_dynamic_perception/.deps"
if [ -d "$_DEPS" ]; then
  export AMENT_PREFIX_PATH="$_DEPS/opt/ros/${ROS_DISTRO:-humble}:${AMENT_PREFIX_PATH:-}"
  export LD_LIBRARY_PATH="$_DEPS/lib:$_DEPS/opt/ros/${ROS_DISTRO:-humble}/lib:${LD_LIBRARY_PATH:-}"
fi
exec /usr/bin/python3 "$_EXP_DIR/run.py" "$@"
