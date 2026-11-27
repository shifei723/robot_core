#!/usr/bin/env bash
# Auto-detect ROS 2 distro (preferring existing ROS_DISTRO, then jazzy/humble) and Python version.
VISUAL_PERCEPTION_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
export ROBOT_CORE="$(cd "$VISUAL_PERCEPTION_ROOT/../.." && pwd)"
export PATH="/usr/bin:/bin:$PATH"
if [[ -z "${ROS_DISTRO:-}" || ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  for _vp_d in jazzy humble; do
    if [[ -f "/opt/ros/$_vp_d/setup.bash" ]]; then
      ROS_DISTRO="$_vp_d"
      break
    fi
  done
  if [[ -z "${ROS_DISTRO:-}" ]]; then
    for _vp_s in /opt/ros/*/setup.bash; do
      [[ -f "$_vp_s" ]] || continue
      ROS_DISTRO="$(basename "$(dirname "$_vp_s")")"
      break
    done
  fi
  unset _vp_d _vp_s
fi
: "${ROS_DISTRO:=humble}"
export ROS_DISTRO
if [[ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" ]]; then
  echo "ROS 2 setup.bash not found under /opt/ros/$ROS_DISTRO" >&2
  return 1 2>/dev/null || exit 1
fi
source "/opt/ros/$ROS_DISTRO/setup.bash"
_VP_PY_VER="$(/usr/bin/python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")' 2>/dev/null || echo "3.10")"
export AMENT_PREFIX_PATH="$VISUAL_PERCEPTION_ROOT/.deps/opt/ros/$ROS_DISTRO:${AMENT_PREFIX_PATH:-}"
export CMAKE_PREFIX_PATH="$VISUAL_PERCEPTION_ROOT/.deps:$VISUAL_PERCEPTION_ROOT/.deps/opt/ros/$ROS_DISTRO:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$VISUAL_PERCEPTION_ROOT/.deps/lib:$VISUAL_PERCEPTION_ROOT/.deps/opt/ros/$ROS_DISTRO/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$VISUAL_PERCEPTION_ROOT/.deps/opt/ros/$ROS_DISTRO/lib/python${_VP_PY_VER}/site-packages:${PYTHONPATH:-}"
unset _VP_PY_VER
if [[ -f "$ROBOT_CORE/install/ws_perception/local_setup.bash" ]]; then
  source "$ROBOT_CORE/install/ws_perception/local_setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-36}"
