#!/usr/bin/env bash
# Shared ROS 2/Python ABI selection. Source this file, then call robot_core_load_ros.

robot_core_source() {
  local had_nounset=0 status=0
  [[ $- == *u* ]] && had_nounset=1 && set +u
  source "$1" || status=$?
  if (( had_nounset )); then set -u; fi
  return "$status"
}

robot_core_prepend() {
  local name="$1" entry="$2" value="${!1:-}"
  [[ -d "$entry" ]] || return 0
  case ":$value:" in *":$entry:"*) ;; *) export "$name=$entry${value:+:$value}" ;; esac
}

robot_core_load_ros() {
  local ros_root="${ROBOT_ROS_ROOT:-/opt/ros}" requested="${ROBOT_ROS_DISTRO:-${ROS_DISTRO:-}}"
  local candidate preferred='' name value entry joined python_required='' path version
  local -a available=()
  for candidate in "$ros_root"/*; do
    [[ -f "$candidate/setup.bash" && -f "$candidate/share/ros_environment/environment/1.ros_version.sh" ]] || continue
    if grep -q 'ROS_VERSION=2' "$candidate/share/ros_environment/environment/1.ros_version.sh"; then
      available+=("${candidate##*/}")
    fi
  done
  if [[ -z "$requested" ]]; then
    preferred="$(. /etc/os-release; case "${UBUNTU_CODENAME:-${VERSION_CODENAME:-}}" in jammy) echo humble ;; noble) echo jazzy ;; esac)"
    if [[ -n "$preferred" && -f "$ros_root/$preferred/setup.bash" ]]; then requested="$preferred"
    elif (( ${#available[@]} == 1 )); then requested="${available[0]}"
    else
      echo "[ROS] Cannot choose ROS 2. Installed: ${available[*]:-(none)}. Set ROBOT_ROS_DISTRO explicitly." >&2
      return 1
    fi
  fi
  if [[ ! "$requested" =~ ^[a-z][a-z0-9_]*$ || ! -f "$ros_root/$requested/setup.bash" ]]; then
    echo "[ROS] Requested '$requested' is not installed in $ros_root (available: ${available[*]:-(none)})." >&2
    return 1
  fi
  export ROBOT_CORE_ROS_PREFIX="$ros_root/$requested"
  # Discard foreign system ROS paths inherited from an already sourced terminal.
  for name in AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH LD_LIBRARY_PATH PYTHONPATH PATH PKG_CONFIG_PATH; do
    value="${!name:-}"; joined=''
    local -a entries=()
    IFS=: read -ra entries <<< "$value"
    for entry in "${entries[@]}"; do
      [[ -n "$entry" ]] || continue
      if [[ "$entry" == "$ros_root/"* && "$entry" != "$ROBOT_CORE_ROS_PREFIX" && "$entry" != "$ROBOT_CORE_ROS_PREFIX/"* ]]; then continue; fi
      if [[ -n "${ROBOT_CORE:-}" && "$entry" == "$ROBOT_CORE/install/"* ]]; then
        local overlay="${entry#"$ROBOT_CORE/install/"}" overlay_ros
        overlay="${overlay%%/*}"
        overlay_ros="$(robot_core_workspace_distro "$overlay")"
        if [[ -n "$overlay_ros" && "$overlay_ros" != "$requested" ]]; then continue; fi
      fi
      if [[ -n "${ROBOT_CORE:-}" && "$entry" == "$ROBOT_CORE/perception/visual_dynamic_perception/.deps"* ]]; then continue; fi
      joined="${joined:+$joined:}$entry"
    done
    export "$name=$joined"
  done
  robot_core_source "$ROBOT_CORE_ROS_PREFIX/setup.bash" || return 1
  if [[ "${ROS_VERSION:-}" != 2 || "${ROS_DISTRO:-}" != "$requested" ]]; then
    echo '[ROS] Setup did not load the requested ROS 2 distribution.' >&2; return 1
  fi
  # Debian ROS packages use lib/pythonX.Y or local/lib/pythonX.Y depending on distro.
  for path in "$ROBOT_CORE_ROS_PREFIX"/lib/python3.* "$ROBOT_CORE_ROS_PREFIX"/local/lib/python3.*; do
    [[ -d "$path" ]] || continue
    version="${path##*/python}"
    [[ "$version" =~ ^3\.[0-9]+$ ]] || continue
    if [[ -n "$python_required" && "$python_required" != "$version" ]]; then
      echo "[ROS] Conflicting Python ABIs in $ROBOT_CORE_ROS_PREFIX." >&2; return 1
    fi
    python_required="$version"
  done
  local interpreter="${ROS_PYTHON_EXECUTABLE:-}"
  if [[ -z "$interpreter" ]]; then
    if [[ -n "$python_required" && -x "/usr/bin/python$python_required" ]]; then interpreter="/usr/bin/python$python_required"
    elif [[ -x /usr/bin/python3 ]]; then interpreter=/usr/bin/python3
    else interpreter="$(command -v python3)"; fi
  fi
  interpreter="$(command -v "$interpreter")" || return 1
  version="$("$interpreter" -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')" || return 1
  if [[ -n "$python_required" && "$version" != "$python_required" ]]; then
    echo "[ROS] $requested requires Python $python_required; $interpreter is Python $version. Select a matching ROS_PYTHON_EXECUTABLE." >&2
    return 1
  fi
  export ROS_PYTHON_EXECUTABLE="$interpreter" ROS_PYTHON_VERSION="$version"
  export ROBOT_CORE_ARCH="$(uname -m)"
  export ROBOT_CORE_OS_VERSION="$(. /etc/os-release; echo "${ID}${VERSION_ID}")"
  export ROS_COLCON_EXECUTABLE="$(command -v colcon || true)"
}

robot_core_workspace_distro() {
  local group="$1" marker="$ROBOT_CORE/install/$1/.robot_core_environment" cache='' value=''
  if [[ -f "$marker" ]]; then sed -n 's/^ROS_DISTRO=//p' "$marker"; return; fi
  if [[ -d "$ROBOT_CORE/build/$group" ]]; then
    cache="$(find "$ROBOT_CORE/build/$group" -mindepth 2 -maxdepth 2 -name CMakeCache.txt -print -quit)"
  fi
  if [[ -n "$cache" ]]; then
    value="$(grep -m1 -E '^(rclcpp|ament_cmake)_DIR:PATH=' "$cache" || true)"
    if [[ "$value" =~ /opt/ros/([^/]+)/ ]]; then echo "${BASH_REMATCH[1]}"; return; fi
  fi
  if [[ -f "$ROBOT_CORE/install/$group/setup.bash" ]]; then
    value="$(grep -m1 -E 'COLCON_CURRENT_PREFIX="/opt/ros/' "$ROBOT_CORE/install/$group/setup.bash" || true)"
    if [[ "$value" =~ /opt/ros/([^/]+) ]]; then echo "${BASH_REMATCH[1]//\"/}"; fi
  fi
}

robot_core_select_workspace() {
  local group="$1" known candidate="${1}${ROBOT_CORE_WORKSPACE_SUFFIX:-}"
  known="$(robot_core_workspace_distro "$candidate")"
  if [[ -n "$known" && "$known" != "$ROS_DISTRO" ]]; then candidate="${group}_${ROS_DISTRO}"; fi
  # A clean distro can reuse its isolated build without touching an existing legacy install.
  if [[ ! -d "$ROBOT_CORE/install/$candidate" && ! -d "$ROBOT_CORE/build/$candidate" &&
        -d "$ROBOT_CORE/install/${group}_${ROS_DISTRO}" ]]; then candidate="${group}_${ROS_DISTRO}"; fi
  known="$(robot_core_workspace_distro "$candidate")"
  if [[ -n "$known" && "$known" != "$ROS_DISTRO" ]]; then
    echo "[ROS] $candidate belongs to $known; refuse to mix ROS build caches." >&2; return 1
  fi
  local marker="$ROBOT_CORE/install/$candidate/.robot_core_environment" key expected actual
  if [[ -f "$marker" ]]; then
    for key in PYTHON_VERSION ARCH OS; do
      case "$key" in PYTHON_VERSION) expected="$ROS_PYTHON_VERSION" ;; ARCH) expected="$ROBOT_CORE_ARCH" ;; OS) expected="$ROBOT_CORE_OS_VERSION" ;; esac
      actual="$(sed -n "s/^$key=//p" "$marker")"
      if [[ -n "$actual" && "$actual" != "$expected" ]]; then
        candidate="${group}_${ROS_DISTRO}_py${ROS_PYTHON_VERSION}_${ROBOT_CORE_ARCH}_${ROBOT_CORE_OS_VERSION}"
        break
      fi
    done
  fi
  printf '%s\n' "$candidate"
}

robot_core_stamp_workspace() {
  mkdir -p "$ROBOT_CORE/install/$1"
  printf 'ROS_DISTRO=%s\nPYTHON_VERSION=%s\nARCH=%s\nOS=%s\n' \
    "$ROS_DISTRO" "$ROS_PYTHON_VERSION" "$ROBOT_CORE_ARCH" "$ROBOT_CORE_OS_VERSION" > "$ROBOT_CORE/install/$1/.robot_core_environment"
}
