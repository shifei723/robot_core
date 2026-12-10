#!/usr/bin/env bash
# Source after defining LOG_DIR, VINS_SRC_CFG, CAMERA_SERIAL and DEPTH_REGISTRATION.
prepare_336l_geometry() {
    export SLASH_336L_MOUNT=${SLASH_336L_MOUNT:-$ROBOT_CORE/scripts/config/slash_336l_mount.yaml}
    local calibration=${CALIBRATION_FILE:-$(dirname "$VINS_SRC_CFG")/calibration.json}
    GEOMETRY_PARAMS="$LOG_DIR/robot_geometry.yaml"
    local options=(--calibration "$calibration" --mount "$SLASH_336L_MOUNT" --serial "$CAMERA_SERIAL" --output "$GEOMETRY_PARAMS")
    [ "${DEPTH_REGISTRATION:-false}" = true ] && options+=(--registered)
    /usr/bin/python3 "$ROBOT_CORE/tools/prepare_336l_navigation.py" "${options[@]}" > "$LOG_DIR/geometry.json" || return 1
    local bx by bz qx qy qz qw
    read -r bx by bz qx qy qz qw < <(/usr/bin/python3 - "$SLASH_336L_MOUNT" <<'PY'
import sys,yaml
p=yaml.safe_load(open(sys.argv[1]));print(*p['base_camera_xyz'],*p['base_camera_quaternion'])
PY
    )
    B2C_XYZ="--x $bx --y $by --z $bz"
    B2C_QUAT="--qx $qx --qy $qy --qz $qz --qw $qw"
}
