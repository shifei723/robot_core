import json
from pathlib import Path
def load_config():
 return json.loads(Path(__file__).with_name("pid_params.json").read_text())

def apply_params(speed_ctrl, balance_ctrl, yaw_ctrl, params: dict):
    """将参数字典应用到控制器对象"""
    speed_ctrl.kp = params.get("speed_kp", speed_ctrl.kp)
    speed_ctrl.ki = params.get("speed_ki", speed_ctrl.ki)
    speed_ctrl.kd = params.get("speed_kd", speed_ctrl.kd)
    speed_ctrl.p_lpf_tau = params.get("speed_p_lpf", speed_ctrl.p_lpf_tau)
    speed_ctrl.output_limit = params.get("speed_limit", speed_ctrl.output_limit)
    speed_ctrl.i_limit = params.get("speed_i_limit", speed_ctrl.i_limit)

    balance_ctrl.kp = params.get("balance_kp", balance_ctrl.kp)
    balance_ctrl.kd = params.get("balance_kd", balance_ctrl.kd)
    balance_ctrl.output_limit = params.get("balance_limit", balance_ctrl.output_limit)
    balance_ctrl.pitch_lever_gain = params.get("pitch_lever_gain", balance_ctrl.pitch_lever_gain)

    yaw_ctrl.kp = params.get("yaw_kp", yaw_ctrl.kp)
    yaw_ctrl.ki = params.get("yaw_ki", yaw_ctrl.ki)
    yaw_ctrl.kd = params.get("yaw_kd", yaw_ctrl.kd)
    yaw_ctrl.i_limit = params.get("yaw_i_limit", yaw_ctrl.i_limit)
    yaw_ctrl.output_limit = params.get("yaw_limit", yaw_ctrl.output_limit)

    try:
        import vmc
        vmc.BODY_MASS = params.get("body_mass", vmc.BODY_MASS)
        vmc.GRAVITY = params.get("gravity", vmc.GRAVITY)
        vmc.PITCH_CONTROL_COMPENSATION = params.get("pitch_comp", vmc.PITCH_CONTROL_COMPENSATION)
    except ImportError:
        pass
