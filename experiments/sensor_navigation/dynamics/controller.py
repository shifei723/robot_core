"""
无头仿真内核 — 复刻 main.py 控制循环 (无 viewer / 无 GUI 子进程)

对标论文《基于 IMM-KalmanNet 位姿估计的双轮足机器人智能控制》第三章:
  3.4 机身姿态平衡控制 (平衡环/速度环/转向环, 式 3-21~3-27)
  3.5 全局运动控制 (差速运动学 + 指令限幅, 式 3-28~3-30)
  3.6 跳跃过程控制 (斜坡轨迹 3-32 / 离地检测 3-33 / 五相状态机)

用途: 批量运行平衡抗扰、加速、减速、跳跃四组验证实验,
      输出逐步遥测 (npz) 与侧视图帧序列 (png), 供 make_figures.py 绘图。

运行:  venv/bin/python experiments/sim_core.py
"""
import math
import os
import sys

import mujoco
import numpy as np

_dir = os.path.dirname(os.path.abspath(__file__))
_root = _dir
sys.path.insert(0, _root)

from vmc import (
    right_ik, left_ik,
    firmware_to_mujoco_left, firmware_to_mujoco_right,
    mujoco_to_firmware, forward_kinematics,
    BalanceController, SpeedController, YawController, RollController,
    JumpController,
    MIN_LOW, MAX_HIGH,
)
MIN_LOW = 0.14
from parameters import load_config, apply_params

XML_PATH = os.path.join(_root, 'assets', 'mjcf', 'scene_flat.xml')
SIDESLOPE_XML = os.path.join(_root, 'assets', 'mjcf', 'scene_sideslope.xml')
DROP_XML = os.path.join(_root, 'assets', 'mjcf', 'scene_dropoff.xml')
DATA_DIR = os.path.join(_dir, 'data')

# ==================== 与 main.py 一致的参数 ====================
DT = 0.002
DEFAULT_HEIGHT = 0.25
HEIGHT_RAMP_RATE = 0.08
WHEEL_RADIUS = 0.095
VEL_LPF_TAU = 0.1
PITCH_LPF_TAU = 0.2
WHEEL_LPF_TAU = 0.10

JUMP_CROUCH_H = 0.15
JUMP_EXTEND_H = 0.30   # 0.36→0.30: 净跳高 0.48→0.29m≈目标 30cm (扫描标定)
JUMP_SOFT_KP = 75.0
JUMP_NORMAL_KP = 150.0
JUMP_AIR_KP = 5.0
JUMP_AIR_KD = 1.2
JUMP_AIR_KW = 0.02
JUMP_AIR_TLIM = 3.0
JUMP_LAUNCH_IKX = -0.018

HD_SIZE = (2160, 2880)  # 关键帧最高渲染分辨率 (受 scene offbuffer 限制, 4:3)

LOG_FIELDS = [
    't', 'pitch', 'pitch_rate', 'roll', 'roll_delta',
    'vel_sp', 'vel_raw', 'vel_f',
    'base_x', 'base_y', 'base_z', 'h_meas', 'h_set', 'h_ref',
    'ik_x', 'bal_tau', 'yaw_out', 'tau_L', 'tau_R', 'tau_hip',
    'jump_step', 'on_ground', 'hip_kp', 'spd_p', 'spd_i', 'spd_err',
]


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


class SlashSim:
    """无头 Slash 仿真: main.py 控制循环的逐行复刻 (去 GUI/telemetry)"""

    def __init__(self, render=False, cam_azimuth=90.0, size=(960, 1280), xml=None):
        self.m = mujoco.MjModel.from_xml_path(xml or XML_PATH)
        self.d = mujoco.MjData(self.m)
        self.renderer = (mujoco.Renderer(self.m, height=size[0], width=size[1])
                         if render else None)
        self.cam = mujoco.MjvCamera()
        self.cam.azimuth = cam_azimuth
        self.cam.elevation = -8.0
        self.cam.distance = 1.35
        self._floor = self.m.geom('floor').id
        self._wheels = {self.m.body('l_wheel_link').id, self.m.body('r_wheel_link').id}
        self._base = self.m.body('base_link').id
        self.reset()

    # -------------------- 状态初始化 --------------------
    def reset(self):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        d.ctrl[:] = m.key_ctrl[0]
        d.qpos[:] = m.key_qpos[0]
        mujoco.mj_forward(m, d)

        params = load_config()
        self.speed_ctrl = SpeedController()
        self.balance = BalanceController()
        self.yaw_ctrl = YawController()
        self.roll_ctrl = RollController()   # 横滚环 (单边越障腿长差动)
        apply_params(self.speed_ctrl, self.balance, self.yaw_ctrl, params)
        self.pitch_comp = params.get('pitch_comp', 85.0)
        self.jump = JumpController(default_h=DEFAULT_HEIGHT, crouch_h=JUMP_CROUCH_H,
                                   extend_h=JUMP_EXTEND_H)

        # 目标 (脚本实验直接改属性, 等价控制面板)
        self.speed_acceleration_limit = None  # None preserves legacy experimental response.
        self.target_vel = 0.0
        self.target_yaw_rate = 0.0
        self.target_h = DEFAULT_HEIGHT
        self.target_pitch = 0.0

        # 内部状态 (对齐 main.py)
        self.current_h = DEFAULT_HEIGHT
        self.vel_sp = 0.0
        self.pitch_sp = 0.0
        self.wheel_vel_f = 0.0
        self.speed_error = 0.0
        self.ik_x = 0.0
        self._brake_direction = 1.0
        self._brake_pending = False   # 急停待决: 指令降为 0 后等轮速过零清速度环积分
        self._last_target_vel = 0.0
        self.hip_kp_now = JUMP_NORMAL_KP
        self._set_hip_kp(JUMP_NORMAL_KP)

        # 外力扰动窗口 [t0, t1, fx, fy, fz]
        self._push = None
        self.log = {k: [] for k in LOG_FIELDS}

    def configure_navigation_drive(self, acceleration_limit=.3, integral_band=.05):
        """Match the planner reference slew and integrate only steady speed error.

        This configures the simulated motor controller; no body pose/velocity
        from the physics engine is used as feedback.
        """
        if not all(math.isfinite(x) and x>0 for x in [acceleration_limit,integral_band]):
            raise ValueError('invalid navigation drive configuration')
        self.speed_acceleration_limit=float(acceleration_limit)
        self.speed_ctrl.integral_separation=float(integral_band)

    def _set_hip_kp(self, kp):
        for ai in range(4):
            self.m.actuator_gainprm[ai, 0] = kp
            self.m.actuator_biasprm[ai, 1] = -kp

    # -------------------- 传感 (main.py 同源) --------------------
    def _on_ground(self):
        """任一轮碰到世界静态几何 (地板/坡道/台阶/hfield) = 触地"""
        d = self.d
        for i in range(d.ncon):
            c = d.contact[i]
            b1 = self.m.geom_bodyid[c.geom1]
            b2 = self.m.geom_bodyid[c.geom2]
            if b1 == 0 and b2 in self._wheels:
                return True
            if b2 == 0 and b1 in self._wheels:
                return True
        return False

    def _imu(self):
        d = self.d
        w, x, y, z = d.sensor('orientation').data
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        pitch = math.atan2(sinr_cosp, cosr_cosp)
        sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
        roll = math.asin(sinp)          # 绕 Y 轴 (前进轴), 负=右侧高
        gyro = d.sensor('gyro').data
        return pitch, roll, (gyro[1], gyro[0], gyro[2])

    # -------------------- 实验接口 --------------------
    def push(self, t0, dur, fx=0.0, fy=0.0, fz=0.0):
        """在 [t0, t0+dur] 期间向机身施加世界系外力 (N), 平衡抗扰实验用"""
        self._push = (t0, t0 + dur, fx, fy, fz)

    def trigger_jump(self):
        return self.jump.trigger(self._on_ground())

    def render_frame(self, lookat=None):
        """离屏渲染当前帧 (侧视), lookat 缺省跟踪机身水平位置"""
        if lookat is None:
            bx, by = self.d.xpos[self._base][:2]
            lookat = [bx, by, 0.32]
        self.cam.lookat[:] = lookat
        self.renderer.update_scene(self.d, camera=self.cam)
        return self.renderer.render()

    # -------------------- 单步控制循环 (main.py 逐段对应) --------------------
    def step(self):
        m, d = self.m, self.d
        dt = DT

        # 外力扰动
        d.xfrc_applied[self._base][:] = 0.0
        if self._push is not None:
            t0, t1, fx, fy, fz = self._push
            if t0 <= d.time <= t1:
                d.xfrc_applied[self._base][:3] = (fx, fy, fz)

        mujoco.mj_step(m, d)

        # 1. IMU + 轮速 + FK + 离地检测
        pitch, roll, gyro = self._imu()
        wheel_v_raw = -WHEEL_RADIUS * 0.5 * (d.joint('l_wheel_joint').qvel[0]
                                             + d.joint('r_wheel_joint').qvel[0])
        self.wheel_vel_f += (wheel_v_raw - self.wheel_vel_f) * dt / (WHEEL_LPF_TAU + dt)
        actual_vel = self.wheel_vel_f

        alpha_l = mujoco_to_firmware(d.joint('lf_joint1').qpos[0])
        beta_l = mujoco_to_firmware(d.joint('lb_joint1').qpos[0])
        alpha_r = mujoco_to_firmware(d.joint('rf_joint1').qpos[0])
        beta_r = mujoco_to_firmware(d.joint('rb_joint1').qpos[0])
        left_foot = forward_kinematics(alpha_l, beta_l)
        right_foot = forward_kinematics(alpha_r, beta_r)
        h_meas = (left_foot[1] + right_foot[1]) * 0.5
        on_ground = self._on_ground()

        # 2. 目标平滑 + 腿高插值
        if self.speed_acceleration_limit is None:
            self.vel_sp += (self.target_vel - self.vel_sp) * dt / (VEL_LPF_TAU + dt)
        else:
            limit=float(self.speed_acceleration_limit)
            if not math.isfinite(limit) or limit<=0:raise ValueError('invalid speed acceleration limit')
            self.vel_sp += _clamp(self.target_vel-self.vel_sp,-limit*dt,limit*dt)
        pitch_sp_prev = self.pitch_sp
        self.pitch_sp += (self.target_pitch - self.pitch_sp) * dt / (PITCH_LPF_TAU + dt)
        target_pitch_rate = (self.pitch_sp - pitch_sp_prev) / dt

        if self.jump.active:
            self.current_h = self.jump.update(h_meas, on_ground, dt)
        else:
            max_step = HEIGHT_RAMP_RATE * dt
            self.current_h += _clamp(self.target_h - self.current_h, -max_step, max_step)

        hip_kp = JUMP_SOFT_KP if self.jump.soft_legs else JUMP_NORMAL_KP
        if hip_kp != self.hip_kp_now:
            self.hip_kp_now = hip_kp
            self._set_hip_kp(hip_kp)

        # 3. 速度环 → IK X
        # 停车捕获: 任意非零指令归零时武装，按实际运动方向检测过零；
        # 新运动指令取消旧捕获，前进、倒车和渐进减速采用相同规则。
        stopping=abs(self.target_vel)<=1e-6
        if stopping and abs(self._last_target_vel)>1e-6:
            self._brake_pending=True
            self._brake_direction=math.copysign(1.,actual_vel if abs(actual_vel)>.01 else self._last_target_vel)
        elif not stopping:
            self._brake_pending=False
        self._last_target_vel = self.target_vel
        if self._brake_pending and abs(self.vel_sp)<.01 and self._brake_direction*actual_vel<=0.:
            self.speed_ctrl.clear_integral()
            self._brake_pending = False
        if not self.jump.freeze_speed:
            self.speed_error = (self.vel_sp - actual_vel) + target_pitch_rate / self.pitch_comp
            self.ik_x = self.speed_ctrl.compute(self.speed_error, self.current_h, dt)
        ik_x_use = self.ik_x + (JUMP_LAUNCH_IKX if self.jump.step == self.jump.LAUNCH else 0.0)

        # 4. 横滚环 → 左右腿长差动 (论文 3.4.3: 单边越障保持机身水平)
        # 跳跃中不作用 (腾空无参考, 且与状态机腿长规划冲突)
        roll_delta = 0.0 if self.jump.active else self.roll_ctrl.compute(roll, gyro[0], dt)
        h_l = _clamp(self.current_h + roll_delta, MIN_LOW, MAX_HIGH)
        h_r = _clamp(self.current_h - roll_delta, MIN_LOW, MAX_HIGH)

        # 5. IK → 髋关节 ctrl (左右腿各自高度)
        a_r, b_r, _ = right_ik(ik_x_use, h_r, -self.pitch_sp)
        a_l, b_l, _ = left_ik(ik_x_use, h_l, -self.pitch_sp)
        q_lf, q_lb = firmware_to_mujoco_left(a_l, b_l)
        q_rf, q_rb = firmware_to_mujoco_right(a_r, b_r)
        d.ctrl[0] = np.clip(q_lf, 0.0, 1.54)
        d.ctrl[1] = np.clip(q_lb, 0.0, 1.54)
        d.ctrl[2] = np.clip(q_rf, 0.0, 1.54)
        d.ctrl[3] = np.clip(q_rb, 0.0, 1.54)

        # 6. 平衡环 + 转向环 → 轮子力矩
        pitch_error = math.radians(self.pitch_sp) - pitch
        bal_tau = self.balance.compute(
            pitch_error_rad=pitch_error, gyro_pitch=gyro[1],
            left_foot=left_foot, right_foot=right_foot,
            target_pitch_rad=math.radians(self.pitch_sp))
        yaw_out = self.yaw_ctrl.compute(gyro[2] - self.target_yaw_rate, dt)

        if self.jump.active and not on_ground:
            qm = 0.5 * (d.joint('l_wheel_joint').qvel[0] + d.joint('r_wheel_joint').qvel[0])
            tau_att = JUMP_AIR_KP * pitch_error + JUMP_AIR_KD * (-gyro[1])
            tau_air = _clamp(-tau_att - JUMP_AIR_KW * qm, -JUMP_AIR_TLIM, JUMP_AIR_TLIM)
            d.ctrl[4] = tau_air
            d.ctrl[5] = tau_air
            tau_L = tau_R = -tau_air
        else:
            tau_L = _clamp(bal_tau + yaw_out, -10.0, 10.0)
            tau_R = _clamp(bal_tau - yaw_out, -10.0, 10.0)
            d.ctrl[4] = -tau_L
            d.ctrl[5] = -tau_R

        # 7. 遥测
        # 论文式(3-33)离地检测曲线用: 髋关节平均力矩 |τ̄|
        tau_hip = float(np.mean(np.abs(d.actuator_force[:4])))
        # h_ref: 状态机各相位的目标高度 (论文图3-8 阶梯参考)
        h_ref = {self.jump.IDLE: DEFAULT_HEIGHT, self.jump.SQUAT: JUMP_CROUCH_H,
                 self.jump.LAUNCH: JUMP_EXTEND_H, self.jump.RETRACT: JUMP_CROUCH_H,
                 self.jump.LAND_WAIT: JUMP_CROUCH_H,
                 self.jump.RECOVER: DEFAULT_HEIGHT}[self.jump.step]
        L = self.log
        L['t'].append(d.time)
        L['pitch'].append(pitch)
        L['pitch_rate'].append(gyro[1])
        L['roll'].append(roll)
        L['roll_delta'].append(roll_delta)
        L['vel_sp'].append(self.vel_sp)
        L['vel_raw'].append(wheel_v_raw)
        L['vel_f'].append(actual_vel)
        L['base_x'].append(d.xpos[self._base][0])
        L['base_y'].append(d.xpos[self._base][1])
        L['base_z'].append(d.xpos[self._base][2])
        L['h_meas'].append(h_meas)
        L['h_set'].append(self.current_h)
        L['h_ref'].append(h_ref)
        L['ik_x'].append(ik_x_use)
        L['bal_tau'].append(bal_tau)
        L['yaw_out'].append(yaw_out)
        L['tau_L'].append(tau_L)
        L['tau_R'].append(tau_R)
        L['tau_hip'].append(tau_hip)
        L['jump_step'].append(self.jump.step)
        L['on_ground'].append(1.0 if on_ground else 0.0)
        L['hip_kp'].append(self.hip_kp_now)
        L['spd_p'].append(self.speed_ctrl.dbg_p)
        L['spd_i'].append(self.speed_ctrl.dbg_i)
        L['spd_err'].append(self.speed_error)

    def run(self, duration):
        n = int(round(duration / DT))
        for _ in range(n):
            self.step()

    def save_log(self, name):
        os.makedirs(DATA_DIR, exist_ok=True)
        arr = {k: np.asarray(v) for k, v in self.log.items()}
        np.savez(os.path.join(DATA_DIR, name + '.npz'), **arr)
        print(f'[sim] {name}: {len(arr["t"])} steps -> data/{name}.npz')
