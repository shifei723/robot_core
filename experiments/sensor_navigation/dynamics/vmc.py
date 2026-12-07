"""
虚拟模型控制 (VMC) 模块 — IK 反解、FK 正解与角度映射
对标固件 LeggedRobot.ino:
  - RightInverseKinematics / LeftInverseKinematics
  - forwardKinematics (实际关节角 → 足端坐标, 喂给平衡环)
  - 固件角度 ↔ MuJoCo 关节角映射

结构参数 (固件 ConfigurationParameter_t):
  thigh = 0.15m, shank = 0.24m, MotorSpacing = 0.085m
"""
import math

# ==================== 结构常量 ====================
THIGH = 0.15            # 大腿长度 m (L1 = L4)
SHANK = 0.24            # 小腿长度 m (L2 = L3)
MOTOR_SPACING = 0.085   # 电机间距 m (L5)
POSTURE_RESTRICTIONS_X = 0.08   # 前后偏移限幅 m
MIN_LOW = 0.13          # 最低腿高 m
MAX_HIGH = 0.37         # 最高腿高 m


def _clamp(x, lo, hi):
    return max(lo, min(hi, x))


def _asin_safe(v):
    return math.asin(_clamp(v, -1.0, 1.0))


def _acos_safe(v):
    return math.acos(_clamp(v, -1.0, 1.0))


# =====================================================================
#  五连杆逆运动学 (完全对标固件 RightInverseKinematics)
# =====================================================================

def right_ik(x: float, y: float, pitch_deg: float):
    """
    右腿五连杆 IK

    :param x:          前后偏移 (m), 正=前
    :param y:          腿高 (m), 正=下
    :param pitch_deg:  俯仰目标 (度)
    :return:           (alpha_deg, beta_deg, error)
                        alpha = 前髋关节角, beta = 后髋关节角
                        error: 0=正常, 1=前髋超范围, 2=后髋超范围
    """
    x = _clamp(x, -POSTURE_RESTRICTIONS_X, POSTURE_RESTRICTIONS_X)
    y = _clamp(y, MIN_LOW, MAX_HIGH)

    AB = THIGH   # 大腿
    BC = SHANK   # 小腿
    OA = MOTOR_SPACING / 2.0

    pitch = math.radians(pitch_deg)

    # 坐标旋转 (加入俯仰角)
    cos_p = math.cos(pitch)
    sin_p = math.sin(pitch)
    x1 = x * cos_p - y * sin_p
    y1 = x * sin_p + y * cos_p

    OF = x1
    FC = y1

    # ---- 关节1 (前髋, alpha) ----
    OC = math.sqrt(OF * OF + FC * FC)
    if OC < 1e-8:
        return 0.0, 0.0, 1

    aOCF = _asin_safe(OF / OC)
    aAOC = math.pi / 2.0 + aOCF

    AC = math.sqrt(OA * OA + OC * OC - 2.0 * OA * OC * math.cos(aAOC))
    if AC >= (AB + BC):
        return 0.0, 0.0, 1

    aOCA = _acos_safe((OC * OC + AC * AC - OA * OA) / (2.0 * OC * AC))
    aOAC = math.pi - aOCA - aAOC
    aBAC = _acos_safe((AB * AB + AC * AC - BC * BC) / (2.0 * AB * AC))
    aBAG = math.pi - aBAC - aOAC

    # ---- 关节2 (后髋, beta) ----
    aOCF2 = -aOCF
    aEOC = math.pi / 2.0 + aOCF2
    OE = OA

    EC = math.sqrt(OE * OE + OC * OC - 2.0 * OE * OC * math.cos(aEOC))
    if EC >= (AB + BC):
        return 0.0, 0.0, 2

    aOCE = _acos_safe((OC * OC + EC * EC - OE * OE) / (2.0 * OC * EC))
    aOEC = math.pi - aOCE - aEOC
    aDEC = _acos_safe((AB * AB + EC * EC - BC * BC) / (2.0 * AB * EC))
    aDEH = math.pi - aDEC - aOEC

    alpha_deg = math.degrees(aBAG)
    beta_deg = math.degrees(aDEH)
    return alpha_deg, beta_deg, 0


def left_ik(x: float, y: float, pitch_deg: float):
    """
    左腿五连杆 IK (对标固件 LeftInverseKinematics)
    左腿镜像: x→-x, pitch→-pitch, 其余与右腿相同

    :return: (alpha_deg, beta_deg, error)
    """
    x = _clamp(x, -POSTURE_RESTRICTIONS_X, POSTURE_RESTRICTIONS_X)
    y = _clamp(y, MIN_LOW, MAX_HIGH)

    # 镜像
    x = -x
    pitch_deg = -pitch_deg

    AB = THIGH
    BC = SHANK
    OA = MOTOR_SPACING / 2.0

    pitch = math.radians(pitch_deg)

    cos_p = math.cos(pitch)
    sin_p = math.sin(pitch)
    x1 = x * cos_p - y * sin_p
    y1 = x * sin_p + y * cos_p

    OF = -x1   # 左腿取反
    FC = y1

    # ---- 关节1 (alpha) ----
    OC = math.sqrt(OF * OF + FC * FC)
    if OC < 1e-8:
        return 0.0, 0.0, 1

    aOCF = _asin_safe(OF / OC)
    aAOC = math.pi / 2.0 + aOCF

    AC = math.sqrt(OA * OA + OC * OC - 2.0 * OA * OC * math.cos(aAOC))
    if AC >= (AB + BC):
        return 0.0, 0.0, 1

    aOCA = _acos_safe((OC * OC + AC * AC - OA * OA) / (2.0 * OC * AC))
    aOAC = math.pi - aOCA - aAOC
    aBAC = _acos_safe((AB * AB + AC * AC - BC * BC) / (2.0 * AB * AC))
    aBAG = math.pi - aBAC - aOAC

    # ---- 关节2 (beta) ----
    aOCF2 = -aOCF
    aEOC = math.pi / 2.0 + aOCF2
    OE = OA

    EC = math.sqrt(OE * OE + OC * OC - 2.0 * OE * OC * math.cos(aEOC))
    if EC >= (AB + BC):
        return 0.0, 0.0, 2

    aOCE = _acos_safe((OC * OC + EC * EC - OE * OE) / (2.0 * OC * EC))
    aOEC = math.pi - aOCE - aEOC
    aDEC = _acos_safe((AB * AB + EC * EC - BC * BC) / (2.0 * AB * EC))
    aDEH = math.pi - aDEC - aOEC

    alpha_deg = math.degrees(aBAG)
    beta_deg = math.degrees(aDEH)
    return alpha_deg, beta_deg, 0


# =====================================================================
#  固件角度 → MuJoCo 关节角映射
# =====================================================================
#  固件 IK 输出 alpha/beta (度) → MuJoCo position actuator ctrl (rad)
#  映射公式: q_mj = π/2 - α_fw_rad
#  验证: 站立 IK→32.24° → ctrl = π/2 - 0.5627 = 1.0081 ≈ keyframe 1.008

def firmware_to_mujoco_left(alpha_deg: float, beta_deg: float):
    """左腿: 固件IK角度(度) → (q_lf, q_lb) MuJoCo ctrl (rad)"""
    q_lf = math.pi / 2.0 - math.radians(alpha_deg)
    q_lb = math.pi / 2.0 - math.radians(beta_deg)
    return q_lf, q_lb


def firmware_to_mujoco_right(alpha_deg: float, beta_deg: float):
    """右腿: 固件IK角度(度) → (q_rf, q_rb) MuJoCo ctrl (rad)"""
    q_rf = math.pi / 2.0 - math.radians(alpha_deg)
    q_rb = math.pi / 2.0 - math.radians(beta_deg)
    return q_rf, q_rb


def mujoco_to_firmware(q_rad: float) -> float:
    """MuJoCo 关节角 (rad) → 固件角度 (度), firmware_to_mujoco 的逆映射"""
    return math.degrees(math.pi / 2.0 - q_rad)


# =====================================================================
#  五连杆正运动学 (对标固件 forwardKinematics)
#  实际关节角 → 足端坐标, 喂给平衡环计算真实力臂
#  左右腿同一公式 (IK 已镜像, 往返验证一致)
# =====================================================================

def forward_kinematics(alpha_deg: float, beta_deg: float):
    """
    单腿五连杆正解 (固件 forwardKinematics 单腿支路)

    :param alpha_deg: 前髋关节角 (度, 固件约定)
    :param beta_deg:  后髋关节角 (度, 固件约定)
    :return:          (x, y) 足端坐标 (m), x 前正 / y 下正, 相对两电机中点
    """
    L1 = L4 = THIGH
    L2 = L3 = SHANK
    L5 = MOTOR_SPACING

    alpha = math.radians(180.0 - alpha_deg)
    beta = math.radians(beta_deg)

    ax = L1 * math.cos(alpha)
    ay = L1 * math.sin(alpha)
    cx = L5 + L4 * math.cos(beta)
    cy = L4 * math.sin(beta)

    a = 2.0 * (ax - cx) * L2
    b = 2.0 * (ay - cy) * L2
    l = math.hypot(ax - cx, ay - cy)
    c = L3 * L3 - L2 * L2 - l * l

    disc = math.sqrt(max(b * b + a * a - c * c, 0.0))
    denom = a + c
    if abs(denom) < 1e-9:
        return 0.0, 0.0
    theta1 = 2.0 * math.atan((b + disc) / denom)
    theta2 = 2.0 * math.atan((b - disc) / denom)

    theta1 = theta1 if theta1 >= 0 else theta1 + 2.0 * math.pi
    theta2 = theta2 if theta2 >= 0 else theta2 + 2.0 * math.pi
    theta = theta2 if theta1 >= math.pi / 2.0 else theta1

    x = ax + L2 * math.cos(theta) - MOTOR_SPACING / 2.0
    y = ay + L2 * math.sin(theta)
    return x, y


# =====================================================================
#  控制模块 (完全对标固件 LeggedRobot.ino 三环架构)
# =====================================================================
#
#  固件控制架构 (并行, 非级联):
#
#    速度环 → TargetPosition_x (IK X)  → IK → 髅关节角度
#                                                     |
#    平衡环 → 轮子力矩 (用实际足端位置计算力臂) ←--┘
#                                                     +
#    转向环 → 左右轮差速力矩
#
#  固件 PID 参数:
#    AnglePid (2, 0, 7, 0, 0)    → Kp=2, Ki=0, Kd=7
#    SpeedPid (1.1, 1.1, 0, 0, 1.3) → Kp=1.1, Ki=1.1, Kd=0, limit=1.3
#    YawPid   (0.6, 2.5, 0, 0, 0)   → Kp=0.6, Ki=2.5
#    RollPid  (0.003, 0.03, 0.00008, 0, 3.5)
#    PitchControlCompensation = 85

# 结构参数
BODY_MASS = 3.0   # 机体质量 kg (固件 BodyWeight)
GRAVITY = 9.8
PITCH_CONTROL_COMPENSATION = 85.0  # 固件俯仰角速度前馈除数


class SpeedController:
    """
    速度环 (对标固件 SpeedPid + SpeedController)

    固件逻辑:
      1. speedError = wheel_avg_vel_f - target_vel_f + TargetPitching_differential/PitchControlCompensation
         (注: TargetPitching_differential 是目标俯仰指令的微分, 非实测 pitch 微分)
      2. speedAcc = SpeedPid.compute(-speedError, dt)  → 目标加速度 (m/s²)
      3. TargetPosition_x = h * tan(arcsin(acc/g))     → IK X 位置 (m)

    物理原理 (倒立摆):
      要产生加速度 a, 需倾斜角 θ = arcsin(a/g)
      足端偏移 x = h * tan(θ)
    """

    def __init__(self):
        # 对标固件 SpeedPid(1.1, 1.1, 0, 0, 1.3)
        # 注: 固件 limit=1.3 仅作积分限幅 (Speed_Pid.iLimit), 输出限幅实际为 0
        # (构造函数 previousError=outputLimit 是固件笔误, outputLimit 恒为 0 不限幅),
        # 真正的限幅在 SpeedController 的 ±7 m/s² 与 ±45°
        self.kp = 0.1
        self.ki = 0.0
        self.kd = 0.0
        self.output_limit = 3.0   # 加速度限幅 (m/s²), 对应倾角 17.8°→ik_x≈0.08 恰好用满IK行程
        self.integral_separation = None  # Optional velocity-error band for steady-load integration.
        self.i_limit = 1.3        # 积分限幅 (固件 Speed_Pid.iLimit = SpeedPid.limit = 1.3)
        # P项频率整形: 误差先过一阶低通再乘 kp (仿真扩展; 固件速度环跑在 50Hz, 自带等效带宽限制)
        # 低频保留高增益(响应快+慢模态阻尼足), 1.4Hz 俯仰共振处增益回落不被激起;
        # τp=0 时退化为普通 P (此时 kp>1.1 即振荡, 已扫描验证)
        self.p_lpf_tau = 0.40

        # 内部状态
        self._integral = 0.0
        self._last_error = 0.0
        self._err_p = 0.0         # P项低通后的误差

        # 调参遥测 (speed_plot 曲线窗口读取)
        self.dbg_p = 0.0
        self.dbg_i = 0.0
        self.dbg_d = 0.0
        self.dbg_acc = 0.0

    def clear_integral(self):
        """清积分: 急停轮速过零时调用。制动期积累的反向积分 (可达 i_limit 1.3 m/s²)
        在停车后衰减极慢, 会把姿态恢复的小幅回摆放大成 ~1m 倒退; 过零清零后
        回退量降至 ~40mm (剩余为接住后仰机身的物理必需)"""
        self._integral = 0.0

    def compute(self, speed_error: float, leg_height: float, dt: float) -> float:
        """
        速度环计算

        :param speed_error: 速度误差 = target_vel_f - actual_vel + 目标俯仰微分/85
                            (仿真符号链与固件镜像, compute 内部取反后方向自洽)
        :param leg_height:  腿高 (m)
        :param dt:          控制周期 (s)
        :return:            target_x (IK X 位置, m)
        """
        # PID (固件: Speed_Pid.compute(-speedError, dt))
        error = -speed_error  # 固件取反

        # Do not store a large acceleration transient as a persistent lean.
        # Outside the optional steady-state band the proportional loop still
        # acts; integral is retained to compensate previously learned loads.
        if self.integral_separation is None or abs(error)<=self.integral_separation:
            self._integral += error * dt
        self._integral = max(-self.i_limit, min(self.i_limit, self._integral))

        deriv = (error - self._last_error) / dt if dt > 0 else 0.0
        self._last_error = error

        # P项频率整形: 误差过一阶低通再乘 kp; I项用原始误差 (与固件一致)
        if self.p_lpf_tau > 1e-9:
            self._err_p += (error - self._err_p) * dt / (self.p_lpf_tau + dt)
        else:
            self._err_p = error

        # 目标加速度 (分项记录供调参曲线)
        # 注: D 项必须是 +d_term (阻尼); 写成 -d_term 会变负阻尼正反馈,
        # 实测 ik_x 步进抖动放大 30 倍 (4.4mm/步) → 高频抖动根源
        p_term = self.kp * self._err_p
        i_term = self.ki * self._integral
        d_term = self.kd * deriv
        acc = p_term + i_term + d_term
        acc = max(-self.output_limit, min(self.output_limit, acc))

        self.dbg_p = p_term
        self.dbg_i = i_term
        self.dbg_d = d_term
        self.dbg_acc = acc

        # 加速度 → IK X 位置 (固件 SpeedController 函数)
        # x = h * tan(arcsin(acc/g))
        ratio = acc / GRAVITY
        ratio = max(-0.7, min(0.7, ratio))  # 限幅防止 asin 溢出 (固件 ±45°)
        arc = math.asin(ratio)
        target_x = leg_height * math.tan(arc)

        # 限幅到 IK 允许范围
        target_x = max(-POSTURE_RESTRICTIONS_X, min(POSTURE_RESTRICTIONS_X, target_x))

        return target_x

    def reset(self):
        self._integral = 0.0
        self._last_error = 0.0
        self._err_p = 0.0


class BalanceController:
    """
    平衡环 (完全对标固件 BalanceController 函数)

    固件逻辑:
      1. 正解得到的实际足端坐标先按目标俯仰旋转 (LeftPlace → LeftPlace_p),
         再按俯仰误差旋转 → 得到重力系下的力臂 l 与旋转半径 r
      2. P项: Kp * M * g * l  (重力力矩)
      3. D项: Kd * gyro_pitch * J  (角动量阻尼, J = M*r²)
      4. 输出: 轮子力矩 (两轮相同)

    固件参数: AnglePid(2, 0, 7, 0, 0) → Kp=2, Kd=7
    """

    def __init__(self):
        # 对标固件 AnglePid
        self.kp = 2.0
        self.ki = 0.0
        self.kd = 0.0
        self.output_limit = 5.0
        # 俯仰力臂参考增益 (仿真扩展, 俯仰角可控性的关键):
        # P项 = kp*M*g*(l - pitch_lever_gain*target_pitch_rad)
        # 原理: 力臂 l 以髋部原点为参考, 稳态力矩=0 迫使轮子回到髋部原点正下方,
        # 导致 IK 旋转与平衡条件精确抵消, 俯仰稳态恒为常数(+1.3°)不可控;
        # 给力臂参考点一个随俯仰指令移动的偏置, 平衡位形才能跟随指令。
        # klv=0.08 实测增益 0.96 (扫描标定: dθ/dklv≈12 rad/rad)
        self.pitch_lever_gain = 0.08

    def compute(self, pitch_error_rad: float, gyro_pitch: float,
                left_foot, right_foot, target_pitch_rad: float = 0.0) -> float:
        """
        计算平衡力矩 (固件: 实际足端坐标双重旋转后取力臂)

        :param pitch_error_rad:  俯仰误差 (rad) = target - actual
        :param gyro_pitch:       俯仰角速度 (rad/s)
        :param left_foot:        左腿实际足端 (x, y) m, 正解输出
        :param right_foot:       右腿实际足端 (x, y) m, 正解输出
        :param target_pitch_rad: 目标俯仰 (rad), IK 已按它摆腿 (固件 pArc)
        :return: balance_torque (Nm)
        """
        M = BODY_MASS
        g = GRAVITY

        # 第二次旋转角 (保持与既有已验证符号链一致: p = -pitch_error)
        e_rot = -pitch_error_rad
        cos_p = math.cos(target_pitch_rad)
        sin_p = math.sin(target_pitch_rad)
        cos_e = math.cos(e_rot)
        sin_e = math.sin(e_rot)

        lever_sum = 0.0
        radius_sum = 0.0
        for fx, fy in (left_foot, right_foot):
            # 固件: 先按目标俯仰正旋转 (LeftPlace → LeftPlace_p)
            xp = fx * cos_p - fy * sin_p
            yp = fx * sin_p + fy * cos_p
            # 再按俯仰误差旋转到重力系
            x1 = xp * cos_e - yp * sin_e
            y1 = xp * sin_e + yp * cos_e
            lever_sum += x1
            radius_sum += math.hypot(x1, y1)

        l = lever_sum * 0.5           # 力臂 (固件 l = (x1+x2)/2)
        r = radius_sum * 0.5          # 旋转半径 (固件 r = (lop+rop)/2)
        J = M * r * r                 # 转动惯量

        # τ = 重力力矩(P) + 角动量阻尼(D)
        # 注意: 仿真 pitch 轴约定与固件相反 (e_rot = -pitch_error 已翻转旋转链),
        # gyro_pitch 必须同步取反, 否则 D 项变负阻尼泵入能量 (1.25Hz 发散实测验证)
        # P项力臂减去随俯仰指令移动的参考 (俯仰可控性, 见 __init__ 注释)
        out_p = self.kp * M * g * (l - self.pitch_lever_gain * target_pitch_rad)
        out_d = self.kd * (-gyro_pitch) * J

        torque = out_p + out_d

        return max(-self.output_limit, min(self.output_limit, torque))

    def reset(self):
        pass


class YawController:
    """
    转向环 (对标固件 YawPid)

    固件逻辑:
      yawError = gyro_yaw - target_yaw_rate  (角速度环, rad/s)
      yawOutput = YawPid.compute(yawError, dt)
      左轮 = balance + yawOutput
      右轮 = balance - yawOutput

    固件参数: YawPid(0.6, 2.5, 0, 0, 0) → Kp=0.6, Ki=2.5

    重要: I 项不可置 0 —— 积分 ∫(gyro_yaw − ω_d)dt 就是**航向角误差**,
    它是唯一的航向(位置)反馈通道。若 Ki=0 则退化为纯角速度环:
      - 单边越障/侧向扰动后角速度能归零, 但航向偏差永久残留 (实测
        50mm 单边高台后残留 3.6° / 横向偏移 75mm, 走不了直线);
      - 转向指令跟踪有 15% 稳态误差 (0.6 rad/s 指令实测仅 0.509)。
    Ki=2.5 (固件原值) 后: 横向偏移 75→0.6mm, 转向跟踪无静差。
    """

    def __init__(self):
        self.kp = 0.0
        self.ki = 0.0
        self.kd = 0.0
        self.i_limit = 2.0
        self.output_limit = 2.0

        self._integral = 0.0
        self._last_error = 0.0

    def compute(self, yaw_error: float, dt: float) -> float:
        """
        :param yaw_error: 偏航角速度误差 = actual_gyro_yaw - target_yaw_rate (rad/s)
        :param dt:        控制周期 (s)
        :return:          yaw_output (Nm), 加到左轮/减到右轮
        """
        self._integral += yaw_error * dt
        self._integral = max(-self.i_limit, min(self.i_limit, self._integral))

        deriv = (yaw_error - self._last_error) / dt if dt > 0 else 0.0
        self._last_error = yaw_error

        output = self.kp * yaw_error + self.ki * self._integral + self.kd * deriv

        return max(-self.output_limit, min(self.output_limit, output))

    def reset(self):
        self._integral = 0.0
        self._last_error = 0.0


class RollController:
    """
    横滚环 (对标固件 RollPid + 论文 3.4.3 节: PID 差动调节两侧腿长维持横滚平衡)

    适用: 单边越障 (左轮平地/右轮高台)、横向斜坡。

    控制律 (几何前馈 + PID 反馈):
      e_r = r_d - r                                横滚误差 (rad)
      Δh = Kp·(W/2)·tan(e_r) + Ki·∫e_r dt + Kd·ṙ   单侧腿长差动量 (m)
      h_L = h + Δh,  h_R = h − Δh

    符号约定 (仿真已验证): roll < 0 = 右侧高 → e_r > 0 → Δh > 0
      → 左腿伸长/右腿缩短, 机身拉回水平。

    注: 纯 P 项存在稳态误差 —— 机身转回水平后 e_r→0, 差动量也随之消失,
    实测仅能把 7.2° 压到 3.9°。必须靠 I 项积分保持差动行程 (单边地形是
    持续恒值扰动), 才能完全消除横滚。
    """

    def __init__(self, wheel_track: float = 0.328):
        self.wheel_track = wheel_track   # 轮距 m (左右轮中心距)
        self.kp = 0.9                    # 几何补偿系数 (1.0 = 瞬时完全补偿)
        self.ki = 0.6                    # 积分 (m/(rad·s)): 消除横滚稳态误差
                                         # (扫描标定: 50mm 单边高台上横滚 7.2°→0.06°)
        self.kd = 0.02                   # 横滚角速度阻尼 (s)
        self.i_limit = 0.05              # 积分限幅 m
        self.delta_limit = 0.06          # 单侧差动限幅 m (防 IK 超行程/奇异)
        self.enabled = True

        self._integral = 0.0
        self.dbg_delta = 0.0             # 遥测: 当前差动量

    def compute(self, roll_rad: float, gyro_roll: float, dt: float,
                target_roll_rad: float = 0.0) -> float:
        """
        :param roll_rad:        实测横滚角 (rad), 负=右侧高
        :param gyro_roll:       横滚角速度 (rad/s)
        :param dt:              控制周期 (s)
        :param target_roll_rad: 目标横滚角 (rad), 默认 0 = 机身水平
        :return: Δh 单侧腿长差动量 (m), 左腿 +Δh / 右腿 −Δh
        """
        if not self.enabled:
            self._integral = 0.0
            self.dbg_delta = 0.0
            return 0.0

        e_r = target_roll_rad - roll_rad
        # 几何项: 使机身转回水平所需的单侧行程 (半轮距×tan)
        delta = self.kp * (self.wheel_track * 0.5) * math.tan(_clamp(e_r, -0.7, 0.7))
        # I 项: 单边地形是恒值扰动, 靠积分保持差动行程消除稳态误差
        self._integral = _clamp(self._integral + e_r * dt * self.ki,
                                -self.i_limit, self.i_limit)
        delta += self._integral
        # D 项: 横滚角速度阻尼 (与 e_r 同向 → gyro 取反)
        delta += self.kd * (-gyro_roll)

        delta = _clamp(delta, -self.delta_limit, self.delta_limit)
        self.dbg_delta = delta
        return delta

    def reset(self):
        self._integral = 0.0
        self.dbg_delta = 0.0


class JumpController:
    """
    跳跃状态机 (完全对标固件 RobotJumping, 6 状态)

    固件流程:
      0 IDLE      待机, set_h = DefaultHeight
      1 SQUAT     下蹲: 斜坡降到 crouch_h (固件 SquattingSpeed=0.3 m/s), 到位→LAUNCH
      2 LAUNCH    蹬伸: 斜坡升到 extend_h (固件 AscendingVelocity=25 m/s, 几乎瞬时),
                  到位或离地→RETRACT
      3 RETRACT   缩腿: set_h 直接置 crouch_h (空中收腿留落地行程),
                  到位或重新触地→LAND_WAIT
      4 LAND_WAIT 等待落地: 触地连续防抖计数 (固件 js>5) →RECOVER
      5 RECOVER   恢复: 斜坡回 DefaultHeight, 到位→IDLE

    配套控制 (固件 LeggedRobot.ino 行3616-3640):
      - 状态 2/3/4: 速度环冻结 (JumpingState=0, 积分停止, ik_x 保持)
      - 状态 1/4/5: 髋关节软增益 (固件 Motor_KP 50→25, 落地缓冲)
    """
    IDLE, SQUAT, LAUNCH, RETRACT, LAND_WAIT, RECOVER = range(6)

    def __init__(self, default_h: float = 0.25, crouch_h: float = 0.15,
                 extend_h: float = 0.36, squat_speed: float = 0.3,
                 ascend_speed: float = 25.0, land_debounce: int = 25):
        self.default_h = default_h
        self.crouch_h = crouch_h        # 固件 ParallelHigh
        self.extend_h = extend_h        # 固件 MaxHigh (留 0.01 远离 IK 奇异)
        self.squat_speed = squat_speed  # 固件 SquattingSpeed
        self.ascend_speed = ascend_speed  # 固件 AscendingVelocity
        self.land_debounce = land_debounce  # 落地防抖步数 (固件 js>5 @50Hz, 500Hz下等效加宽)

        self.step = self.IDLE           # 固件 body.JumpingStep
        self._set_h = default_h
        self._land_count = 0            # 固件 js

    def trigger(self, on_ground: bool) -> bool:
        """请求起跳 (固件: 仅双脚在地且空闲时响应)"""
        if self.step == self.IDLE and on_ground:
            self.step = self.SQUAT
            self._land_count = 0
            return True
        return False

    def update(self, h_meas: float, on_ground: bool, dt: float) -> float:
        """
        状态机单步 (固件 RobotJumping)

        :param h_meas:    实测腿高 m (FK 双腿 y 均值, 固件 (Left+Right)*0.5)
        :param on_ground: 触地标志 (固件 LegOffGround[2]==1 = 腿部受载)
        :param dt:        控制周期 s
        :return:          腿高设定值 set_h (m)
        """
        if self.step == self.IDLE:
            self._set_h = self.default_h
            self._land_count = 0

        elif self.step == self.SQUAT:
            max_step = abs(dt * self.squat_speed)
            self._set_h += _clamp(self.crouch_h - self._set_h, -max_step, max_step)
            if abs(h_meas - self.crouch_h) < 0.005:
                self.step = self.LAUNCH

        elif self.step == self.LAUNCH:
            max_step = abs(dt * self.ascend_speed)
            self._set_h += _clamp(self.extend_h - self._set_h, -max_step, max_step)
            if abs(h_meas - self.extend_h) < 0.005 or not on_ground:
                self.step = self.RETRACT

        elif self.step == self.RETRACT:
            self._set_h = self.crouch_h   # 固件: 直接置位 (斜坡版被固件注释掉)
            if abs(h_meas - self.crouch_h) < 0.005 or on_ground:
                self.step = self.LAND_WAIT

        elif self.step == self.LAND_WAIT:
            if on_ground:
                self._land_count += 1
                if self._land_count > self.land_debounce:
                    self.step = self.RECOVER
            else:
                self._land_count = 0

        elif self.step == self.RECOVER:
            max_step = abs(dt * self.squat_speed)
            self._set_h += _clamp(self.default_h - self._set_h, -max_step, max_step)
            if abs(h_meas - self.default_h) < 0.01:
                self.step = self.IDLE

        self._set_h = _clamp(self._set_h, MIN_LOW, MAX_HIGH)
        return self._set_h

    @property
    def active(self) -> bool:
        """跳跃进行中 (非待机)"""
        return self.step != self.IDLE

    @property
    def freeze_speed(self) -> bool:
        """速度环冻结 (固件 JumpingState=0: 蹬伸/缩腿/等待落地)"""
        return self.step in (self.LAUNCH, self.RETRACT, self.LAND_WAIT)

    @property
    def soft_legs(self) -> bool:
        """髋关节软增益 (固件 Motor_KP=25: 下蹲/等待落地/恢复)"""
        return self.step in (self.SQUAT, self.LAND_WAIT, self.RECOVER)

    @property
    def state_name(self) -> str:
        return ('待机', '下蹲', '蹬伸', '缩腿', '落地', '恢复')[self.step]

    def reset(self):
        self.step = self.IDLE
        self._set_h = self.default_h
        self._land_count = 0
