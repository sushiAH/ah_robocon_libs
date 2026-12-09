from dataclasses import dataclass, field

from identify import ProcessModel, scale_model

DJI_GEAR_RATIO = {"m3508": 3591.0 / 187.0, "m2006": 36.0}
ZN_PI_KP = 0.9
ZN_PI_TI = 3.33
SIMC_TI_FACTOR = 4.0


@dataclass
class LoopGain:
    kc: float
    ti: float
    td: float
    closed_tau: float


@dataclass
class Feedforward:
    vel_gain: float
    acc_gain: float


@dataclass
class FirmwareGains:
    vel_kp: float
    vel_ki: float
    vel_kd: float
    pos_kp: float
    pos_ki: float
    pos_kd: float
    vel_loop: LoopGain
    pos_loop: LoopGain
    ff: Feedforward = None
    notes: list = field(default_factory=list)
    vel_valid: bool = True


def tune_vel_zn(model: ProcessModel, min_delay: float):
    """Ziegler-Nicholsのステップ応答法(反応曲線法)でPIゲインを決める"""
    delay = max(model.delay, min_delay)
    kc = ZN_PI_KP / (model.slope * delay)
    return LoopGain(kc, ZN_PI_TI * delay, 0.0, delay)


def tune_vel_simc(model: ProcessModel, min_delay: float, lam_target: float):
    """SIMC(内部モデル制御を基にした調整則)で、閉ループ時定数λのPIゲインを決める"""
    delay = max(model.delay, min_delay)
    lam = max(delay, lam_target)
    if model.kind == "integrating":
        kc = 1.0 / (model.slope * (lam + delay))
        return LoopGain(kc, SIMC_TI_FACTOR * (lam + delay), 0.0, lam)
    kc = model.time_constant / (model.gain * (lam + delay))
    ti = min(model.time_constant, SIMC_TI_FACTOR * (lam + delay))
    return LoopGain(kc, ti, 0.0, lam)


def tune_vel_loop(model: ProcessModel, rule: str, min_delay: float, lam_target: float):
    """指定した調整則で速度ループのPIゲインを決める"""
    if rule == "zn":
        return tune_vel_zn(model, min_delay)
    if rule == "simc":
        return tune_vel_simc(model, min_delay, lam_target)
    raise ValueError("TUNING_RULE は 'simc' か 'zn' にしてください: " + rule)


def series_to_parallel(kc: float, ti: float, td: float):
    """直列形PID Kc(1+1/(Ti s))(1+Td s) を並列形の Kp, Ki, Kd に直す"""
    kp = kc * (1.0 + td / ti)
    ki = kc / ti
    kd = kc * td
    return kp, ki, kd


def tune_dc_pos(model: ProcessModel, min_delay: float, lam_target: float, use_integral: bool):
    """PWM→角度を 360K/(s(Ts+1)) e^{-Ls} とみて、SIMCで位置PIDを決める"""
    delay = max(model.delay, min_delay)
    lam = max(delay, lam_target)
    k_int = 360.0 * model.gain
    kc = 1.0 / (k_int * (lam + delay))
    ti = SIMC_TI_FACTOR * (lam + delay)
    td = model.time_constant
    if not use_integral:
        return LoopGain(kc, 0.0, td, lam), (kc, 0.0, kc * td)
    return LoopGain(kc, ti, td, lam), series_to_parallel(kc, ti, td)


def tune_dji_pos(vel_loop: LoopGain, model: ProcessModel, min_delay: float, lam_target: float):
    """速度ループを e^{-Ls}/(λs+1) とみなし、角度へは積分なので P 制御のゲインをSIMCで決める"""
    theta = max(model.delay, min_delay) + vel_loop.closed_tau
    lam = max(theta, lam_target)
    kc = 1.0 / (lam + theta)
    return LoopGain(kc, 0.0, 0.0, lam), (kc, 0.0, 0.0)


def make_feedforward(model: ProcessModel):
    """モデル K/(Ts+1) の逆から、速度・加速度の前送り係数を決める"""
    return Feedforward(1.0 / model.gain, model.time_constant / model.gain)


def make_dc_gains(model: ProcessModel, cfg, vel_lam: float, pos_lam: float, pot_ratio: float):
    """DCモーター版(偏差rps→PWM、位置は偏差deg→PWM)のゲインと前送りを決める"""
    vel = tune_vel_loop(model, cfg.tuning_rule, cfg.sample_period, vel_lam)
    vel_ki = vel.kc / vel.ti
    if model.kind == "integrating":
        notes = ["応答が整定しなかったので、位置ゲインと前送りは計算していません(STEP_SECONDSを延ばしてください)"]
        return FirmwareGains(vel.kc, vel_ki, 0.0, 0.0, 0.0, 0.0, vel, LoopGain(0.0, 0.0, 0.0, 0.0), None, notes)
    pos_model = scale_model(model, pot_ratio)
    pos, pid = tune_dc_pos(pos_model, cfg.sample_period, pos_lam, cfg.pos_use_integral)
    gains = FirmwareGains(vel.kc, vel_ki, 0.0, pid[0], pid[1], pid[2], vel, pos)
    if cfg.use_feedforward:
        gains.ff = make_feedforward(pos_model)
    return gains


def make_dji_gains(model: ProcessModel, cfg, vel_lam: float, pos_lam: float):
    """DJI版(偏差ローターrpm→電流、位置は偏差deg→速度deg/s)のゲインに換算する"""
    vel = tune_vel_loop(model, cfg.tuning_rule, cfg.sample_period, vel_lam)
    scale = 1.0 / (60.0 * DJI_GEAR_RATIO[cfg.motor_type])
    vel_kp = vel.kc * scale
    vel_ki = vel_kp / vel.ti
    pos, pid = tune_dji_pos(vel, model, cfg.sample_period, pos_lam)
    return FirmwareGains(vel_kp, vel_ki, 0.0, pid[0], pid[1], pid[2], vel, pos)


def make_firmware_gains(model: ProcessModel, cfg, vel_lam: float, pos_lam: float, pot_ratio: float):
    """モーターの種類に応じて、ファームウェアにそのまま送れるゲインを作る(pot_ratio はポテンショ角度/エンコーダー角度)"""
    if model.gain <= 0.0:
        raise ValueError("正のPWMで速度が負になりました。回転方向(set_motor_rot_dir)かエンコーダーの向きを合わせてください")
    if cfg.motor_type == "dc":
        return make_dc_gains(model, cfg, vel_lam, pos_lam, pot_ratio)
    if cfg.motor_type in DJI_GEAR_RATIO:
        return make_dji_gains(model, cfg, vel_lam, pos_lam)
    raise ValueError("MOTOR_TYPE は 'dc'、'm3508'、'm2006' のどれかにしてください: " + cfg.motor_type)
