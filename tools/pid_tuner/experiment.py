import time
from dataclasses import dataclass, field

import numpy as np

from ah_python_lib import ah_python_can as ahcan
from can_io import CURRENT_POS_ADDR, CURRENT_VEL_ADDR, read_value, send_gains, stop_motor
from progress import PROGRESS, check_cancel

SETTLE_BEFORE_TEST = 0.3
MODE_SWITCH_WAIT = 0.05
STILL_VEL = 0.02
STILL_COUNT = 20
BRAKE_TIMEOUT = 5.0
POS_SAFE_RATIO = 2.0
WATCH_CHECK_EVERY = 3
WATCH_MAX_MISSES = 5


@dataclass
class RangeWatch:
    addr: int
    low: float
    high: float
    start: float
    max_travel: float


@dataclass
class Record:
    name: str
    t: list = field(default_factory=list)
    value: list = field(default_factory=list)
    command: list = field(default_factory=list)
    step_time: float = 0.0
    aborted: bool = False
    offset: float = 0.0
    scale: float = 1.0
    watch: RangeWatch = None
    samples: int = 0
    misses: int = 0

    def arrays(self):
        """時刻・測定値・指令値をnumpy配列で返す"""
        return np.array(self.t), np.array(self.value), np.array(self.command)


def is_unsafe(value: float, addr: int, cfg, rec: Record):
    """速度の上限か、(範囲を見張っていないときの)位置の上限を超えたか調べる"""
    if addr == CURRENT_VEL_ADDR:
        return abs(value) > cfg.max_safe_vel
    if rec.watch is not None:
        return False
    return abs(value) > POS_SAFE_RATIO * abs(cfg.verify_pos)


def out_of_bounds(rec: Record, angle):
    """センサーの位置が見張りの範囲を出たか、max_travel より多く動いたか、読めない状態が続いたかを調べる"""
    if angle is None:
        rec.misses += 1
        return rec.misses >= WATCH_MAX_MISSES
    rec.misses = 0
    if angle < rec.watch.low or angle > rec.watch.high:
        return True
    return abs(angle - rec.watch.start) > rec.watch.max_travel


def check_watch(bus, cfg, rec: Record, value: float, addr: int):
    """範囲を見張っているとき、出そうならTrueを返す(位置を記録しているときはその値、ほかは数回に1回センサーを読む)"""
    if rec.watch is None:
        return False
    if addr == CURRENT_POS_ADDR:
        return out_of_bounds(rec, value)
    rec.samples += 1
    if rec.samples % WATCH_CHECK_EVERY != 0:
        return False
    return out_of_bounds(rec, read_value(bus, cfg.can_id, rec.watch.addr, cfg.read_timeout))


def store_sample(rec: Record, cfg, now: float, value: float, command: float, addr: int):
    """1サンプルを記録し、速度や位置が上限を超えたらFalseを返す(速度は scale 倍して記録する)"""
    if addr == CURRENT_VEL_ADDR:
        value = value * rec.scale
    value_out = value
    command_out = command
    if addr == CURRENT_POS_ADDR:
        value_out = value - rec.offset
        command_out = command - rec.offset
    rec.t.append(now)
    rec.value.append(value_out)
    rec.command.append(command_out)
    if is_unsafe(value, addr, cfg, rec):
        rec.aborted = True
        return False
    return True


def record_segment(bus, cfg, rec: Record, send_func, command: float, addr: int, t0: float, duration: float):
    """指令を定期的に送り直しながら一定時間だけ現在値を記録し、危なければすぐ打ち切ってFalseを返す(止め方は呼び出し側で決める)"""
    start = time.monotonic()
    next_resend = start
    next_sample = start
    PROGRESS.set_record(rec, addr)
    while time.monotonic() - start < duration:
        check_cancel()
        if time.monotonic() >= next_resend:
            send_func(cfg.can_id, command, bus)
            next_resend += cfg.resend_period
        value = read_value(bus, cfg.can_id, addr, cfg.read_timeout)
        if value is not None and not store_sample(rec, cfg, time.monotonic() - t0, value, command, addr):
            return False
        if check_watch(bus, cfg, rec, value, addr):
            rec.aborted = True
            return False
        next_sample += cfg.sample_period
        time.sleep(max(0.0, next_sample - time.monotonic()))
    return True


def wait_until_still(bus, cfg, send_func, command: float):
    """指令を送り続けながら速度を読み、止まるまで(最大BRAKE_TIMEOUT)待つ"""
    start = time.monotonic()
    still = 0
    while still < STILL_COUNT and time.monotonic() - start < BRAKE_TIMEOUT:
        check_cancel()
        send_func(cfg.can_id, command, bus)
        value = read_value(bus, cfg.can_id, CURRENT_VEL_ADDR, cfg.read_timeout)
        still += 1
        if value is None or abs(value) > STILL_VEL:
            still = 0
        time.sleep(cfg.sample_period)
    return still >= STILL_COUNT


def brake_to_still(bus, cfg):
    """速度制御で止まるまで待ってから停止モードにする(範囲を決めないエンコーダーの機構用)"""
    ahcan.set_enc_vel_mode(cfg.can_id, bus)
    ok = wait_until_still(bus, cfg, ahcan.set_goal_vel, 0.0)
    stop_motor(bus, cfg.can_id)
    time.sleep(SETTLE_BEFORE_TEST)
    return ok


def record_open_loop(bus, cfg, rec: Record):
    """PWMモードで、PWM(DJIは電流)を基準値から一段上げて速度の応答を記録する(打ち切ったらFalse)"""
    ahcan.set_goal_pwm(cfg.can_id, cfg.step_base, bus)
    ahcan.set_pwm_mode(cfg.can_id, bus)
    time.sleep(MODE_SWITCH_WAIT)
    t0 = time.monotonic()
    ok = record_segment(bus, cfg, rec, ahcan.set_goal_pwm, cfg.step_base, CURRENT_VEL_ADDR, t0, cfg.base_seconds)
    rec.step_time = time.monotonic() - t0
    if not ok:
        return False
    top = cfg.step_base + cfg.step_amplitude
    return record_segment(bus, cfg, rec, ahcan.set_goal_pwm, top, CURRENT_VEL_ADDR, t0, cfg.step_seconds)


def run_open_loop_step(bus, cfg):
    """止まってから開ループのステップ応答を記録し、PWM 0で止まるのを待って停止する(範囲を決めない機構用)"""
    rec = Record("open_loop")
    brake_to_still(bus, cfg)
    try:
        record_open_loop(bus, cfg, rec)
        ahcan.set_goal_pwm(cfg.can_id, 0.0, bus)
        wait_until_still(bus, cfg, ahcan.set_goal_pwm, 0.0)
    finally:
        stop_motor(bus, cfg.can_id)
    return rec


def run_closed_loop_step(bus, cfg, rec: Record, set_mode, send_func, goal: float, addr: int):
    """閉ループのモードで目標を0から一段変え、応答を記録する(エンコーダーの機構用)"""
    brake_to_still(bus, cfg)
    try:
        set_mode(cfg.can_id, bus)
        time.sleep(MODE_SWITCH_WAIT)
        t0 = time.monotonic()
        ok = record_segment(bus, cfg, rec, send_func, 0.0, addr, t0, cfg.verify_wait)
        rec.step_time = time.monotonic() - t0
        if ok:
            record_segment(bus, cfg, rec, send_func, goal, addr, t0, cfg.verify_seconds)
    finally:
        stop_motor(bus, cfg.can_id)
    return rec


def run_velocity_verify(bus, cfg, gains):
    """求めたゲインを送り、速度ステップ応答を記録する"""
    send_gains(bus, cfg.can_id, gains)
    rec = Record("verify_velocity")
    return run_closed_loop_step(bus, cfg, rec, ahcan.set_enc_vel_mode, ahcan.set_goal_vel, cfg.verify_vel,
                                CURRENT_VEL_ADDR)


def run_position_verify(bus, cfg, gains):
    """求めたゲインとプロファイルを送り、位置ステップ応答を記録する(エンコーダーの機構用)"""
    send_gains(bus, cfg.can_id, gains)
    ahcan.set_profile_vel(cfg.can_id, cfg.verify_profile_vel, bus)
    ahcan.set_profile_accel(cfg.can_id, cfg.verify_profile_accel, bus)
    rec = Record("verify_position")
    return run_closed_loop_step(bus, cfg, rec, ahcan.set_enc_pos_mode, ahcan.set_goal_pos, cfg.verify_pos,
                                CURRENT_POS_ADDR)
