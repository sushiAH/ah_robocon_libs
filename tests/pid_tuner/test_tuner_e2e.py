import dataclasses
import math
import os
import sys
import time

import can

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../../ros2/ah_python_lib_ros_pkg"))
sys.path.insert(0, os.path.join(HERE, "../../tools/pid_tuner"))
from ah_python_lib import ah_python_can as ahcan
from can_io import read_value
from fake_board import FakeBoard
from pid_tuner import make_config, run_tuning

OUTPUT_ROOT = os.path.join(HERE, "result")
MAX_OVERSHOOT_VEL = 25.0
MAX_STEADY_RATIO = 0.05
MAX_POS_ERROR = 2.0

CASES = {
    "dc": {"step_base": 150.0, "step_amplitude": 250.0, "base_seconds": 0.6, "step_seconds": 0.8,
           "max_safe_vel": 8.0, "verify_vel": 1.5},
    "m3508": {"step_base": 0.0, "step_amplitude": 1000.0, "base_seconds": 0.3, "step_seconds": 1.0,
              "max_safe_vel": 3.0, "verify_vel": 1.0},
    "m2006": {"step_base": 0.0, "step_amplitude": 600.0, "base_seconds": 0.3, "step_seconds": 1.0,
              "max_safe_vel": 3.0, "verify_vel": 1.0},
}

FW_LIMIT_LOW = 1000.0
FW_LIMIT_HIGH = 1600.0
FW_LIMIT_OVERRUN = 15.0
ENC_LIMIT_LOW = -100.0
ENC_LIMIT_HIGH = 200.0
ENC_LIMIT_OVERRUN = 20.0


def make_case_config(name: str, values: dict):
    """テスト用に、仮想CANとケースごとの値で設定を作る"""
    cfg = make_config()
    cfg = dataclasses.replace(cfg, can_interface="virtual", can_channel="pid_tuner_" + name,
                              output_dir=os.path.join(OUTPUT_ROOT, name))
    return dataclasses.replace(cfg, **values)


def judge(cfg, metrics):
    """確認の結果が、オーバーシュート・定常偏差・位置誤差の基準に入っているか調べる"""
    vel, pos = metrics
    if vel is None or math.isnan(vel.overshoot):
        return False
    if vel.overshoot > MAX_OVERSHOOT_VEL:
        return False
    if abs(vel.steady_error) > MAX_STEADY_RATIO * cfg.verify_vel:
        return False
    if pos is None:
        return False
    return abs(pos.steady_error) < MAX_POS_ERROR


def run_case(motor_type: str):
    """エンコーダーの機構で、同定からゲインの設定までを通しで実行する"""
    cfg = make_case_config(motor_type, CASES[motor_type])
    cfg = dataclasses.replace(cfg, motor_type=motor_type)
    board = FakeBoard(cfg.can_channel, motor_type)
    board.start()
    try:
        _, _, metrics = run_tuning(cfg)
    finally:
        board.stop()
    return judge(cfg, metrics)


def drive_pwm(bus, pwm: float, seconds: float):
    """PWMモードで一定時間PWMを送り続ける"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ahcan.set_goal_pwm(0x010, pwm, bus)
        time.sleep(0.02)


def drive_pot_goal(bus, goal: float, seconds: float):
    """ポテンショ位置制御で、一定時間目標角度を送り続ける"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ahcan.set_goal_pos(0x010, goal, bus)
        time.sleep(0.02)


def exercise_fw_limit(bus):
    """範囲制限を設定し、PWMモードで上限へ押し付け、戻し、位置制御で範囲外を目標にする"""
    ahcan.set_pot_limit(0x010, FW_LIMIT_LOW, FW_LIMIT_HIGH, bus)
    ahcan.set_pwm_mode(0x010, bus)
    drive_pwm(bus, 400.0, 4.0)
    _, at_high = ahcan.read_pot(0x010, bus)
    drive_pwm(bus, -300.0, 0.5)
    _, after_back = ahcan.read_pot(0x010, bus)
    ahcan.set_stop_mode(0x010, bus)
    ahcan.set_pos_pid_gain(0x010, 15.0, 0.0, 0.3, bus)
    ahcan.set_profile_vel(0x010, 360.0, bus)
    ahcan.set_profile_accel(0x010, 1440.0, bus)
    ahcan.set_potentio_pos_mode(0x010, bus)
    drive_pot_goal(bus, 300.0, 5.0)
    _, at_low = ahcan.read_pot(0x010, bus)
    ahcan.set_stop_mode(0x010, bus)
    return at_high, after_back, at_low


def run_fw_limit_case():
    """ファームウェアの範囲制限だけで、PWMでも位置制御でも範囲の手前で止まるかを確かめる"""
    board = FakeBoard("pid_tuner_fw_limit", "dc_pot")
    board.set_pot(1500.0, 1.0)
    board.start()
    bus = can.Bus(interface="virtual", channel="pid_tuner_fw_limit")
    try:
        at_high, after_back, at_low = exercise_fw_limit(bus)
        broken, low, high = board.pot_report()
    finally:
        bus.shutdown()
        board.stop()
    print(f"  上限側 {at_high}°、戻した後 {after_back}°、下限側 {at_low}°、動いた範囲 {low:.1f}〜{high:.1f}°")
    if broken or at_high is None or after_back is None or at_low is None:
        return False
    if high > FW_LIMIT_HIGH + FW_LIMIT_OVERRUN or low < FW_LIMIT_LOW - FW_LIMIT_OVERRUN:
        return False
    return after_back < at_high and at_low < FW_LIMIT_LOW + 20.0


def read_pos(bus):
    """モーター0の角度を読む(読めなければNone)"""
    return read_value(bus, 0x010, 4, 0.02)


def exercise_enc_limit(bus):
    """エンコーダーの範囲制限で、PWMを上限で止める・戻す・位置制御の目標を収める・停止で解除される、を順に試す"""
    ahcan.set_stop_mode(0x010, bus)
    time.sleep(0.05)
    ahcan.set_goal_pwm(0x010, 0.0, bus)
    ahcan.set_pwm_mode(0x010, bus)
    ahcan.set_enc_limit(0x010, ENC_LIMIT_LOW, ENC_LIMIT_HIGH, bus)
    drive_pwm(bus, 300.0, 2.0)
    at_high = read_pos(bus)
    drive_pwm(bus, -200.0, 0.3)
    after_back = read_pos(bus)
    ahcan.set_pos_pid_gain(0x010, 3.0, 0.0, 0.05, bus)
    ahcan.set_goal_pos(0x010, after_back, bus)
    ahcan.set_enc_pos_mode(0x010, bus)
    drive_goal(bus, -1000.0, 3.0)
    at_low = read_pos(bus)
    ahcan.set_stop_mode(0x010, bus)
    time.sleep(0.05)
    ahcan.set_goal_pwm(0x010, 0.0, bus)
    ahcan.set_pwm_mode(0x010, bus)
    drive_pwm(bus, 300.0, 2.0)
    free_run = read_pos(bus)
    ahcan.set_stop_mode(0x010, bus)
    return at_high, after_back, at_low, free_run


def drive_goal(bus, goal: float, seconds: float):
    """位置制御で、一定時間目標角度を送り続ける"""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ahcan.set_goal_pos(0x010, goal, bus)
        time.sleep(0.02)


def run_enc_limit_case():
    """エンコーダーの範囲制限(アドレス21・22)が、PWMでも位置制御でも効き、停止で解除されるかを確かめる"""
    board = FakeBoard("pid_tuner_enc_limit", "dc")
    board.start()
    bus = can.Bus(interface="virtual", channel="pid_tuner_enc_limit")
    try:
        at_high, after_back, at_low, free_run = exercise_enc_limit(bus)
    finally:
        bus.shutdown()
        board.stop()
    print(f"  上限側 {at_high}°、戻した後 {after_back}°、下限側 {at_low}°、停止のあと制限なしで {free_run}°")
    if at_high is None or after_back is None or at_low is None or free_run is None:
        return False
    if at_high > ENC_LIMIT_HIGH + ENC_LIMIT_OVERRUN or at_high < ENC_LIMIT_HIGH - ENC_LIMIT_OVERRUN:
        return False
    if at_low < ENC_LIMIT_LOW - ENC_LIMIT_OVERRUN or at_low > ENC_LIMIT_LOW + ENC_LIMIT_OVERRUN:
        return False
    return after_back < at_high and free_run > ENC_LIMIT_HIGH + 100.0


def count_failure(name: str, ok: bool):
    """合否を表示し、不合格なら1を返す"""
    if ok:
        print("PASS", name)
        return 0
    print("FAIL", name)
    return 1


def main():
    """範囲を決めないエンコーダーの3種類と、ファームウェアの範囲制限(ポテンショ・エンコーダー)のテストを実行する"""
    failures = 0
    for motor_type in CASES:
        print("=====", motor_type, "=====")
        failures += count_failure(motor_type, run_case(motor_type))
    print("===== fw_limit =====")
    failures += count_failure("fw_limit", run_fw_limit_case())
    print("===== fw_enc_limit =====")
    failures += count_failure("fw_enc_limit", run_enc_limit_case())
    print("failures:", failures)
    sys.exit(failures)


if __name__ == "__main__":
    main()
