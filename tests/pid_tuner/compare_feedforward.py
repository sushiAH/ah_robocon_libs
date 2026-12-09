import dataclasses
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../../ros2/ah_python_lib_ros_pkg"))
sys.path.insert(0, os.path.join(HERE, "../../tools/pid_tuner"))
import can
from ah_python_lib import ah_python_can as ahcan
from experiment import run_position_verify, run_velocity_verify
from fake_board import FakeBoard
from pid_tuner import make_config, run_tuning
from refine import without_feedforward
from report import calc_metrics

OUTPUT_ROOT = os.path.join(HERE, "result", "compare_ff")
BATTERIES = [12.0, 10.8, 13.2]
DC_VALUES = {"motor_type": "dc", "step_base": 150.0, "step_amplitude": 250.0, "base_seconds": 0.6,
             "step_seconds": 0.8, "max_safe_vel": 8.0, "verify_vel": 1.5}


def make_cfg(name: str, use_ff: bool):
    """DCモーター(範囲を決めない調整)の設定を、前送りの有無ごとに作る"""
    cfg = make_config()
    cfg = dataclasses.replace(cfg, can_interface="virtual", can_channel="cmp_ff_" + name,
                              output_dir=os.path.join(OUTPUT_ROOT, name), **DC_VALUES)
    return dataclasses.replace(cfg, use_feedforward=use_ff)


def tune(name: str, use_ff: bool):
    """電源12 Vで調整して、選ばれたゲインを返す"""
    cfg = make_cfg(name, use_ff)
    board = FakeBoard(cfg.can_channel, "dc")
    board.start()
    try:
        _, gains, _ = run_tuning(cfg)
    finally:
        board.stop()
    return cfg, gains


def profile_reference(t: float, distance: float, vmax: float, amax: float):
    """台形プロファイルで動いたときの、時刻 t の理想の位置を返す"""
    t_acc = vmax / amax
    d_acc = 0.5 * amax * t_acc * t_acc
    if 2.0 * d_acc > distance:
        t_acc = (distance / amax) ** 0.5
        vmax = amax * t_acc
        d_acc = distance / 2.0
    t_flat = (distance - 2.0 * d_acc) / vmax
    if t < 0.0:
        return 0.0
    if t < t_acc:
        return 0.5 * amax * t * t
    if t < t_acc + t_flat:
        return d_acc + vmax * (t - t_acc)
    if t < 2.0 * t_acc + t_flat:
        rest = 2.0 * t_acc + t_flat - t
        return distance - 0.5 * amax * rest * rest
    return distance


def max_lag(rec, cfg):
    """位置の試験で、理想のプロファイルからの遅れの最大[deg]を返す"""
    t, y, _ = rec.arrays()
    worst = 0.0
    for i in range(len(t)):
        ref = profile_reference(t[i] - rec.step_time, cfg.verify_pos, cfg.verify_profile_vel,
                                cfg.verify_profile_accel)
        worst = max(worst, abs(ref - y[i]))
    return worst


def evaluate(cfg, board, bus, gains, volt: float):
    """電源電圧を変えて、速度と位置のステップ応答を測る"""
    board.set_battery(volt)
    vel_rec = run_velocity_verify(bus, cfg, gains)
    pos_rec = run_position_verify(bus, cfg, gains)
    vel = calc_metrics(vel_rec, cfg.verify_vel)
    pos = calc_metrics(pos_rec, cfg.verify_pos)
    return vel, pos, max_lag(pos_rec, cfg)


def send_without_ff(gains):
    """前送りを0にして送るゲインを作る(ESP32に残った前送りも消す)"""
    return without_feedforward(gains)


def print_row(label: str, volt: float, result: tuple):
    """1行分の結果を表示する"""
    vel, pos, lag = result
    print(f"| {label} | {volt:.1f} V | {vel.overshoot:.1f} % | {vel.settling_time * 1000:.0f} ms | "
          f"{pos.overshoot:.1f} % | {pos.settling_time * 1000:.0f} ms | {pos.steady_error:.2f}° | {lag:.1f}° |")


def compare(sets: list):
    """調整済みのゲインの組を、電源電圧ごとに同じボードで比べる"""
    cfg = make_cfg("eval", True)
    board = FakeBoard(cfg.can_channel, "dc")
    board.start()
    bus = can.Bus(interface="virtual", channel=cfg.can_channel)
    print("| 組み合わせ | 電源 | 速度の行き過ぎ | 速度の整定 | 位置の行き過ぎ | 位置の整定 | 位置の定常偏差 | 移動中の最大の遅れ |")
    print("|---|---|---|---|---|---|---|---|")
    try:
        for label, gains in sets:
            for volt in BATTERIES:
                print_row(label, volt, evaluate(cfg, board, bus, gains, volt))
    finally:
        ahcan.set_stop_mode(cfg.can_id, bus)
        bus.shutdown()
        board.stop()


def main():
    """前送りあり・なしで調整し、ゲインの違いと、電源電圧を変えたときの応答を比べる"""
    _, ff_gains = tune("with_ff", True)
    _, plain_gains = tune("without_ff", False)
    print("前送りありで調整:", ff_gains)
    print("前送りなしで調整:", plain_gains)
    sets = [("前送りありで調整・前送りを使う", ff_gains),
            ("前送りありで調整・前送りを送らない", send_without_ff(ff_gains)),
            ("前送りなしで調整", send_without_ff(plain_gains))]
    compare(sets)


if __name__ == "__main__":
    main()
