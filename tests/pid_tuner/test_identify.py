import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../tools/pid_tuner"))
from identify import identify_step

SAMPLE_PERIOD = 0.003
NOISE = 0.02
SEED = 1
TOLERANCE = 0.15


def make_fopdt_data(gain: float, tau: float, delay: float, du: float, duration: float):
    """むだ時間+一次遅れの応答に雑音を加えた、試験用のステップ応答を作る"""
    rng = np.random.default_rng(SEED)
    t = np.arange(0.0, duration, SAMPLE_PERIOD)
    step_time = 0.3
    shifted = np.clip(t - step_time - delay, 0.0, None)
    y = gain * du * (1.0 - np.exp(-shifted / tau)) + rng.normal(0.0, NOISE, len(t))
    u = np.where(t >= step_time, du, 0.0)
    return t, y, u, step_time


def close_enough(value: float, expected: float):
    """相対誤差が許容範囲に入っているか調べる"""
    return abs(value - expected) <= TOLERANCE * abs(expected)


def test_fopdt():
    """整定する応答から K、T、L を取り出せるか"""
    t, y, u, step_time = make_fopdt_data(0.005, 0.08, 0.012, 400.0, 1.3)
    model = identify_step(t, y, u, step_time)
    print(f"fopdt: kind={model.kind} K={model.gain:.5f} T={model.time_constant:.4f} L={model.delay:.4f}")
    ok = model.kind == "fopdt" and close_enough(model.gain, 0.005) and close_enough(model.time_constant, 0.08)
    return ok and abs(model.delay - 0.012) < 0.004


def test_integrating():
    """整定しない(ほぼ積分の)応答から、傾き R と L を取り出せるか"""
    t, y, u, step_time = make_fopdt_data(0.5, 10.0, 0.004, 1000.0, 1.0)
    model = identify_step(t, y, u, step_time)
    print(f"integrating: kind={model.kind} R={model.slope:.5f} L={model.delay:.4f}")
    ok = model.kind == "integrating" and close_enough(model.slope, 0.05)
    return ok and abs(model.delay - 0.004) < 0.004


def main():
    """同定のテストをまとめて実行する"""
    failures = 0
    for test in [test_fopdt, test_integrating]:
        if test():
            print("PASS", test.__name__)
            continue
        print("FAIL", test.__name__)
        failures += 1
    print("failures:", failures)
    sys.exit(failures)


if __name__ == "__main__":
    main()
