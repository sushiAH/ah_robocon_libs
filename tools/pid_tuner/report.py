import csv
import math
import os
from dataclasses import dataclass

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from identify import model_response, split_step

SETTLING_BAND = 0.05
STEADY_RATIO = 0.2


@dataclass
class StepMetrics:
    rise_time: float
    overshoot: float
    settling_time: float
    steady_error: float


def save_csv(rec, out_dir: str):
    """記録した時刻・指令・測定値をCSVに保存する"""
    path = os.path.join(out_dir, rec.name + ".csv")
    with open(path, "w", newline="", encoding="utf-8") as f:
        writer = csv.writer(f)
        writer.writerow(["t", "command", "value", "step_time"])
        for i in range(len(rec.t)):
            writer.writerow([f"{rec.t[i]:.5f}", rec.command[i], rec.value[i], f"{rec.step_time:.5f}"])
    return path


def first_time_reaching(t, y, level: float):
    """出力が初めて指定の値以上になった時刻を返す(届かなければNaN)"""
    idx = np.nonzero(y >= level)[0]
    if len(idx) == 0:
        return float("nan")
    return float(t[idx[0]])


def calc_settling_time(t, y):
    """正規化した出力が1±5%の帯から最後に出た直後の時刻を、整定時間として返す"""
    outside = np.nonzero(np.abs(y - 1.0) > SETTLING_BAND)[0]
    if len(outside) == 0:
        return 0.0
    if outside[-1] == len(t) - 1:
        return float("nan")
    return float(t[outside[-1] + 1])


def calc_metrics(rec, goal: float):
    """閉ループのステップ応答から立ち上がり時間・オーバーシュート・整定時間・定常偏差を求める"""
    t, y, _ = rec.arrays()
    after = t >= rec.step_time
    ts = t[after] - rec.step_time
    ys = y[after] / goal
    rise = first_time_reaching(ts, ys, 0.9) - first_time_reaching(ts, ys, 0.1)
    overshoot = max(0.0, float(np.max(ys)) - 1.0) * 100.0
    settling = calc_settling_time(ts, ys)
    tail = ys[int(len(ys) * (1.0 - STEADY_RATIO)):]
    steady = (1.0 - float(np.mean(tail))) * goal
    return StepMetrics(rise, overshoot, settling, steady)


def plot_open_loop(rec, model, out_dir: str):
    """開ループのステップ応答と、同定したモデルの応答を重ねて保存する"""
    t, y, u = rec.arrays()
    ts, dy, du = split_step(t, y, u, rec.step_time)
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(8, 6))
    axes[0].plot(ts, dy, ".", markersize=3, label="measured")
    axes[0].plot(ts, model_response(model, ts, du), "-", label="model (" + model.kind + ")")
    axes[0].set_ylabel("velocity change [rps]")
    axes[0].legend()
    axes[0].grid(True)
    axes[1].plot(t - rec.step_time, u, "-")
    axes[1].set_ylabel("input (PWM / current)")
    axes[1].set_xlabel("time from step [s]")
    axes[1].grid(True)
    path = os.path.join(out_dir, "open_loop.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_closed_loop(rec, unit: str, out_dir: str):
    """閉ループのステップ応答(目標と測定値)を保存する"""
    t, y, goal = rec.arrays()
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.plot(t - rec.step_time, goal, "-", label="goal")
    ax.plot(t - rec.step_time, y, ".-", markersize=3, label="measured")
    ax.set_xlabel("time from step [s]")
    ax.set_ylabel(unit)
    ax.legend()
    ax.grid(True)
    path = os.path.join(out_dir, rec.name + ".png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def format_value(value: float):
    """NaNを「-」にして、数値を見やすい桁で文字列にする"""
    if math.isnan(value):
        return "-"
    return f"{value:.4g}"


def model_lines(model):
    """同定結果の説明行を作る"""
    lines = ["[同定結果] モデル: " + model.kind]
    lines.append(f"  むだ時間 L = {model.delay * 1000:.1f} ms")
    if model.kind == "fopdt":
        lines.append(f"  ゲイン K = {model.gain:.5g} rps/入力, 時定数 T = {model.time_constant * 1000:.1f} ms")
    lines.append(f"  立ち上がりの傾き R = K/T = {model.slope:.5g} (rps/s)/入力")
    lines.append(f"  当てはめ誤差 RMSE = {model.rmse:.4g} rps")
    return lines


def ff_lines(ff, can_id: int):
    """前送りの係数と、PCから送るコード例の行を作る"""
    if ff is None:
        return [], []
    lines = [f"  前送り   速度 = {ff.vel_gain:.5g} PWM/rps, 加速度 = {ff.acc_gain:.5g} PWM/(rps/s)"]
    code = [f"  ahcan.set_ff_gain({can_id:#05x}, {ff.vel_gain:.5g}, {ff.acc_gain:.5g}, bus)"]
    return lines, code


def gain_lines(gains, cfg, title: str):
    """ファームウェアに送るゲイン・前送りと、PCから送るコード例の行を作る"""
    lines = ["[" + title + "] 調整則: " + cfg.tuning_rule]
    if gains.vel_valid:
        lines.append(f"  速度PID  P = {gains.vel_kp:.5g}, I = {gains.vel_ki:.5g}, D = {gains.vel_kd:.5g}"
                     f"(狙いの時定数 {gains.vel_loop.closed_tau * 1000:.0f} ms)")
    else:
        lines.append("  速度PID  ポテンショの位置制御では使わないので、変更しません")
    lines.append(f"  位置PID  P = {gains.pos_kp:.5g}, I = {gains.pos_ki:.5g}, D = {gains.pos_kd:.5g}"
                 f"(狙いの時定数 {gains.pos_loop.closed_tau * 1000:.0f} ms)")
    ff_text, ff_code = ff_lines(gains.ff, cfg.can_id)
    lines.extend(ff_text)
    for note in gains.notes:
        lines.append("  注意: " + note)
    lines.append("[コード例] ESP32は電源を切ると忘れるので、起動のたびにPCから送る")
    if gains.vel_valid:
        lines.append(f"  ahcan.set_vel_pid_gain({cfg.can_id:#05x}, {gains.vel_kp:.5g}, {gains.vel_ki:.5g}, "
                     f"{gains.vel_kd:.5g}, bus)")
    lines.append(f"  ahcan.set_pos_pid_gain({cfg.can_id:#05x}, {gains.pos_kp:.5g}, {gains.pos_ki:.5g}, "
                 f"{gains.pos_kd:.5g}, bus)")
    lines.extend(ff_code)
    return lines


def trial_lines(title: str, trials: list, best):
    """λの候補ごとの評価の一覧の行を作る"""
    lines = ["[自動調整] " + title]
    for trial in trials:
        mark = "  "
        if trial is best:
            mark = "→ "
        lines.append(f"  {mark}λ = {trial.lam * 1000:5.0f} ms  評価値 = {format_value(trial.cost)}  "
                     f"オーバーシュート = {format_value(trial.metrics.overshoot)} %  "
                     f"整定 = {format_value(trial.metrics.settling_time * 1000)} ms")
    return lines


def metrics_lines(title: str, metrics: StepMetrics, unit: str):
    """閉ループ確認の結果の行を作る"""
    lines = ["[確認] " + title]
    lines.append("  立ち上がり時間(10→90%) = " + format_value(metrics.rise_time * 1000) + " ms")
    lines.append("  オーバーシュート = " + format_value(metrics.overshoot) + " %")
    lines.append("  整定時間(±5%) = " + format_value(metrics.settling_time * 1000) + " ms")
    lines.append("  定常偏差 = " + format_value(metrics.steady_error) + " " + unit)
    return lines


def save_summary(lines: list, out_dir: str):
    """結果の文章を表示し、summary.txt にも保存する"""
    text = "\n".join(lines)
    print(text)
    path = os.path.join(out_dir, "summary.txt")
    with open(path, "w", encoding="utf-8") as f:
        f.write(text + "\n")
    return path
