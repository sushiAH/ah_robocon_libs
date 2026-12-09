import dataclasses
from dataclasses import dataclass

import numpy as np

DELAY_STEP = 0.001
DELAY_MAX_RATIO = 0.3
TAU_GRID_SIZE = 120
TAU_MIN = 0.002
TAU_MAX_RATIO = 50.0
SETTLED_RATIO = 0.4
BASELINE_RATIO = 0.5


@dataclass
class ProcessModel:
    kind: str
    gain: float
    time_constant: float
    delay: float
    slope: float
    rmse: float
    base_input: float
    base_output: float


def calc_baseline(t, y, u, step_time: float):
    """ステップ前の後半(整定した部分)の平均を、入力と出力の基準値として返す"""
    start = step_time * (1.0 - BASELINE_RATIO)
    window = (t >= start) & (t < step_time)
    if np.count_nonzero(window) == 0:
        return 0.0, 0.0
    return float(np.mean(u[window])), float(np.mean(y[window]))


def split_step(t, y, u, step_time: float):
    """ステップ前の基準値からの変化として、ステップ後の時間・出力変化・入力変化を取り出す"""
    after = t >= step_time
    if np.count_nonzero(after) < 10:
        raise ValueError("ステップ後のサンプルが少なすぎます")
    u0, y0 = calc_baseline(t, y, u, step_time)
    du = float(np.mean(u[after])) - u0
    if abs(du) < 1e-9:
        raise ValueError("入力の変化量が0です")
    return t[after] - step_time, y[after] - y0, du


def fit_tau_grid(t, dy, du: float, delay: float, taus):
    """むだ時間を固定し、時定数の候補ごとにゲインを最小二乗で求めて誤差が最小の組を返す"""
    shifted = np.clip(t - delay, 0.0, None)
    phi = 1.0 - np.exp(-shifted[None, :] / taus[:, None])
    num = phi @ dy
    den = np.sum(phi * phi, axis=1)
    den = np.where(den > 0.0, den, 1e-12)
    k_du = num / den
    err = np.sum((dy[None, :] - k_du[:, None] * phi) ** 2, axis=1)
    best = int(np.argmin(err))
    return float(err[best]), float(taus[best]), float(k_du[best] / du)


def fit_fopdt(t, dy, du: float):
    """むだ時間+一次遅れモデル K e^{-Ls}/(Ts+1) を、むだ時間と時定数の格子探索で当てはめる"""
    duration = float(t[-1])
    delays = np.arange(0.0, duration * DELAY_MAX_RATIO, DELAY_STEP)
    taus = np.geomspace(TAU_MIN, duration * TAU_MAX_RATIO, TAU_GRID_SIZE)
    best_err = np.inf
    best = (0.0, 0.0, 0.0)
    for delay in delays:
        err, tau, gain = fit_tau_grid(t, dy, du, float(delay), taus)
        if err < best_err:
            best_err = err
            best = (gain, tau, float(delay))
    rmse = float(np.sqrt(best_err / len(t)))
    return best[0], best[1], best[2], rmse


def identify_step(t, y, u, step_time: float):
    """ステップ応答から、整定するならFOPDT、整定しないなら積分+むだ時間のモデルを決める"""
    t = np.asarray(t)
    y = np.asarray(y)
    u = np.asarray(u)
    ts, dy, du = split_step(t, y, u, step_time)
    u0, y0 = calc_baseline(t, y, u, step_time)
    gain, tau, delay, rmse = fit_fopdt(ts, dy, du)
    slope = gain / tau
    kind = "integrating"
    if tau <= SETTLED_RATIO * float(ts[-1]):
        kind = "fopdt"
    return ProcessModel(kind, gain, tau, delay, slope, rmse, u0, y0)


def model_response(model: ProcessModel, t, du: float):
    """同定したモデルのステップ応答(出力の変化量)を計算する"""
    shifted = np.clip(np.asarray(t) - model.delay, 0.0, None)
    return model.gain * du * (1.0 - np.exp(-shifted / model.time_constant))


def scale_model(model: ProcessModel, ratio: float):
    """出力の単位を ratio 倍した(エンコーダーの軸からポテンショの軸に直した)モデルを返す"""
    return dataclasses.replace(model, gain=model.gain * ratio, slope=model.slope * ratio,
                               base_output=model.base_output * ratio, rmse=model.rmse * ratio)
