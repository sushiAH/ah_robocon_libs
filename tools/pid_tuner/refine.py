import dataclasses
import math
from dataclasses import dataclass

import numpy as np

from experiment import run_position_verify, run_velocity_verify
from report import calc_metrics
from tuning import Feedforward, make_firmware_gains


@dataclass
class Trial:
    loop: str
    lam: float
    gains: object
    rec: object
    metrics: object
    cost: float


def calc_itae(rec, goal: float):
    """目標で正規化した偏差の、時間重み付き絶対値積分(ITAE)を求める"""
    t, y, _ = rec.arrays()
    after = t >= rec.step_time
    ts = t[after] - rec.step_time
    err = np.abs(1.0 - y[after] / goal)
    if len(ts) < 2:
        return math.inf
    return float(np.sum(err[1:] * ts[1:] * np.diff(ts)))


def calc_cost(rec, metrics, goal: float, cfg):
    """ITAEに、オーバーシュートと定常偏差の罰則を足した評価値を返す(小さいほど良い)"""
    if rec.aborted or math.isnan(metrics.overshoot):
        return math.inf
    itae = calc_itae(rec, goal)
    overshoot = cfg.overshoot_weight * metrics.overshoot / 100.0
    steady = cfg.steady_weight * abs(metrics.steady_error / goal)
    return itae + overshoot + steady


def without_feedforward(gains):
    """前送りを0にしたゲインを返す(フィードバックだけの応答で速度ループを比べるため)"""
    if gains.ff is None:
        return gains
    return dataclasses.replace(gains, ff=Feedforward(0.0, 0.0))


def run_trial(bus, cfg, model, loop: str, vel_lam: float, pos_lam: float):
    """1組のλでゲインを作り、速度(前送りなし)か位置のステップ応答を測って評価する"""
    gains = make_firmware_gains(model, cfg, vel_lam, pos_lam, 1.0)
    if loop == "vel":
        rec = run_velocity_verify(bus, cfg, without_feedforward(gains))
        goal = cfg.verify_vel
        lam = vel_lam
    else:
        rec = run_position_verify(bus, cfg, gains)
        goal = cfg.verify_pos
        lam = pos_lam
    metrics = calc_metrics(rec, goal)
    return Trial(loop, lam, gains, rec, metrics, calc_cost(rec, metrics, goal, cfg))


def pick_best(trials: list):
    """評価値が最小の試行を返す"""
    best = trials[0]
    for trial in trials:
        if trial.cost < best.cost:
            best = trial
    return best


def search_velocity(bus, cfg, model):
    """速度ループのλの候補を実機で試し、評価値が最小のものを選ぶ"""
    trials = []
    for lam in cfg.vel_lambda_candidates:
        trials.append(run_trial(bus, cfg, model, "vel", lam, cfg.pos_lambda_min))
    return pick_best(trials), trials


def search_position(bus, cfg, model, vel_lam: float):
    """速度ループのλを固定し、位置ループのλの候補を実機で試して評価値が最小のものを選ぶ"""
    trials = []
    for lam in cfg.pos_lambda_candidates:
        trials.append(run_trial(bus, cfg, model, "pos", vel_lam, lam))
    return pick_best(trials), trials
