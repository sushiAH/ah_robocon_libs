import os
from dataclasses import dataclass

from can_io import open_bus, send_gains, stop_motor
from experiment import run_open_loop_step, run_position_verify, run_velocity_verify
from identify import identify_step
from progress import CANCEL_EVENT, PROGRESS, TuningCancelled, reset_progress
from range_flow import tune_in_range
from range_motion import RangeSafetyError, brake
from range_setup import check_range_config, prompt_hand_move
from refine import search_position, search_velocity
from report import (calc_metrics, gain_lines, metrics_lines, model_lines, plot_closed_loop, plot_open_loop,
                    save_csv, save_summary, trial_lines)
from tuning import make_firmware_gains

CAN_INTERFACE = "socketcan"
CAN_CHANNEL = "can0"
MOTOR_CAN_ID = 0x010
MOTOR_TYPE = "m3508"
POSITION_SENSOR = "encoder"

USE_RANGE = False
RANGE_MIN = None
RANGE_MAX = None
STOP_MARGIN = 60.0
MAX_TEST_TRAVEL = 360.0
WAIT_HAND_MOVE = True
MOVE_INPUT = 150.0
MOVE_VEL = 0.2

STEP_BASE = 0.0
STEP_AMPLITUDE = 1000.0
BASE_SECONDS = 0.5
STEP_SECONDS = 1.5
MAX_SAFE_VEL = 3.0

SAMPLE_PERIOD = 0.002
READ_TIMEOUT = 0.005
RESEND_PERIOD = 0.05

TUNING_RULE = "simc"
VEL_LAMBDA_MIN = 0.03
POS_LAMBDA_MIN = 0.05
POS_USE_INTEGRAL = True
USE_FEEDFORWARD = True

AUTO_REFINE = True
VEL_LAMBDA_CANDIDATES = [0.015, 0.03, 0.06]
POS_LAMBDA_CANDIDATES = [0.03, 0.05, 0.1]
OVERSHOOT_WEIGHT = 0.2
STEADY_WEIGHT = 1.0
APPLY_RESULT = True

RUN_VERIFY = True
VERIFY_WAIT = 0.3
VERIFY_SECONDS = 1.5
VERIFY_VEL = 1.0
VERIFY_POS = 90.0
VERIFY_PROFILE_VEL = 360.0
VERIFY_PROFILE_ACCEL = 1440.0

OUTPUT_DIR = "./pid_tuner_result"

INPUT_LIMIT = {"dc": 1000.0, "m3508": 16384.0, "m2006": 10000.0}


@dataclass
class TunerConfig:
    can_interface: str
    can_channel: str
    can_id: int
    motor_type: str
    position_sensor: str
    use_range: bool
    range_min: float
    range_max: float
    stop_margin: float
    max_test_travel: float
    wait_hand_move: bool
    move_input: float
    move_vel: float
    step_base: float
    step_amplitude: float
    base_seconds: float
    step_seconds: float
    max_safe_vel: float
    sample_period: float
    read_timeout: float
    resend_period: float
    tuning_rule: str
    vel_lambda_min: float
    pos_lambda_min: float
    pos_use_integral: bool
    use_feedforward: bool
    auto_refine: bool
    vel_lambda_candidates: list
    pos_lambda_candidates: list
    overshoot_weight: float
    steady_weight: float
    apply_result: bool
    run_verify: bool
    verify_wait: float
    verify_seconds: float
    verify_vel: float
    verify_pos: float
    verify_profile_vel: float
    verify_profile_accel: float
    output_dir: str


def make_config():
    """ファイル先頭の設定値から設定をまとめる"""
    return TunerConfig(CAN_INTERFACE, CAN_CHANNEL, MOTOR_CAN_ID, MOTOR_TYPE, POSITION_SENSOR, USE_RANGE, RANGE_MIN,
                       RANGE_MAX, STOP_MARGIN, MAX_TEST_TRAVEL, WAIT_HAND_MOVE, MOVE_INPUT, MOVE_VEL, STEP_BASE,
                       STEP_AMPLITUDE,
                       BASE_SECONDS, STEP_SECONDS, MAX_SAFE_VEL, SAMPLE_PERIOD, READ_TIMEOUT, RESEND_PERIOD,
                       TUNING_RULE, VEL_LAMBDA_MIN, POS_LAMBDA_MIN, POS_USE_INTEGRAL, USE_FEEDFORWARD,
                       AUTO_REFINE, VEL_LAMBDA_CANDIDATES, POS_LAMBDA_CANDIDATES, OVERSHOOT_WEIGHT,
                       STEADY_WEIGHT, APPLY_RESULT, RUN_VERIFY, VERIFY_WAIT, VERIFY_SECONDS, VERIFY_VEL,
                       VERIFY_POS, VERIFY_PROFILE_VEL, VERIFY_PROFILE_ACCEL, OUTPUT_DIR)


def check_config(cfg: TunerConfig):
    """モーターの種類と、入力が上限を超えないかを確かめる"""
    if cfg.motor_type not in INPUT_LIMIT:
        raise ValueError("MOTOR_TYPE は 'dc'、'm3508'、'm2006' のどれかにしてください")
    limit = INPUT_LIMIT[cfg.motor_type]
    if abs(cfg.step_base) > limit or abs(cfg.step_base + cfg.step_amplitude) > limit:
        raise ValueError(f"STEP_BASE と STEP_AMPLITUDE の合計が上限 {limit} を超えています")
    if cfg.step_amplitude == 0.0:
        raise ValueError("STEP_AMPLITUDE が0です")
    if cfg.position_sensor not in ("encoder", "potentio"):
        raise ValueError("POSITION_SENSOR は 'encoder' か 'potentio' にしてください")
    if cfg.position_sensor == "potentio" and cfg.motor_type != "dc":
        raise ValueError("ポテンショの位置制御はDCモーター版だけです")
    if uses_range(cfg):
        check_range_config(cfg)


def uses_range(cfg: TunerConfig):
    """範囲を決めて調整するか(ポテンショは常に範囲を決める)を返す"""
    return cfg.position_sensor == "potentio" or cfg.use_range


def identify_motor(bus, cfg: TunerConfig, lines: list):
    """開ループのステップ応答を測り、モデルを同定する(エンコーダーの機構用)"""
    PROGRESS.set_stage("同定(開ループのステップ)")
    rec = run_open_loop_step(bus, cfg)
    save_csv(rec, cfg.output_dir)
    if rec.aborted:
        lines.append(f"[注意] 速度が MAX_SAFE_VEL({cfg.max_safe_vel} rps)を超えたので途中で止めました")
    t, y, u = rec.arrays()
    model = identify_step(t, y, u, rec.step_time)
    plot_open_loop(rec, model, cfg.output_dir)
    lines.extend(model_lines(model))
    return model


def save_result_rec(rec, unit: str, cfg: TunerConfig):
    """確認や自動調整で選んだ応答を、CSVとグラフに保存する"""
    save_csv(rec, cfg.output_dir)
    plot_closed_loop(rec, unit, cfg.output_dir)


def refine_gains(bus, cfg: TunerConfig, model, lines: list):
    """速度、位置の順にλの候補を実機で試して評価値が最小のゲインを選び、最後に速度を前送りありで測り直す"""
    PROGRESS.set_stage("自動調整(候補を試す)")
    vel_best, vel_trials = search_velocity(bus, cfg, model)
    lines.extend(trial_lines("速度ループ(前送りなしで比較)", vel_trials, vel_best))
    if vel_best.gains.pos_kp <= 0.0:
        vel_metrics, _ = verify_gains(bus, cfg, vel_best.gains)
        return vel_best.gains, vel_metrics, None
    pos_best, pos_trials = search_position(bus, cfg, model, vel_best.lam)
    save_result_rec(pos_best.rec, "position [deg]", cfg)
    lines.extend(trial_lines("位置ループ", pos_trials, pos_best))
    vel_rec = run_velocity_verify(bus, cfg, pos_best.gains)
    save_result_rec(vel_rec, "velocity [rps]", cfg)
    return pos_best.gains, calc_metrics(vel_rec, cfg.verify_vel), pos_best.metrics


def verify_gains(bus, cfg: TunerConfig, gains):
    """求めたゲインで速度と位置のステップ応答を1回ずつ測る"""
    PROGRESS.set_stage("確認")
    vel_rec = run_velocity_verify(bus, cfg, gains)
    save_result_rec(vel_rec, "velocity [rps]", cfg)
    vel_metrics = calc_metrics(vel_rec, cfg.verify_vel)
    if gains.pos_kp <= 0.0:
        return vel_metrics, None
    pos_rec = run_position_verify(bus, cfg, gains)
    save_result_rec(pos_rec, "position [deg]", cfg)
    return vel_metrics, calc_metrics(pos_rec, cfg.verify_pos)


def tune_and_check(bus, cfg: TunerConfig, model, lines: list):
    """自動調整か、決まったλでの計算(と確認)をして、ゲインと評価を返す"""
    if cfg.auto_refine:
        return refine_gains(bus, cfg, model, lines)
    gains = make_firmware_gains(model, cfg, cfg.vel_lambda_min, cfg.pos_lambda_min, 1.0)
    if not cfg.run_verify:
        return gains, None, None
    vel_metrics, pos_metrics = verify_gains(bus, cfg, gains)
    return gains, vel_metrics, pos_metrics


def add_result_lines(cfg: TunerConfig, gains, metrics: tuple, code: list, lines: list):
    """選んだゲインと、運用で送るもののコード例、応答の評価を結果の行に足す"""
    vel_metrics, pos_metrics = metrics
    lines.extend(gain_lines(gains, cfg, "選んだゲイン"))
    lines.extend(code)
    if vel_metrics is not None:
        lines.extend(metrics_lines(f"速度 0 → {cfg.verify_vel} rps", vel_metrics, "rps"))
    if pos_metrics is not None:
        lines.extend(metrics_lines("位置のステップ(プロファイルあり)", pos_metrics, "deg"))


def tune_by_range(bus, cfg: TunerConfig, hand_move_func, lines: list):
    """範囲を決めるかどうかに応じて、同定・ゲインの計算・自動調整を行う"""
    if uses_range(cfg):
        return tune_in_range(bus, cfg, hand_move_func, lines)
    model = identify_motor(bus, cfg, lines)
    gains, vel_metrics, pos_metrics = tune_and_check(bus, cfg, model, lines)
    return model, gains, vel_metrics, pos_metrics, []


def brake_after_cancel(bus, cfg: TunerConfig):
    """中止したとき、停止モードの前にブレーキをかける(DJIは停止モードだと惰性で回り続けるため。もう一度中止されたら、すぐ停止モードにする)"""
    CANCEL_EVENT.clear()
    try:
        brake(bus, cfg)
    except (TuningCancelled, KeyboardInterrupt):
        return


def run_tuning(cfg: TunerConfig, hand_move_func=None, lines: list = None):
    """同定・ゲインの計算と自動調整・確認を順に行い、選んだゲインをモーターに設定する(hand_move_func は手で動かす待ち、lines は結果の行を足していくリスト)"""
    check_config(cfg)
    reset_progress()
    if hand_move_func is None:
        hand_move_func = prompt_hand_move
    if lines is None:
        lines = []
    os.makedirs(cfg.output_dir, exist_ok=True)
    bus = open_bus(cfg.can_interface, cfg.can_channel)
    lines.append(f"モーター {cfg.can_id:#05x}({cfg.motor_type}、位置センサー {cfg.position_sensor})")
    try:
        model, gains, vel_metrics, pos_metrics, code = tune_by_range(bus, cfg, hand_move_func, lines)
        add_result_lines(cfg, gains, (vel_metrics, pos_metrics), code, lines)
        if cfg.apply_result:
            send_gains(bus, cfg.can_id, gains)
    except RangeSafetyError as err:
        lines.append("[中止] " + str(err))
        save_summary(lines, cfg.output_dir)
        raise
    except TuningCancelled as err:
        brake_after_cancel(bus, cfg)
        lines.append("[中止] " + str(err))
        save_summary(lines, cfg.output_dir)
        raise
    except KeyboardInterrupt:
        brake_after_cancel(bus, cfg)
        lines.append("[中止] Ctrl+C で止めました")
        save_summary(lines, cfg.output_dir)
        raise
    finally:
        stop_motor(bus, cfg.can_id)
        bus.shutdown()
        PROGRESS.set_stage("終了")
    save_summary(lines, cfg.output_dir)
    return model, gains, (vel_metrics, pos_metrics)


def main():
    """ファイル先頭の設定でゲインの同定と自動調整を実行する"""
    run_tuning(make_config())


if __name__ == "__main__":
    main()
