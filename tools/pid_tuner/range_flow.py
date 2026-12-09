import math
import time

from ah_python_lib import ah_python_can as ahcan
from can_io import CURRENT_POS_ADDR, CURRENT_VEL_ADDR, read_value, send_gains, send_passive_gains
from experiment import MODE_SWITCH_WAIT, RangeWatch, Record, record_open_loop, record_segment
from identify import identify_step
from range_motion import RangePlan, RangeSafetyError, brake, is_dji, move_to, read_position
from progress import PROGRESS
from range_setup import PROBE_MIN_MOVE, align_direction, set_firmware_limit, start_session
from refine import Trial, calc_cost, pick_best, without_feedforward
from report import calc_metrics, model_lines, plot_closed_loop, plot_open_loop, save_csv, trial_lines
from tuning import make_firmware_gains

EDGE_SPACE = 5.0
COAST_SAFETY = 2.0
TRAVEL_SLACK = 1.1
HOLD_SECONDS = 0.3
MOVE_SETTLE_SECONDS = 0.5


def check_in_firmware_range(pos: float, plan: RangePlan):
    """位置がファームウェアの範囲制限の内側にあるかを確かめる(外なら中止する)"""
    low, high = plan.firmware()
    if low <= pos <= high:
        return
    raise RangeSafetyError(f"位置 {pos:.1f} がファームウェアの範囲制限 {low:.1f}〜{high:.1f} の外に出ました")


def identify_travel(plan: RangePlan, cfg):
    """同定の試験で動かしてよい量(MAX_TEST_TRAVEL と、試験で動かす範囲の幅の小さいほう)を返す"""
    low, high = plan.planned()
    return min(cfg.max_test_travel, high - low - 2.0 * EDGE_SPACE)


def check_coast(cut, still: float, plan: RangePlan, lines: list):
    """止めてから惰性で進んだ量が、止まるまでの余裕(STOP_MARGIN)の半分に収まるかを確かめる"""
    if cut is None:
        return
    coast = abs(still - cut)
    lines.append(f"[範囲] 同定のあと、止めてから {coast:.1f} 進みました(余裕 STOP_MARGIN = {plan.margin:.0f})")
    if coast * COAST_SAFETY <= plan.margin:
        return
    raise RangeSafetyError(f"止めてから {coast:.1f} 進みました。STOP_MARGIN を {coast * COAST_SAFETY:.0f} 以上にするか、"
                           "STEP_AMPLITUDE・MAX_SAFE_VEL を小さくしてください")


def run_identify_step(bus, cfg, plan: RangePlan, ratio: float, start: float):
    """範囲と移動量を見張りながら開ループのステップ応答を記録し、ブレーキで止める"""
    low, high = plan.planned()
    rec = Record("open_loop")
    rec.scale = ratio
    rec.watch = RangeWatch(plan.addr, low, high, start, identify_travel(plan, cfg))
    record_open_loop(bus, cfg, rec)
    cut = read_value(bus, cfg.can_id, plan.addr, cfg.read_timeout)
    brake(bus, cfg)
    return rec, cut, read_position(bus, cfg, plan.addr)


def identify_in_range(bus, cfg, plan: RangePlan, ratio: float, lines: list):
    """同定で動かす区間が範囲の中央に来る位置まで動かしてから、正の向きのステップ応答でモデルを同定する"""
    PROGRESS.set_stage("同定(開ループのステップ)")
    low, high = plan.planned()
    travel = identify_travel(plan, cfg)
    start = move_to(bus, cfg, plan, (low + high) / 2.0 - travel / 2.0)
    rec, cut, still = run_identify_step(bus, cfg, plan, ratio, start)
    save_csv(rec, cfg.output_dir)
    check_in_firmware_range(still, plan)
    lines.append(f"[同定] {start:.1f} から正の向きに試験し、{still:.1f} で止まりました(動かしてよい量 {travel:.0f})")
    if rec.aborted:
        lines.append("[注意] 動かしてよい範囲か量の上限、または速度の上限に達したので、試験を途中で止めました")
    check_coast(cut, still, plan, lines)
    t, y, u = rec.arrays()
    model = identify_step(t, y, u, rec.step_time)
    plot_open_loop(rec, model, cfg.output_dir)
    if cfg.position_sensor == "potentio":
        lines.append("[同定結果] 速度はポテンショの軸の回転数[rps]に直しています")
    lines.extend(model_lines(model))
    return model


def make_range_gains(model, cfg, vel_lam: float, pos_lam: float):
    """範囲を決めた機構のゲインを作る(ポテンショの位置制御は速度PIDを使わないので、速度ゲインは送らない)"""
    gains = make_firmware_gains(model, cfg, vel_lam, pos_lam, 1.0)
    if cfg.position_sensor == "potentio":
        gains.vel_valid = False
    return gains


def velocity_room(plan: RangePlan, cfg, pos: float):
    """速度の試験で動く量と、それを動ける向き(広い側。どちらも足りなければ0)を返す"""
    need = abs(cfg.verify_vel) * 360.0 * cfg.verify_seconds * TRAVEL_SLACK
    low, high = plan.planned()
    if need > cfg.max_test_travel:
        return 0.0, need
    if high - pos >= pos - low and high - pos >= need:
        return 1.0, need
    if pos - low >= need:
        return -1.0, need
    return 0.0, need


def run_velocity_in_range(bus, cfg, plan: RangePlan, gains, sign: float, need: float):
    """速度制御で0から sign 向きの VERIFY_VEL へ一段変えて記録し、目標速度0で止める(DJIはモードを変えても内部状態がやり直される)"""
    send_gains(bus, cfg.can_id, without_feedforward(gains))
    rec = Record("trial_velocity")
    pos = read_position(bus, cfg, plan.addr)
    low, high = plan.firmware()
    rec.watch = RangeWatch(plan.addr, low, high, pos, need)
    ahcan.set_goal_vel(cfg.can_id, 0.0, bus)
    ahcan.set_enc_vel_mode(cfg.can_id, bus)
    time.sleep(MODE_SWITCH_WAIT)
    t0 = time.monotonic()
    ok = record_segment(bus, cfg, rec, ahcan.set_goal_vel, 0.0, CURRENT_VEL_ADDR, t0, cfg.verify_wait)
    rec.step_time = time.monotonic() - t0
    if ok:
        record_segment(bus, cfg, rec, ahcan.set_goal_vel, sign * cfg.verify_vel, CURRENT_VEL_ADDR, t0,
                       cfg.verify_seconds)
    brake(bus, cfg)
    return rec


def search_velocity_in_range(bus, cfg, plan: RangePlan, model, lines: list):
    """DJIで範囲に収まるときだけ、速度ループのλの候補を穏やかな順に試す(DCは位置制御に速度PIDを使わないので試さない)"""
    if not is_dji(cfg) or not cfg.auto_refine:
        return None, []
    PROGRESS.set_stage("速度ループの試験")
    trials = []
    for lam in sorted(cfg.vel_lambda_candidates, reverse=True):
        sign, need = velocity_room(plan, cfg, read_position(bus, cfg, plan.addr))
        if sign == 0.0:
            lines.append(f"[注意] 速度の試験には {need:.0f}° 必要で、範囲か MAX_TEST_TRAVEL に収まらないので、残りの候補は試しません")
            break
        gains = make_range_gains(model, cfg, lam, cfg.pos_lambda_min)
        rec = run_velocity_in_range(bus, cfg, plan, gains, sign, need)
        goal = sign * cfg.verify_vel
        metrics = calc_metrics(rec, goal)
        trials.append(Trial("vel", lam, gains, rec, metrics, calc_cost(rec, metrics, goal, cfg)))
        if rec.aborted:
            lines.append(f"[注意] 速度ループ λ = {lam * 1000:.0f} ms で範囲に近づいたので、これより速い候補は試しません")
            break
    if len(trials) == 0:
        return None, []
    return pick_best(trials), trials


def enter_position_mode(bus, cfg, plan: RangePlan):
    """ゲイン0で位置制御モードに入って目標を今の位置にする(停止を挟まないので、原点と範囲制限は保たれる)"""
    send_passive_gains(bus, cfg.can_id)
    ahcan.set_profile_vel(cfg.can_id, cfg.verify_profile_vel, bus)
    ahcan.set_profile_accel(cfg.can_id, cfg.verify_profile_accel, bus)
    ahcan.set_goal_pos(cfg.can_id, read_position(bus, cfg, plan.addr), bus)
    if cfg.position_sensor == "potentio":
        ahcan.set_potentio_pos_mode(cfg.can_id, bus)
    else:
        ahcan.set_enc_pos_mode(cfg.can_id, bus)
    time.sleep(MODE_SWITCH_WAIT)
    ahcan.set_goal_pos(cfg.can_id, read_position(bus, cfg, plan.addr), bus)


def calc_move_seconds(distance: float, cfg):
    """プロファイルで distance 動くのにかかる時間に、整定の余裕を足した時間を返す"""
    accel_time = cfg.verify_profile_vel / cfg.verify_profile_accel
    return abs(distance) / cfg.verify_profile_vel + accel_time + MOVE_SETTLE_SECONDS


def run_range_step(bus, cfg, plan: RangePlan, gains, goal: float, name: str):
    """位置制御のまま、ゲインを入れ替えて今の位置から goal へ動かし、範囲と移動量を見張りながら記録する"""
    send_gains(bus, cfg.can_id, gains)
    rec = Record(name)
    rec.offset = read_position(bus, cfg, plan.addr)
    low, high = plan.firmware()
    rec.watch = RangeWatch(plan.addr, low, high, rec.offset, abs(goal - rec.offset) * TRAVEL_SLACK + PROBE_MIN_MOVE)
    t0 = time.monotonic()
    ok = record_segment(bus, cfg, rec, ahcan.set_goal_pos, rec.offset, CURRENT_POS_ADDR, t0, HOLD_SECONDS)
    rec.step_time = time.monotonic() - t0
    if ok:
        duration = max(cfg.verify_seconds, calc_move_seconds(goal - rec.offset, cfg))
        record_segment(bus, cfg, rec, ahcan.set_goal_pos, goal, CURRENT_POS_ADDR, t0, duration)
    return rec


def calc_step(plan: RangePlan, cfg):
    """位置の試験で1回に動かす幅を、VERIFY_POS・MAX_TEST_TRAVEL・範囲の半分のうち最も小さい値にする"""
    low, high = plan.planned()
    return min(abs(cfg.verify_pos), cfg.max_test_travel, (high - low) / 2.0 - EDGE_SPACE)


def next_goal(pos: float, direction: float, step: float, plan: RangePlan):
    """今の位置から direction の向きに step 動いた目標を返す(範囲を出るなら逆向きにする)"""
    low, high = plan.planned()
    goal = pos + direction * step
    if low <= goal <= high:
        return goal, direction
    return pos - direction * step, -direction


def position_trial(bus, cfg, plan: RangePlan, gains, lam: float, goal: float, name: str):
    """1組のゲインで goal へ一段動かし、その応答を評価する"""
    rec = run_range_step(bus, cfg, plan, gains, goal, name)
    target = goal - rec.offset
    metrics = calc_metrics(rec, target)
    return Trial("pos", lam, gains, rec, metrics, calc_cost(rec, metrics, target, cfg))


def search_position_in_range(bus, cfg, plan: RangePlan, model, vel_lam: float, lams: list, lines: list):
    """位置制御に1回だけ入り、穏やかな候補から順に向きを交互にして試す。範囲に近づいたらブレーキで止めてやめる"""
    PROGRESS.set_stage("位置ループの試験")
    step = calc_step(plan, cfg)
    enter_position_mode(bus, cfg, plan)
    direction = 1.0
    trials = []
    for lam in lams:
        gains = make_range_gains(model, cfg, vel_lam, lam)
        goal, direction = next_goal(read_position(bus, cfg, plan.addr), direction, step, plan)
        trial = position_trial(bus, cfg, plan, gains, lam, goal, f"trial_position_{lam * 1000:.0f}ms")
        trials.append(trial)
        direction = -direction
        if trial.rec.aborted:
            brake(bus, cfg)
            lines.append(f"[注意] 位置ループ λ = {lam * 1000:.0f} ms で範囲か移動量の上限に近づいたので、これより速い候補は試しません")
            return trials, step, True
    return trials, step, False


def verify_in_range(bus, cfg, plan: RangePlan, best, step: float):
    """選んだゲインで、もう一度位置のステップ応答を測って評価する(位置制御モードのまま)"""
    PROGRESS.set_stage("確認")
    goal, _ = next_goal(read_position(bus, cfg, plan.addr), 1.0, step, plan)
    trial = position_trial(bus, cfg, plan, best.gains, best.lam, goal, "verify_position")
    save_csv(trial.rec, cfg.output_dir)
    plot_closed_loop(trial.rec, "position change", cfg.output_dir)
    if trial.rec.aborted:
        brake(bus, cfg)
        raise RangeSafetyError("確認の試験で範囲か移動量の上限に近づきました。POS_LAMBDA_CANDIDATES に大きい値を入れてください")
    return trial.metrics


def pick_position(trials: list):
    """評価値が最小の位置の候補を返す(どれも範囲に近づいたなら中止する)"""
    best = pick_best(trials)
    if math.isinf(best.cost):
        raise RangeSafetyError("どの候補も範囲か移動量の上限に近づきました。POS_LAMBDA_CANDIDATES に大きい値(穏やかな候補)を入れてください")
    return best


def test_in_range(bus, cfg, plan: RangePlan, model, lines: list):
    """(自動調整なら)候補を範囲の中で試してゲインを選び、確認の試験をして、ゲインと評価を返す"""
    gains = make_range_gains(model, cfg, cfg.vel_lambda_min, cfg.pos_lambda_min)
    if gains.pos_kp <= 0.0 or (not cfg.auto_refine and not cfg.run_verify):
        return gains, None, None
    if cfg.motor_type == "dc" and cfg.position_sensor != "potentio":
        lines.append("[注意] DCモーターの位置制御は速度PIDを使わないので、速度PIDは計算した値のままです(試していません)")
    vel_best, vel_trials = search_velocity_in_range(bus, cfg, plan, model, lines)
    vel_lam = cfg.vel_lambda_min
    vel_metrics = None
    if vel_best is not None:
        lines.extend(trial_lines("速度ループ(前送りなしで比較)", vel_trials, vel_best))
        vel_lam = vel_best.lam
        vel_metrics = vel_best.metrics
    lams = [cfg.pos_lambda_min]
    if cfg.auto_refine:
        lams = sorted(cfg.pos_lambda_candidates, reverse=True)
    trials, step, aborted = search_position_in_range(bus, cfg, plan, model, vel_lam, lams, lines)
    best = pick_position(trials)
    save_csv(best.rec, cfg.output_dir)
    plot_closed_loop(best.rec, "position change", cfg.output_dir)
    if cfg.auto_refine:
        lines.extend(trial_lines(f"位置ループ(1回 {step:.0f} ずつ、向きを交互に)", trials, best))
    if cfg.auto_refine and cfg.run_verify and not aborted:
        return best.gains, vel_metrics, verify_in_range(bus, cfg, plan, best, step)
    return best.gains, vel_metrics, best.metrics


def range_code_lines(cfg, plan: RangePlan):
    """範囲を決めた機構で、運用のときにPCから送るもの(回転方向・範囲制限)のコード例の行を作る"""
    lines = []
    low, high = plan.firmware()
    if plan.rot_dir == 1:
        lines.append(f"  ahcan.set_motor_rot_dir({cfg.can_id:#05x}, 1, bus)  # 回転方向の反転。起動のたびに必ず送る")
    if cfg.position_sensor == "potentio":
        lines.append(f"  ahcan.set_pot_limit({cfg.can_id:#05x}, {low:.0f}, {high:.0f}, bus)  # ポテンショの範囲制限。必ず送る")
        return lines
    lines.append(f"  ahcan.set_enc_limit({cfg.can_id:#05x}, {low:.0f}, {high:.0f}, bus)  # 調整のときと同じ位置で停止した場合の範囲制限")
    lines.append("  # エンコーダーの範囲制限は停止した位置が0になり、停止すると解除されます。停止のあと、その位置に合わせて送ってください")
    return lines


def tune_in_range(bus, cfg, hand_move_func, lines: list):
    """停止は最初の1回だけにして、方向合わせ → 範囲の中での同定 → 範囲の中での試験を行い、ゲインと評価を返す"""
    plan, start = start_session(bus, cfg, hand_move_func, lines)
    ratio = align_direction(bus, cfg, plan, start, lines)
    set_firmware_limit(bus, cfg, plan, lines)
    model = identify_in_range(bus, cfg, plan, ratio, lines)
    gains, vel_metrics, pos_metrics = test_in_range(bus, cfg, plan, model, lines)
    lines.append(f"[範囲] 終わったときの位置 {read_position(bus, cfg, plan.addr):.1f}")
    return model, gains, vel_metrics, pos_metrics, range_code_lines(cfg, plan)
