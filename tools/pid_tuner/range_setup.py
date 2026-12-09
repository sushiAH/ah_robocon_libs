import time

from ah_python_lib import ah_python_can as ahcan
from can_io import CURRENT_POS_ADDR, read_value, stop_motor
from experiment import MODE_SWITCH_WAIT
from progress import PROGRESS, check_cancel
from range_motion import (DJI_BRAKE_VEL_GAINS, RangePlan, RangeSafetyError, brake, check_planned, drive, is_dji,
                          read_position, sensor_addr, start_drive)

POT_FULL_SCALE = 3600.0
PROBE_MIN_MOVE = 8.0
PROBE_TIMEOUT = 2.0
PROBE_BUDGET = 30.0
MIN_ENC_MOVE = 1.0
LIMIT_WAIT = 0.05
INPUT_LIMIT = {"dc": 1000.0, "m3508": 16384.0, "m2006": 10000.0}


def check_range_config(cfg):
    """範囲(下限・上限)、止まるまでの余裕、1回の試験で動かす量、小さく動かす入力が正しく設定されているかを確かめる"""
    if cfg.range_min is None or cfg.range_max is None:
        raise RangeSafetyError("RANGE_MIN と RANGE_MAX(機構が絶対に超えてはいけない範囲)を設定してください")
    if cfg.range_min >= cfg.range_max:
        raise RangeSafetyError("RANGE_MIN < RANGE_MAX にしてください")
    if cfg.position_sensor == "potentio" and not 0.0 < cfg.range_min < cfg.range_max < POT_FULL_SCALE:
        raise RangeSafetyError("ポテンショの範囲は 0〜3600° の内側にしてください")
    if cfg.range_max - cfg.range_min - 2.0 * cfg.stop_margin < 2.0 * PROBE_BUDGET:
        raise RangeSafetyError("範囲が狭すぎます(STOP_MARGIN を両側から引いた幅が 60° 以上必要です)")
    if cfg.max_test_travel < 2.0 * PROBE_MIN_MOVE:
        raise RangeSafetyError("MAX_TEST_TRAVEL が小さすぎます(16° 以上にしてください)")
    if cfg.motor_type == "dc" and not 0.0 < cfg.move_input <= INPUT_LIMIT["dc"]:
        raise RangeSafetyError("MOVE_INPUT は 0 より大きく 1000 以下にしてください")
    if cfg.step_base < 0.0 or cfg.step_amplitude <= 0.0:
        raise RangeSafetyError("範囲を決めるときは、方向を合わせてから正の向きに試験するので、STEP_BASE ≥ 0、STEP_AMPLITUDE > 0 にしてください")
    if cfg.motor_type != "dc" and cfg.move_vel <= 0.0:
        raise RangeSafetyError("MOVE_VEL は 0 より大きくしてください")


def prompt_hand_move(bus, cfg, addr: int):
    """今の位置を表示し、手で機構を範囲の中央付近まで動かしてから Enter を押してもらう"""
    pos = read_position(bus, cfg, addr)
    print(f"今の位置: {pos:.1f}(範囲 {cfg.range_min}〜{cfg.range_max})")
    print("手で機構を範囲の中央付近まで動かしてから Enter を押してください(モーターには力を入れていません)")
    input()
    print(f"動かしたあとの位置: {read_position(bus, cfg, addr):.1f}")


def make_plan(cfg, pos: float, lines: list):
    """設定の範囲で今の位置を判断し、相対位置のセンサーで符号が逆なら範囲を反転した計画を作る"""
    low = cfg.range_min
    high = cfg.range_max
    addr = sensor_addr(cfg)
    if cfg.position_sensor == "potentio" or low <= pos <= high:
        return RangePlan(addr, low, high, cfg.stop_margin)
    if -high <= pos <= -low:
        lines.append(f"[範囲] 手で動かした向きでセンサーの値が減ったので、範囲を {0.0 - high:.0f}〜{0.0 - low:.0f} として扱います")
        return RangePlan(addr, 0.0 - high, 0.0 - low, cfg.stop_margin)
    raise RangeSafetyError(f"今の位置 {pos:.1f} が範囲 {low}〜{high} の外です。起動した位置と RANGE_MIN・RANGE_MAX を確かめてください")


def check_start(pos: float, plan: RangePlan):
    """方向合わせで少し動かせるだけの余裕が、今の位置の両側にあるかを確かめる"""
    low, high = plan.planned()
    if low + PROBE_BUDGET <= pos <= high - PROBE_BUDGET:
        return
    raise RangeSafetyError(f"今の位置 {pos:.1f} が範囲の端に近すぎます({low + PROBE_BUDGET:.1f}〜{high - PROBE_BUDGET:.1f} に入れてください)。"
                           "手で機構を範囲の中央付近まで動かしてから実行してください")


def set_pot_limit_first(bus, cfg, lines: list):
    """ポテンショは範囲制限が有効なときだけ読まれるので、絶対値の範囲制限を最初に設定する"""
    if cfg.position_sensor != "potentio":
        return
    plan = RangePlan(sensor_addr(cfg), cfg.range_min, cfg.range_max, cfg.stop_margin)
    low, high = plan.firmware()
    ahcan.set_pot_limit(cfg.can_id, low, high, bus)
    time.sleep(LIMIT_WAIT)
    lines.append(f"[範囲] ファームウェアのポテンショの範囲制限 {low:.0f}〜{high:.0f}°")


def start_session(bus, cfg, hand_move_func, lines: list):
    """最初に1回だけ停止して原点を決め、力を入れないモードで手で動かしてもらい、範囲の計画と今の位置を返す"""
    PROGRESS.set_stage("最初の停止と、手で動かす待ち")
    stop_motor(bus, cfg.can_id)
    ahcan.set_motor_rot_dir(cfg.can_id, 0, bus)
    if is_dji(cfg):
        ahcan.set_vel_pid_gain(cfg.can_id, DJI_BRAKE_VEL_GAINS[0], DJI_BRAKE_VEL_GAINS[1], DJI_BRAKE_VEL_GAINS[2], bus)
    set_pot_limit_first(bus, cfg, lines)
    ahcan.set_goal_pwm(cfg.can_id, 0.0, bus)
    ahcan.set_pwm_mode(cfg.can_id, bus)
    time.sleep(MODE_SWITCH_WAIT)
    addr = sensor_addr(cfg)
    if cfg.wait_hand_move:
        hand_move_func(bus, cfg, addr)
    pos = read_position(bus, cfg, addr)
    plan = make_plan(cfg, pos, lines)
    check_start(pos, plan)
    lines.append(f"[範囲] 機構の範囲 {plan.safe_min:.0f}〜{plan.safe_max:.0f}、試験で動かす範囲 "
                 f"{plan.planned()[0]:.0f}〜{plan.planned()[1]:.0f}、始めの位置 {pos:.1f}")
    return plan, pos


def drive_probe(bus, cfg, plan: RangePlan, start: float):
    """正の向きの小さい入力で、どちらの向きに動いても start から PROBE_MIN_MOVE 離れたら(範囲を出そうでも)やめる"""
    low, high = plan.planned()
    begin = time.monotonic()
    pos = start
    while abs(pos - start) < PROBE_MIN_MOVE and time.monotonic() - begin < PROBE_TIMEOUT:
        check_cancel()
        drive(bus, cfg, 1.0)
        value = read_value(bus, cfg.can_id, plan.addr, cfg.read_timeout)
        if value is not None:
            pos = value
        if pos < low or pos > high:
            break
        time.sleep(cfg.sample_period)
    return time.monotonic() - begin


def probe(bus, cfg, plan: RangePlan, start: float):
    """正の向きの小さい入力で少しだけ動かして止め、止まった位置・エンコーダーの移動量・速さを返す"""
    enc_start = read_value(bus, cfg.can_id, CURRENT_POS_ADDR, cfg.read_timeout)
    start_drive(bus, cfg)
    seconds = drive_probe(bus, cfg, plan, start)
    brake(bus, cfg)
    end = read_position(bus, cfg, plan.addr)
    check_planned(end, plan)
    enc_end = read_value(bus, cfg.can_id, CURRENT_POS_ADDR, cfg.read_timeout)
    if enc_start is None or enc_end is None:
        raise RangeSafetyError("エンコーダーの角度が読めません")
    return end, enc_end - enc_start, abs(end - start) / max(seconds, 1e-3)


def check_probe(start: float, end: float, enc_move: float):
    """方向合わせで、モーターが回ったか、センサーの値が変わったかを確かめる"""
    if abs(enc_move) < MIN_ENC_MOVE:
        raise RangeSafetyError("MOVE_INPUT(DJIは MOVE_VEL)でモーターが動きません。不感帯より大きくしてください")
    if abs(end - start) < PROBE_MIN_MOVE / 2.0:
        raise RangeSafetyError("回してもセンサーの値が変わりません。配線と MOTOR_CAN_ID を確認してください")


def align_direction(bus, cfg, plan: RangePlan, start: float, lines: list):
    """正の入力でセンサーの値が増えるかを確かめ、逆ならDCモーターの回転方向を反転して確かめ直し、ポテンショ/エンコーダーの比を返す"""
    PROGRESS.set_stage("方向合わせ")
    end, enc_move, speed = probe(bus, cfg, plan, start)
    check_probe(start, end, enc_move)
    if end < start:
        if is_dji(cfg):
            raise RangeSafetyError("DJIモーターで正の指令なのに角度が減りました。ファームウェアを確かめてください")
        ahcan.set_motor_rot_dir(cfg.can_id, 1, bus)
        plan.rot_dir = 1
        lines.append("[方向合わせ] 正のPWMでセンサーの値が減ったので、回転方向を反転しました(rot_dir = 1)")
        start = end
        end, enc_move, speed = probe(bus, cfg, plan, start)
        check_probe(start, end, enc_move)
    if end < start:
        raise RangeSafetyError("回転方向を反転しても、正のPWMでセンサーの値が増えません。配線を確かめてください")
    plan.move_speed = speed
    ratio = 1.0
    if cfg.position_sensor == "potentio":
        ratio = (end - start) / enc_move
    lines.append(f"[方向合わせ] {start:.1f} → {end:.1f}(エンコーダー {enc_move:.1f}°)、比 = {ratio:.5g}")
    return ratio


def set_firmware_limit(bus, cfg, plan: RangePlan, lines: list):
    """方向を合わせたあとに、エンコーダー(DJIは内蔵エンコーダー)の範囲制限をファームウェアに設定する"""
    if cfg.position_sensor == "potentio":
        return
    low, high = plan.firmware()
    ahcan.set_enc_limit(cfg.can_id, low, high, bus)
    time.sleep(LIMIT_WAIT)
    lines.append(f"[範囲] ファームウェアのエンコーダーの範囲制限 {low:.0f}〜{high:.0f}°(停止すると解除されます)")
