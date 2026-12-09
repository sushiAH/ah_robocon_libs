import time
from dataclasses import dataclass

from ah_python_lib import ah_python_can as ahcan
from can_io import CURRENT_POS_ADDR, CURRENT_POT_ADDR, read_average, read_value
from experiment import MODE_SWITCH_WAIT, wait_until_still
from progress import check_cancel

POSITION_READ_COUNT = 5
MOVE_TOLERANCE = 5.0
MOVE_ATTEMPTS = 4
MOVE_TIME_RATIO = 3.0
MOVE_TIME_EXTRA = 1.0
MOVE_TIMEOUT_DEFAULT = 10.0
DJI_BRAKE_VEL_GAINS = (8.0, 300.0, 0.0)


class RangeSafetyError(Exception):
    pass


@dataclass
class RangePlan:
    addr: int
    safe_min: float
    safe_max: float
    margin: float
    move_speed: float = 0.0
    rot_dir: int = 0

    def planned(self):
        """試験で動かす範囲(絶対に超えてはいけない範囲から、止まるまでの余裕を引いた範囲)を返す"""
        return self.safe_min + self.margin, self.safe_max - self.margin

    def firmware(self):
        """ファームウェアに設定する範囲制限(絶対に超えてはいけない範囲の手前、余裕の半分の位置)を返す"""
        half = self.margin / 2.0
        return self.safe_min + half, self.safe_max - half


def sensor_addr(cfg):
    """範囲を判定するセンサーの読み出しアドレス(ポテンショは20、エンコーダーとDJIは4)を返す"""
    if cfg.position_sensor == "potentio":
        return CURRENT_POT_ADDR
    return CURRENT_POS_ADDR


def is_dji(cfg):
    """DJIモーターかを返す"""
    return cfg.motor_type != "dc"


def read_position(bus, cfg, addr: int):
    """センサーの位置を数回の平均で読む(読めなければ中止する)"""
    value = read_average(bus, cfg.can_id, addr, cfg.read_timeout, POSITION_READ_COUNT)
    if value is None:
        raise RangeSafetyError("センサーの位置が読めません。配線と MOTOR_CAN_ID、ファームウェアの版を確かめてください")
    return value


def drive(bus, cfg, sign: float):
    """小さい入力で sign の向きに動かす(DCはPWMモードのPWM、DJIは速度制御の目標速度)"""
    if is_dji(cfg):
        ahcan.set_goal_vel(cfg.can_id, sign * cfg.move_vel, bus)
        return
    ahcan.set_goal_pwm(cfg.can_id, sign * cfg.move_input, bus)


def start_drive(bus, cfg):
    """小さく動かすためのモードに入る(DCはPWMモード、DJIは速度制御)"""
    if is_dji(cfg):
        ahcan.set_goal_vel(cfg.can_id, 0.0, bus)
        ahcan.set_enc_vel_mode(cfg.can_id, bus)
    else:
        ahcan.set_goal_pwm(cfg.can_id, 0.0, bus)
        ahcan.set_pwm_mode(cfg.can_id, bus)
    time.sleep(MODE_SWITCH_WAIT)


def brake(bus, cfg):
    """停止モードを使わずに止める(DCはPWM 0でブレーキ、DJIは速度制御で目標速度0)。原点と範囲制限は保たれる"""
    if is_dji(cfg):
        ahcan.set_goal_vel(cfg.can_id, 0.0, bus)
        ahcan.set_enc_vel_mode(cfg.can_id, bus)
        return wait_until_still(bus, cfg, ahcan.set_goal_vel, 0.0)
    ahcan.set_goal_pwm(cfg.can_id, 0.0, bus)
    ahcan.set_pwm_mode(cfg.can_id, bus)
    return wait_until_still(bus, cfg, ahcan.set_goal_pwm, 0.0)


def check_planned(pos: float, plan: RangePlan):
    """位置が試験で動かす範囲を出ていたら、止めてから中止する"""
    low, high = plan.planned()
    if low <= pos <= high:
        return
    raise RangeSafetyError(f"位置 {pos:.1f} が試験で動かす範囲 {low:.1f}〜{high:.1f} の外に出ました")


def drive_until(bus, cfg, plan: RangePlan, sign: float, stop_at: float, timeout: float):
    """sign の向きに、位置が stop_at を越えるか範囲を出るか時間切れになるまで動かし、最後に読めた位置を返す"""
    low, high = plan.planned()
    begin = time.monotonic()
    pos = None
    while time.monotonic() - begin < timeout:
        check_cancel()
        drive(bus, cfg, sign)
        value = read_value(bus, cfg.can_id, plan.addr, cfg.read_timeout)
        if value is not None:
            pos = value
        if pos is not None and (sign * (pos - stop_at) >= 0.0 or pos < low or pos > high):
            break
        time.sleep(cfg.sample_period)
    return pos


def calc_move_timeout(plan: RangePlan, distance: float):
    """方向合わせで測った速さから、distance 動くのにかかる時間の上限を決める"""
    if plan.move_speed <= 0.0:
        return MOVE_TIMEOUT_DEFAULT
    return abs(distance) / plan.move_speed * MOVE_TIME_RATIO + MOVE_TIME_EXTRA


def move_once(bus, cfg, plan: RangePlan, target: float, pos: float):
    """目標の手前(許容幅の半分)まで小さい入力で動かし、ブレーキで止めてから位置を返す"""
    sign = 1.0
    if target < pos:
        sign = -1.0
    stop_at = target - sign * MOVE_TOLERANCE / 2.0
    start_drive(bus, cfg)
    drive_until(bus, cfg, plan, sign, stop_at, calc_move_timeout(plan, target - pos))
    brake(bus, cfg)
    pos = read_position(bus, cfg, plan.addr)
    check_planned(pos, plan)
    return pos


def move_to(bus, cfg, plan: RangePlan, target: float):
    """ゲインがなくても動かせる小さい入力で、目標の位置(許容幅 MOVE_TOLERANCE)まで動かす"""
    pos = read_position(bus, cfg, plan.addr)
    for _ in range(MOVE_ATTEMPTS):
        if abs(target - pos) <= MOVE_TOLERANCE:
            return pos
        pos = move_once(bus, cfg, plan, target, pos)
    return pos
