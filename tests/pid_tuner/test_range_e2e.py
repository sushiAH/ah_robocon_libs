import dataclasses
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../../ros2/ah_python_lib_ros_pkg"))
sys.path.insert(0, os.path.join(HERE, "../../tools/pid_tuner"))
from fake_board import FakeBoard
from pid_tuner import make_config, run_tuning
from range_motion import RangeSafetyError

OUTPUT_ROOT = os.path.join(HERE, "result")
MAX_POS_ERROR = 2.0
MAX_OVERSHOOT = 10.0
POT_GEAR = 3.0

DC_VALUES = {"motor_type": "dc", "step_base": 150.0, "step_amplitude": 250.0, "base_seconds": 0.6,
             "step_seconds": 0.8, "max_safe_vel": 3.0, "verify_pos": 90.0, "move_input": 150.0}
DJI_VALUES = {"step_base": 0.0, "step_amplitude": 1000.0, "base_seconds": 0.3, "step_seconds": 1.0,
              "max_safe_vel": 3.0, "verify_vel": 0.5, "verify_pos": 90.0, "move_vel": 0.2}
M2006_VALUES = dict(DJI_VALUES)
M2006_VALUES["step_amplitude"] = 600.0

POT_RANGE = (400.0, 2600.0)

SCENARIOS = {
    "pot_center": {"board": "dc_pot", "values": DC_VALUES, "sensor": "potentio", "range": POT_RANGE,
                   "pot": (1500.0, 1.0), "polarity": 1.0, "hand": 0.0, "travel": 360.0, "error": False},
    "pot_near_high": {"board": "dc_pot", "values": DC_VALUES, "sensor": "potentio", "range": POT_RANGE,
                      "pot": (2450.0, 1.0), "polarity": 1.0, "hand": 0.0, "travel": 360.0, "error": False},
    "pot_small_travel": {"board": "dc_pot", "values": DC_VALUES, "sensor": "potentio", "range": POT_RANGE,
                         "pot": (1500.0, 1.0), "polarity": 1.0, "hand": 0.0, "travel": 60.0, "error": False},
    "pot_too_close": {"board": "dc_pot", "values": DC_VALUES, "sensor": "potentio", "range": POT_RANGE,
                      "pot": (470.0, 1.0), "polarity": 1.0, "hand": 0.0, "travel": 360.0, "error": True},
    "pot_reversed": {"board": "dc_pot", "values": DC_VALUES, "sensor": "potentio", "range": POT_RANGE,
                     "pot": (1500.0, -1.0), "polarity": 1.0, "hand": 0.0, "travel": 360.0, "error": False},
    "enc_dc": {"board": "dc", "values": DC_VALUES, "sensor": "encoder", "range": (0.0, 1500.0),
               "pot": None, "polarity": 1.0, "hand": 750.0, "travel": 360.0, "error": False},
    "enc_dc_reversed": {"board": "dc", "values": DC_VALUES, "sensor": "encoder", "range": (0.0, 1500.0),
                        "pot": None, "polarity": -1.0, "hand": 750.0, "travel": 360.0, "error": False},
    "enc_dc_mirrored": {"board": "dc", "values": DC_VALUES, "sensor": "encoder", "range": (0.0, 1500.0),
                        "pot": None, "polarity": 1.0, "hand": -750.0, "travel": 360.0, "error": False},
    "enc_dc_not_moved": {"board": "dc", "values": DC_VALUES, "sensor": "encoder", "range": (0.0, 1500.0),
                         "pot": None, "polarity": 1.0, "hand": 0.0, "travel": 360.0, "error": True},
    "enc_m3508": {"board": "m3508", "values": DJI_VALUES, "sensor": "encoder", "range": (0.0, 2000.0),
                  "pot": None, "polarity": 1.0, "hand": 1000.0, "travel": 720.0, "error": False},
    "enc_m2006": {"board": "m2006", "values": M2006_VALUES, "sensor": "encoder", "range": (0.0, 1000.0),
                  "pot": None, "polarity": 1.0, "hand": 500.0, "travel": 360.0, "error": False},
}


class HandMover:

    def __init__(self, board: FakeBoard, delta: float):
        """テストで、人のかわりにモーター0の機構を手で動かす"""
        self.board = board
        self.delta = delta

    def move(self, bus, cfg, addr: int):
        """ツールが手で動かすのを待っているあいだに、決めた量だけ動かす"""
        self.board.hand_move(0, self.delta)


def make_scenario_config(name: str, scenario: dict):
    """場面ごとに、仮想CANと範囲の設定を作る"""
    cfg = make_config()
    cfg = dataclasses.replace(cfg, can_interface="virtual", can_channel="range_" + name,
                              output_dir=os.path.join(OUTPUT_ROOT, name), **scenario["values"])
    motor_type = cfg.motor_type
    if scenario["board"] in ("m3508", "m2006"):
        motor_type = scenario["board"]
    low, high = scenario["range"]
    return dataclasses.replace(cfg, motor_type=motor_type, position_sensor=scenario["sensor"], use_range=True,
                               range_min=low, range_max=high, max_test_travel=scenario["travel"],
                               wait_hand_move=True)


def mech_limits(scenario: dict):
    """機構の端を、ツールを起動した位置からの出力軸の角度で返す(範囲の外に出たら壊れたと記録させる)"""
    low, high = scenario["range"]
    if scenario["pot"] is not None:
        offset, sign = scenario["pot"]
        a = (low - offset) * POT_GEAR * sign
        b = (high - offset) * POT_GEAR * sign
        return min(a, b), max(a, b)
    if scenario["hand"] < 0.0:
        return -high, -low
    return low, high


def setup_board(name: str, scenario: dict):
    """模擬ボードを作り、ポテンショ・配線の向き・機構の端を設定して動かし始める"""
    board = FakeBoard("range_" + name, scenario["board"])
    if scenario["pot"] is not None:
        board.set_pot(scenario["pot"][0], scenario["pot"][1])
    board.set_polarity(0, scenario["polarity"])
    low, high = mech_limits(scenario)
    board.set_mech_range(0, low, high)
    board.start()
    return board


def run_scenario(name: str):
    """1つの場面で調整を通しで実行し、中止したか・機構が壊れたか・結果を返す"""
    scenario = SCENARIOS[name]
    cfg = make_scenario_config(name, scenario)
    board = setup_board(name, scenario)
    stopped = False
    metrics = None
    try:
        _, _, metrics = run_tuning(cfg, HandMover(board, scenario["hand"]).move)
    except RangeSafetyError as err:
        print("  中止:", err)
        stopped = True
    finally:
        report = board.mech_report(0)
        board.stop()
    return judge(name, stopped, metrics, report)


def judge(name: str, stopped: bool, metrics, report: tuple):
    """機構の端を超えなかったか、期待どおり中止したか、位置の応答が基準に入ったかを調べる"""
    broken, low, high = report
    print(f"  機構が動いた範囲(端からの角度) {low:.1f}〜{high:.1f}°、壊れた = {broken}")
    if broken:
        return False
    if stopped != SCENARIOS[name]["error"]:
        return False
    if stopped:
        return True
    _, pos = metrics
    if pos is None:
        return False
    print(f"  位置の定常偏差 {pos.steady_error:.3f}、オーバーシュート {pos.overshoot:.2f} %")
    return abs(pos.steady_error) < MAX_POS_ERROR and pos.overshoot < MAX_OVERSHOOT


def main():
    """範囲を決めた調整の場面を全部実行する(引数で場面の名前を指定すればそれだけ実行する)"""
    names = list(SCENARIOS.keys())
    if len(sys.argv) > 1:
        names = sys.argv[1:]
    failures = 0
    for name in names:
        print("=====", name, "=====")
        if run_scenario(name):
            print("PASS", name)
        else:
            print("FAIL", name)
            failures += 1
    print("failures:", failures)
    sys.exit(failures)


if __name__ == "__main__":
    main()
