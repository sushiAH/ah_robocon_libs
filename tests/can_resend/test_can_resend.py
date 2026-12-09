import os
import sys
import threading
import time

import can

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "../../ros2/ah_python_lib_ros_pkg"))
from ah_python_lib import ah_python_can as ahcan
from ah_python_lib import can_resend

MOTOR = 0x010
IMMEDIATE_LIMIT = 0.005
GOAL_RATE_MIN = 17
GOAL_RATE_MAX = 22
CONFIG_RATE_MIN = 1
CONFIG_RATE_MAX = 3
MANY_MOTORS = 48
RACE_COUNT = 300


class Listener(threading.Thread):

    def __init__(self, channel: str):
        """同じ仮想CANにつないで、届いたフレームを時刻つきで記録する(ESP32のかわり)"""
        super().__init__(daemon=True)
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.frames = []
        self.lock = threading.Lock()
        self.running = True

    def run(self):
        """フレームを受け取り続ける"""
        while self.running:
            msg = self.bus.recv(timeout=0.01)
            if msg is None:
                continue
            with self.lock:
                self.frames.append((time.monotonic(), msg.arbitration_id, list(msg.data)))

    def count(self, can_id: int, addr: int, since: float):
        """since 以降に届いた、指定したモーター・アドレスのフレーム数を返す"""
        n = 0
        with self.lock:
            for stamp, frame_id, data in self.frames:
                if stamp >= since and frame_id == can_id and data[0] == addr:
                    n += 1
        return n

    def last_data(self, can_id: int, addr: int):
        """指定したモーター・アドレスの、最後に届いたフレームの中身を返す"""
        found = None
        with self.lock:
            for _, frame_id, data in self.frames:
                if frame_id == can_id and data[0] == addr:
                    found = data
        return found

    def first_time(self, can_id: int, addr: int, since: float):
        """since 以降で最初に届いた、指定したモーター・アドレスのフレームの時刻を返す"""
        with self.lock:
            for stamp, frame_id, data in self.frames:
                if stamp >= since and frame_id == can_id and data[0] == addr:
                    return stamp
        return None

    def max_per_window(self, since: float, window: float):
        """since 以降で、window 秒の間に届いたフレーム数の最大を返す(バスに一度に出る量)"""
        stamps = []
        with self.lock:
            for stamp, _, _ in self.frames:
                if stamp >= since:
                    stamps.append(stamp)
        best = 0
        for i in range(len(stamps)):
            n = 0
            for j in range(i, len(stamps)):
                if stamps[j] - stamps[i] < window:
                    n += 1
            best = max(best, n)
        return best

    def stop(self):
        """受信を止めてバスを閉じる"""
        self.running = False
        self.join()
        self.bus.shutdown()


def open_pair(name: str):
    """PC側のバスと、受け取る側を開く"""
    listener = Listener("resend_" + name)
    listener.start()
    bus = can.Bus(interface="virtual", channel="resend_" + name)
    return bus, listener


def close_pair(bus, listener):
    """送り直しを止め、両方を閉じる"""
    ahcan.stop_resend()
    bus.shutdown()
    listener.stop()


def test_immediate():
    """送り直しを有効にしても、新しい指令はその場で送られるか(遅れが増えないか)"""
    bus, listener = open_pair("immediate")
    ahcan.start_resend(bus)
    worst = 0.0
    for i in range(20):
        t0 = time.monotonic()
        ahcan.set_goal_vel(MOTOR, 0.1 * i, bus)
        time.sleep(0.02)
        arrived = listener.first_time(MOTOR, 2, t0)
        if arrived is None:
            worst = 1.0
            continue
        worst = max(worst, arrived - t0)
    close_pair(bus, listener)
    print(f"  新しい指令が届くまでの最大 {worst * 1000:.2f} ms")
    return worst < IMMEDIATE_LIMIT


def test_rates():
    """1回だけ送った目標は約20回/秒、設定は約1回/秒で送り直されるか"""
    bus, listener = open_pair("rates")
    ahcan.start_resend(bus)
    ahcan.set_enc_vel_mode(MOTOR, bus)
    ahcan.set_vel_pid_gain(MOTOR, 1.0, 2.0, 0.0, bus)
    ahcan.set_goal_vel(MOTOR, 1.0, bus)
    t0 = time.monotonic()
    time.sleep(2.0)
    goal = listener.count(MOTOR, 2, t0) / 2.0
    mode = listener.count(MOTOR, 0, t0) / 2.0
    gain = listener.count(MOTOR, 9, t0) / 2.0
    close_pair(bus, listener)
    print(f"  目標 {goal:.1f} 回/秒、モード {mode:.1f} 回/秒、ゲイン {gain:.1f} 回/秒")
    return GOAL_RATE_MIN <= goal <= GOAL_RATE_MAX and CONFIG_RATE_MIN <= mode <= CONFIG_RATE_MAX and CONFIG_RATE_MIN <= gain <= CONFIG_RATE_MAX


def test_no_extra_when_node_sends():
    """ノード自身が50 Hzで目標を送っているときは、送り直しを足さないか(バスの使用量が増えないか)"""
    bus, listener = open_pair("no_extra")
    ahcan.start_resend(bus)
    t0 = time.monotonic()
    sent = 0
    while time.monotonic() - t0 < 1.0:
        ahcan.set_goal_vel(MOTOR, 1.0, bus)
        sent += 1
        time.sleep(0.02)
    time.sleep(0.01)
    arrived = listener.count(MOTOR, 2, t0)
    resender = ahcan.resender
    resent = resender.resent
    close_pair(bus, listener)
    print(f"  ノードが送った {sent}、届いた {arrived}、送り直した {resent}")
    return resent <= 2 and arrived <= sent + 2


def test_stop_forgets_goals():
    """停止モードにしたモーターの目標は送り直さず、停止モードだけを送り直すか"""
    bus, listener = open_pair("stop")
    ahcan.start_resend(bus)
    ahcan.set_enc_vel_mode(MOTOR, bus)
    ahcan.set_goal_vel(MOTOR, 1.0, bus)
    time.sleep(0.2)
    ahcan.set_stop_mode(MOTOR, bus)
    t0 = time.monotonic()
    time.sleep(1.5)
    goal_after = listener.count(MOTOR, 2, t0)
    mode = listener.last_data(MOTOR, 0)
    close_pair(bus, listener)
    print(f"  停止のあとの目標の送り直し {goal_after} 回、最後のモード {mode}")
    return goal_after == 0 and mode == [0, 0]


def test_enc_limit_not_resent():
    """エンコーダーの範囲制限(21・22)は、停止で原点が変わるので送り直さないか"""
    bus, listener = open_pair("limit")
    ahcan.start_resend(bus)
    t0 = time.monotonic()
    ahcan.set_enc_limit(MOTOR, -10.0, 100.0, bus)
    ahcan.set_pot_limit(MOTOR, 300.0, 3000.0, bus)
    time.sleep(2.2)
    enc = listener.count(MOTOR, 21, t0)
    pot = listener.count(MOTOR, 18, t0)
    close_pair(bus, listener)
    print(f"  エンコーダーの範囲制限 {enc} 回(1回だけのはず)、ポテンショの範囲制限 {pot} 回(送り直す)")
    return enc == 1 and pot >= 2


def test_burst_limit():
    """多くの設定を一度に送っても、送り直しは10 msあたり8フレームまでに抑えられるか(バスが詰まらないか)"""
    bus, listener = open_pair("burst")
    ahcan.start_resend(bus)
    for i in range(MANY_MOTORS):
        ahcan.set_vel_pid_gain(0x100 + i, 1.0, 2.0, 0.0, bus)
    t0 = time.monotonic() + 0.5
    time.sleep(2.5)
    burst = listener.max_per_window(t0, 0.01)
    total = listener.count(0x100, 9, t0)
    close_pair(bus, listener)
    print(f"  {MANY_MOTORS * 3} 個の設定の送り直しで、10 msあたり最大 {burst} フレーム。1台目のゲインPは {total} 回")
    return burst <= can_resend.MAX_FRAMES_PER_TICK + 2 and total >= 1


def hammer(bus):
    """別のスレッドから、短い間隔で目標を変え続ける(最後は 99.0)"""
    for i in range(RACE_COUNT):
        ahcan.set_goal_vel(MOTOR, float(i % 7), bus)
        time.sleep(0.0005)
    ahcan.set_goal_vel(MOTOR, 99.0, bus)


def test_latest_wins():
    """送り直しと新しい指令が重なっても、最後に届くのは必ず最新の値か"""
    bus, listener = open_pair("race")
    ahcan.start_resend(bus, 0.001, 1.0)
    worker = threading.Thread(target=hammer, args=(bus,))
    worker.start()
    worker.join()
    time.sleep(0.3)
    last = listener.last_data(MOTOR, 2)
    close_pair(bus, listener)
    expect = [2, 0xB8, 0x82, 0x01, 0x00]
    print(f"  最後に届いた目標 {last}(99.0 = {expect})")
    return last == expect


def test_disabled():
    """start_resend を呼ばなければ、今までどおり1回だけ送るか"""
    bus, listener = open_pair("disabled")
    t0 = time.monotonic()
    ahcan.set_goal_vel(MOTOR, 1.0, bus)
    time.sleep(0.5)
    n = listener.count(MOTOR, 2, t0)
    close_pair(bus, listener)
    print(f"  届いた目標 {n} 回")
    return n == 1


TESTS = [
    ("新しい指令はすぐ送る", test_immediate),
    ("送り直しの周期", test_rates),
    ("ノードが送っているときは足さない", test_no_extra_when_node_sends),
    ("停止したら目標を忘れる", test_stop_forgets_goals),
    ("エンコーダーの範囲制限は送り直さない", test_enc_limit_not_resent),
    ("一度に出す量の上限", test_burst_limit),
    ("最新の値が最後に届く", test_latest_wins),
    ("無効なら今までどおり", test_disabled),
]


def main():
    """すべてのテストを実行して、失敗数を返す"""
    failures = 0
    for name, func in TESTS:
        print("=====", name, "=====")
        if func():
            print("PASS", name)
        else:
            print("FAIL", name)
            failures += 1
    print("failures:", failures)
    sys.exit(failures)


if __name__ == "__main__":
    main()
