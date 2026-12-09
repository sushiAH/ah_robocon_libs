import threading
import time
from dataclasses import dataclass

import can

MODE_ADDR = 0
STOP_MODE = 0
GOAL_ADDRS = (1, 2, 3)
NO_RESEND_ADDRS = (21, 22)
GOAL_PERIOD = 0.05
CONFIG_PERIOD = 1.0
TICK = 0.01
MAX_FRAMES_PER_TICK = 8

SEND_LOCK = threading.Lock()


@dataclass
class ResendEntry:
    can_id: int
    data: list
    period: float
    last_sent: float


def send_frame(bus, msg):
    """複数のスレッドから同じバスに送っても混ざらないよう、ロックを取って1フレーム送る"""
    with SEND_LOCK:
        bus.send(msg)


def is_goal(addr: int):
    """目標値(位置・速度・PWM)のアドレスかを返す"""
    return addr in GOAL_ADDRS


class CanResender:

    def __init__(self, bus, goal_period: float, config_period: float):
        """モーターごと・アドレスごとの最新の値を覚え、裏のスレッドで定期的に送り直す"""
        self.bus = bus
        self.goal_period = goal_period
        self.config_period = config_period
        self.entries = {}
        self.lock = threading.Lock()
        self.running = False
        self.thread = None
        self.resent = 0
        self.errors = 0

    def period_of(self, addr: int):
        """アドレスの種類に応じた送り直しの周期を返す(目標値は速く、設定はゆっくり)"""
        if is_goal(addr):
            return self.goal_period
        return self.config_period

    def forget_goals(self, can_id: int):
        """停止モードにしたモーターの目標値を忘れる(ファームウェアも停止で目標を0に戻すので、古い目標を送り直さない)"""
        for addr in GOAL_ADDRS:
            self.entries.pop((can_id, addr), None)

    def remember(self, can_id: int, data: list):
        """フレームの中身を最新の値として覚える(ロックを取ってから呼ぶ。範囲制限21・22は、停止で原点が変わるので覚えない)"""
        addr = data[0]
        if addr in NO_RESEND_ADDRS:
            return
        if addr == MODE_ADDR and data[1] == STOP_MODE:
            self.forget_goals(can_id)
        self.entries[(can_id, addr)] = ResendEntry(can_id, list(data), self.period_of(addr), time.monotonic())

    def send_and_remember(self, bus, can_id: int, data: list):
        """呼び出し側の指令をすぐ送り、同時に最新の値として覚える(送り直しと順番が入れ替わらないよう、まとめてロックする)"""
        msg = can.Message(arbitration_id=can_id, data=data, is_extended_id=False)
        with self.lock:
            self.remember(can_id, data)
            send_frame(bus, msg)

    def collect_due(self, now: float, goal_first: bool, due: list):
        """送り直す時刻になった値を、1回あたりの上限まで due に足す(goal_first なら目標値だけ、でなければ設定だけ)"""
        for key in self.entries:
            if len(due) >= MAX_FRAMES_PER_TICK:
                return
            entry = self.entries[key]
            if is_goal(entry.data[0]) != goal_first:
                continue
            if now - entry.last_sent >= entry.period:
                due.append(entry)

    def due_entries(self, now: float):
        """送り直す値を、目標値を先に、1回あたり MAX_FRAMES_PER_TICK 個まで選ぶ"""
        due = []
        with self.lock:
            self.collect_due(now, True, due)
            self.collect_due(now, False, due)
        return due

    def resend(self, entry: ResendEntry, now: float):
        """1つの値を送り直す(その間に新しい値が送られていたら送らない。送れなかったら数えるだけで、次の機会にまた送る)"""
        msg = can.Message(arbitration_id=entry.can_id, data=entry.data, is_extended_id=False)
        with self.lock:
            if self.entries.get((entry.can_id, entry.data[0])) is not entry:
                return
            try:
                send_frame(self.bus, msg)
            except can.CanError:
                self.errors += 1
                return
            entry.last_sent = now
            self.resent += 1

    def run(self):
        """TICK ごとに、送り直す時刻になった値を送る"""
        while self.running:
            now = time.monotonic()
            for entry in self.due_entries(now):
                self.resend(entry, now)
            time.sleep(TICK)

    def start(self):
        """送り直しのスレッドを始める(プログラムが終わると一緒に終わる)"""
        self.running = True
        self.thread = threading.Thread(target=self.run, daemon=True)
        self.thread.start()

    def stop(self):
        """送り直しのスレッドを止める"""
        self.running = False
        if self.thread is not None:
            self.thread.join()
            self.thread = None
