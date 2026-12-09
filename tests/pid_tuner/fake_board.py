import ctypes
import os
import random
import shutil
import tempfile
import threading
import time

import can

LIB_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "libboard_sim.so")
BOARD_TYPE = {"dc": 0, "m3508": 1, "m2006": 2, "dc_pot": 3}
RECV_TIMEOUT = 0.0005
HAND_STEP_DEG = 2.0
HAND_STEP_SECONDS = 0.005


def load_private_lib():
    """ボードごとに別の状態を持てるよう、共有ライブラリを一時ファイルにコピーして読み込む"""
    folder = tempfile.mkdtemp(prefix="board_sim_")
    path = os.path.join(folder, "libboard_sim.so")
    shutil.copyfile(LIB_PATH, path)
    lib = ctypes.CDLL(path)
    lib.sim_set_pot.argtypes = [ctypes.c_float, ctypes.c_float]
    lib.sim_set_pot_n.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float]
    lib.sim_pot_angle.restype = ctypes.c_float
    lib.sim_pot_min_seen.restype = ctypes.c_float
    lib.sim_pot_max_seen.restype = ctypes.c_float
    lib.sim_set_board_id.argtypes = [ctypes.c_uint32]
    lib.sim_set_polarity.argtypes = [ctypes.c_int, ctypes.c_float]
    lib.sim_set_mech_range.argtypes = [ctypes.c_int, ctypes.c_float, ctypes.c_float]
    lib.sim_hand_move.argtypes = [ctypes.c_int, ctypes.c_float]
    lib.sim_set_battery.argtypes = [ctypes.c_float]
    return lib, folder


class FakeBoard(threading.Thread):

    def __init__(self, channel: str, motor_type: str, board_id: int = 0x010, drop_rate: float = 0.0):
        """仮想CANにつながったESP32のかわりに、ファームウェアの処理と4つのモーターを実時間で動かす"""
        super().__init__(daemon=True)
        self.lib, self.folder = load_private_lib()
        self.motor_type = motor_type
        self.board_id = board_id
        self.lib.sim_init(BOARD_TYPE[motor_type])
        self.lib.sim_set_board_id(board_id)
        self.bus = can.Bus(interface="virtual", channel=channel)
        self.lock = threading.Lock()
        self.running = True
        self.drop_rate = drop_rate
        self.rng = random.Random(board_id)
        self.received = 0
        self.dropped = 0

    def is_dropped(self):
        """drop_rate の確率で、受け取ったフレームを捨てる(通信の取りこぼしの模擬)"""
        if self.drop_rate <= 0.0:
            return False
        return self.rng.random() < self.drop_rate

    def handle(self, msg):
        """1フレームをファームウェアの受信処理に渡し、返信があれば送る"""
        self.received += 1
        if self.is_dropped():
            self.dropped += 1
            return
        data = (ctypes.c_uint8 * 8)(*msg.data)
        rid = ctypes.c_uint32(0)
        rval = ctypes.c_int32(0)
        with self.lock:
            need = self.lib.sim_handle(msg.arbitration_id, data, len(msg.data), ctypes.byref(rid),
                                       ctypes.byref(rval))
        if not need:
            return
        payload = rval.value.to_bytes(4, "little", signed=True)
        self.bus.send(can.Message(arbitration_id=rid.value, data=payload, is_extended_id=False))

    def run(self):
        """受信と、経過時間ぶんのシミュレーションを繰り返す"""
        last = time.monotonic()
        while self.running:
            msg = self.bus.recv(timeout=RECV_TIMEOUT)
            if msg is not None:
                self.handle(msg)
            steps = int((time.monotonic() - last) * 1000)
            if steps > 0:
                with self.lock:
                    self.lib.sim_step(steps)
                last += steps / 1000.0

    def set_pot(self, offset: float, sign: float):
        """モーター0をポテンショ付きにして、初期角度と向きを設定する"""
        with self.lock:
            self.lib.sim_init(BOARD_TYPE["dc_pot"])
            self.lib.sim_set_pot(offset, sign)

    def set_pot_n(self, motor: int, offset: float, sign: float):
        """指定したモーターのポテンショの初期角度と向きを設定する"""
        with self.lock:
            self.lib.sim_set_pot_n(motor, offset, sign)

    def set_driver(self, motor: int, driver: int):
        """指定したモーターのドライバの種類(0:Cytron、1:IBT-2)を設定する"""
        with self.lock:
            self.lib.sim_set_driver(motor, driver)

    def set_polarity(self, motor: int, polarity: float):
        """指定したモーターの配線の向き(1:そのまま、-1:モーターの線が逆)を設定する"""
        with self.lock:
            self.lib.sim_set_polarity(motor, polarity)

    def pot_report(self):
        """モーター0のポテンショが壊れたか、動いた範囲の最小・最大を返す"""
        return self.pot_report_n(0)

    def pot_report_n(self, motor: int):
        """指定したモーターのポテンショが壊れたか、動いた範囲の最小・最大を返す"""
        low = ctypes.c_float(0.0)
        high = ctypes.c_float(0.0)
        with self.lock:
            broken = self.lib.sim_pot_report_n(motor, ctypes.byref(low), ctypes.byref(high))
        return broken, low.value, high.value

    def true_state(self, motor: int):
        """モーターの本当の出力軸の角度[deg]と速度[rps]を返す"""
        pos = ctypes.c_float(0.0)
        vel = ctypes.c_float(0.0)
        with self.lock:
            self.lib.sim_true_state(motor, ctypes.byref(pos), ctypes.byref(vel))
        return pos.value, vel.value

    def set_mech_range(self, motor: int, low: float, high: float):
        """指定したモーターの機構の端を、今の本当の角度からの相対[deg]で設定する(超えたら壊れたと記録する)"""
        with self.lock:
            self.lib.sim_set_mech_range(motor, low, high)

    def mech_report(self, motor: int):
        """指定したモーターの機構が壊れたか、端を設定したときからの動いた範囲の最小・最大を返す"""
        low = ctypes.c_float(0.0)
        high = ctypes.c_float(0.0)
        with self.lock:
            broken = self.lib.sim_mech_report(motor, ctypes.byref(low), ctypes.byref(high))
        return broken, low.value, high.value

    def hand_move(self, motor: int, delta: float):
        """人が手で回すように、出力軸を少しずつ delta[deg] 回す"""
        steps = int(abs(delta) / HAND_STEP_DEG) + 1
        for _ in range(steps):
            with self.lock:
                self.lib.sim_hand_move(motor, delta / steps)
            time.sleep(HAND_STEP_SECONDS)

    def ff_gains(self, motor: int):
        """指定したモーターの前送りの係数(速度・加速度)を返す"""
        vel = ctypes.c_float(0.0)
        acc = ctypes.c_float(0.0)
        with self.lock:
            self.lib.sim_ff_gains(motor, ctypes.byref(vel), ctypes.byref(acc))
        return vel.value, acc.value

    def set_battery(self, volt: float):
        """DCモーターの電源電圧[V]を変える"""
        with self.lock:
            self.lib.sim_set_battery(volt)

    def stop(self):
        """スレッドを止めてバスを閉じ、一時ファイルを消す"""
        self.running = False
        self.join()
        self.bus.shutdown()
        shutil.rmtree(self.folder, ignore_errors=True)
