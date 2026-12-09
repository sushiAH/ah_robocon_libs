import struct
import time

import can

from ah_python_lib import ah_python_can as ahcan

CURRENT_POS_ADDR = 4
CURRENT_VEL_ADDR = 5
CURRENT_POT_ADDR = 20
REPLY_OFFSET = 4


def open_bus(interface: str, channel: str):
    """CANバスを開く"""
    return can.Bus(interface=interface, channel=channel)


def drain(bus):
    """遅れて届いた返信を読み捨てて、受信キューを空にする"""
    msg = bus.recv(timeout=0.0)
    while msg is not None:
        msg = bus.recv(timeout=0.0)


def decode_reply(msg):
    """返信フレームの4バイトを符号付きint32として読み、1000で割る"""
    if len(msg.data) < 4:
        return None
    return struct.unpack("<i", bytes(msg.data[0:4]))[0] / 1000.0


def read_value(bus, can_id: int, addr: int, timeout: float):
    """現在値の読み出し要求を送り、同じモーターからの返信だけを待って値を返す"""
    drain(bus)
    msg = can.Message(arbitration_id=can_id, data=[addr], is_extended_id=False)
    bus.send(msg)
    deadline = time.monotonic() + timeout
    remain = timeout
    while remain > 0.0:
        reply = bus.recv(timeout=remain)
        if reply is None:
            return None
        if reply.arbitration_id == can_id + REPLY_OFFSET:
            return decode_reply(reply)
        remain = deadline - time.monotonic()
    return None


def send_gains(bus, can_id: int, gains):
    """速度PID(使うときだけ)・位置PIDのゲインと、あれば前送りの係数をモーターに送る"""
    if gains.vel_valid:
        ahcan.set_vel_pid_gain(can_id, gains.vel_kp, gains.vel_ki, gains.vel_kd, bus)
    ahcan.set_pos_pid_gain(can_id, gains.pos_kp, gains.pos_ki, gains.pos_kd, bus)
    if gains.ff is None:
        return
    ahcan.set_ff_gain(can_id, gains.ff.vel_gain, gains.ff.acc_gain, bus)


def stop_motor(bus, can_id: int):
    """停止モードを数回送って、確実に止める"""
    for _ in range(3):
        ahcan.set_stop_mode(can_id, bus)
        time.sleep(0.01)


def send_passive_gains(bus, can_id: int):
    """位置PIDのゲインと前送りを0にして、位置制御モードでも出力が0になるようにする"""
    ahcan.set_pos_pid_gain(can_id, 0.0, 0.0, 0.0, bus)
    ahcan.set_ff_gain(can_id, 0.0, 0.0, bus)


def read_average(bus, can_id: int, addr: int, timeout: float, count: int):
    """現在値を数回読んで平均を返す(1回も読めなければNone)"""
    total = 0.0
    n = 0
    for _ in range(count):
        value = read_value(bus, can_id, addr, timeout)
        if value is not None:
            total += value
            n += 1
        time.sleep(0.005)
    if n == 0:
        return None
    return total / n
