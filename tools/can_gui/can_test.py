#!/usr/bin/env python3
import asyncio
import can
import time
import numpy as np
import struct

import atexit

import os
import sys

target_dir = os.path.abspath("/home/aratahorie/ah_python_libraries")
sys.path.append(target_dir)
from ah_python_can import *


bus = can.interface.Bus(bustype="socketcan",
                        channel="can0",
                        asynchronous=True,
                        bitrate=1000000)

id = 0x020

recv_data_array = [0, 0, 0, 0]


async def send(bus, period):
    """目標位置4000と0を1秒ごとに交互に送り続ける"""
    while 1:
        set_goal_pos(id, 4000, bus)
        time.sleep(1.0)
        set_goal_pos(id, 0, bus)
        time.sleep(1.0)


        await asyncio.sleep(period)


async def receive_frame_task(bus, period):
    """現在位置を読み出して表示し続ける"""
    while 1:
        motor_id, recv_data = read_pos(id, bus)
        if (recv_data is not None):
            print(recv_data)

        await asyncio.sleep(period)


async def main_1():
    """送信タスクと受信タスクを並行実行する"""
    await asyncio.gather(send(bus, 0.01), receive_frame_task(bus, 0.001))


def stop():
    """終了時に停止モードを送る"""
    set_stop_mode(id, bus)


atexit.register(stop)

asyncio.run(main_1())
