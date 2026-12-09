import asyncio
import can
import time
import numpy as np
import struct

try:
    from ah_python_lib.can_resend import CONFIG_PERIOD, GOAL_PERIOD, CanResender, send_frame
except ImportError:
    from can_resend import CONFIG_PERIOD, GOAL_PERIOD, CanResender, send_frame

resender = None


def start_resend(bus, goal_period: float = GOAL_PERIOD, config_period: float = CONFIG_PERIOD):
    """送った指令の最新値を覚え、裏で定期的に送り直す(目標値は goal_period、設定は config_period ごと)。読み出し要求は送り直さない"""
    global resender
    stop_resend()
    resender = CanResender(bus, goal_period, config_period)
    resender.start()
    return resender


def stop_resend():
    """送り直しを止める(覚えていた値も捨てる)"""
    global resender
    if resender is None:
        return
    resender.stop()
    resender = None


def send_command(can_id, packet, bus):
    """指令のフレームを送る(送り直しが有効なら、最新の値として覚える)"""
    if resender is None:
        send_frame(bus, can.Message(arbitration_id=can_id, data=packet, is_extended_id=False))
        return
    resender.send_and_remember(bus, can_id, packet)


def send_packet_1byte(can_id, table_addr, data, bus):
    """テーブルアドレスと1バイトの値を2バイトのCANフレームで送信する"""
    packet = [table_addr, data]
    send_command(can_id, packet, bus)


def send_packet_4byte(can_id, table_addr, data, bus):
    """値を1000倍したint32をリトルエンディアンで付けた5バイトのCANフレームで送信する"""
    data_int = int(data * 1000)
    byte1, byte2, byte3, byte4 = from_int32_to_bytes(data_int)
    packet = [table_addr, byte1, byte2, byte3, byte4]
    send_command(can_id, packet, bus)


def from_int32_to_bytes(data):
    """int32をリトルエンディアンの4バイトに分解する"""
    byte4 = (data >> 24) & 0xFF
    byte3 = (data >> 16) & 0xFF
    byte2 = (data >> 8) & 0xFF
    byte1 = (data) & 0xFF

    return (byte1, byte2, byte3, byte4)


def receive_frame(period, bus):
    """返信フレームを1つ受信し、返信元IDと符号付きint32の値を取り出す"""
    recv_msg = bus.recv(timeout=period)

    if recv_msg is None:
        return None, None

    motor_id = (recv_msg.arbitration_id & 0x00F) - 4

    if motor_id < 0 or motor_id > 3:
        return None, None

    recv_data = ((recv_msg.data[3] << 24) | (recv_msg.data[2] << 16) |
                 (recv_msg.data[1] << 8) | (recv_msg.data[0]))

    if (recv_data is None):
        return None, None

    recv_data = struct.pack("<I", recv_data)
    recv_data = struct.unpack("<i", recv_data)[0]

    return recv_msg.arbitration_id - 4, recv_data


def set_stop_mode(can_id, bus):
    """停止モードを設定する"""
    table_addr = 0
    data = 0

    send_packet_1byte(can_id, table_addr, data, bus)


def set_enc_pos_mode(can_id, bus):
    """エンコーダー位置制御モードを設定する"""
    table_addr = 0
    data = 1

    send_packet_1byte(can_id, table_addr, data, bus)


def set_potentio_pos_mode(can_id, bus):
    """ポテンショメーター位置制御モードを設定する"""
    table_addr = 0
    data = 2

    send_packet_1byte(can_id, table_addr, data, bus)


def set_enc_vel_mode(can_id, bus):
    """エンコーダー速度制御モードを設定する"""
    table_addr = 0
    data = 3

    send_packet_1byte(can_id, table_addr, data, bus)


def set_pwm_mode(can_id, bus):
    """PWM直接指令モードを設定する"""
    table_addr = 0
    data = 4

    send_packet_1byte(can_id, table_addr, data, bus)


def set_air_mode(can_id, bus):
    """エア出力モードを設定する"""
    table_addr = 0
    data = 5

    send_packet_1byte(can_id, table_addr, data, bus)


def set_goal_pos(can_id, data, bus):
    """目標位置[deg]を送信する"""
    table_addr = 1
    send_packet_4byte(can_id, table_addr, data, bus)


def set_goal_vel(can_id, data, bus):
    """目標速度[rps]を送信する"""
    table_addr = 2
    send_packet_4byte(can_id, table_addr, data, bus)


def set_goal_pwm(can_id, data, bus):
    """目標PWMを送信する"""
    table_addr = 3
    send_packet_4byte(can_id, table_addr, data, bus)


def set_current_mode(can_id, bus):
    """DJIモーターを電流直接指令モードにする(DCモーター版のPWMモードと同じ番号)"""
    set_pwm_mode(can_id, bus)


def set_goal_current(can_id, data, bus):
    """DJIモーターのESC電流指令値(M3508は±16384、M2006は±10000)を送信する"""
    set_goal_pwm(can_id, data, bus)


def set_air(can_id, data, bus):
    """エア出力のON/OFFを送信する"""
    table_addr = 12
    send_packet_1byte(can_id, table_addr, data, bus)


def set_motor_rot_dir(can_id, data, bus):
    """モーターの回転方向設定を送信する"""
    table_addr = 13
    send_packet_1byte(can_id, table_addr, data, bus)


def set_profile_vel(can_id, data, bus):
    """台形プロファイルの最大速度[deg/s]を送信する"""
    table_addr = 14
    send_packet_4byte(can_id, table_addr, data, bus)


def set_profile_accel(can_id, data, bus):
    """台形プロファイルの最大加速度[deg/s^2]を送信する"""
    table_addr = 15
    send_packet_4byte(can_id, table_addr, data, bus)


def set_pos_pid_gain(can_id, p_gain, i_gain, d_gain, bus):
    """位置PIDのP・I・Dゲインを3フレームで送信する"""
    send_packet_4byte(can_id, 6, p_gain, bus)
    send_packet_4byte(can_id, 7, i_gain, bus)
    send_packet_4byte(can_id, 8, d_gain, bus)


def set_vel_pid_gain(can_id, p_gain, i_gain, d_gain, bus):
    """速度PIDのP・I・Dゲインを3フレームで送信する"""
    send_packet_4byte(can_id, 9, p_gain, bus)
    send_packet_4byte(can_id, 10, i_gain, bus)
    send_packet_4byte(can_id, 11, d_gain, bus)


def set_ff_gain(can_id, vel_gain, acc_gain, bus):
    """DCモーター版の前送り(速度[PWM/rps]・加速度[PWM/(rps/s)])を2フレームで送信する"""
    send_packet_4byte(can_id, 16, vel_gain, bus)
    send_packet_4byte(can_id, 17, acc_gain, bus)


def set_pot_limit(can_id, min_angle, max_angle, bus):
    """DCモーター版のポテンショの範囲制限[deg]を送信する(この角度に達したら、さらに進む向きの出力を0にする)"""
    send_packet_4byte(can_id, 18, min_angle, bus)
    send_packet_4byte(can_id, 19, max_angle, bus)


def set_enc_limit(can_id, min_angle, max_angle, bus):
    """エンコーダー(DJIは内蔵エンコーダー)の範囲制限[deg]を送信する(停止モードに入ると解除されるので、停止のあとに送る)"""
    send_packet_4byte(can_id, 21, min_angle, bus)
    send_packet_4byte(can_id, 22, max_angle, bus)


def send_read_pot_instruction(can_id, bus):
    """ポテンショの角度の読み出し要求を送信する"""
    packet = [20]
    msg = can.Message(arbitration_id=can_id, data=packet, is_extended_id=False)
    send_frame(bus, msg)


def read_pot(can_id, bus):
    """ポテンショの角度の読み出し要求を送り、1ms以内の返信を1000で割って返す(範囲制限が有効なときに読める)"""
    send_read_pot_instruction(can_id, bus)
    motor_id, recv_data = receive_frame(0.001, bus)
    if motor_id != can_id:
        return None, None
    return motor_id, recv_data / 1000.0


def send_read_pos_instruction(can_id, bus):
    """現在位置の読み出し要求を送信する"""
    current_pos_table_addr = 4

    packet = [current_pos_table_addr]
    msg = can.Message(arbitration_id=can_id, data=packet, is_extended_id=False)
    send_frame(bus, msg)


def send_read_vel_instruction(can_id, bus):
    """現在速度の読み出し要求を送信する"""
    current_vel_table_addr = 5

    packet = [current_vel_table_addr]
    msg = can.Message(arbitration_id=can_id, data=packet, is_extended_id=False)
    send_frame(bus, msg)


def read_pos(can_id, bus):
    """現在位置の読み出し要求を送り、1ms以内の返信を1000で割って返す"""
    send_read_pos_instruction(can_id, bus)
    motor_id, recv_data = receive_frame(0.001, bus)
    if motor_id != can_id:

        return None, None
    return motor_id, recv_data / 1000.0


def read_vel(can_id, bus):
    """現在速度の読み出し要求を送り、1ms以内の返信を1000で割って返す"""
    send_read_vel_instruction(can_id, bus)
    motor_id, recv_data = receive_frame(0.001, bus)
    if motor_id != can_id:
        return None, None

    return motor_id, recv_data / 1000.0
