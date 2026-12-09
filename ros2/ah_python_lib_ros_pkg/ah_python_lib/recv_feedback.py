import serial
import time
import struct
import numpy as np


def calc_checksum(packet_data):
    """バイト列全体の排他的論理和を計算する"""
    checksum_val = 0
    for i in range(0, len(packet_data)):
        checksum_val ^= packet_data[i]
    return checksum_val


def receive_packet(struct_format, ser):
    """ヘッダ0xAAから1パケット読み、チェックサムを確かめて構造体フォーマットで展開する"""
    HEADER = 0xAA

    packet_len = struct.calcsize(struct_format)

    recv_header = ser.read(1)
    if len(recv_header) < 1:
        return None
    if recv_header[0] != HEADER:
        print("headerが誤っています", recv_header[0])
        return None

    remaining_data_len = packet_len - 1
    remaining_data = ser.read(remaining_data_len)

    if len(remaining_data) < remaining_data_len:
        print("データ長が短いです")
        return None

    full_packet_bin = recv_header + remaining_data

    checksum_val = calc_checksum(full_packet_bin)
    if checksum_val != 0:
        print("チェックサムが正しくありません", checksum_val)
        return None

    packet = struct.unpack(struct_format, full_packet_bin)

    return packet
