import os
import struct
import threading
from dynamixel_sdk import *

MY_DXL = "X_SERIES"

if MY_DXL == "X_SERIES" or MY_DXL == "MX_SERIES":
    ADDR_TORQUE_ENABLE = 64
    ADDR_GOAL_POSITION = 116
    ADDR_GOAL_VELOCITY = 104
    ADDR_PRESENT_POSITION = 132
    ADDR_PRESENT_VELOCITY = 128
    ADDR_POS_P_GAIN = 84
    ADDR_GOAL_PWM = 100
    ADDR_CHANGE_MODE = 11
    ADDR_ID = 8
    ADDR_PROFILE_ACCELERATION = 108
    ADDR_PROFILE_VEL = 112

    DXL_MINIMUM_POSITION_VALUE = (
        0
    )
    DXL_MAXIMUM_POSITION_VALUE = (
        4095
    )
    BAUDRATE = 115200

    LEN_GOAL_POSITION = 4
    LEN_GOAL_VELOCITY = 4
    LEN_TORQUE_ENABLE = 1

elif MY_DXL == "PRO_SERIES":
    ADDR_TORQUE_ENABLE = 562
    ADDR_GOAL_POSITION = 596
    ADDR_PRESENT_POSITION = 611
    DXL_MINIMUM_POSITION_VALUE = (
        -150000)
    DXL_MAXIMUM_POSITION_VALUE = (
        150000
    )
    BAUDRATE = 57600
elif MY_DXL == "P_SERIES" or MY_DXL == "PRO_A_SERIES":
    ADDR_TORQUE_ENABLE = 512
    ADDR_GOAL_POSITION = 564
    ADDR_PRESENT_POSITION = 580
    DXL_MINIMUM_POSITION_VALUE = (
        -150000)
    DXL_MAXIMUM_POSITION_VALUE = (
        150000
    )
    BAUDRATE = 57600
elif MY_DXL == "XL320":
    ADDR_TORQUE_ENABLE = 24
    ADDR_GOAL_POSITION = 30
    ADDR_PRESENT_POSITION = 37
    DXL_MINIMUM_POSITION_VALUE = 0
    DXL_MAXIMUM_POSITION_VALUE = 1023
    BAUDRATE = 1000000


def from_uint32_to_int32(value):
    """uint32として読んだ値を符号付きint32に直す"""
    if value > 0x7FFFFFFF:
        value -= 0x100000000
    return value


def goal_to_4byte(goal):
    """目標値をリトルエンディアンの4バイトリストに分解する"""
    param_goal = [
        DXL_LOBYTE(DXL_LOWORD(goal)),
        DXL_HIBYTE(DXL_LOWORD(goal)),
        DXL_LOBYTE(DXL_HIWORD(goal)),
        DXL_HIBYTE(DXL_HIWORD(goal)),
    ]
    return param_goal


class dxl_controller:

    groupSyncWrite_pos = None
    groupSyncWrite_vel = None
    groupSyncWrite_torque = None

    portHandler = None
    packetHandler = None

    _lock = threading.Lock()

    def __init__(self, port_name, dxl_id, mode):
        """初回だけポートとSyncWriteを準備し、トルクOFF→モード設定→トルクONを行う"""
        PROTOCOL_VERSION = 2.0

        if dxl_controller.portHandler == None:

            dxl_controller.portHandler = PortHandler(port_name)
            dxl_controller.packetHandler = PacketHandler(PROTOCOL_VERSION)

            dxl_controller.groupSyncWrite_pos = GroupSyncWrite(
                dxl_controller.portHandler,
                dxl_controller.packetHandler,
                ADDR_GOAL_POSITION,
                LEN_GOAL_POSITION,
            )
            dxl_controller.groupSyncWrite_vel = GroupSyncWrite(
                dxl_controller.portHandler,
                dxl_controller.packetHandler,
                ADDR_GOAL_VELOCITY,
                LEN_GOAL_VELOCITY,
            )
            dxl_controller.groupSyncWrite_torque = GroupSyncWrite(
                dxl_controller.portHandler,
                dxl_controller.packetHandler,
                ADDR_TORQUE_ENABLE,
                LEN_TORQUE_ENABLE,
            )
            dxl_controller.portHandler.openPort()
            dxl_controller.portHandler.setBaudRate(BAUDRATE)

        self.initialize_pos = 0

        self.dxl_id = dxl_id
        self.mode = mode
        self.set_torque(0)
        self.set_mode()
        self.set_torque(1)

    def set_torque(self, torque):
        """トルクのON/OFFを書き込む"""
        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write1ByteTxRx(
                dxl_controller.portHandler, self.dxl_id, ADDR_TORQUE_ENABLE,
                torque)
        return dxl_comm_result, dxl_error

    def set_mode(self):
        """動作モードを書き込む(拡張位置モードでは現在位置を原点として記録)"""
        if self.mode == 4:
            self.initialize_pos = self.read_pos()

        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write1ByteTxRx(
                dxl_controller.portHandler, self.dxl_id, ADDR_CHANGE_MODE,
                self.mode)
        return dxl_comm_result, dxl_error

    def write_pos(self, goal_pos):
        """目標位置を書き込む(拡張位置モードでは原点オフセットを加える)"""
        if self.mode == 4:
            goal_pos = goal_pos + self.initialize_pos

        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write4ByteTxRx(
                dxl_controller.portHandler, self.dxl_id, ADDR_GOAL_POSITION,
                goal_pos)
        return dxl_comm_result, dxl_error

    def write_vel(self, goal_vel):
        """目標速度を書き込む"""
        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write4ByteTxRx(
                dxl_controller.portHandler, self.dxl_id, ADDR_GOAL_VELOCITY,
                goal_vel)
        return dxl_comm_result, dxl_error

    def write_profile_vel(self, profile_vel):
        """プロファイル速度を書き込む"""
        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write4ByteTxRx(
                dxl_controller.portHandler, self.dxl_id, ADDR_PROFILE_VEL,
                profile_vel)
        return dxl_comm_result, dxl_error

    def write_profile_accel(self, profile_accel):
        """プロファイル加速度を書き込む"""
        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write4ByteTxRx(
                dxl_controller.portHandler, self.dxl_id,
                ADDR_PROFILE_ACCELERATION, profile_accel)
        return dxl_comm_result, dxl_error

    def write_pos_p_gain(self, p_gain):
        """位置制御のPゲインを書き込む"""
        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write2ByteTxRx(
                dxl_controller.portHandler, self.dxl_id, ADDR_POS_P_GAIN,
                p_gain)
        return dxl_comm_result, dxl_error

    def add_sync_param_pos(self, goal_pos):
        """SyncWrite用の目標位置パラメータを追加する"""
        if self.mode == 4:
            goal_pos = goal_pos + self.initialize_pos
        param_goal_pos = goal_to_4byte(goal_pos)
        dxl_controller.groupSyncWrite_pos.addParam(self.dxl_id, param_goal_pos)

    def write_group_dyna_pos(self):
        """溜めた目標位置をSyncWriteで一括送信し、パラメータを消す"""
        with dxl_controller._lock:
            dxl_controller.groupSyncWrite_pos.txPacket()
            dxl_controller.groupSyncWrite_pos.clearParam()

    def add_sync_param_vel(self, goal_vel):
        """SyncWrite用の目標速度パラメータを追加する"""
        param_goal_vel = goal_to_4byte(goal_vel)
        dxl_controller.groupSyncWrite_vel.addParam(self.dxl_id, param_goal_vel)

    def write_group_dyna_vel(self):
        """溜めた目標速度をSyncWriteで一括送信し、パラメータを消す"""
        with dxl_controller._lock:
            dxl_controller.groupSyncWrite_vel.txPacket()
            dxl_controller.groupSyncWrite_vel.clearParam()

    def add_sync_param_torque(self, torque: int):
        """SyncWrite用のトルクON/OFFパラメータを追加する"""
        dxl_controller.groupSyncWrite_torque.addParam(self.dxl_id, [torque])

    def write_group_dyna_torque(self):
        """溜めたトルクON/OFFをSyncWriteで一括送信し、パラメータを消す"""
        with dxl_controller._lock:
            dxl_controller.groupSyncWrite_torque.txPacket()
            dxl_controller.groupSyncWrite_torque.clearParam()

    def write_goal_pwm(self, goal_pwm):
        """目標PWMを書き込む"""
        with dxl_controller._lock:
            dxl_comm_result, dxl_error = dxl_controller.packetHandler.write2ByteTxRx(
                dxl_controller.portHandler, self.dxl_id, ADDR_GOAL_PWM,
                goal_pwm)
        return dxl_comm_result, dxl_error

    def read_pos(self):
        """現在位置を読み出して符号付きで返す"""
        with dxl_controller._lock:
            dxl_present_position, dxl_comm_result, dxl_error = (
                dxl_controller.packetHandler.read4ByteTxRx(
                    dxl_controller.portHandler, self.dxl_id,
                    ADDR_PRESENT_POSITION))
        dxl_present_position = from_uint32_to_int32(dxl_present_position)
        return dxl_present_position

    def read_vel(self):
        """現在速度を読み出して符号付きで返す"""
        with dxl_controller._lock:
            dxl_present_velocity, dxl_comm_result, dxl_error = (
                dxl_controller.packetHandler.read4ByteTxRx(
                    dxl_controller.portHandler, self.dxl_id,
                    ADDR_PRESENT_VELOCITY))

        dxl_present_velocity = from_uint32_to_int32(dxl_present_velocity)
        return dxl_present_velocity

    def close_port(self):
        """シリアルポートを閉じる"""
        dxl_controller.portHandler.closePort()
