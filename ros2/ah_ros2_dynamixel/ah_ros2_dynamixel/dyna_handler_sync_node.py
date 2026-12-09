import time

import rclpy
from rclpy.node import Node

from dyna_interfaces.msg import DynaTarget
from ah_python_lib.dyna_lib import dxl_controller

CHECK_PERIOD = 0.01
RESEND_PERIOD = 0.05
TORQUE_PERIOD = 1.0
INIT_WAIT = 0.01

DEFAULT_PORT = "/dev/ttyUSB0"
DEFAULT_MOTOR_IDS = [1, 2]
DEFAULT_MODE = 3
DEFAULT_PROFILE_VEL = 200
DEFAULT_PROFILE_ACCEL = 50


class DynaSyncSender:

    def __init__(self, controllers: dict):
        """IDごとの最新の目標値と、すぐ送る必要があるかどうかの印を持つ"""
        self.controllers = controllers
        self.port_owner = None
        for dxl_id in controllers:
            self.port_owner = controllers[dxl_id]
            break
        self.pos_targets = {}
        self.vel_targets = {}
        self.dirty = False
        self.last_send = 0.0

    def set_pos(self, dxl_id: int, target: int):
        """立ち上げ済みのIDなら目標位置を保存し、次の確認ですぐ送るようにする"""
        if dxl_id not in self.controllers:
            return False
        self.pos_targets[dxl_id] = target
        self.dirty = True
        return True

    def set_vel(self, dxl_id: int, target: int):
        """立ち上げ済みのIDなら目標速度を保存し、次の確認ですぐ送るようにする"""
        if dxl_id not in self.controllers:
            return False
        self.vel_targets[dxl_id] = target
        self.dirty = True
        return True

    def update(self, now: float):
        """新しい目標が届いたか、前回の送信から再送周期が過ぎていれば全目標を送る"""
        if not self.dirty and now - self.last_send < RESEND_PERIOD:
            return False
        self.send_targets()
        self.dirty = False
        self.last_send = now
        return True

    def send_targets(self):
        """保存している全IDの目標位置と目標速度を、それぞれ1回のSyncWriteで送る"""
        if len(self.pos_targets) > 0:
            for dxl_id in self.pos_targets:
                self.controllers[dxl_id].add_sync_param_pos(self.pos_targets[dxl_id])
            self.port_owner.write_group_dyna_pos()
        if len(self.vel_targets) > 0:
            for dxl_id in self.vel_targets:
                self.controllers[dxl_id].add_sync_param_vel(self.vel_targets[dxl_id])
            self.port_owner.write_group_dyna_vel()

    def send_torque_on(self):
        """全IDにトルクONをSyncWriteで送る(電源の瞬断で切れたトルクを戻す)"""
        if self.port_owner is None:
            return
        for dxl_id in self.controllers:
            self.controllers[dxl_id].add_sync_param_torque(1)
        self.port_owner.write_group_dyna_torque()

    def stop_velocity(self):
        """速度の目標を持つ全IDを0にして送る"""
        if len(self.vel_targets) == 0:
            return
        for dxl_id in self.vel_targets:
            self.vel_targets[dxl_id] = 0
        self.send_targets()


class DynaHandler(Node):

    def __init__(self):
        """パラメータのIDでモーターを立ち上げ、購読と送信タイマーを準備する"""
        super().__init__("dyna_handler_node")
        port = self.declare_parameter("port_name", DEFAULT_PORT).value
        motor_ids = self.declare_parameter("motor_ids", DEFAULT_MOTOR_IDS).value
        self.get_logger().info(f"Initializing motors: {motor_ids} on {port}")
        controllers = self.init_motors(port, motor_ids)
        self.sender = DynaSyncSender(controllers)
        self.create_subscription(DynaTarget, "/dyna_target_pos", self.pos_cb, 10)
        self.create_subscription(DynaTarget, "/dyna_target_extpos", self.pos_cb, 10)
        self.create_subscription(DynaTarget, "/dyna_target_vel", self.vel_cb, 10)
        self.create_timer(CHECK_PERIOD, self.on_check_timer)
        self.create_timer(TORQUE_PERIOD, self.on_torque_timer)

    def init_motors(self, port: str, motor_ids: list):
        """IDごとにモード・プロファイルを設定して立ち上げ、IDと制御クラスの辞書を返す"""
        controllers = {}
        for dxl_id in motor_ids:
            prefix = f"motors.id{dxl_id}"
            mode = self.declare_parameter(prefix + ".operating_mode", DEFAULT_MODE).value
            p_vel = self.declare_parameter(prefix + ".profile_vel", DEFAULT_PROFILE_VEL).value
            p_accel = self.declare_parameter(prefix + ".profile_accel", DEFAULT_PROFILE_ACCEL).value
            controller = dxl_controller(port, dxl_id, mode)
            controller.write_profile_vel(p_vel)
            controller.write_profile_accel(p_accel)
            controllers[dxl_id] = controller
            time.sleep(INIT_WAIT)
        return controllers

    def pos_cb(self, msg: DynaTarget):
        """目標位置を保存する(未登録のIDは警告して無視する)"""
        if not self.sender.set_pos(msg.id, msg.target):
            self.get_logger().warn(f"未登録のID {msg.id} への目標位置を無視しました", throttle_duration_sec=1.0)

    def vel_cb(self, msg: DynaTarget):
        """目標速度を保存する(未登録のIDは警告して無視する)"""
        if not self.sender.set_vel(msg.id, msg.target):
            self.get_logger().warn(f"未登録のID {msg.id} への目標速度を無視しました", throttle_duration_sec=1.0)

    def on_check_timer(self):
        """新しい目標の送信と、定期的な再送を行う"""
        self.sender.update(time.monotonic())

    def on_torque_timer(self):
        """全IDにトルクONを送り直す"""
        self.sender.send_torque_on()


def main(args=None):
    """ノードを動かし、終了時は速度モードのモーターを止めてから破棄する"""
    rclpy.init(args=args)
    node = DynaHandler()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sender.stop_velocity()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
