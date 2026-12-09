import rclpy
from rclpy.node import Node
import math
import numpy as np
import atexit
import time
import threading

from dyna_interfaces.msg import DynaTarget, DynaFeedback
import os
import sys

from ah_python_lib.dyna_lib import *


class DynaHandler(Node):

    def __init__(self):
        """パラメータのID一覧からモーターを立ち上げ、目標値トピックを購読する"""
        super().__init__("dyna_handler_node")
        self.id_instance_dict = {}

        self.declare_parameter("port_name", "/dev/ttyUSB0")
        SERIAL_PORT_NAME = self.get_parameter("port_name").value

        self.declare_parameter("motor_ids", [0, 0])
        motor_ids = self.get_parameter("motor_ids").value
        print(motor_ids)

        for id in motor_ids:
            prefix = f'motors.id{id}'

            self.declare_parameter(f'{prefix}.operating_mode', 3)
            self.declare_parameter(f'{prefix}.profile_vel', 0)
            self.declare_parameter(f'{prefix}.profile_accel', 0)

            mode = self.get_parameter(f'{prefix}.operating_mode').value
            profile_vel = self.get_parameter(f'{prefix}.profile_vel').value
            profile_accel = self.get_parameter(f'{prefix}.profile_accel').value

            self.id_instance_dict[id] = dxl_controller(SERIAL_PORT_NAME, id,
                                                       mode)
            self.id_instance_dict[id].write_profile_vel(profile_vel)

            time.sleep(0.01)

        self.subscription_pos = self.create_subscription(
            DynaTarget,
            "/dyna_target_pos",
            self.dyna_target_pos_callback,
            10,
        )

        self.subscription_extpos = self.create_subscription(
            DynaTarget,
            "/dyna_target_extpos",
            self.dyna_target_extpos_callback,
            10,
        )

        self.subscription_vel = self.create_subscription(
            DynaTarget,
            "/dyna_target_vel",
            self.dyna_target_vel_callback,
            10,
        )


        self.dyna_feedback_publisher = self.create_publisher(
            DynaFeedback, "/feedback", 10)

        self.subscription_pos
        self.subscription_extpos
        self.subscription_vel

        publish_period = 0.01


        self.dyna_vel_gain = (0.229 * 2.0 * math.pi) / 60.0

    def dyna_target_pos_callback(self, msg):
        """立ち上げ済みのIDなら目標位置を書き込む"""
        if msg.id not in self.id_instance_dict:
            return

        self.id_instance_dict[msg.id].write_pos(msg.target)

    def dyna_target_extpos_callback(self, msg):
        """立ち上げ済みのIDなら拡張位置モードの目標位置を書き込む"""
        if msg.id not in self.id_instance_dict:
            return

        self.id_instance_dict[msg.id].write_pos(msg.target)

    def dyna_target_vel_callback(self, msg):
        """立ち上げ済みのIDなら目標速度を書き込む"""
        if msg.id not in self.id_instance_dict:
            return

        self.id_instance_dict[msg.id].write_vel(msg.target)


def main(args=None):
    """ノードを生成してspinする"""
    rclpy.init(args=args)

    dyna_handler_node = DynaHandler()
    rclpy.spin(dyna_handler_node)
    dyna_handler_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
