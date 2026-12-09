import rclpy
from rclpy.node import Node
import math
import numpy as np
import atexit

from dyna_interfaces.msg import DynaTarget, DynaFeedback
import os
import sys

from ah_python_lib.dyna_lib import *

SERIAL_PORT_NAME = "/dev/ttyUSB2"


class DynaHandler(Node):

    def __init__(self):
        """目標値トピックの購読と、ID0・1の速度を10ms周期でpublishするタイマーを準備する"""
        super().__init__("dyna_handler")

        self.declare_parameter("port_name", "/dev/ttyUSB1")
        SERIAL_PORT_NAME = self.get_parameter("port_name").value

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

        self.dxl_1 = dxl_controller(SERIAL_PORT_NAME, 0, 1)
        self.dxl_2 = dxl_controller(SERIAL_PORT_NAME, 1, 1)

        self.dyna_feedback_publisher = self.create_publisher(
            DynaFeedback, "/feedback", 10)

        self.subscription_pos
        self.subscription_extpos
        self.subscription_vel

        self.id_instance_dict = {}

        publish_period = 0.01
        self.dyna_publish_timer = self.create_timer(publish_period,
                                                    self.publish_feedback)

        self.dyna_vel_gain = (0.229 * 2.0 * math.pi) / 60.0

    def dyna_target_pos_callback(self, msg):
        """初回は位置制御モードでモーターを立ち上げ、目標位置を書き込む"""
        pos_mode_num = 3

        if msg.id not in self.id_instance_dict:
            self.id_instance_dict[msg.id] = dxl_controller(
                SERIAL_PORT_NAME, msg.id, pos_mode_num)
            if (msg.id == 3):
                self.id_instance_dict[msg.id].write_profile_vel(30)

        self.id_instance_dict[msg.id].write_pos(msg.target)

    def dyna_target_extpos_callback(self, msg):
        """初回は拡張位置制御モードでモーターを立ち上げ、目標位置を書き込む"""
        extpos_mode_num = 4

        if msg.id not in self.id_instance_dict:
            self.id_instance_dict[msg.id] = dxl_controller(
                SERIAL_PORT_NAME, msg.id, extpos_mode_num)

        self.id_instance_dict[msg.id].write_pos(msg.target)

    def dyna_target_vel_callback(self, msg):
        """初回は速度制御モードでモーターを立ち上げ、目標速度を書き込む"""
        vel_mode_num = 1

        if msg.id not in self.id_instance_dict:
            self.id_instance_dict[msg.id] = dxl_controller(
                SERIAL_PORT_NAME, msg.id, vel_mode_num)

        self.id_instance_dict[msg.id].write_vel(msg.target)

    def publish_feedback(self):
        """ID0・1の現在速度を読み、角速度に換算してpublishする"""
        V_r = np.int32(self.dxl_1.read_vel()) * self.dyna_vel_gain
        V_l = -(np.int32(self.dxl_2.read_vel()) * self.dyna_vel_gain)

        feedback_data = DynaFeedback()

        feedback_data.data[0] = V_r
        feedback_data.data[1] = V_l

        self.dyna_feedback_publisher.publish(feedback_data)


def main(args=None):
    """ノードを生成してspinする"""
    rclpy.init(args=args)

    dyna_handler_node = DynaHandler()
    rclpy.spin(dyna_handler_node)
    dyna_handler_node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
