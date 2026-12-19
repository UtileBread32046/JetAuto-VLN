#!/usr/bin/env python3
# encoding: utf-8
"""Small ROS 2 keyboard teleop client for the central command multiplexer."""

import os
import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

LIN_VEL = 0.2
ANG_VEL = 0.5


class TeleopControl(Node):
    def __init__(self):
        super().__init__('teleop_control')
        self.publisher = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        self.linear = 0.0
        self.angular = 0.0
        self._terminal_settings = None
        self._interactive = sys.stdin.isatty()
        if self._interactive and os.name != 'nt':
            self._terminal_settings = termios.tcgetattr(sys.stdin)
            tty.setcbreak(sys.stdin.fileno())
        self.create_timer(0.05, self._poll_keyboard)
        self.get_logger().info('Keyboard teleop ready. Use w/a/s/d, Ctrl-C to quit.')

    def _poll_keyboard(self):
        if not self._interactive:
            return
        readable, _, _ = select.select([sys.stdin], [], [], 0)
        if not readable:
            return
        key = sys.stdin.read(1)
        if key == 'w':
            self.linear, self.angular = LIN_VEL, 0.0
        elif key == 's':
            self.linear, self.angular = -LIN_VEL, 0.0
        elif key == 'a':
            self.linear, self.angular = 0.0, ANG_VEL
        elif key == 'd':
            self.linear, self.angular = 0.0, -ANG_VEL
        elif key in (' ', '\x03', 'q'):
            self.linear = self.angular = 0.0
            if key in ('\x03', 'q'):
                rclpy.shutdown()
        self._publish()

    def _publish(self):
        msg = Twist()
        msg.linear.x = self.linear
        msg.angular.z = self.angular
        self.publisher.publish(msg)

    def destroy_node(self):
        if rclpy.ok():
            self.linear = self.angular = 0.0
            self._publish()
        if self._terminal_settings is not None:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self._terminal_settings)
            self._terminal_settings = None
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopControl()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
