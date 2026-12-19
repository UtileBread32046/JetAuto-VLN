#!/usr/bin/env python3
"""Single-owner velocity arbiter for the JetAuto base.

Every producer publishes to a source topic.  This node is the only publisher of
``/cmd_vel`` and applies freshness, priority, limits, and a zero command when
no source is alive.
"""
import time
from dataclasses import dataclass

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node


@dataclass(frozen=True)
class Source:
    topic: str
    priority: int
    timeout: float


class CmdVelMux(Node):
    SOURCES = (
        Source('/cmd_vel_safety', 120, 0.35),
        Source('/cmd_vel_teleop', 100, 0.35),
        Source('/cmd_vel_nav', 80, 0.60),
        Source('/cmd_vel_raw', 50, 0.45),       # legacy tools
        Source('/controller/cmd_vel', 40, 0.45),
        Source('/cmd_vel_auto', 30, 0.45),
    )

    def __init__(self):
        super().__init__('cmd_vel_mux')
        self.max_linear = 0.4
        self.max_lateral = 0.4
        self.max_angular = 1.5
        self.latest = {s.topic: (Twist(), 0.0) for s in self.SOURCES}
        self._subscriptions = [
            self.create_subscription(Twist, s.topic, self._callback(s.topic), 10)
            for s in self.SOURCES
        ]
        self.publisher = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_timer(0.05, self._publish_selected)
        self.get_logger().info('single-owner velocity mux online')

    def _callback(self, topic):
        def receive(msg):
            self.latest[topic] = (msg, time.monotonic())
        return receive

    @staticmethod
    def _clamp(value, limit):
        return max(-limit, min(limit, float(value)))

    def _publish_selected(self):
        now = time.monotonic()
        selected = None
        for source in self.SOURCES:
            msg, stamp = self.latest[source.topic]
            if now - stamp <= source.timeout:
                selected = msg
                break
        out = Twist()
        if selected is not None:
            out.linear.x = self._clamp(selected.linear.x, self.max_linear)
            out.linear.y = self._clamp(selected.linear.y, self.max_lateral)
            out.linear.z = 0.0
            out.angular.z = self._clamp(selected.angular.z, self.max_angular)
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelMux()
    try:
        rclpy.spin(node)
    finally:
        node.publisher.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
