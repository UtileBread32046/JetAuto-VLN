#!/usr/bin/env python3
# volt_probe.py — 电池电压单次采样探针 (3s 窗口自然退出, 输出 mV 整数, 读不到输出 0)
import rclpy
import time
from rclpy.node import Node
from std_msgs.msg import UInt16

rclpy.init()
n = Node('volt_probe')
got = {}
n.create_subscription(UInt16, '/ros_robot_controller/battery',
                      lambda m: got.__setitem__('v', int(m.data)), 1)
t0 = time.time()
while time.time() - t0 < 3 and 'v' not in got:
    rclpy.spin_once(n, timeout_sec=0.3)
print(got.get('v', 0))
