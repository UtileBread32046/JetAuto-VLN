#!/usr/bin/env python3
# drive_pattern.py — SLAM 测试统一驾驶动作: 原地转4×90° + 前进0.4m (约45s)
# 前提: 网页无按键(cmd_publisher 静默), 本脚本独占 /cmd_vel
import rclpy, time, math
from geometry_msgs.msg import Twist

rclpy.init()
n = rclpy.create_node('drive_pattern')
pub = n.create_publisher(Twist, '/cmd_vel', 5)

def drive(lin, ang, sec):
    t = Twist()
    t.linear.x, t.angular.z = lin, ang
    t0 = time.time()
    while time.time() - t0 < sec:
        pub.publish(t)
        time.sleep(0.1)

def stop(sec=1.0):
    t0 = time.time()
    while time.time() - t0 < sec:
        pub.publish(Twist())
        time.sleep(0.1)

print('动作: 4×90° 原地旋转 + 前进0.4m')
for i in range(4):
    drive(0.0, 0.42, 3.8)   # ~90°
    stop(1.2)
    print(f'  转了 {90*(i+1)}°')
drive(0.14, 0.0, 3.0)       # ~0.4m
stop(2.0)
print('完成')
pub.publish(Twist())
rclpy.shutdown()
