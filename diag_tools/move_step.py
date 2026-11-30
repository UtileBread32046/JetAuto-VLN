#!/usr/bin/env python3
# move_step.py vx wz 秒 — 开环走一步
import rclpy, time, sys
from rclpy.node import Node
from geometry_msgs.msg import Twist
vx, wz, dur = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
rclpy.init()
n = rclpy.create_node("mover")
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)
for _ in range(8):
    pub.publish(Twist()); time.sleep(0.02)   # 预脉冲清残留
m = Twist(); m.linear.x = vx; m.angular.z = wz
pub.publish(m)
t0 = time.time()
while time.time() - t0 < dur:
    pub.publish(m); time.sleep(0.1)
    rclpy.spin_once(n, timeout_sec=0.0)
for _ in range(8):
    pub.publish(Twist()); time.sleep(0.03)
print(f"MOVE_DONE vx={vx} wz={wz} t={dur}")
