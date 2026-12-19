#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# force_unstick.py — 强脱困: 不管去哪, 只管从当前困境出来
# 循环: 转向空侧 → 倒车 → 前进试探; 每轮验证位移, 无效则换角度加大力度
# 成功判据: 累计净位移 ≥ 0.8m (脱离原困点) 或 scan 前方开阔 > 1.5m 且前进顺畅
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

sys.stdout.reconfigure(line_buffering=True)
rclpy.init()
n = Node('force_unstick')
buf = Buffer()
TransformListener(buf, n)
pub = n.create_publisher(Twist, '/cmd_vel_raw', 5)
scan_st = {'front': 99.0, 'left': 99.0, 'right': 99.0, 'back': 99.0, 't': 0.0}
odom_st = {'p': None}

def on_scan(m):
    try:
        a0, inc = m.angle_min, m.angle_increment
        f, l, r, b = [], [], [], []
        for i, r_ in enumerate(m.ranges):
            if not (m.range_min < r_ < m.range_max):
                continue
            ang = a0 + i * inc
            if abs(ang) < 0.5:
                f.append(r_)
            elif 0.5 <= ang < 1.6:
                l.append(r_)
            elif -1.6 < ang <= -0.5:
                r.append(r_)
            elif abs(ang) > 2.6:
                b.append(r_)
        scan_st['front'] = min(f) if f else 99.0
        scan_st['left'] = min(l) if l else 99.0
        scan_st['right'] = min(r) if r else 99.0
        scan_st['back'] = min(b) if b else 99.0
        scan_st['t'] = time.time()
    except Exception:
        pass

n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
from nav_msgs.msg import Odometry
def on_odom(m):
    odom_st['p'] = (m.pose.pose.position.x, m.pose.pose.position.y)
n.create_subscription(Odometry, '/odom', on_odom, 1)

def pose_now():
    return odom_st['p']

def drive(lin, ang, sec):
    t = Twist(); t.linear.x = float(lin); t.angular.z = float(ang)
    t0 = time.time()
    while time.time() - t0 < sec:
        pub.publish(t); time.sleep(0.05)
    pub.publish(Twist())

# 等 TF + scan
t0 = time.time()
p0 = None
while time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)
    p0 = pose_now()
    if p0 and scan_st['t'] > 0:
        break
if p0 is None:
    print('UNSTICK_FAIL 无 TF'); sys.exit(2)
print(f'困点: ({p0[0]:.2f},{p0[1]:.2f}) scan F={scan_st["front"]:.2f} '
      f'L={scan_st["left"]:.2f} R={scan_st["right"]:.2f} B={scan_st["back"]:.2f}', flush=True)

ok = False
for rnd in range(1, 5):
    print(f'--- 脱困第 {rnd} 轮 ---', flush=True)
    # 1. 朝空侧转 (左空转左, 右空转右, 都堵就转 180)
    side = 'L' if scan_st['left'] > scan_st['right'] else 'R'
    ang = 1.1 if side == 'L' else -1.1
    if rnd >= 3:
        ang = 2.4 if side == 'L' else -2.4      # 加大角度
    drive(0, ang, 1.6 if rnd < 3 else 2.2)
    # 2. 倒车 (后方空才倒)
    t0 = time.time()
    while time.time() - t0 < 1.6:
        drive(-0.16, 0, 0.06)
        if scan_st['back'] < 0.30:
            drive(0, ang, 0.3)                   # 后堵 → 边倒边转
    # 3. 前进试探 (前方空才走)
    if scan_st['front'] > 0.55:
        drive(0.14, 0, 2.0)
    p1 = pose_now()
    if p1 is None:
        continue
    moved = math.hypot(p1[0] - p0[0], p1[1] - p0[1])
    print(f'轮{rnd}: 位移 {moved:.2f}m @ ({p1[0]:.2f},{p1[1]:.2f}) '
          f'F={scan_st["front"]:.2f} L={scan_st["left"]:.2f} R={scan_st["right"]:.2f}', flush=True)
    if moved >= 0.8 and scan_st['front'] > 0.9:
        print(f'UNSTICK_OK 已脱离困境 ({moved:.2f}m)', flush=True)
        ok = True
        break
    p0 = p1
    time.sleep(0.5)

pub.publish(Twist())
if not ok:
    p = pose_now()
    print(f'UNSTICK_PARTIAL 4轮结束 @ ({p[0]:.2f},{p[1]:.2f}) — 建议人工查看车姿态', flush=True)
n.destroy_node()
rclpy.shutdown()
