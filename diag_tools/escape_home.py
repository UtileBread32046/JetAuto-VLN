#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# escape_home.py — 反射式回家: 直发 cmd_vel + scan 避障反射 (绕过 nav2)
# 场景: 车被困椅子阵, DWB 全轨迹灭 → nav2 废掉; 底盘实测正常 → 里程计罗盘直控
# 控制: 朝原点方向前进, scan 前扇区 <0.45m 减停并朝空侧绕行
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

rclpy.init()
n = rclpy.create_node('escape_home')
buf = Buffer()
TransformListener(buf, n)
pub = n.create_publisher(Twist, '/cmd_vel', 5)
scan_st = {'front': 99.0, 'left': 99.0, 'right': 99.0, 't': 0.0}

def on_scan(m):
    try:
        a0, inc = m.angle_min, m.angle_increment
        front, left, right = [], [], []
        for i, r in enumerate(m.ranges):
            if not (m.range_min < r < m.range_max):
                continue
            ang = a0 + i * inc
            if abs(ang) < 0.52:            # ±30° 前扇区
                front.append(r)
            elif 0.52 <= ang < 1.57:       # 左 30-90°
                left.append(r)
            elif -1.57 < ang <= -0.52:     # 右 30-90°
                right.append(r)
        scan_st['front'] = min(front) if front else 99.0
        scan_st['left'] = min(left) if left else 99.0
        scan_st['right'] = min(right) if right else 99.0
        scan_st['t'] = time.time()
    except Exception:
        pass

n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)

def pose_now():
    try:
        t = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (tr.x, tr.y, yaw)
    except Exception:
        return None

# 等 TF + scan
t0 = time.time()
p = None
while time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)
    p = pose_now()
    if p and scan_st['t'] > 0:
        break
if p is None:
    print('ESCAPE_FAIL 无 TF'); sys.exit(2)

target = (0.0, 0.0)          # 原点
print(f'起点 ({p[0]:.2f},{p[1]:.2f}) → 原点, 反射式导航开始', flush=True)

t0 = time.time()
stuck_t0 = time.time()
stuck_p0 = p
try:
    while time.time() - t0 < 180:
        rclpy.spin_once(n, timeout_sec=0.05)
        p = pose_now()
        if p is None:
            time.sleep(0.3)
            continue
        x, y, yaw = p
        d = math.hypot(x - target[0], y - target[1])
        if d < 0.30:
            pub.publish(Twist())
            print(f'✓ 到家 ({x:.2f},{y:.2f}) 距原点 {d:.2f}m 用时 {time.time()-t0:.0f}s', flush=True)
            sys.exit(0)
        # 朝向目标的角度差
        want = math.atan2(target[1] - y, target[0] - x)
        err = math.atan2(math.sin(want - yaw), math.cos(want - yaw))
        cmd = Twist()
        # 避障反射: 前方近障碍 → 转向空侧, 倒退脱身
        f = scan_st['front']
        if f < 0.45:
            cmd.linear.x = -0.10
            cmd.angular.z = 0.9 if scan_st['left'] > scan_st['right'] else -0.9
        else:
            cmd.linear.x = 0.13 if abs(err) < 0.9 else 0.04
            cmd.angular.z = max(-1.0, min(1.0, 1.6 * err))
        pub.publish(cmd)
        time.sleep(0.08)
        # 卡死检测 (60s 位移 <0.2m → 换绕行方向狂转)
        if time.time() - stuck_t0 > 60:
            if math.hypot(x - stuck_p0[0], y - stuck_p0[1]) < 0.2:
                t = Twist(); t.angular.z = 1.4
                tt = time.time()
                while time.time() - tt < 2.5:
                    pub.publish(t); time.sleep(0.08)
            stuck_t0 = time.time()
            stuck_p0 = (x, y)
    print('ESCAPE_FAIL 180s 未到家', flush=True)
    pub.publish(Twist())
    sys.exit(3)
finally:
    pub.publish(Twist())
