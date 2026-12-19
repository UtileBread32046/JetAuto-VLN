#!/usr/bin/env python3
# 连续采样 odom->base yaw 60 秒, 看漂移速率
import rclpy, math, time
from rclpy.node import Node
import tf2_ros

rclpy.init()
n = rclpy.create_node('driftwatch')
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, n)
t0 = time.time()
first = None
last_printed = -1
x = y = yaw = 0.0
while time.time() - t0 < 60:
    rclpy.spin_once(n, timeout_sec=0.05)
    try:
        T = buf.lookup_transform('odom', 'base_footprint', rclpy.time.Time())
        q = T.transform.rotation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        x, y = T.transform.translation.x, T.transform.translation.y
        now = time.time() - t0
        if first is None:
            first = (now, x, y, yaw)
            print(f'  t={now:5.1f}s  x={x:+.3f} y={y:+.3f} yaw={math.degrees(yaw):+7.1f}°')
        elif int(now) % 10 == 0 and abs(now - last_printed) >= 0.1:
            print(f'  t={now:5.1f}s  x={x:+.3f} y={y:+.3f} yaw={math.degrees(yaw):+7.1f}°')
            last_printed = now
        time.sleep(0.1)
    except Exception:
        time.sleep(0.1)
if first is None:
    print('60秒内没有收到 odom→base_footprint TF')
    rclpy.shutdown()
    raise SystemExit(2)
dx, dy = x - first[1], y - first[2]
dyaw = math.degrees(yaw - first[3])
print(f'  t={time.time()-t0:5.1f}s  x={x:+.3f} y={y:+.3f} yaw={math.degrees(yaw):+7.1f}°')
print(f'60秒漂移: dx={dx:+.3f}m dy={dy:+.3f}m dyaw={dyaw:+.1f}°')
