#!/usr/bin/env python3
# 正确版贴墙率: 用完整 TF 链 (map->lidar_frame) 变换扫描点再投影
# 老版 align_check 直接把 scan 角度当车身系用, 雷达 yaw=π 时全错
import rclpy, math
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan, PointCloud2
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import tf2_ros

rclpy.init()
node = rclpy.create_node('align2')
st = {}
qos_latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(OccupancyGrid, '/map', lambda m: st.setdefault('map', m), qos_latch)
node.create_subscription(LaserScan, '/scan', lambda m: st.update(scan=m), 1)   # 存最新帧
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, node)

import time
t0 = time.time()
while time.time() - t0 < 8 and ('map' not in st or 'scan' not in st):
    rclpy.spin_once(node, timeout_sec=0.2)
# 给 TF listener 一点时间积累
t0 = time.time()
while time.time() - t0 < 3:
    rclpy.spin_once(node, timeout_sec=0.2)

m, s = st['map'], st['scan']
# 拿 scan 同一时刻的 TF (scan.header.stamp), 消除 scan/TF 时间错位
from rclpy.time import Time
stamp = Time(seconds=s.header.stamp.sec, nanoseconds=s.header.stamp.nanosec)
T = buf.lookup_transform('map', 'lidar_frame', stamp)
tx, ty = T.transform.translation.x, T.transform.translation.y
q = T.transform.rotation
tyaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
print(f'雷达在 map 系: ({tx:.2f}, {ty:.2f}, {math.degrees(tyaw):.0f}°)')

res, ox, oy = m.info.resolution, m.info.origin.position.x, m.info.origin.position.y
W, H = m.info.width, m.info.height
near = free_hit = unknown = 0
miss = []
a = s.angle_min
for r in s.ranges:
    if s.range_min < r < min(s.range_max, 9.0):
        # 雷达系 → map 系 (旋转 tyaw + 平移)
        lx = r * math.cos(a); ly = r * math.sin(a)
        wx = tx + lx*math.cos(tyaw) - ly*math.sin(tyaw)
        wy = ty + lx*math.sin(tyaw) + ly*math.cos(tyaw)
        gx = int((wx-ox)/res); gy = int((wy-oy)/res)
        if 0 <= gx < W and 0 <= gy < H:
            v = m.data[gy*W+gx]
            hit = False
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    xx, yy = gx+dx, gy+dy
                    if 0 <= xx < W and 0 <= yy < H and m.data[yy*W+xx] >= 65:
                        hit = True
            if hit: near += 1
            elif v >= 0: free_hit += 1; miss.append((round(math.degrees(a)), round(r, 2)))
            else: unknown += 1
    a += s.angle_increment
tot = near + free_hit + unknown
print(f'有效点 {tot} | 贴墙 {near} ({near*100//max(tot,1)}%) | 落自由区 {free_hit} ({free_hit*100//max(tot,1)}%) | 未知 {unknown}')
print('自由区最远点(雷达角度°,距离m):', sorted(miss, key=lambda x:-x[1])[:6])
