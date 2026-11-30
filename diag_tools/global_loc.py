#!/usr/bin/env python3
# 全局扫描定位(numpy 向量化): 当前 /scan vs 静态地图 穷举相关性, 找车真实位姿并发布 /initialpose
import time
import math
import rclpy
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

rclpy.init()
node = rclpy.create_node('global_loc')
st = {}
qos_latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(OccupancyGrid, '/map', lambda m: st.setdefault('map', m), qos_latch)
node.create_subscription(LaserScan, '/scan', lambda m: st.setdefault('scan', m), 1)
pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

t0 = time.time()
while time.time() - t0 < 8 and ('map' not in st or 'scan' not in st):
    rclpy.spin_once(node, timeout_sec=0.2)
m, s = st['map'], st['scan']
W, H, res = m.info.width, m.info.height, m.info.resolution
ox, oy = m.info.origin.position.x, m.info.origin.position.y

g = np.array(m.data, dtype=np.int32).reshape(H, W)   # 行=y 列=x

# 距离场: 每格到最近障碍的格距
from scipy.ndimage import distance_transform_edt
dist = distance_transform_edt(g < 65).astype(np.float32)   # 非障碍格到最近障碍格的欧氏格距
dist = np.minimum(dist, 40.0)

# 扫描点(车身系), 降采样
sel = np.arange(0, len(s.ranges), 3)
rr = np.array(s.ranges, dtype=np.float32)[sel]
aa = s.angle_min + np.arange(len(s.ranges), dtype=np.float32)[sel] * s.angle_increment
ok = (rr > s.range_min) & (rr < min(s.range_max, 9.0))
lx = (rr * np.cos(aa))[ok]; ly = (rr * np.sin(aa))[ok]
N = len(lx)
print(f'扫描点 {N}, 地图 {W}x{H}, dist 最大 {dist.max():.0f}')

# 候选自由格(间隔2格)
free = np.argwhere((g >= 0) & (g < 25))
free = free[(free[:, 0] % 2 == 0) & (free[:, 1] % 2 == 0)]     # y,x 均偶
cwy = oy + (free[:, 0] + 0.5) * res
cwx = ox + (free[:, 1] + 0.5) * res
C = len(cwx)
print(f'候选 {C} × 36 yaw')

best_cost = 1e18; best = None
for k in range(36):
    yaw = k * math.pi / 18
    c, sn = math.cos(yaw), math.sin(yaw)
    # 旋转扫描点 → 全局偏移 (N,2)
    dx = lx * c - ly * sn
    dy = lx * sn + ly * c
    # 广播: (C,1)+(N,) → (C,N)
    px = cwx[:, None] + dx[None, :]
    py = cwy[:, None] + dy[None, :]
    gx = ((px - ox) / res).astype(np.int32)
    gy = ((py - oy) / res).astype(np.int32)
    inb = (gx >= 0) & (gx < W) & (gy >= 0) & (gy < H)
    d = np.where(inb, dist[np.clip(gy, 0, H-1), np.clip(gx, 0, W-1)], 25.0)
    d = np.minimum(d, 20.0)
    n_out = (~inb).sum(axis=1)
    cost = d.sum(axis=1) + n_out * 25.0
    bad = n_out > N * 0.3
    cost[bad] += 1e12
    i = int(np.argmin(cost))
    if cost[i] < best_cost:
        best_cost = float(cost[i])
        best = (float(cwx[i]), float(cwy[i]), yaw)
    if k % 12 == 0:
        print(f'  yaw {math.degrees(yaw):.0f}° 完成, 当前最优 cost {best_cost/N:.2f}/点')

bx, by, byaw = best
print(f'\n最优位姿: ({bx:.2f}, {by:.2f}, {math.degrees(byaw):.0f}°) 平均距离代价 {best_cost/N:.2f} 格')
print('=> <2.5 格 = 可信; 发 /initialpose ...')
msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.header.stamp = node.get_clock().now().to_msg()
msg.pose.pose.position.x = bx
msg.pose.pose.position.y = by
msg.pose.pose.orientation.z = math.sin(byaw / 2)
msg.pose.pose.orientation.w = math.cos(byaw / 2)
cv = [0.0] * 36
cv[0] = cv[7] = 0.04
cv[35] = 0.04
msg.pose.covariance = cv
for _ in range(3):
    pub.publish(msg); time.sleep(0.1)
print('已发布 ×3')
