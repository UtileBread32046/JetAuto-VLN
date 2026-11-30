#!/usr/bin/env python3
# metrics.py — SLAM 对比指标: 订阅 /map 统计占据格/散点噪声 + (可选)采样贴墙率
import rclpy, time, sys
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

rclpy.init()
n = rclpy.create_node('map_metrics')
got = {}
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda m: got.update(m=m), qos)
t0 = time.time()
while time.time() - t0 < 20 and not got:
    rclpy.spin_once(n, timeout_sec=0.3)
if not got:
    print('✗ 没拿到 /map'); rclpy.shutdown(); sys.exit(1)
m = got['m']
g = np.array(m.data).reshape(m.info.height, m.info.width)
occ = (g >= 65)
free = (g == 0)
unk = (g < 0)
total = g.size
# 散点噪声: 占据格中 8邻域全是自由/未知的 = 孤立噪点
occ_idx = np.argwhere(occ)
iso = 0
for y, x in occ_idx:
    blk = g[max(0,y-1):y+2, max(0,x-1):x+2]
    if (blk >= 65).sum() == 1:
        iso += 1
print(f'地图 {m.info.width}x{m.info.height} 覆盖 {total*m.info.resolution*m.info.resolution:.0f}m²')
print(f'占据 {occ.sum()} 格 | 自由 {free.sum()} | 未知 {unk.sum()} ({unk.sum()*100//total}%)')
print(f'孤立噪点 {iso} 个 ({iso*100//max(occ.sum(),1)}% 的占据格)')
rclpy.shutdown()
