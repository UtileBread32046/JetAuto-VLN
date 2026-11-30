#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# map_stabilizer.py — slam 动态图 → 固定尺寸稳定图 (根治 controller_server SIGSEGV)
#
# 11-29 三次崩溃实锤: slam_toolbox 的 /map 随探索扩张 (128x110 → 数百x数百, origin
# 同步漂移), nav2 global_costmap 的 static_layer 每次跟随 resize, resize 与 DWB
# 控制环并发访问 costmap 无锁 → controller_server SIGSEGV → lifecycle 整组关停.
# 定位模式 (map_server 固定图) 从不崩 = resize 是唯一变量.
#
# 方案: 本节点维护一张预分配固定网格 (500x500 @0.05 = 25m x 25m, 原点固定),
# slam 每帧按世界坐标贴入, TRANSIENT_LOCAL 发布 /map_stable.
# nav2 侧只在 slam_nav.launch.py 里把 controller/planner 的 /map remap 到
# /map_stable → costmap 尺寸永不变 → resize 不存在 → 崩溃源消失.
# 定位模式 (nav_standalone.launch.py) 不 remap, 完全不受影响.
import math
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid

GRID = 500               # 固定网格边长 (格)
RES = 0.05               # 分辨率 (与 slam 一致)
ORIGIN = -GRID * RES / 2  # -12.5 m, 固定原点 (实验室 25m 窗口)

sys.stdout.reconfigure(line_buffering=True)
rclpy.init()
n = rclpy.create_node('map_stabilizer')
qos_l = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)

stable = np.full((GRID, GRID), -1, dtype=np.int8)   # 窗口外=未知
pub = n.create_publisher(OccupancyGrid, '/map_stable', qos_l)

cnt = {'n': 0, 'clip_warned': False}

def on_map(m):
    h, w = m.info.height, m.info.width
    res = m.info.resolution
    m_ox = m.info.origin.position.x
    m_oy = m.info.origin.position.y
    g = np.array(m.data, dtype=np.int8).reshape(h, w)
    # slam 图格 (0,0) 在固定网格中的索引
    gx0 = int(round((m_ox - ORIGIN) / RES))
    gy0 = int(round((m_oy - ORIGIN) / RES))
    gx1, gy1 = gx0 + w, gy0 + h
    # 超出固定窗口 → clip (窗口 25m, 实验室内不应触发)
    sx0, sx1 = max(0, gx0), min(GRID, gx1)
    sy0, sy1 = max(0, gy0), min(GRID, gy1)
    if sx1 <= sx0 or sy1 <= sy0:
        return
    if (gx0 < 0 or gy0 < 0 or gx1 > GRID or gy1 > GRID) and not cnt['clip_warned']:
        print(f'[stabilizer] 警告: slam 图 [{gx0},{gy0}]-[{gx1},{gy1}] 超出固定窗口, '
              f'已裁剪 (探索跑出 25m 窗口?)', flush=True)
        cnt['clip_warned'] = True
    stable[sy0:sy1, sx0:sx1] = g[sy0 - gy0:sy1 - gy0, sx0 - gx0:sx1 - gx0]

    out = OccupancyGrid()
    out.header.frame_id = 'map'
    out.header.stamp = n.get_clock().now().to_msg()
    out.info.resolution = RES
    out.info.width = GRID
    out.info.height = GRID
    out.info.origin.position.x = ORIGIN
    out.info.origin.position.y = ORIGIN
    out.data = stable.ravel().tolist()
    pub.publish(out)
    cnt['n'] += 1
    if cnt['n'] == 1 or cnt['n'] % 30 == 0:
        known = int((stable >= 0).sum())
        print(f'[stabilizer] 已发 {cnt["n"]} 帧, 稳定图已知区 {known * RES * RES:.0f} m²',
              flush=True)

n.create_subscription(OccupancyGrid, '/map', on_map, qos_l)
print('[stabilizer] 运行中: /map (动态) → /map_stable (500x500 固定)', flush=True)
rclpy.spin(n)
