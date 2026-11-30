#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
保存一帧 /map 为 PGM+YAML（nav2 map_server 兼容格式）
替代 map_saver_cli：slam_toolbox 的 /map 是 TRANSIENT_LOCAL(latched)，
nav2 humble 的 map_saver 用 VOLATILE 订阅拿不到帧会报
"Failed to spin map subscription"，这里用匹配 QoS 立即取 latched 帧。
用法: python3 save_map.py <路径前缀>   → 生成 <前缀>.pgm + <前缀>.yaml
"""
import os
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid


def save(path_prefix, timeout=10.0):
    rclpy.init()
    node = rclpy.create_node('map_save_web')
    got = {}
    qos = QoSProfile(depth=1,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     reliability=ReliabilityPolicy.RELIABLE)
    node.create_subscription(OccupancyGrid, '/map',
                             lambda m: got.setdefault('m', m), qos)
    t0 = time.time()
    while time.time() - t0 < timeout and 'm' not in got:
        rclpy.spin_once(node, timeout_sec=0.2)
    if 'm' not in got:
        node.destroy_node()
        rclpy.shutdown()
        return False, '超时未收到 /map（slam 没在跑？）'
    m = got['m']
    node.destroy_node()
    rclpy.shutdown()

    w, h, res = m.info.width, m.info.height, m.info.resolution
    # OccupancyGrid 行0=地图 y 最小边；PGM 行0=图像顶部=地图 y 最大 → 行序翻转
    # 阈值同 map_saver 默认: occ>65→0(黑) 0..24→254(白) 其余(-1/过渡)→205(灰)
    def px(v):
        if v > 65:
            return 0
        if 0 <= v < 25:
            return 254
        return 205
    pgm = path_prefix + '.pgm'
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        for y in range(h - 1, -1, -1):
            base = y * w
            f.write(bytes(px(v) for v in m.data[base:base + w]))
    yaml_txt = (
        f'image: {os.path.basename(pgm)}\n'
        f'resolution: {res}\n'
        f'origin: [{m.info.origin.position.x}, {m.info.origin.position.y}, 0.0]\n'
        'negate: 0\n'
        'occupied_thresh: 0.65\n'
        'free_thresh: 0.25\n')
    with open(path_prefix + '.yaml', 'w') as f:
        f.write(yaml_txt)
    return True, f'{w}x{h} 格 @ {res}m'


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print('用法: save_map.py <路径前缀>')
        sys.exit(2)
    ok, msg = save(sys.argv[1])
    print(('OK: ' if ok else 'FAIL: ') + msg)
    sys.exit(0 if ok else 1)
