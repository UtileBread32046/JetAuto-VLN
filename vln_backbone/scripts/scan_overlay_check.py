#!/usr/bin/env python3
"""B-1 定量闭环判据: 把一帧 /scan 变换到 map 系, 量每个激光点到地图占据栅格的距离
用法: scan_overlay_check.py [--scan-topic /scan] [--max-dist 0.30]
判读: median/p90 残差 + 残差<5cm/<10cm 的点占比 (只统计落点周围已知区域的点)
依赖: TF 链 map→odom(slam) + odom→base(chassis) + base→lidar(URDF)
"""
import sys, math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=5)


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    max_dist = 0.30
    args = sys.argv[1:]
    if '--max-dist' in args:
        max_dist = float(args[args.index('--max-dist') + 1])
    rclpy.init()
    node = Node('scan_overlay_check')
    buf = Buffer()
    TransformListener(buf, node)
    scan_msg = [None]
    map_msg = [None]

    node.create_subscription(LaserScan, '/scan',
                             lambda m: scan_msg.__setitem__(0, m), QOS)
    node.create_subscription(OccupancyGrid, '/map',
                             lambda m: map_msg.__setitem__(0, m), QOS)

    t0 = node.get_clock().now()
    while (scan_msg[0] is None or map_msg[0] is None or
           not buf.can_transform('map', 'lidar_frame', Time())) \
            and (node.get_clock().now() - t0).nanoseconds / 1e9 < 20:
        rclpy.spin_once(node, timeout_sec=0.3)

    if scan_msg[0] is None or map_msg[0] is None:
        print('FAIL: scan 或 map 20s 内没等到'); sys.exit(1)
    try:
        tf = buf.lookup_transform('map', 'lidar_frame', Time())
    except Exception as e:
        print(f'FAIL: TF map→lidar_frame 不可得: {e}'); sys.exit(1)

    scan, grid = scan_msg[0], map_msg[0]
    tx, ty = tf.transform.translation.x, tf.transform.translation.y
    th = yaw(tf.transform.rotation)

    # 激光端点 (lidar_frame 系) → map 系
    ang = scan.angle_min + np.arange(len(scan.ranges)) * scan.angle_increment
    r = np.array(scan.ranges)
    valid = np.isfinite(r) & (r >= scan.range_min) & (r <= scan.range_max)
    r, a = r[valid], ang[valid]
    lx, ly = r * np.cos(a), r * np.sin(a)
    mx = tx + lx * math.cos(th) - ly * math.sin(th)
    my = ty + lx * math.sin(th) + ly * math.cos(th)

    # 地图栅格
    res, w, h = grid.info.resolution, grid.info.width, grid.info.height
    ox, oy = grid.info.origin.position.x, grid.info.origin.position.y
    cells = np.array(grid.data, dtype=np.int16).reshape(h, w)
    cx = ((mx - ox) / res).astype(int)
    cy = ((my - oy) / res).astype(int)
    occ_y, occ_x = np.where(cells == 100)
    if len(occ_x) == 0:
        print('FAIL: 地图里没有任何占据格'); sys.exit(1)

    # 每个点找 3×max_dist 邻域内最近占据格 (换算成 m)
    rad = int(math.ceil(max_dist * 3 / res))
    resid, checked = [], 0
    for px, py, gx, gy in zip(mx, my, cx, cy):
        if 0 <= gx < w and 0 <= gy < h:
            y0, y1 = max(0, gy - rad), min(h, gy + rad + 1)
            x0, x1 = max(0, gx - rad), min(w, gx + rad + 1)
            region = cells[y0:y1, x0:x1]
            if not ((region == 100) | (region == -1)).any():
                continue  # 周围全是自由区=打在已知空地中间, 不算墙判据
            checked += 1
            oy_, ox_ = np.where(region == 100)
            if len(ox_):
                d = np.hypot((ox_ + x0 - gx), (oy_ + y0 - gy)) * res
                resid.append(d.min())
    resid = np.array(resid)
    if not checked:
        print('FAIL: 没有可统计的激光点'); sys.exit(1)
    print(f'位姿: map→lidar tx={tx:.3f} ty={ty:.3f} yaw={math.degrees(th):.1f}°')
    print(f'激光点: 有效 {len(r)} 统计 {checked} (周围含墙/未知区)')
    print(f'离墙残差: median={np.median(resid)*100:.1f}cm p90={np.percentile(resid, 90)*100:.1f}cm '
          f'<5cm 占比={(resid < 0.05).mean()*100:.0f}% <10cm 占比={(resid < 0.10).mean()*100:.0f}%')
    print(f'B-1 判读: {"PASS" if np.median(resid) < 0.10 else "FAIL"} (判据: median <10cm)')
    sys.exit(0)


if __name__ == '__main__':
    main()
