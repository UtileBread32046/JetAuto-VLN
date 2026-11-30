#!/usr/bin/env python3
# 决定性实验: 全图穷举(图内点mean口径) — 看这张图的score天花板与最优位置
import math, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformListener

SIG, MAXD = 0.08, 0.6
rclpy.init()
n = rclpy.create_node('exhaust')
st = {}
qos_l = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m), qos_l)
n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), 10)
buf = Buffer()
TransformListener(buf, n)
t0 = time.time()
while time.time() - t0 < 8 and ('map' not in st or 'scan' not in st):
    rclpy.spin_once(n, timeout_sec=0.2)
if 'map' not in st or 'scan' not in st:
    print('EXH_FAIL 数据不全'); raise SystemExit

m = st['map']
info = m.info
g = np.array(m.data, dtype=np.int32).reshape(info.height, info.width)
d_m = distance_transform_edt(g < 65) * info.resolution
field = np.exp(-d_m * d_m / (2 * SIG * SIG)).astype(np.float32)
field[d_m > MAXD] = 0.0
W, H, res = info.width, info.height, info.resolution
ox, oy = info.origin.position.x, info.origin.position.y
print(f'图 {W}x{H} origin ({ox:.2f},{oy:.2f})', flush=True)

sc = st['scan']
try:
    T = buf.lookup_transform('base_footprint', 'lidar_frame', rclpy.time.Time())
    t = T.transform.translation
    q = T.transform.rotation
    yy = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    ltx, lty, lc, ls = t.x, t.y, math.cos(yy), math.sin(yy)
except Exception as e:
    print('EXH_FAIL 无雷达TF', e); raise SystemExit
a = sc.angle_min
xs, ys = [], []
for r in sc.ranges:
    if sc.range_min < r < min(sc.range_max, 6.0):
        lx, ly = r * math.cos(a), r * math.sin(a)
        xs.append(ltx + lx * lc - ly * ls)
        ys.append(lty + lx * ls + ly * lc)
    a += sc.angle_increment
bx = np.asarray(xs[::2], np.float32)
by = np.asarray(ys[::2], np.float32)
N = len(bx)
print(f'波束点 {N} 个 (原始 {len(xs)})', flush=True)

# 全图穷举: 0.1m 步进 + 12° 步进 yaw
gx0 = np.arange(ox + 0.1, ox + W * res - 0.1, 0.10)
gy0 = np.arange(oy + 0.1, oy + H * res - 0.1, 0.10)
results = []
t00 = time.time()
for ti, dyaw in enumerate(np.arange(-180, 180, 12)):
    th = math.radians(dyaw)
    c_, s_ = math.cos(th), math.sin(th)
    # 波束点先转到该朝向 (车体系 → 朝向th的车体系差)
    rx = bx * math.cos(dyaw * math.pi / 180) - by * math.sin(dyaw * math.pi / 180)
    ry = bx * math.sin(dyaw * math.pi / 180) + by * math.cos(dyaw * math.pi / 180)
    for px in gx0:
        X = px + rx
        ix = ((X - ox) / res).astype(np.int32)
        for py in gy0:
            Y = py + ry
            iy = ((Y - oy) / res).astype(np.int32)
            ok = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
            cnt = int(ok.sum())
            if cnt < max(20, N * 0.5):
                continue
            sc_ = float(field[iy[ok], ix[ok]].mean())
            results.append((sc_, px, py, dyaw))
print(f'穷举耗时 {time.time()-t00:.0f}s, 候选 {len(results)}', flush=True)
results.sort(key=lambda r: -r[0])
for i, (sc_, px, py, dyaw) in enumerate(results[:5]):
    print(f'TOP{i+1}: ({px:.2f}, {py:.2f}, {dyaw:.0f}°) score={sc_:.3f}', flush=True)
if results:
    s_all = np.array([r[0] for r in results])
    print(f'全图 score 分布: 均值 {s_all.mean():.3f} p90 {np.percentile(s_all, 90):.3f} max {s_all.max():.3f}', flush=True)
