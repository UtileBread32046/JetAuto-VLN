#!/usr/bin/env python3
# eval_pose.py — 用统一评分器对比若干候选位姿（判断 EKF 收敛结果 vs 全局搜索结果谁对）
# 用法: eval_pose.py x1 y1 yaw1_deg [x2 y2 yaw2_deg ...]
import rclpy, math, sys, time
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import tf2_ros
from scipy.ndimage import distance_transform_edt

rclpy.init()
node = rclpy.create_node('eval_pose')
st = {}
qos_latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(OccupancyGrid, '/map', lambda m: st.update(map=m), qos_latch)
node.create_subscription(LaserScan, '/scan', lambda m: st.update(scan=m), 1)
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, node)

t0 = time.time()
while time.time() - t0 < 35 and ('map' not in st or 'scan' not in st):
    rclpy.spin_once(node, timeout_sec=0.2)
t0 = time.time()
while time.time() - t0 < 2.5:
    rclpy.spin_once(node, timeout_sec=0.1)

m, s = st['map'], st['scan']
W, H, res = m.info.width, m.info.height, m.info.resolution
ox, oy = m.info.origin.position.x, m.info.origin.position.y
g = np.array(m.data, dtype=np.int32).reshape(H, W)
d_m = distance_transform_edt(g < 65) * res
field = np.exp(-d_m * d_m / (2 * 0.08 ** 2)).astype(np.float32)
field[d_m > 0.6] = 0.0

# scan → base 系（经安装 TF, 雷达 yaw=π 的坑）
T = buf.lookup_transform('base_footprint', 'lidar_frame', rclpy.time.Time())
t = T.transform.translation
lyaw = math.atan2(2 * (T.transform.rotation.w * T.transform.rotation.z +
                       T.transform.rotation.x * T.transform.rotation.y),
                  1 - 2 * (T.transform.rotation.y ** 2 + T.transform.rotation.z ** 2))
lc, ls = math.cos(lyaw), math.sin(lyaw)
bx_l, by_l = [], []
a = s.angle_min
for r in s.ranges:
    if s.range_min < r < min(s.range_max, 6.0):
        lx, ly = r * math.cos(a), r * math.sin(a)
        bx_l.append(t.x + lx * lc - ly * ls)
        by_l.append(t.y + lx * ls + ly * lc)
    a += s.angle_increment
step = max(1, len(bx_l) // 90)
bx = np.asarray(bx_l[::step], dtype=np.float32)
by = np.asarray(by_l[::step], dtype=np.float32)
print(f'波束 {len(bx)}, 安装 yaw={math.degrees(lyaw):.0f}°')

# 最近障碍剖面（车体坐标系, 8 扇区）—— 结构指纹
sect = []
for k in range(8):
    lo, hi = -math.pi + k * math.pi / 4, -math.pi + (k + 1) * math.pi / 4
    idx = [i for i in range(len(bx_l)) if lo <= math.atan2(by_l[i], bx_l[i]) < hi]
    sect.append(min(math.hypot(bx_l[i], by_l[i]) for i in idx) if idx else -1)
print('最近障碍指纹(8扇区, 车头朝 -π+45°*k 边界):', ' '.join(f'{v:.2f}' for v in sect))

args = sys.argv[1:]
for i in range(0, len(args), 3):
    x, y, deg = float(args[i]), float(args[i + 1]), float(args[i + 2])
    yaw = math.radians(deg)
    c, sn = math.cos(yaw), math.sin(yaw)
    px = x + bx * c - by * sn
    py = y + bx * sn + by * c
    gx = ((px - ox) / res).astype(np.int32)
    gy = ((py - oy) / res).astype(np.int32)
    inb = (gx >= 0) & (gx < W) & (gy >= 0) & (gy < H)
    f = field[np.clip(gy, 0, H - 1), np.clip(gx, 0, W - 1)] * inb
    print(f'位姿 ({x:+.2f},{y:+.2f},{deg:+.0f}°): score={f.mean():.3f}  '
          f'贴墙率={(f>0.3).mean()*100:.0f}%  出界率={(~inb).mean()*100:.0f}%')
rclpy.shutdown()
