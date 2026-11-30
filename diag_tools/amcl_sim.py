#!/usr/bin/env python3
# 复刻 AMCL likelihood_field_model 打分, 检验它为何收敛到 (0,0):
# 1) scan 端点按 AMCL 方式预变换到 base 系 (用 base->lidar 安装 TF)
# 2) field = exp(-d²/2σ²), σ=0.08m, clamp 0.6m, 障碍源=occ>=65
# 3) score = Σ(z_hit*field + rand), max_beams=120 抽样
import rclpy, math, time
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import tf2_ros
from scipy.ndimage import distance_transform_edt

rclpy.init()
node = rclpy.create_node('amcl_sim')
st = {}
qos_latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(OccupancyGrid, '/map', lambda m: st.setdefault('map', m), qos_latch)
node.create_subscription(LaserScan, '/scan', lambda m: st.setdefault('scan', m), 1)
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, node)

t0 = time.time()
while time.time() - t0 < 25 and ('map' not in st or 'scan' not in st):
    rclpy.spin_once(node, timeout_sec=0.2)
t0 = time.time()
while time.time() - t0 < 2.5:
    rclpy.spin_once(node, timeout_sec=0.2)

m, s = st['map'], st['scan']
W, H, res = m.info.width, m.info.height, m.info.resolution
ox, oy = m.info.origin.position.x, m.info.origin.position.y
g = np.array(m.data, dtype=np.int32).reshape(H, W)

# ---- AMCL likelihood field ----
SIG, MAXD, Z_HIT, Z_RAND = 0.08, 0.6, 0.7, 0.3/0.05   # z_rand/z_max
d_m = distance_transform_edt(g < 65) * res            # 米
field = np.exp(-d_m * d_m / (2 * SIG * SIG))
field[d_m > MAXD] = 0.0

# ---- scan -> base 系 (复刻 AMCL 预变换) ----
T = buf.lookup_transform('base_footprint', 'lidar_frame', rclpy.time.Time())
ltx, lty = T.transform.translation.x, T.transform.translation.y
q = T.transform.rotation
lyaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
ca, sa = math.cos(lyaw), math.sin(lyaw)
bx_l, by_l = [], []
a = s.angle_min
for r in s.ranges:
    if s.range_min < r < min(s.range_max, 6.0):
        lx, ly = r * math.cos(a), r * math.sin(a)
        bx_l.append(ltx + lx*ca - ly*sa)
        by_l.append(lty + lx*sa + ly*ca)
    a += s.angle_increment
bx = np.array(bx_l); by = np.array(by_l)
step = max(1, len(bx) // 120)                # max_beams=120
bx, by = bx[::step], by[::step]
N = len(bx)
print(f'base系点 {N} (安装TF: t=({ltx:.3f},{lty:.3f}) yaw={math.degrees(lyaw):.0f}°)')

def score(x, y, yaw):
    c, sn = math.cos(yaw), math.sin(yaw)
    mx = x + bx*c - by*sn
    my = y + bx*sn + by*c
    gx = ((mx - ox) / res).astype(int)
    gy = ((my - oy) / res).astype(int)
    inb = (gx >= 0) & (gx < W) & (gy >= 0) & (gy < H)
    f = np.where(inb, field[np.clip(gy, 0, H-1), np.clip(gx, 0, W-1)], 0.0)
    return float((Z_HIT * f + Z_RAND).sum())

# AMCL 当前 TF 位姿 (map->base_footprint)
T2 = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
ax, ay = T2.transform.translation.x, T2.transform.translation.y
q2 = T2.transform.rotation
ayaw = math.atan2(2*(q2.w*q2.z+q2.x*q2.y), 1-2*(q2.y*q2.y+q2.z*q2.z))
sB = score(ax, ay, ayaw)
sA = score(-0.46, 0.50, math.radians(-82))
print(f'AMCL 当前 ({ax:.2f},{ay:.2f},{math.degrees(ayaw):.0f}°): score={sB:.1f}  ({sB/N:.3f}/束)')
print(f'refine 真值 (-0.46,0.50,-82°): score={sA:.1f}  ({sA/N:.3f}/束)')
print('=> AMCL 模型下谁分高, 它收敛到谁就是"理性"的; 分低还收敛=实现有 bug')

# 全图粗扫: AMCL 模型最优解
free = np.argwhere((g >= 0) & (g < 25))
free = free[(free[:,0] % 4 == 0) & (free[:,1] % 4 == 0)]
cwx = ox + (free[:,1]+0.5)*res
cwy = oy + (free[:,0]+0.5)*res
best = (-1, None)
for k in range(36):
    yaw = k*math.pi/18
    c, sn = math.cos(yaw), math.sin(yaw)
    dx = bx*c - by*sn
    dy = bx*sn + by*c
    px = cwx[:,None] + dx[None,:]
    py = cwy[:,None] + dy[None,:]
    gx = ((px-ox)/res).astype(np.int32)
    gy = ((py-oy)/res).astype(np.int32)
    inb = (gx>=0)&(gx<W)&(gy>=0)&(gy<H)
    f = np.where(inb, field[np.clip(gy,0,H-1), np.clip(gx,0,W-1)], 0.0)
    sc = (Z_HIT*f + Z_RAND).sum(axis=1)
    inb_ok = inb.sum(axis=1) > N*0.5
    sc[~inb_ok] = -1
    i = int(np.argmax(sc))
    if sc[i] > best[0]:
        best = (float(sc[i]), (float(cwx[i]), float(cwy[i]), yaw))
bsc, (bx_, by_, byaw_) = best
print(f'\nAMCL 模型全图最优: ({bx_:.2f},{by_:.2f},{math.degrees(byaw_):.0f}°) score={bsc/N:.3f}/束')
