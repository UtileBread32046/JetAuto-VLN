#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# mcl_loc.py — 蒙特卡洛(粒子滤波)全局定位, 成功后由 start_nav 接 EKF 融合跟踪
# 为什么需要它: 本房间结构重复+雷达倒装, scan 匹配多解 — 穷举 global_loc 只报
# 单个最优解, 错峰时 cost 差异微小必锁错 (11-20/23 "地图飘逸"实锤). 粒子并行
# 假设让数据淘汰错误峰, 且能报告收敛质量, 失败安全回退人工校准.
# 粒子初始化混合: 有 last_pose 时 70% 聚其附近(车没搬→秒收敛) + 30% 全图均匀
# (车被搬过也能全局找回). 成功输出: MCL_RESULT x y yaw score / 失败: MCL_RESULT FAIL
import json
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from scipy.ndimage import distance_transform_edt
from tf2_ros import Buffer, TransformListener

SIG, MAXD = 0.08, 0.6          # 似然场参数, 与 ekf_loc 同款
N_PAR = 3000                    # 粒子数
N_BEAMS = 90                    # 每帧降采样波束数, 与 ekf_loc 同款
BETA = 25.0                     # 权重锐度 (score∈0~1)
TIMEOUT = 75.0                  # 全局搜索上限秒
CONV_XY, CONV_TH = 0.15, 12.0   # 收敛判据: 粒子云 xy/yaw 标准差
MIN_SCORE = 0.40                # 收敛后平均场值下限 (低于=聚到错误位置)
LAST_POSE = '/home/ubuntu/maps/last_pose.json'

sys.stdout.reconfigure(line_buffering=True)
rclpy.init()
n = rclpy.create_node('mcl_loc')
st = {}
qos_l = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda m: st.setdefault('map', m), qos_l)
n.create_subscription(LaserScan, '/scan', lambda m: st.__setitem__('scan', m), 10)
buf = Buffer()
TransformListener(buf, n)

def fail(why):
    print(f'[mcl] ✗ {why}', flush=True)
    print('MCL_RESULT FAIL', flush=True)
    sys.exit(2)

# ---- 等地图+扫描 ----
t0 = time.time()
while time.time() - t0 < 20 and ('map' not in st or 'scan' not in st):
    rclpy.spin_once(n, timeout_sec=0.2)
if 'map' not in st:
    fail('10s 没收到 /map (map_server 没激活?)')
if 'scan' not in st:
    fail('10s 没收到 /scan')

# ---- 似然场 (ekf_loc 同款) ----
m = st['map']
info = m.info
g = np.array(m.data, dtype=np.int32).reshape(info.height, info.width)
d_m = distance_transform_edt(g < 65) * info.resolution
field = np.exp(-d_m * d_m / (2 * SIG * SIG)).astype(np.float32)
field[d_m > MAXD] = 0.0
W, H, res = info.width, info.height, info.resolution
ox, oy = info.origin.position.x, info.origin.position.y
print(f'[mcl] 地图 {W}x{H} field 就绪', flush=True)

# ---- 雷达安装 TF (base_footprint→lidar_frame, 含倒装) ----
lidar_tf = None
while lidar_tf is None and time.time() - t0 < 20:
    rclpy.spin_once(n, timeout_sec=0.2)
    try:
        T = buf.lookup_transform('base_footprint', 'lidar_frame', rclpy.time.Time())
        t = T.transform.translation
        q = T.transform.rotation
        yy = math.atan2(2 * (q.w * q.z + q.x * q.y),
                        1 - 2 * (q.y * q.y + q.z * q.z))
        lidar_tf = (t.x, t.y, math.cos(yy), math.sin(yy))
    except Exception:
        pass
if lidar_tf is None:
    fail('拿不到雷达安装 TF')

def scan_points(sc):
    """有效波束 → base 系笛卡尔, 降采样到 N_BEAMS (ekf_loc 同款)"""
    ltx, lty, lc, ls = lidar_tf
    a = sc.angle_min
    xs, ys = [], []
    for r in sc.ranges:
        if sc.range_min < r < min(sc.range_max, 6.0):
            lx, ly = r * math.cos(a), r * math.sin(a)
            xs.append(ltx + lx * lc - ly * ls)
            ys.append(lty + lx * ls + ly * lc)
        a += sc.angle_increment
    if len(xs) < 20:
        return None
    step = max(1, len(xs) // N_BEAMS)
    return np.asarray(xs[::step], np.float32), np.asarray(ys[::step], np.float32)

# ---- 蒙特卡洛全图假设评估 (确定性网格版) ----
# 11-23 实锤: 纯随机粒子撒全图, "位置+朝向"双对真值邻域的覆盖概率极低,
# 且车静止时无运动信息消歧 → 聚不拢/聚错. 改为全图假设的确定性穷举评估
# (粗0.25m/12° 一级向量化一次算 + top 邻域细搜), 数学上是粒子滤波的网格极限,
# 静止可用, ~秒级. start_nav 拿到结果后接 EKF 融合跟踪.

lp = None
try:
    d = json.load(open(LAST_POSE))
    lp = (float(d['x']), float(d['y']), float(d['yaw']))
except Exception:
    pass

sc = st.get('scan')
pts = scan_points(sc)
if pts is None:
    fail('当前 scan 无有效波束')
bx, by = pts
N = len(bx)
print(f'[mcl] 波束点 {N} 个, 开始全图假设评估...', flush=True)

def eval_cands(cands):
    """cands (M,3) → (M,) 图内点 mean-field (图内点<一半的假设记 0)"""
    c = np.cos(cands[:, 2])[:, None]
    s = np.sin(cands[:, 2])[:, None]
    X = cands[:, 0][:, None] + bx[None, :] * c - by[None, :] * s
    Y = cands[:, 1][:, None] + bx[None, :] * s + by[None, :] * c
    ix = ((X - ox) / res).astype(np.int32)
    iy = ((Y - oy) / res).astype(np.int32)
    okm = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
    cnt = okm.sum(axis=1)
    # clip 后索引 (越界点被 okm 乘成 0), 与 ekf_loc.scan_score 同款
    fv = field[np.clip(iy, 0, H - 1), np.clip(ix, 0, W - 1)] * okm
    out = np.zeros(len(cands), np.float32)
    good = cnt >= max(20, N * 0.5)
    out[good] = fv.sum(axis=1)[good] / cnt[good]
    return out

# 粗: 全图 0.25m / 10°
gx = np.arange(ox + 0.125, ox + W * res, 0.25)
gy = np.arange(oy + 0.125, oy + H * res, 0.25)
ga = np.arange(-180, 180, 10)
cands = np.array([(x, y, math.radians(a)) for a in ga for x in gx for y in gy])
print(f'[mcl] 粗搜 {len(cands)} 个假设...', flush=True)
sc_c = eval_cands(cands)
# 11-30 连续性先验 (镜像峰抑制): 这个房间 180° 对称, 穷举在真峰与镜像峰之间
# 反复锁错 (两次定位差 6 米、都满分, 11-29 实锤). 有 last_pose 时, 对距离
# last_pose >2m 或朝向差 >100° 的假设压 0.35 倍 — 连续解优先, 镜像峰被抑制.
if lp is not None:
    d_lp = np.hypot(cands[:, 0] - lp[0], cands[:, 1] - lp[1])
    dyaw = np.abs((np.degrees(cands[:, 2]) - lp[2] + 180) % 360 - 180)
    pen = (d_lp > 2.0) | (dyaw > 100)
    sc_c = sc_c * np.where(pen, 0.35, 1.0).astype(np.float32)
    print(f'[mcl] 连续性先验: 惩罚假设 {int(pen.sum())} 个 (镜像峰抑制)', flush=True)
top = np.argsort(-sc_c)[:20]
print(f'[mcl] 粗搜最优 score={float(sc_c[top[0]]):.2f}', flush=True)

# 细: top20 邻域 0.05m / 2°
fine = []
for i in top:
    cx, cy, ca = cands[i]
    fx = np.arange(cx - 0.2, cx + 0.21, 0.05)
    fy = np.arange(cy - 0.2, cy + 0.21, 0.05)
    fa = ca + np.radians(np.arange(-6, 6.1, 2))
    fine.extend([(x, y, a) for a in fa for x in fx for y in fy])
fine = np.array(fine)
sc_f = eval_cands(fine)
j = int(np.argmax(sc_f))
bx_, by_, bth = fine[j]
bs = float(sc_f[j])
print(f'[mcl] 细搜最优 ({bx_:.2f}, {by_:.2f}, {math.degrees(bth):.0f}°) score={bs:.2f}', flush=True)

# 180° 对称性诊断: 本房间结构重复, 穷举/MCL 可能锁到镜像峰 (11-25 "每回点导航
# 图翻180°"实锤). 输出最优解与其 180° 镜像的 score 对比, 供消歧与记录.
c18, s18 = math.cos(bth + math.pi), math.sin(bth + math.pi)
X18 = bx_ + bx * c18 - by * s18
Y18 = by_ + bx * s18 + by * c18
ix18 = ((X18 - ox) / res).astype(np.int32)
iy18 = ((Y18 - oy) / res).astype(np.int32)
ok18 = (ix18 >= 0) & (ix18 < W) & (iy18 >= 0) & (iy18 < H)
sc18 = float(field[np.clip(iy18, 0, H-1), np.clip(ix18, 0, W-1)].mean()) if ok18.any() else 0.0
gap = bs - sc18
print(f'[mcl] 180°镜像对: 最优 {bs:.2f} vs 镜像 {sc18:.2f} (差 {gap:+.2f})', flush=True)
if abs(gap) < 0.10:
    warn18 = '⚠ 180°双峰等高(真歧义)'
else:
    warn18 = '✓ 最优峰显著高于镜像'
print(f'[mcl] {warn18}', flush=True)

if bs < MIN_SCORE:
    fail(f'全图最优 score={bs:.2f} < {MIN_SCORE} — 图/scan 数据质量不足以定位, '
         '请重建一轮高质量的图(慢速,多直线)或「📍校准位置」人工指认')
print(f'[mcl] ✓ 全局定位成功 ({bx_:.2f}, {by_:.2f}, {math.degrees(bth):.0f}°) '
      f'score={bs:.2f} 耗时={time.time()-t0:.1f}s', flush=True)
print(f'MCL_RESULT {bx_:.2f} {by_:.2f} {math.degrees(bth):.1f} {bs:.2f}', flush=True)
n.destroy_node()
rclpy.shutdown()
