#!/usr/bin/env python3
# render_cloud.py — 渲染俯视+侧视图 PNG
#   默认: 订阅 rtabmap /cloud_map (需 sudo+UDP, root发布)
#   --from-file: 读 cloud_sniffer.py 落盘的最新快照, 零DDS依赖(网页按钮用这条路)
import rclpy, time, sys, os, struct
import numpy as np
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as pc2
from PIL import Image, ImageDraw

CLOUD_CACHE = '/tmp/cloud_map_latest.bin'

if '--from-file' in sys.argv:
    # 快照模式: 不 init rclpy, 任何用户可跑
    if not os.path.exists(CLOUD_CACHE):
        print('✗ 快照不存在(本次会话没出过云图)'); sys.exit(1)
    with open(CLOUD_CACHE, 'rb') as f:
        cloud = deserialize_message(f.read(), PointCloud2)
    age = time.time() - os.path.getmtime(CLOUD_CACHE)
    print(f'快照模式: 云图 {len(cloud.data)//1024}KB, 拍摄于 {age:.0f} 秒前')
else:
    rclpy.init()
    n = rclpy.create_node('render_cloud')
    got = {}
    n.create_subscription(PointCloud2, '/cloud_map', lambda m: got.update(cloud=m), 1)
    t0 = time.time()
    while time.time() - t0 < 60 and 'cloud' not in got:
        rclpy.spin_once(n, timeout_sec=0.5)
    if 'cloud' not in got:
        print('✗ 没收到 /cloud_map'); rclpy.shutdown(); sys.exit(1)
    cloud = got['cloud']
    rclpy.shutdown()

# ---- 读点: rtabmap /cloud_map 自带 rgb 字段(相机本色), 解出来直接真彩渲染 ----
def unpack_rgb(v):
    # rgb 字段是 float32, 位模式里包着 0x00BBGGRR
    try:
        b = struct.pack('<f', float(v))
        u = struct.unpack('<I', b)[0]
        return ((u >> 16) & 255, (u >> 8) & 255, u & 255)
    except Exception:
        return None


raw = list(pc2.read_points(cloud, field_names=('x', 'y', 'z', 'rgb'), skip_nans=True))
pts = np.array([[p[0], p[1], p[2]] for p in raw])
rgbs = [unpack_rgb(p[3]) for p in raw]
has_rgb = any(c and c != (0, 0, 0) for c in rgbs)
print(f'点云 {len(pts)} 点, rgb={"有,真彩渲染" if has_rgb else "无,退回高度着色"}')
if len(pts) < 100:
    print('点太少'); sys.exit(1)

# ---- 俯视图 (x-y) ----
x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
rng = 12.0  # ±12m 视野
W = H = 640
img = Image.new('RGB', (W, H), (10, 12, 16))
d = ImageDraw.Draw(img)
# 1m 网格 + 原点(机器人起步位)十字
m2px = W / (2 * rng)
for gx in range(-int(rng), int(rng) + 1):
    px = int((gx + rng) * m2px)
    d.line((px, 0, px, H), fill=(28, 34, 44))
for gy in range(-int(rng), int(rng) + 1):
    py = H - int((gy + rng) * m2px)
    d.line((0, py, W, py), fill=(28, 34, 44))
cx, cy = int(rng * m2px), H - int(rng * m2px)
d.line((cx - 7, cy, cx + 7, cy), fill=(255, 80, 80)); d.line((cx, cy - 7, cx, cy + 7), fill=(255, 80, 80))
d.text((cx + 8, cy - 16), '起步点', fill=(255, 120, 120))
zmin, zmax = np.percentile(z, 2), np.percentile(z, 98)
zs = np.clip((z - zmin) / max(zmax - zmin, 1e-6), 0, 1)
for i, (xi, yi) in enumerate(zip(x, y)):
    px = int((xi + rng) / (2 * rng) * W)
    py = H - int((yi + rng) / (2 * rng) * H)
    if 0 <= px < W - 1 and 0 <= py < H - 1:
        if has_rgb:
            c = rgbs[i] or (128, 128, 128)
        else:
            zi = zs[i]
            c = (60, int(80 + 120 * zi), int(40 + 200 * zi))
        d.rectangle((px, py, px + 1, py + 1), fill=c)   # 2x2 点, 别太细看不清
d.text((8, 6), 'RTAB-VSLAM 3D map TOP (x-y)' + ('' if has_rgb else ', color=height'), fill=(255, 255, 100))

# ---- 侧视图 (x-z), 同样真彩 ----
img2 = Image.new('RGB', (W, 320), (10, 12, 16))
d2 = ImageDraw.Draw(img2)
for i, (xi, zi) in enumerate(zip(x, z)):
    px = int((xi + rng) / (2 * rng) * W)
    py = 320 - int((zi + 1.5) / 3.0 * 320)   # z -1.5m..1.5m
    if 0 <= px < W - 1 and 0 <= py < 319:
        c = rgbs[i] if (has_rgb and rgbs[i]) else (80, 180, 120)
        d2.rectangle((px, py, px + 1, py + 1), fill=c)
d2.text((8, 6), 'SIDE (x-z)', fill=(255, 255, 100))

out = Image.new('RGB', (W, H + 330), (0, 0, 0))
out.paste(img, (0, 0)); out.paste(img2, (0, H + 10))
out.save('/home/ubuntu/web_control/img/rtabmap_3d.png')
print(f'已渲染 → /img/rtabmap_3d.png  (z范围 {zmin:.2f}~{zmax:.2f}m)')
