#!/usr/bin/env python3
# render_view.py — 点云透视渲染: 从建图节点自身的位姿"看出去",
# 用画家算法(近遮远)+距离雾化画出人眼视角的点云 — 物体呈现本来形状,
# 与同节点照片并排拼图 = "照片 vs 建出来的图"逐点对照.
# 为什么俯视图不行: 3D 压 2D 丢形状, 竖直物体只剩一条窄带 — 用户看到的就是碎渣.
import os
import sys

import numpy as np
from PIL import Image, ImageDraw

W, H = 640, 420          # 输出渲染分辨率(与照片一致)
FOV_DEG = 70             # 水平视场(模拟人眼)
MAX_DIST = 4.0           # 雾化终点(米)


def load_cloud(path):
    with open(path, 'rb') as f:
        data = f.read()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    header = data[:end].decode(errors='replace')
    n = int(next(l.split()[-1] for l in header.splitlines() if l.startswith('element vertex')))
    dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                   ('r', 'u1'), ('g', 'u1'), ('b', 'u1'),
                   ('nx', '<f4'), ('ny', '<f4'), ('nz', '<f4'), ('curv', '<f4')])
    pts = np.frombuffer(data, dtype=dt, count=n, offset=end)
    xyz = np.stack([pts['x'], pts['y'], pts['z']], 1).astype(np.float32)
    rgb = np.stack([pts['r'], pts['g'], pts['b']], 1).astype(np.float32)
    keep = (xyz[:, 2] > -0.03) & (xyz[:, 2] < 1.8)
    return xyz[keep], rgb[keep]


def load_poses(path):
    out = []
    for line in open(path):
        if line.startswith('#'):
            continue
        p = line.split()
        if len(p) >= 9:
            out.append((int(p[8]), np.array(list(map(float, p[1:4]))),
                        np.array(list(map(float, p[4:8])))))
    return out


def quat_rot(q):
    """四元数(xyzw)→3x3旋转矩阵"""
    x, y, z, w = q
    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - z*w),     2*(x*z + y*w)],
        [2*(x*y + z*w),     1 - 2*(x*x + z*z), 2*(y*z - x*w)],
        [2*(x*z - y*w),     2*(y*z + x*w),     1 - 2*(x*x + y*y)]])


def render_view(xyz, rgb, t, q):
    """从位姿(t,q)渲染透视点云图. 返回 PIL Image."""
    R = quat_rot(q)                       # body←map
    Pb = (xyz - t) @ R.T                  # 世界点→车体系(x前y左z上)
    cam = np.stack([-Pb[:, 1], -Pb[:, 2], Pb[:, 0]], 1)   # →光学系(X右Y下Z前)
    valid = cam[:, 2] > 0.15
    cam = cam[valid]
    col = rgb[valid]
    dist = np.linalg.norm(cam, axis=1)
    fx = W / (2 * np.tan(np.radians(FOV_DEG) / 2))
    u = (fx * cam[:, 0] / cam[:, 2] + W / 2).astype(int)
    v = (fx * cam[:, 1] / cam[:, 2] + H / 2).astype(int)
    inb = (u >= 0) & (u < W) & (v >= 0) & (v < H)
    u, v, col, dist = u[inb], v[inb], col[inb], dist[inb]
    # 画家算法: 远→近画, 近点覆盖远点
    order = np.argsort(-dist)
    img = Image.new('RGB', (W, H), (16, 18, 22))
    d = ImageDraw.Draw(img)
    fog = np.clip(1.0 - dist / MAX_DIST, 0.3, 1.0)        # 远处暗=深度感
    for i in order:
        ds = dist[i]
        sz = max(1, min(4, int(3.0 / max(ds, 0.3))))
        c = tuple(int(v * fog[i]) for v in col[i])
        d.rectangle([u[i], v[i], u[i] + sz, v[i] + sz], fill=c)
    d.text((8, 8), 'point cloud from robot view', fill=(180, 200, 220))
    return img


def main():
    ply = sys.argv[1] if len(sys.argv) > 1 else '/tmp/vslam_export/map_cloud.ply'
    poses_f = sys.argv[2] if len(sys.argv) > 2 else '/tmp/vslam_export/map_poses.txt'
    photo_dir = sys.argv[3] if len(sys.argv) > 3 else '/tmp/vslam_imgs/vslam_1114_113047_rgb'
    out_dir = sys.argv[4] if len(sys.argv) > 4 else '/home/ubuntu/web_control/img'
    xyz, rgb = load_cloud(ply)
    poses = load_poses(poses_f)
    print(f'点云 {len(xyz)} 点, 位姿 {len(poses)} 个')

    cards = []
    for nid, t, q in poses:
        photo_p = os.path.join(photo_dir, f'{nid}.jpg')
        if not os.path.exists(photo_p):
            continue
        view = render_view(xyz, rgb, t, q)
        photo = Image.open(photo_p)
        # 对照卡: 左照片右点云渲染, 下方标注节点号
        card = Image.new('RGB', (W * 2 + 12, H + 26), (12, 12, 16))
        card.paste(photo.resize((W, H)), (0, 0))
        card.paste(view, (W + 12, 0))
        dr = ImageDraw.Draw(card)
        dr.text((6, H + 6), f'node {nid}: PHOTO (camera)', fill=(120, 220, 120))
        dr.text((W + 18, H + 6), 'POINT CLOUD (same view)', fill=(240, 200, 120))
        p = os.path.join(out_dir, f'vslam_pair_{nid:02d}.png')
        card.save(p)
        cards.append(p)
        print('对照卡:', p)
    print(f'完成 {len(cards)} 张对照卡')


if __name__ == '__main__':
    main()
