#!/usr/bin/env python3
# render_ply.py — 从 rtabmap-export 导出的全库组装云(PLY)渲染高质量 TOP+SIDE 图
# 为什么不用 /cloud_map 快照: 运行时组装云只给了全库的 ~1/3(11-14 实测 7662 vs 25854 点),
# 且快照里渣点(深度飞点/边缘悬空点)没滤 — 页面上就是"碎渣".
# 清渣管线: z截断(地面下/天花板渣) → 体素匀化(2.5cm) → 孤立体素剔除(26邻域<3个邻居=渣).
# 用法: python3 render_ply.py /tmp/vslam_export/map_cloud.ply [poses.txt] [输出png]
import struct
import sys

import numpy as np
from PIL import Image, ImageDraw

VOX = 0.025          # 体素边(米)
Z_MIN, Z_MAX = -0.03, 1.60   # 保留的 z 范围(地面~-3cm 到家具顶)
MIN_NEIGHBORS = 3    # 26邻域里邻居少于这个数 = 孤立渣, 剔
PX_PER_M = 110       # 出图比例尺


def read_ply(path):
    with open(path, 'rb') as f:
        data = f.read()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    header = data[:end].decode(errors='replace')
    n = int(next(l.split()[-1] for l in header.splitlines() if l.startswith('element vertex')))
    # rtabmap-export 默认: x y z (f4) rgb (u1) normal (f4) curvature (f4) = 31B packed
    dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                   ('r', 'u1'), ('g', 'u1'), ('b', 'u1'),
                   ('nx', '<f4'), ('ny', '<f4'), ('nz', '<f4'), ('curv', '<f4')])
    pts = np.frombuffer(data, dtype=dt, count=n, offset=end)
    return pts


def clean(pts):
    xyz = np.stack([pts['x'], pts['y'], pts['z']], 1).astype(np.float64)
    keep = (xyz[:, 2] > Z_MIN) & (xyz[:, 2] < Z_MAX)
    xyz, rgb = xyz[keep], np.stack([pts['r'], pts['g'], pts['b']], 1)[keep]
    # 体素匀化: key→均值
    key = np.floor(xyz / VOX).astype(np.int64)
    kk = key[:, 0] * 400003 + key[:, 1] * 1009 + key[:, 2]   # 线性组合作一维key
    uniq, inv = np.unique(kk, return_inverse=True)
    cnt = np.bincount(inv)
    summ = np.zeros((len(uniq), 3))
    np.add.at(summ, inv, xyz)
    sumc = np.zeros((len(uniq), 3), dtype=np.int64)
    np.add.at(sumc, inv, rgb)
    vxyz = summ / cnt[:, None]
    vrgb = (sumc / cnt[:, None]).astype(np.float64)
    # 11-16: 自动亮度增益+饱和度 — rtabmap grid 采样混入暗/灰点(实拍色相发闷),
    # 按 P90 亮度拉到 210, 饱和度 1.35x, 保留实拍色相
    lum = vrgb @ np.array([0.299, 0.587, 0.114])
    p90 = max(40.0, float(np.percentile(lum, 90)))
    gain = min(2.4, 210.0 / p90)
    mean = vrgb.mean(1, keepdims=True)
    vrgb = np.clip((mean + (vrgb - mean) * 1.35) * gain, 0, 255).astype(np.uint8)
    # 孤立体素剔除: densify 到包围盒 3D 数组, 26邻域卷积
    lo = vxyz.min(0)
    idx = np.floor((vxyz - lo) / VOX).astype(int)
    dims = idx.max(0) + 3
    if np.prod(dims) < 200_000_000:
        grid = np.zeros(dims, dtype=np.int32)
        grid[idx[:, 0] + 1, idx[:, 1] + 1, idx[:, 2] + 1] = 1
        acc = np.zeros(dims, dtype=np.int32)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for dz in (-1, 0, 1):
                    if dx or dy or dz:
                        acc[1:-1, 1:-1, 1:-1] += grid[1 + dx:grid.shape[0] - 1 + dx,
                                                      1 + dy:grid.shape[1] - 1 + dy,
                                                      1 + dz:grid.shape[2] - 1 + dz]
        alive = acc[idx[:, 0] + 1, idx[:, 1] + 1, idx[:, 2] + 1] + grid[idx[:, 0] + 1, idx[:, 1] + 1, idx[:, 2] + 1] >= MIN_NEIGHBORS
        vxyz, vrgb = vxyz[alive], vrgb[alive]
    return vxyz, vrgb


def render_top(vxyz, vrgb, poses, out_path):
    lo = vxyz.min(0)
    w, h = int((vxyz[:, 0] - lo[0]).max() * PX_PER_M) + 120, int((vxyz[:, 1] - lo[1]).max() * PX_PER_M) + 120
    w, h = max(w, 500), max(h, 500)
    img = Image.new('RGB', (w, h), (12, 12, 16))
    d = ImageDraw.Draw(img)
    # 网格 0.5m
    for gx in range(0, w, int(0.5 * PX_PER_M)):
        d.line([(gx, 0), (gx, h)], fill=(26, 26, 32))
    for gy in range(0, h, int(0.5 * PX_PER_M)):
        d.line([(0, gy), (w, gy)], fill=(26, 26, 32))
    px = ((vxyz[:, 0] - lo[0]) * PX_PER_M + 60).astype(int)
    py = h - ((vxyz[:, 1] - lo[1]) * PX_PER_M + 60).astype(int)   # ROS y 上翻到屏幕上
    # 密度调亮: 同像素点越多越实
    cell = {}
    for i in range(len(px)):
        cell.setdefault((px[i], py[i]), []).append(i)
    for (cx, cy), idxs in cell.items():
        c = vrgb[idxs].mean(0).astype(int)
        boost = 0.9 + 0.7 * min(1.0, len(idxs) / 6)
        d.rectangle([cx, cy, cx + 2, cy + 2],
                    fill=tuple(min(255, int(v * boost)) for v in c))
    # 轨迹
    if poses is not None:
        pts = [(int((x - lo[0]) * PX_PER_M + 60), h - int((y - lo[1]) * PX_PER_M + 60)) for x, y in poses]
        if len(pts) > 1:
            d.line(pts, fill=(255, 60, 60), width=3)
        d.line([pts[0], (pts[0][0] + 18, pts[0][1])], fill=(255, 200, 0), width=3)  # 起点朝向
        d.ellipse([pts[0][0] - 5, pts[0][1] - 5, pts[0][0] + 5, pts[0][1] + 5], outline=(255, 200, 0), width=2)
    d.text((10, 8), f'TOP (x-y)  {len(vxyz)} voxels  {PX_PER_M}px/m  grid=0.5m', fill=(200, 200, 200))
    img.save(out_path)


def render_side(vxyz, vrgb, out_path):
    lo = vxyz.min(0)
    w = int((vxyz[:, 0] - lo[0]).max() * PX_PER_M) + 120
    h = int((vxyz[:, 2] - lo[2]).max() * PX_PER_M) + 120
    img = Image.new('RGB', (w, h), (12, 12, 16))
    d = ImageDraw.Draw(img)
    px = ((vxyz[:, 0] - lo[0]) * PX_PER_M + 60).astype(int)
    pz = h - ((vxyz[:, 2] - lo[2]) * PX_PER_M + 60).astype(int)
    for i in range(len(px)):
        d.rectangle([px[i], pz[i], px[i] + 2, pz[i] + 2], fill=tuple(vrgb[i]))
    d.text((10, 8), 'SIDE (x-z)', fill=(200, 200, 200))
    img.save(out_path)


def render_occ(vxyz, vrgb, poses, out_path):
    """伪占据俯视图: 障碍层(z 0.08~1.2m, 家具/桌腿/墙脚)按真彩画实心,
    地面层(z<0.08 可见地面)涂暗青 — 人眼最容易读出房间布局的一张图."""
    obs = vxyz[:, 2] >= 0.08
    grd = ~obs
    lo = vxyz.min(0)
    w = int((vxyz[:, 0] - lo[0]).max() * PX_PER_M) + 120
    h = int((vxyz[:, 1] - lo[1]).max() * PX_PER_M) + 120
    w, h = max(w, 500), max(h, 500)
    img = Image.new('RGB', (w, h), (12, 12, 16))
    d = ImageDraw.Draw(img)
    for gx in range(0, w, int(0.5 * PX_PER_M)):
        d.line([(gx, 0), (gx, h)], fill=(26, 26, 32))
    for gy in range(0, h, int(0.5 * PX_PER_M)):
        d.line([(0, gy), (w, gy)], fill=(26, 26, 32))
    def proj(arr):
        return ((arr[:, 0] - lo[0]) * PX_PER_M + 60).astype(int), h - ((arr[:, 1] - lo[1]) * PX_PER_M + 60).astype(int)
    gpx, gpy = proj(vxyz[grd])
    for i in range(len(gpx)):
        d.rectangle([gpx[i], gpy[i], gpx[i] + 2, gpy[i] + 2], fill=(52, 66, 74))
    opx, opy = proj(vxyz[obs])
    oc = vrgb[obs]
    for i in range(len(opx)):
        d.rectangle([opx[i], opy[i], opx[i] + 2, opy[i] + 2], fill=tuple(oc[i]))
    if poses is not None:
        pts = [(int((x - lo[0]) * PX_PER_M + 60), h - int((y - lo[1]) * PX_PER_M + 60)) for x, y in poses]
        if len(pts) > 1:
            d.line(pts, fill=(255, 60, 60), width=3)
        d.ellipse([pts[0][0] - 5, pts[0][1] - 5, pts[0][0] + 5, pts[0][1] + 5], outline=(255, 200, 0), width=2)
    d.text((10, 8), f'OCCUPANCY (x-y)  obstacles={obs.sum()} ground={grd.sum()}  red=track', fill=(200, 200, 200))
    img.save(out_path)


def main():
    ply = sys.argv[1] if len(sys.argv) > 1 else '/tmp/vslam_export/map_cloud.ply'
    poses_f = sys.argv[2] if len(sys.argv) > 2 else '/tmp/vslam_export/map_poses.txt'
    out = sys.argv[3] if len(sys.argv) > 3 else '/home/ubuntu/web_control/img/rtabmap_3d_full'
    pts = read_ply(ply)
    n0 = len(pts)
    vxyz, vrgb = clean(pts)
    poses = None
    try:
        p = np.loadtxt(poses_f)
        poses = p[:, 1:3] if p.ndim > 1 else None
    except Exception:
        pass
    render_top(vxyz, vrgb, poses, out + '_top.png')
    render_side(vxyz, vrgb, out + '_side.png')
    render_occ(vxyz, vrgb, poses, out + '_occ.png')
    print(f'原始 {n0} 点 → 清渣后 {len(vxyz)} 体素 → 已渲染 {out}_{{top,side,occ}}.png')


if __name__ == '__main__':
    main()
