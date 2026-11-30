#!/usr/bin/env python3
# render_view2.py — 从导出的原始 RGB+Depth 图直接重建点云(绕开 rtabmap Grid 栅格过滤),
# 按建图位姿拼到地图系, 透视渲染"车眼里的世界", 与照片并排对照.
# v1 用 db 组装云(5cm 占据栅格+分割过滤, 每节点只剩几百点) → 对照卡空荡 — 根因在此.
# 用法: python3 render_view2.py <rgb目录> <depth目录> <calib目录> <poses.txt> <输出目录>
import os
import sys
import time

import numpy as np
from PIL import Image, ImageDraw

W, H = 640, 420
FOV_DEG = 80
PITCH_DEG = -14        # 固定俯角(模拟相机朝前微下), 保证观感与照片接近
MAX_DIST = 5.0
STRIDE = 2            # 渲染点抽稀(每 N 点画 1), 防百万点拖死 PIL


def quat_rot(q):
    """v3: 只取yaw(丢roll/pitch) — 底盘odom的roll/pitch漂移会让渲染地平线歪斜,
    用户看对照卡得歪脖子. 渲染永远水平, pitch由固定俯角参数模拟相机安装."""
    x, y, z, w = q
    yaw = np.arctan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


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


def node_cloud(rgb_p, dep_p):
    """单节点: RGB+Depth → 车体系点云(x前y左z上, 米). 深度320x240, RGB640x480."""
    rgb = np.asarray(Image.open(rgb_p)).astype(np.float32)[::2, ::2]   # →320x240
    dep = np.asarray(Image.open(dep_p)).astype(np.float32) / 1000.0    # mm→m
    h, w = dep.shape
    fx, fy = 545.14 / 2, 545.14 / 2
    cx, cy = 317.15 / 2, 236.07 / 2
    v, u = np.mgrid[0:h, 0:w]
    ok = (dep > 0.25) & (dep < 5.0)
    z = dep[ok]
    x = (u[ok] - cx) / fx * z
    y = (v[ok] - cy) / fy * z
    # 相机光学系(x右y下z前) → 车体系(x前y左z上): [ -y, z, -x ]
    pb = np.stack([-y, z, -x], 1)
    col = rgb[ok]
    return pb, col


def main():
    rgb_dir, dep_dir, poses_f, out_dir = (sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4])
    poses = load_poses(poses_f)
    all_p, all_c = [], []
    for nid, t, q in poses:
        rp, dp = f'{rgb_dir}/{nid}.jpg', f'{dep_dir}/{nid}.png'
        if not (os.path.exists(rp) and os.path.exists(dp)):
            continue
        pb, col = node_cloud(rp, dp)
        R = quat_rot(q)
        pw = pb @ R + t                     # 车系→地图系
        all_p.append(pw)
        all_c.append(col)
    xyz = np.concatenate(all_p)
    rgb = np.concatenate(all_c)
    print(f'原始重建 {len(xyz)} 点(19节点深度直读)')

    # 3cm 体素下采样
    key = np.floor(xyz / 0.03).astype(np.int64)
    kk = key[:, 0] * 400003 + key[:, 1] * 1009 + key[:, 2]
    uniq, inv = np.unique(kk, return_inverse=True)
    cnt = np.bincount(inv)
    summ = np.zeros((len(uniq), 3))
    sumc = np.zeros((len(uniq), 3))
    np.add.at(summ, inv, xyz)
    np.add.at(sumc, inv, rgb)
    xyz = summ / cnt[:, None]
    rgb = (sumc / cnt[:, None]).astype(np.float32)
    print(f'体素后 {len(xyz)} 点')

    fx = W / (2 * np.tan(np.radians(FOV_DEG) / 2))
    for nid, t, q in poses:
        rp = f'{rgb_dir}/{nid}.jpg'
        if not os.path.exists(rp):
            continue
        R = quat_rot(q)
        Pb = (xyz - t) @ R.T
        # 车体系→相机光学系后再加固定俯角(绕X_cam转PITCH_DEG)
        cam = np.stack([-Pb[:, 1], -Pb[:, 2], Pb[:, 0]], 1)
        cp, sp = np.cos(np.radians(PITCH_DEG)), np.sin(np.radians(PITCH_DEG))
        cam = np.stack([cam[:, 0], cp*cam[:, 1] - sp*cam[:, 2], sp*cam[:, 1] + cp*cam[:, 2]], 1)
        valid = cam[:, 2] > 0.15
        cam, col = cam[valid], rgb[valid]
        dist = np.linalg.norm(cam, axis=1)
        u = (fx * cam[:, 0] / cam[:, 2] + W / 2).astype(int)
        v = (fx * cam[:, 1] / cam[:, 2] + H / 2).astype(int)
        inb = (u >= 0) & (u < W) & (v >= 0) & (v < H)
        u, v, col, dist = u[inb], v[inb], col[inb], dist[inb]
        # 抽稀(画家算法逐点画是瓶颈, 8万点内流畅)
        if len(u) > 120000:
            sel = np.random.RandomState(0).choice(len(u), 120000, replace=False)
            u, v, col, dist = u[sel], v[sel], col[sel], dist[sel]
        order = np.argsort(-dist)
        img = Image.new('RGB', (W, H), (16, 18, 22))
        d = ImageDraw.Draw(img)
        d.line([(0, H//2), (W, H//2)], fill=(60, 70, 80))          # 地平线参考
        for gx in range(0, W, W//6):
            d.line([(gx, 0), (gx, H)], fill=(30, 34, 40))
        fog = np.clip(1.0 - dist / MAX_DIST, 0.62, 1.0)
        for i in order:
            sz = max(2, min(6, int(4.5 / max(dist[i], 0.3))))
            d.rectangle([u[i], v[i], u[i] + sz, v[i] + sz],
                        fill=tuple(min(255, int(c * fog[i] * 1.35)) for c in col[i]))
        # 对照卡
        photo = Image.open(rp)
        card = Image.new('RGB', (W * 2 + 12, H + 26), (12, 12, 16))
        card.paste(photo.resize((W, H)), (0, 0))
        card.paste(img, (W + 12, 0))
        dr = ImageDraw.Draw(card)
        dr.text((6, H + 6), f'node {nid}: PHOTO (camera)', fill=(120, 220, 120))
        dr.text((W + 18, H + 6), 'POINT CLOUD (raw depth, same view)', fill=(240, 200, 120))
        card.save(f'{out_dir}/vslam_pair_{nid:02d}.png')
        print(f'node {nid} 对照卡完成')

    # ---- 全局等距"上帝视角": 一张图看全整个重建 ----
    center = xyz.mean(0)
    span = np.ptp(xyz, axis=0)
    camDist = float(max(3.0, max(span) * 1.1))
    pitch = np.radians(42)
    q0 = poses[0][2]
    yaw0 = np.arctan2(2*(q0[3]*q0[2] + q0[0]*q0[1]), 1 - 2*(q0[1]**2 + q0[2]**2))
    ex = center[0] + camDist*np.cos(pitch)*(-np.sin(yaw0))
    ey = center[1] + camDist*np.cos(pitch)*(-np.cos(yaw0))
    ez = center[2] + camDist*np.sin(pitch)
    dvec = np.array([center[0]-ex, center[1]-ey, center[2]-ez]); dvec /= np.linalg.norm(dvec)
    rvec = np.array([dvec[1], -dvec[0], 0.0]); rvec /= np.linalg.norm(rvec)
    uvec = np.cross(rvec, dvec)
    f = H * 1.15
    P = xyz - [ex, ey, ez]
    zc = P @ dvec
    uu = (f*(P @ rvec)/zc + W/2)
    vv = (H/2 - f*(P @ uvec)/zc)
    idx = np.where(zc > 0.2)[0]
    order = idx[np.argsort(-zc[idx])]
    oimg = Image.new('RGB', (W*2, H), (14, 16, 20))
    od = ImageDraw.Draw(oimg)
    fog = np.clip(1.0 - zc/(camDist*2.0), 0.5, 1.0)
    sizes = np.clip((10/zc).astype(int), 2, 6)
    for i in order:
        s = sizes[i]; g = fog[i]; c = rgb[i]
        od.rectangle([uu[i], vv[i], uu[i]+s, vv[i]+s],
                     fill=(min(255,int(c[0]*g*1.3)), min(255,int(c[1]*g*1.3)), min(255,int(c[2]*g*1.3))))
    od.text((10, 10), 'OVERVIEW (isometric) - entire rebuild', fill=(180, 200, 220))
    oimg.save(f'{out_dir}/vslam_overview.png')
    print(f'上帝视角 vslam_overview.png 完成 ({len(xyz)} 体素)')

    # 系列图按编号错开 mtime (每轮覆盖拷贝mtime几乎相同 → 图库时间排序乱序, 09跑到01前)
    import glob as _glob
    base_t = time.time() - 7200
    i = 0
    for f in sorted(_glob.glob(f'{out_dir}/vslam_pair_*.png'),
                    key=lambda s: int(s.rsplit('_', 1)[1].split('.')[0])):
        os.utime(f, (base_t + i * 3, base_t + i * 3))
        i += 1
    # 建图照片拷贝进图库目录(编号命名+错开mtime)
    import shutil
    j = 0
    for f in sorted(_glob.glob(f'{rgb_dir}/*.jpg'),
                    key=lambda s: int(s.rsplit('/', 1)[1].split('.')[0])):
        dst = f"{out_dir}/vslam_photo_{j+1:02d}.jpg"
        shutil.copy(f, dst)
        os.utime(dst, (base_t + i * 3 + j * 2, base_t + i * 3 + j * 2))
        j += 1
    # 清掉上一轮多出来的编号(本轮节点少时, 旧photo_NN残留会错序)
    import glob as _g2
    for old in _g2.glob(f"{out_dir}/vslam_photo_*.jpg"):
        n = int(old.rsplit('_', 1)[1].split('.')[0])
        if n > j:
            os.remove(old)
    print(f'照片 {j} 张已入图库(按编号排序)')
    # 全地图系"上帝视角斜看"一张(等距视角, 看整体重建)
    pass


if __name__ == '__main__':
    main()
