#!/usr/bin/env python3
"""B-1/B-2 地图定量判读: 墙厚分布(重影=厚带), 覆盖统计, 可视化 PNG
用法: map_wall_analysis.py <map.pgm> [--res 0.05] [--png 输出.png]
判据: 单条墙≈2格(10cm); ≥4格(20cm)的墙像素占比 <3% = 无明显重影
"""
import sys
import numpy as np
from PIL import Image


def dilate(m):
    g = m.copy()
    g[1:, :] |= m[:-1, :]
    g[:-1, :] |= m[1:, :]
    g[:, 1:] |= m[:, :-1]
    g[:, :-1] |= m[:, 1:]
    return g


def main():
    args = sys.argv[1:]
    pgm = args[0]
    res, png = 0.05, None
    if '--res' in args:
        res = float(args[args.index('--res') + 1])
    if '--png' in args:
        png = args[args.index('--png') + 1]

    img = np.array(Image.open(pgm))
    h, w = img.shape
    occ = (img == 0)
    free = (img == 254)
    unk = (img == 205)
    nw = occ.sum()
    if nw == 0:
        print('FAIL: 图里没有墙')
        sys.exit(1)
    print(f'图 {w}x{h}格 = {w*res:.1f}x{h*res:.1f}m | 墙 {nw} 自由 {free.sum()} '
          f'未知 {unk.sum()} ({unk.mean()*100:.0f}%) 自由区≈{free.sum()*res*res:.0f}m²')

    # 墙厚 = 墙像素到最近非墙像素的步数: 从非墙区膨胀, 墙被吞时的步数即距离
    nonwall = ~occ
    dist = np.zeros(img.shape, np.int16)
    cur = nonwall.copy()
    for step in range(1, 15):
        nxt = dilate(cur)
        newly = nxt & ~cur          # 这一步被吞掉的墙
        dist[newly] = step
        cur = nxt
        if (cur == occ).all():
            break
    tw = dist[occ]                  # 每个墙像素到边缘的步数(1=单格墙)
    thick = np.minimum(tw, 15)      # 封顶, 防 15 步外未吞(孤立大团)失真
    vals, counts = np.unique(thick, return_counts=True)
    print('墙厚分布 (厚度→墙像素占比, 厚度=到墙沿步数):')
    for v, c in zip(vals, counts):
        print(f'  ≤{v}格(≈{v*res*100:.0f}cm): {c/nw*100:.1f}%')
    # 重影探针: 大团核心 = 距墙沿 >3 格的像素(≥4格带中心), 单条10cm墙不会有
    core = (tw > 3).sum()
    ratio = core / nw * 100
    verdict = 'PASS(无明显重影)' if ratio < 3.0 else 'FAIL(疑似重影)'
    print(f'核心重影占比(>3格深处): {ratio:.1f}% → B-1/B-2 判读: {verdict}')

    if png:
        vis = np.full(img.shape, 255, np.uint8)
        vis[unk] = 225
        vis[free] = 245
        vis[occ] = 0
        core_mask = np.zeros_like(occ)
        core_mask[occ] = tw > 3
        vis[core_mask] = 60   # 重影核心标深灰
        Image.fromarray(vis).save(png)
        print(f'可视化 → {png}')


if __name__ == '__main__':
    main()
