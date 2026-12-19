#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# explorer.py — frontier 自主探索 (11-26 计划书功能)
# 记忆: maps/visited_grid.png — 车走过区域的栅格记忆, 跨导航会话持久累积,
#       每次启动自动加载 → "知道自己已经去过的地方"
# 算法: frontier 探索 — 已知自由区与未知区边界聚簇评分, nav2 NavigateToPose
#       规划避障前往 (最高效路径), 到达后重选下一边界, 直到无新区域
# 状态文件: /tmp/explorer_state.json — server/网页轮询展示
import json
import math
import os
import sys
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.action import ActionClient
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

MEM_DIR = '/home/ubuntu/maps'
VISITED_PNG = os.path.join(MEM_DIR, 'visited_grid.png')
STATE_FILE = '/tmp/explorer_state.json'
VISITED_R = 0.30            # 足迹膨胀半径 m (车走过≈看过的保守半径)
FRONTIER_MIN = 6            # 边界簇最少格数
GOAL_INSET = 0.40           # 目标点从边界向已知自由区内缩 m
MAX_GOAL_DIST = 6.0         # 单个边界目标最大距离 m (定位漂移保守)
NAV_TIMEOUT = 75.0          # 单个边界导航超时
REACHED_DIST = 0.5          # 视为到达距离

sys.stdout.reconfigure(line_buffering=True)
rclpy.init()
n = rclpy.create_node('explorer')
qos_l = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)
st = {'map': None, 'goal_active': False, 'goal_done': None}
n.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m), qos_l)
buf = Buffer()
TransformListener(buf, n)
nav_client = ActionClient(n, NavigateToPose, 'navigate_to_pose')

def state(phase, detail='', coverage=None):
    try:
        d = {'phase': phase, 'detail': detail, 't': int(time.time())}
        if coverage is not None:
            d['coverage_pct'] = round(coverage, 1)
        tmp = STATE_FILE + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(d, f, ensure_ascii=False)
        os.replace(tmp, STATE_FILE)
    except Exception:
        pass
    print(f'[explorer] {phase} {detail}', flush=True)

# ---- 等 /map 与定位 TF ----
state('等待地图与定位...', '需要导航栈+MCL/EKF 已就绪')
t0 = time.time()
while time.time() - t0 < 60 and ('map' not in st or st['map'] is None):
    rclpy.spin_once(n, timeout_sec=0.2)
if st['map'] is None:
    state('FAIL', '60s 未收到 /map — 导航栈未就绪'); sys.exit(2)

m0 = st['map']
info = m0.info
W, H, res = info.width, info.height, info.resolution
ox, oy = info.origin.position.x, info.origin.position.y

# ---- 探索记忆: visited grid 加载/初始化 (跨会话持久) ----
if os.path.exists(VISITED_PNG):
    vis = cv2.imread(VISITED_PNG, cv2.IMREAD_GRAYSCALE)
    if vis is None or vis.shape != (H, W):
        print('[explorer] visited 尺寸不匹配(地图换过), 重建', flush=True)
        vis = np.zeros((H, W), np.uint8)
else:
    vis = np.zeros((H, W), np.uint8)
print(f'[explorer] 探索记忆加载: {W}x{H} (历史去过 {int((vis > 0).sum() * res * res)} m²)', flush=True)

def stamp_visited(wx, wy):
    """车位姿足迹 → visited 记忆 (膨胀圆)"""
    cx = int((wx - ox) / res)
    cy = int((wy - oy) / res)
    if 0 <= cx < W and 0 <= cy < H:
        r = max(1, int(VISITED_R / res))
        cv2.circle(vis, (cx, cy), r, 255, -1)

def save_visited():
    tmp = VISITED_PNG.replace('.png', '.tmp.png')
    cv2.imwrite(tmp, vis)
    os.replace(tmp, VISITED_PNG)

def coverage_pct():
    """已探索覆盖率 = 历史自由区(非unknown)中被足迹覆盖的比例"""
    g = np.array(st['map'].data, dtype=np.int32).reshape(H, W)
    known = g >= 0
    tot = int(known.sum())
    if tot == 0:
        return 0.0
    return 100.0 * float((vis[known] > 0).sum()) / tot

def pose_now():
    try:
        t = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (tr.x, tr.y, yaw)
    except Exception:
        return None

def send_goal(wx, wy, yaw):
    if not nav_client.wait_for_server(timeout_sec=5.0):
        return None
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.header.stamp = n.get_clock().now().to_msg()
    g.pose.pose.position.x = wx
    g.pose.pose.position.y = wy
    g.pose.pose.orientation.z = math.sin(yaw / 2)
    g.pose.pose.orientation.w = math.cos(yaw / 2)
    fut = nav_client.send_goal_async(g)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return None
    rf = gh.get_result_async()
    return gh, rf

# ---- 主循环: 选边界 → nav2 → 到达 → 重选 ----
state('探索开始', 'frontier 评估中')
nav_client.wait_for_server(timeout_sec=10.0)
session_x, session_y = [], []
abort_flag = {'stop': False}
stopfile = '/tmp/explorer_stop'
if os.path.exists(stopfile):
    os.remove(stopfile)

try:
    while True:
        if os.path.exists(stopfile):
            state('用户停止'); break
        rclpy.spin_once(n, timeout_sec=0.3)
        p = pose_now()
        if p is None:
            state('等待定位 TF...'); time.sleep(2); continue
        px, py, pyaw = p
        stamp_visited(px, py)
        session_x.append(px); session_y.append(py)
        save_visited()
        cov = coverage_pct()

        # ---- frontier 检测 (numpy 向量化) ----
        m = st['map']
        g = np.array(m.data, dtype=np.int32).reshape(H, W)
        known = (g >= 0) & (g < 65)
        unknown = (g == -1)
        u_up = np.roll(unknown, 1, 0); u_dn = np.roll(unknown, -1, 0)
        u_lf = np.roll(unknown, 1, 1); u_rt = np.roll(unknown, -1, 1)
        fr = known & (u_up | u_dn | u_lf | u_rt) & (vis == 0)
        nlab, lab = cv2.connectedComponents(fr.astype(np.uint8), connectivity=4)
        cands = []
        for ci in range(1, nlab):
            ys, xs = np.where(lab == ci)
            if len(xs) < FRONTIER_MIN:
                continue
            # 质心向 known 自由区内缩: 取簇内 known 质心
            kxs = xs[known[ys, xs]]; kys = ys[known[ys, xs]]
            if len(kxs) == 0:
                continue
            wx = ox + (kxs.mean() + 0.5) * res
            wy = oy + (kys.mean() + 0.5) * res
            dist = math.hypot(wx - px, wy - py)
            cands.append((len(xs), wx, wy, dist))
        cands = [c for c in cands if c[3] <= MAX_GOAL_DIST and c[3] > 0.6]
        cands.sort(key=lambda c: (-c[0], c[3]))     # 大边界优先, 近的优先
        if not cands:
            state('✓ 探索完成', '无可达新边界 (全覆盖/都被搬动过则重扫地图)', cov)
            save_visited()
            break
        size, wx, wy, dist = cands[0]
        # 目标内缩: 朝车方向回撤 INSET, 保证落在已知自由区
        ux, uy = (px - wx) / max(dist, 1e-6), (py - wy) / max(dist, 1e-6)
        wx2 = wx + ux * GOAL_INSET
        wy2 = wy + uy * GOAL_INSET
        yaw = math.atan2(wy2 - py, wx2 - px)
        state(f'前往边界#{1}', f'目标 ({wx2:.2f},{wy2:.2f}) 距离 {dist:.1f}m '
              f'簇 {size}格 覆盖 {cov:.0f}%', cov)
        goal_pair = send_goal(wx2, wy2, yaw)
        if goal_pair is None:
            state('nav2 无法接单, 跳过该边界'); time.sleep(2)
            # 简单黑名单: 标记 visited 该处防死循环
            stamp_visited(wx, wy); save_visited()
            continue
        gh, rf = goal_pair
        t_goal = time.time()
        result = None
        while time.time() - t_goal < NAV_TIMEOUT:
            rclpy.spin_once(n, timeout_sec=0.3)
            if os.path.exists(stopfile):
                abort_flag['stop'] = True
                break
            p = pose_now()
            if p:
                stamp_visited(p[0], p[1])
                session_x.append(p[0]); session_y.append(p[1])
                if math.hypot(p[0] - wx2, p[1] - wy2) < REACHED_DIST:
                    break
            if rf.done():
                result = rf.result()
                break
        if abort_flag['stop']:
            if not rf.done():
                cf = gh.cancel_goal_async() if gh else None
                rclpy.spin_until_future_complete(n, cf, timeout_sec=5.0) if cf else None
            state('用户停止')
            break
        save_visited()
        cov = coverage_pct()
        if result is not None and result.status == 4:      # STATUS_SUCCEEDED
            state(f'到达边界 (覆盖 {cov:.0f}%) — 评估下一目标', '', cov)
        else:
            state('导航未正常完成(超时/失败) — 重选边界', '', cov)
        time.sleep(1.0)
finally:
    save_visited()
    # 会话摘要写 spatial_memory
    try:
        mem_path = '/home/ubuntu/maps/spatial_memory.json'
        mem = {}
        if os.path.exists(mem_path):
            mem = json.load(open(mem_path))
        tr = mem.setdefault('trail', [])
        for x, y in zip(session_x[::10], session_y[::10]):
            tr.append({'t': int(time.time()), 'x': round(x, 3), 'y': round(y, 3),
                       'note': 'explore'})
        if len(tr) > 800:
            mem['trail'] = tr[-800:]
        mem['last_explore'] = {'t': int(time.time()),
                               'points': len(session_x),
                               'coverage_pct': round(coverage_pct(), 1)}
        tmp = mem_path + '.tmp'
        json.dump(mem, open(tmp, 'w'), ensure_ascii=False, indent=1)
        os.replace(tmp, mem_path)
    except Exception:
        pass
    state('已退出', f'本次探索轨迹点 {len(session_x)}', coverage_pct())
n.destroy_node()
rclpy.shutdown()
