#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# explorer2.py — SLAM 建图模式 frontier 自主探索, 探索完自动导航回起点
#
# 与 explorer.py (定位模式, 用已存地图) 的区别:
#   - 配合 slam_nav.launch.py: /map 来自 slam_toolbox 实时扩张
#   - slam_toolbox 的图窗口尺寸/origin 随轨迹动态变 → 本文件不缓存任何地图
#     几何参数, 每帧从 m.info 现读 (11-29 实锤: 缓存 W/H 在扩图时 reshape 崩)
#   - 足迹记忆用世界坐标固定网格 (map 系稳定, 不怕扩图窗口漂移), 跨会话持久
#   - 启动时记录起点位姿 → 探索结束 (无新边界/停滞/用户停/低电量) 自动回家
#   - 电量护栏: <10.3V 停止探索立即回家; <9.9V 取消一切原地停 (欠压保护优先)
#   - 停滞检测: 近 12 个目标覆盖率增长 <1% → 判定完成
#   - frontier 黑名单: 同一 0.5m 网格导航失败 ≥2 次 → 拉黑 (防障碍后死循环)
# 记忆: maps/visited_grid.png = 起点±12m 世界网格足迹 (尺寸恒定, 无重建问题)
# 状态: /tmp/explorer_state.json   停止: touch /tmp/explorer_stop
import json
import math
import os
import subprocess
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
from std_msgs.msg import UInt16
from tf2_ros import Buffer, TransformListener

MEM_DIR = '/home/ubuntu/maps'
VISITED_PNG = os.path.join(MEM_DIR, 'visited_grid.png')
STATE_FILE = '/tmp/explorer_state.json'
STOP_FILE = '/tmp/explorer_stop'
HOME_FILE = '/tmp/explorer_home.json'   # 持久起点 (nav2 崩溃重启续跑时回家目标不漂移)

GRID_RES = 0.05           # 足迹世界网格分辨率
GRID_HALF = 12.0          # 足迹网格半径 m (起点±12m, 覆盖全屋)
GW = GH = int(2 * GRID_HALF / GRID_RES)     # 480x480
VISITED_R = 0.30          # 足迹膨胀半径 m (车走过≈看过的保守半径)
FRONTIER_MIN = 6          # 边界簇最少格数
GOAL_INSET = 0.40         # 目标点从边界向已知自由区内缩 m
MAX_GOAL_DIST = 8.0       # 单个边界目标最大距离 m (=雷达可信距离)
NAV_TIMEOUT = 75.0        # 单个边界导航超时 s
HOME_TIMEOUT = 120.0      # 回家导航超时 s
REACHED_DIST = 0.5        # 视为到达距离 m
HOME_DIST = 0.35          # 视为到家距离 m
VOLT_WARN = 0            # 禁用: 用户明确指示不管电量
VOLT_CRIT = 9700         # 仅防欠压重启(9.5V线上200mV), 跌破立即急停保任务
STALL_N = 12              # 近 N 个目标的覆盖率增长 < STALL_PCT → 完成
STALL_PCT = 1.0
MISS_LIMIT = 2            # 连续 N 轮无可用边界 → 完成
BLACKLIST_FAILS = 2       # 同 0.5m 网格失败 N 次 → 拉黑
VIS_SKIP_RATIO = 0.75    # 足迹占比跳过阈值 (0.6 过杀)
# ---- 椅子腿/细障碍 加强 (11-29 用户实锤: 进椅子阵卡住出不来) ----
STUCK_WINDOW = 30.0       # 卡住检测窗口 s
STUCK_DIST = 0.15         # 窗口内净位移 < 此值 = 卡住
UNSTUCK_SPIN = 2.2        # 脱困自转 rad (~126°)
UNSTUCK_BACK = 0.28       # 脱困倒车 m (0.5s)
FRONTIER_OCC_MAX = 0.30   # 质心 0.4m 窗口障碍占比上限 (0.22 过杀导致误判完成)

sys.stdout.reconfigure(line_buffering=True)
rclpy.init()
n = rclpy.create_node('explorer2')
qos_l = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   reliability=ReliabilityPolicy.RELIABLE)
st = {'map': None, 'volt': None}
n.create_subscription(OccupancyGrid, '/map', lambda m: st.__setitem__('map', m), qos_l)

# battery 订阅带静默自愈 (server.py 同款, 11-14 实锤: reader 对 writer 失聪
# 表现为"命令行探针正常而常驻订阅收不到" → 销毁重建订阅即恢复)
bat_st = {'sub': None, 'last': 0.0}

def on_bat(m):
    st['volt'] = int(m.data)
    bat_st['last'] = time.time()

bat_st['sub'] = n.create_subscription(UInt16, '/ros_robot_controller/battery', on_bat, 1)

def bat_heal():
    if time.time() - bat_st['last'] > 25:
        try:
            n.destroy_subscription(bat_st['sub'])
        except Exception:
            pass
        bat_st['sub'] = n.create_subscription(
            UInt16, '/ros_robot_controller/battery', on_bat, 1)
        bat_st['last'] = time.time()
        print('[explorer2] battery 订阅自愈重建', flush=True)

# 兜底: 本进程订阅失聪时 (11-29 实锤: 同一 DDS 域 volt_probe 独立进程秒收,
# 本进程怎么重建都收不到), 每 30s spawn volt_probe 探针读电压 (探针模式 100% 可靠)
volt_poll = {'proc': None, 't': 0.0}

def poll_volt():
    p = volt_poll['proc']
    if p is not None and p.poll() is not None:
        try:
            out = p.stdout.read().decode().strip()
            # >3000 才是合理电压 (探针读不到输出 0 — 绝不能把 0 当 0V 触发急停)
            if out.isdigit() and int(out) > 3000:
                st['volt'] = int(out)
                bat_st['last'] = time.time()
        except Exception:
            pass
        volt_poll['proc'] = None
        volt_poll['t'] = time.time()
    if volt_poll['proc'] is None and time.time() - volt_poll['t'] > 30:
        try:
            volt_poll['proc'] = subprocess.Popen(
                ['python3', '/home/ubuntu/diag_tools/volt_probe.py'],
                stdout=subprocess.PIPE)   # 继承本进程 env (RMW/PYTHONPATH 已就位)
        except Exception:
            volt_poll['t'] = time.time()
buf = Buffer()
TransformListener(buf, n)
nav_client = ActionClient(n, NavigateToPose, 'navigate_to_pose')


def state(phase, detail='', coverage=None):
    try:
        d = {'phase': phase, 'detail': detail, 't': int(time.time()),
             'volt_mv': st['volt']}
        if coverage is not None:
            d['coverage_pct'] = round(coverage, 1)
        tmp = STATE_FILE + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(d, f, ensure_ascii=False)
        os.replace(tmp, STATE_FILE)
    except Exception:
        pass
    print(f'[explorer2] {phase} {detail}', flush=True)


# ---- 等地图 (slam_toolbox TRANSIENT_LOCAL latched) ----
state('INIT', '等待 /map (slam_toolbox) ...')
t0 = time.time()
while time.time() - t0 < 90 and st['map'] is None:
    rclpy.spin_once(n, timeout_sec=0.2)
if st['map'] is None:
    state('FAIL', '90s 未收到 /map — slam_toolbox 未就绪')
    sys.exit(2)

# ---- 等 TF (slam 发 map->odom, 底盘栈发 odom->base_footprint) ----
def pose_now():
    try:
        t = buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        tr = t.transform.translation
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (tr.x, tr.y, yaw)
    except Exception:
        return None

state('INIT', '等待 map->base_footprint TF ...')
# 持久起点优先: nav2 崩溃重启续跑时, 回家目标必须还是原起点 (不能漂到当前位置)
home = None
if os.path.exists(HOME_FILE):
    try:
        h = json.load(open(HOME_FILE))
        if time.time() - h.get('t', 0) < 21600:      # 6h 内有效
            home = (h['x'], h['y'], h['yaw'])
            print(f'[explorer2] 沿用持久起点: ({home[0]:.2f},{home[1]:.2f})', flush=True)
    except Exception:
        home = None
t0 = time.time()
while home is None and time.time() - t0 < 30:
    rclpy.spin_once(n, timeout_sec=0.2)
    home = pose_now()
    if home is not None:
        try:
            tmp = HOME_FILE + '.tmp'
            json.dump({'t': time.time(), 'x': home[0], 'y': home[1], 'yaw': home[2]},
                      open(tmp, 'w'))
            os.replace(tmp, HOME_FILE)
        except Exception:
            pass
if home is None:
    state('FAIL', '30s 未收到 TF — slam TF 链未通')
    sys.exit(2)
# TF 可用性确认 (沿用持久起点时也必须查得到 TF 才能开工)
t0 = time.time()
while pose_now() is None and time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.2)
if pose_now() is None:
    state('FAIL', 'TF 链不可用 (15s)')
    sys.exit(2)
print(f'[explorer2] 起点 (原点): ({home[0]:.2f}, {home[1]:.2f}, {math.degrees(home[2]):.0f}°)',
      flush=True)

# ---- 足迹记忆: 世界坐标固定网格 (起点锚定; slam 扩图窗口漂移不影响) ----
gox = home[0] - GRID_HALF
goy = home[1] - GRID_HALF
if os.path.exists(VISITED_PNG):
    vis = cv2.imread(VISITED_PNG, cv2.IMREAD_GRAYSCALE)
    if vis is None or vis.shape != (GH, GW):
        print(f'[explorer2] visited 形状异常, 重建', flush=True)
        vis = np.zeros((GH, GW), np.uint8)
    else:
        print(f'[explorer2] 探索记忆加载: 历史去过 '
              f'{(vis > 0).sum() * GRID_RES * GRID_RES:.1f} m²', flush=True)
else:
    vis = np.zeros((GH, GW), np.uint8)

def stamp_visited(wx, wy):
    cx = int((wx - gox) / GRID_RES)
    cy = int((wy - goy) / GRID_RES)
    if 0 <= cx < GW and 0 <= cy < GH:
        r = max(1, int(VISITED_R / GRID_RES))
        cv2.circle(vis, (cx, cy), r, 255, -1)

def save_visited():
    try:
        tmp = VISITED_PNG.replace('.png', '.tmp.png')
        cv2.imwrite(tmp, vis)
        os.replace(tmp, VISITED_PNG)
    except Exception:
        pass

def vis_cover_ratio(wx, wy, r=0.5):
    """(wx,wy) 半径 r 窗口内足迹占比; 界外=0"""
    cx = int((wx - gox) / GRID_RES)
    cy = int((wy - goy) / GRID_RES)
    rr = int(r / GRID_RES)
    if cx < -rr or cy < -rr or cx >= GW + rr or cy >= GH + rr:
        return 0.0
    x0, x1 = max(0, cx - rr), min(GW, cx + rr + 1)
    y0, y1 = max(0, cy - rr), min(GH, cy + rr + 1)
    return float((vis[y0:y1, x0:x1] > 0).mean())

def coverage_pct():
    """已探索覆盖率 = slam 图已知区(映射到世界网格)中被足迹覆盖的比例"""
    m = st['map']
    if m is None:
        return 0.0
    h, w = m.info.height, m.info.width
    res = m.info.resolution
    m_ox = m.info.origin.position.x
    m_oy = m.info.origin.position.y
    g = np.array(m.data, dtype=np.int32).reshape(h, w)
    ys, xs = np.where(g >= 0)
    if len(ys) == 0:
        return 0.0
    wxs = m_ox + (xs + 0.5) * res
    wys = m_oy + (ys + 0.5) * res
    gxs = ((wxs - gox) / GRID_RES).astype(np.int32)
    gys = ((wys - goy) / GRID_RES).astype(np.int32)
    inb = (gxs >= 0) & (gxs < GW) & (gys >= 0) & (gys < GH)
    tot = int(inb.sum())
    if tot == 0:
        return 0.0
    return 100.0 * float((vis[gys[inb], gxs[inb]] > 0).sum()) / tot

def unstick():
    """卡住脱困: 原地自转 + 倒车 (直发 cmd_vel, nav2 已无活跃目标不干扰)"""
    from geometry_msgs.msg import Twist
    tp = n.create_publisher(Twist, '/cmd_vel', 5)
    t = Twist()
    t.angular.z = UNSTUCK_SPIN / 1.6          # 1.6s 转完
    t0 = time.time()
    while time.time() - t0 < 1.6:
        tp.publish(t); time.sleep(0.08)
    t = Twist()
    t.linear.x = -UNSTUCK_BACK / 1.0          # 1s 倒完
    t0 = time.time()
    while time.time() - t0 < 1.0:
        tp.publish(t); time.sleep(0.08)
    tp.publish(Twist())

def unstick_hard():
    """围困脱困 (连续导航ABORT): 大力转180° + 长倒车, 逃离椅子腿包围圈"""
    from geometry_msgs.msg import Twist
    tp = n.create_publisher(Twist, '/cmd_vel', 5)
    t = Twist()
    t.angular.z = 3.14 / 2.5                  # 2.5s 转 180°
    t0 = time.time()
    while time.time() - t0 < 2.5:
        tp.publish(t); time.sleep(0.08)
    t = Twist()
    t.linear.x = -0.40 / 1.5                  # 1.5s 倒 0.4m
    t0 = time.time()
    while time.time() - t0 < 1.5:
        tp.publish(t); time.sleep(0.08)
    tp.publish(Twist())

def find_frontiers(px, py):
    """返回 [(簇格数, 质心wx, 质心wy, 距车距离, key)], 已过滤拉黑/过远/已覆盖"""
    m = st['map']
    h, w = m.info.height, m.info.width
    res = m.info.resolution
    m_ox = m.info.origin.position.x
    m_oy = m.info.origin.position.y
    g = np.array(m.data, dtype=np.int32).reshape(h, w)
    known = (g >= 0) & (g < 65)
    unknown = (g == -1)
    # ---- 可达连通域 (11-29 玻璃实锤: 雷达穿玻璃产生鬼影区, 车把玻璃后当新地
    # 疯狂冲击 — frontier 必须与车位姿同连通域, 鬼影/隔离区直接出局) ----
    nlab_c, lab_c = cv2.connectedComponents(known.astype(np.uint8), connectivity=4)
    rgx = int((px - m_ox) / res); rgy = int((py - m_oy) / res)
    seed = lab_c[rgy, rgx] if 0 <= rgx < w and 0 <= rgy < h else 0
    if seed == 0:      # 车位姿格非free (TF误差) — 3格邻域找种子
        for dy in range(-3, 4):
            for dx in range(-3, 4):
                yy, xx = rgy + dy, rgx + dx
                if 0 <= xx < w and 0 <= yy < h and lab_c[yy, xx] > 0:
                    seed = lab_c[yy, xx]; break
            if seed > 0:
                break
    reach = (lab_c == seed) if seed > 0 else known
    u_up = np.roll(unknown, 1, 0); u_dn = np.roll(unknown, -1, 0)
    u_lf = np.roll(unknown, 1, 1); u_rt = np.roll(unknown, -1, 1)
    # 注意: vis 条件移到簇质心级 (slam 图坐标系漂移, 不能逐格与固定 vis 对齐)
    fr = known & (u_up | u_dn | u_lf | u_rt)
    # stats 版: 一次拿面积+质心 (4096² 逐簇 np.where 要 105s, stats 版 1.85s)
    nlab, lab, stats, cents = cv2.connectedComponentsWithStats(
        fr.astype(np.uint8), connectivity=4)
    cands = []
    for ci in range(1, nlab):
        area = int(stats[ci, cv2.CC_STAT_AREA])
        if area < FRONTIER_MIN:
            continue
        cx_, cy_ = cents[ci]      # 簇格全在 known 域 → 几何质心 = known 质心
        wx = m_ox + cx_ * res
        wy = m_oy + cy_ * res
        if vis_cover_ratio(wx, wy) > VIS_SKIP_RATIO:
            continue              # 质心周边已走过 → 该边界视为已覆盖
        # 椅子阵过滤: 质心 0.4m 窗口障碍占比过高 = 细障碍陷阱区, 跳过
        gx = int((wx - m_ox) / res); gy = int((wy - m_oy) / res)
        r8 = int(0.40 / res)
        x0, x1 = max(0, gx - r8), min(w, gx + r8 + 1)
        y0, y1 = max(0, gy - r8), min(h, gy + r8 + 1)
        win = g[y0:y1, x0:x1]
        if win.size and float((win > 65).sum()) / win.size > FRONTIER_OCC_MAX:
            continue
        # 连通性: 质心格必须在车可达域内 (玻璃鬼影/隔离区出局)
        tgx = int(cx_); tgy = int(cy_)
        if not (0 <= tgx < w and 0 <= tgy < h) or not reach[tgy, tgx]:
            continue
        dist = math.hypot(wx - px, wy - py)
        if dist > MAX_GOAL_DIST or dist < 0.6:
            continue
        # 0.5m 网格量化拉黑
        key = (int(round(wx / 0.5)), int(round(wy / 0.5)))
        if fails.get(key, 0) >= BLACKLIST_FAILS:
            continue
        cands.append((area, wx, wy, dist, key))
    cands.sort(key=lambda c: (-c[0], c[3]))   # 大边界优先, 近优先
    return cands

def send_goal(wx, wy, yaw):
    """返回 (goal_handle|None, result_future|None) — 修复原版 gh 作用域 bug"""
    if not nav_client.wait_for_server(timeout_sec=5.0):
        return None, None
    g = NavigateToPose.Goal()
    g.pose.header.frame_id = 'map'
    g.pose.header.stamp = n.get_clock().now().to_msg()
    g.pose.pose.position.x = float(wx)
    g.pose.pose.position.y = float(wy)
    g.pose.pose.orientation.z = math.sin(yaw / 2)
    g.pose.pose.orientation.w = math.cos(yaw / 2)
    fut = nav_client.send_goal_async(g)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10.0)
    gh = fut.result()
    if gh is None or not gh.accepted:
        return None, None
    rf = gh.get_result_async()
    return gh, rf

def cancel_goal(gh):
    if gh is not None:
        try:
            cf = gh.cancel_goal_async()
            rclpy.spin_until_future_complete(n, cf, timeout_sec=5.0)
        except Exception:
            pass

fails = {}
if os.path.exists(STOP_FILE):
    os.remove(STOP_FILE)

nav_client.wait_for_server(timeout_sec=15.0)
state('RUN', f'探索开始 起点({home[0]:.2f},{home[1]:.2f}) 电量 {st["volt"]}mV', coverage_pct())

end_reason = None          # complete / low_battery / user_stop / crit_volt / nav_fail
cov_hist = [coverage_pct()]
miss = 0
nav_fail_cnt = 0           # 连续无法接单计数 (nav2 组崩溃检测)
gh = rf = None
goal_xy = None
goal_key = None
goal_centroid = (0.0, 0.0)
goal_t = 0.0
stuck_hist = []            # 卡住检测窗口 [(t, x, y)]
vis_last_save = 0.0
abort_cnt = 0              # 连续导航 ABORT 计数 (围困检测)

try:
    while True:
        rclpy.spin_once(n, timeout_sec=0.3)
        bat_heal()
        poll_volt()

        # ---- 电量护栏 ----
        v = st['volt']
        if v is not None and 3000 < v < VOLT_CRIT:   # 合理区间内的低电压才算欠压
            cancel_goal(gh)
            from geometry_msgs.msg import Twist
            tp = n.create_publisher(Twist, '/cmd_vel', 5)
            for _ in range(10):
                tp.publish(Twist()); time.sleep(0.1)
            end_reason = 'crit_volt'
            state('CRIT_STOP', f'电量 {v}mV < {VOLT_CRIT} — 原地急停保电池')
            break
        if v is not None and v < VOLT_WARN and end_reason is None:
            end_reason = 'low_battery'
            cancel_goal(gh); gh = rf = goal_xy = None   # 立即弃目标, 别再耗电
            state('WRAPUP', f'电量 {v}mV < {VOLT_WARN} — 停止探索, 回家', cov_hist[-1])
        if os.path.exists(STOP_FILE) and end_reason is None:
            end_reason = 'user_stop'
            cancel_goal(gh); gh = rf = goal_xy = None
            state('WRAPUP', '收到停止指令 — 回家', cov_hist[-1])

        p = pose_now()
        if p is None:
            time.sleep(1.0)
            continue
        stamp_visited(p[0], p[1])
        if time.time() - vis_last_save > 30.0:    # 定期落盘, kill 也不丢足迹
            vis_last_save = time.time()
            save_visited()

        # ---- 目标进行中 ----
        if rf is not None:
            # 卡住检测 (椅子腿陷阱: 车在动但位移≈0) — 30s 内净位移 <0.15m
            stuck_hist.append((time.time(), p[0], p[1]))
            while stuck_hist and time.time() - stuck_hist[0][0] > STUCK_WINDOW:
                stuck_hist.pop(0)
            if len(stuck_hist) >= 2 and \
                    stuck_hist[-1][0] - stuck_hist[0][0] >= STUCK_WINDOW - 3:
                net = math.hypot(stuck_hist[-1][1] - stuck_hist[0][1],
                                 stuck_hist[-1][2] - stuck_hist[0][2])
                if net < STUCK_DIST:
                    cancel_goal(gh)
                    fails[goal_key] = fails.get(goal_key, 0) + 1
                    if fails[goal_key] >= BLACKLIST_FAILS:
                        stamp_visited(goal_centroid[0], goal_centroid[1])
                        save_visited()
                    gh = rf = goal_xy = None
                    stuck_hist.clear()
                    state('STUCK', f'卡住(30s位移{net:.2f}m) — 脱困+拉黑重选',
                          cov_hist[-1])
                    unstick()
                    continue
            d = math.hypot(p[0] - goal_xy[0], p[1] - goal_xy[1])
            if d < REACHED_DIST:
                cancel_goal(gh) if not rf.done() else None
                gh = rf = goal_xy = None
                cov_hist.append(coverage_pct())
                if len(cov_hist) > STALL_N + 2:
                    cov_hist.pop(0)
                if len(cov_hist) > STALL_N and cov_hist[-1] - cov_hist[0] < STALL_PCT:
                    if end_reason is None:
                        end_reason = 'complete'
                        state('WRAPUP', f'近{len(cov_hist)}目标覆盖仅增 '
                              f'{cov_hist[-1]-cov_hist[0]:.1f}% — 判定完成', cov_hist[-1])
                continue
            if rf.done():
                res_status = rf.result().status
                gh = rf = goal_xy = None
                cov_hist.append(coverage_pct())
                if len(cov_hist) > STALL_N + 2:
                    cov_hist.pop(0)
                if res_status == 4:
                    if len(cov_hist) > STALL_N and cov_hist[-1] - cov_hist[0] < STALL_PCT:
                        if end_reason is None:
                            end_reason = 'complete'
                            state('WRAPUP', '覆盖停滞 — 判定完成', cov_hist[-1])
                else:
                    fails[goal_key] = fails.get(goal_key, 0) + 1
                    if fails[goal_key] >= BLACKLIST_FAILS:
                        stamp_visited(goal_centroid[0], goal_centroid[1])
                        save_visited()
                    abort_cnt += 1
                    if abort_cnt >= 3:
                        # 连续 3 次 ABORT = 车被围死 (DWB 全轨迹灭) — 大力脱困
                        abort_cnt = 0
                        state('STUCK', '连续导航ABORT — 判定围困, 大力脱困(转180°+倒车)',
                              cov_hist[-1])
                        unstick_hard()
                    state('RETRY', f'导航未完成(status={res_status}) — 重选', cov_hist[-1])
                continue
            # 超时
            if time.time() - goal_t > NAV_TIMEOUT:
                cancel_goal(gh)
                fails[goal_key] = fails.get(goal_key, 0) + 1
                if fails[goal_key] >= BLACKLIST_FAILS:
                    stamp_visited(goal_centroid[0], goal_centroid[1])
                gh = rf = goal_xy = None
                state('RETRY', f'导航超时{NAV_TIMEOUT:.0f}s — 拉黑计数, 重选', cov_hist[-1])
                continue
            continue

        # ---- 空闲: 选新目标 (回家理由已定则不再选) ----
        if end_reason is not None:
            break
        cands = find_frontiers(p[0], p[1])
        if not cands:
            miss += 1
            if miss >= MISS_LIMIT:
                end_reason = 'complete'
                state('WRAPUP', f'连续{MISS_LIMIT}轮无可达新边界 — 判定完成',
                      cov_hist[-1])
                break
            time.sleep(2.0)     # 等 slam 图更新
            continue
        miss = 0
        size, wx, wy, dist, goal_key = cands[0]
        goal_centroid = (wx, wy)
        ux, uy = (p[0] - wx) / max(dist, 1e-6), (p[1] - wy) / max(dist, 1e-6)
        tx, ty = wx + ux * GOAL_INSET, wy + uy * GOAL_INSET
        yaw = math.atan2(ty - p[1], tx - p[0])
        gh, rf = send_goal(tx, ty, yaw)
        if rf is None:
            # nav2 拒单/失联 连续 4 次 = 组崩溃 (lifecycle 已关停) — 退出让编排层重启
            nav_fail_cnt += 1
            if nav_fail_cnt >= 4:
                end_reason = 'nav_fail'
                state('WRAPUP', 'nav2 连续无法接单 — 判定导航组崩溃', cov_hist[-1])
                break
            fails[goal_key] = fails.get(goal_key, 0) + 1
            if fails[goal_key] >= BLACKLIST_FAILS:
                stamp_visited(wx, wy)
            state('RETRY', f'nav2 无法接单({nav_fail_cnt}/4) — 重选', cov_hist[-1])
            time.sleep(1.0)
            continue
        nav_fail_cnt = 0
        goal_xy = (tx, ty)
        goal_t = time.time()
        state('GOTO', f'目标({tx:.2f},{ty:.2f}) 距{dist:.1f}m 簇{size}格 '
              f'覆盖{cov_hist[-1]:.0f}% 电量{v}mV', cov_hist[-1])
finally:
    save_visited()
    cancel_goal(gh)

    # ---- 回家 (欠压急停/导航组崩溃除外 — 后者没法回家) ----
    if end_reason not in ('crit_volt', 'nav_fail'):
        state('GOING_HOME', f'返回起点({home[0]:.2f},{home[1]:.2f})')
        arrived = False
        for attempt in range(3):
            p = pose_now()
            if p and math.hypot(p[0] - home[0], p[1] - home[1]) < HOME_DIST:
                arrived = True
                break
            hgh, hrf = send_goal(home[0], home[1], home[2])
            if hrf is None:
                time.sleep(2.0)
                continue
            t_h = time.time()
            while time.time() - t_h < HOME_TIMEOUT:
                rclpy.spin_once(n, timeout_sec=0.3)
                p = pose_now()
                if p:
                    stamp_visited(p[0], p[1])
                    if math.hypot(p[0] - home[0], p[1] - home[1]) < HOME_DIST:
                        break
                if hrf.done():
                    break
            if not hrf.done():
                cancel_goal(hgh)
            p = pose_now()
            if p and math.hypot(p[0] - home[0], p[1] - home[1]) < HOME_DIST:
                arrived = True
                break
            state('GOING_HOME', f'第{attempt + 1}次回家未到位, 重试')
        if arrived:
            p = pose_now()
            off = math.hypot(p[0] - home[0], p[1] - home[1]) if p else -1
            state('HOME_OK', f'✓ 已回到起点, 偏差 {off:.2f}m', coverage_pct())
        else:
            p = pose_now()
            if p:
                state('HOME_FAIL', f'回家未到位 — 车停在 ({p[0]:.2f},{p[1]:.2f}) '
                      f'距起点 {math.hypot(p[0]-home[0], p[1]-home[1]):.2f}m',
                      coverage_pct())
            else:
                state('HOME_FAIL', '回家未到位且 TF 丢失', coverage_pct())
    else:
        state('HOME_SKIP', '欠压急停, 不执行回家', coverage_pct())

    # ---- 会话摘要 → spatial_memory ----
    try:
        mem_path = '/home/ubuntu/maps/spatial_memory.json'
        mem = {}
        if os.path.exists(mem_path):
            mem = json.load(open(mem_path))
        mem['last_explore2'] = {
            't': int(time.time()), 'end_reason': end_reason,
            'coverage_pct': cov_hist[-1],
            'volt_mv': st['volt'], 'home': [round(home[0], 3), round(home[1], 3)],
            'blacklisted': sum(1 for c in fails.values() if c >= BLACKLIST_FAILS)}
        tmp = mem_path + '.tmp'
        json.dump(mem, open(tmp, 'w'), ensure_ascii=False, indent=1)
        os.replace(tmp, mem_path)
    except Exception:
        pass
    state('EXITED', f'结束原因={end_reason}', cov_hist[-1])

n.destroy_node()
rclpy.shutdown()
