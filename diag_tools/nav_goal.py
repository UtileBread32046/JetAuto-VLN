#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 发送 NavigateToPose 目标: python3 nav_goal.py x y yaw_deg [timeout_sec]
# 网页点图导航的后端执行器 (server.py 派生, 靠杀 SIGINT 取消目标):
# - SIGINT  → 向 nav2 请求取消当前目标后退出 (旧行为是直接死, 目标还挂在 nav2 里继续跑)
# - 超时    → 同样取消后退出 (旧行为 "放弃等待" = 目标无人看管继续跑, 11-20 修)
# - 末行固定输出 "RESULT status=<n>" 供 server.py 解析 (3=SUCCEEDED)
import math
import signal
import sys
import time

sys.stdout.reconfigure(line_buffering=True)  # server.py 逐行追读输出, 管道必须行缓冲

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer, TransformListener

x, y, deg = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
timeout_sec = float(sys.argv[4]) if len(sys.argv) > 4 else 120.0
yaw = math.radians(deg)

gh = None          # goal_handle, SIGINT 时好取消


def _sigint(signum, frame):
    raise KeyboardInterrupt


signal.signal(signal.SIGINT, _sigint)

rclpy.init()
n = rclpy.create_node('navgoal')
ac = ActionClient(n, NavigateToPose, 'navigate_to_pose')
tf_buf = Buffer()
TransformListener(tf_buf, n)

def tf_dist_to(x, y):
    """TF 实际位置到目标 (x,y) 的距离; TF 不可用返回 None"""
    try:
        t = tf_buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        dx = t.transform.translation.x - x
        dy = t.transform.translation.y - y
        return math.hypot(dx, dy)
    except Exception:
        return None


def _cancel_and_exit(code):
    """把取消请求发出去再走 — 不 cancel 就退出 = nav2 里目标还在跑"""
    print('⏹ 收到取消, 请求 nav2 取消目标…')
    try:
        if gh is not None:
            cf = gh.cancel_goal_async()
            t0 = time.time()
            while not cf.done() and time.time() - t0 < 2.0:
                rclpy.spin_once(n, timeout_sec=0.1)
    except Exception:
        pass
    sys.exit(code)


try:
    if not ac.wait_for_server(timeout_sec=10):
        print('✗ navigate_to_pose action 服务器不可用')
        sys.exit(1)

    goal = NavigateToPose.Goal()
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = n.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2)
    p.pose.orientation.w = math.cos(yaw / 2)
    goal.pose = p
    print(f'发送目标 ({x}, {y}, {deg}°) ...')
    fut = ac.send_goal_async(goal)
    rclpy.spin_until_future_complete(n, fut, timeout_sec=10)
    gh = fut.result()
    if gh is None or not gh.accepted:
        print('✗ 目标被拒绝')
        sys.exit(1)
    print('✓ 目标已接受, 等待执行...')
    res_fut = gh.get_result_async()
    t0 = time.time()
    while not res_fut.done():
        rclpy.spin_once(n, timeout_sec=0.2)
        if time.time() - t0 > timeout_sec:
            # 超时前先看实际距离: <0.35m 视为到达, 不取消
            d = tf_dist_to(x, y)
            if d is not None and d < 0.35:
                print(f'RESULT status=3', flush=True)
                sys.exit(0)
            print(f'⏱ 超时 {timeout_sec:.0f}s, 取消目标')
            _cancel_and_exit(4)
    res = res_fut.result()
    st = res.status
    # 11-29 语义裁决: nav2 BT 恢复切换时 goal 可能报 CANCELED(4) 而非 SUCCEEDED(3),
    # 但车实际已逼近目标 — 用 TF 实距 <0.35m (nav2 容差 0.25+裕量) 修正为到达
    if st == 4:
        d = tf_dist_to(x, y)
        if d is not None and d < 0.35:
            print(f'实际位置距目标 {d:.2f}m, 视为到达', flush=True)
            st = 3
    print(f'结果: status={st} (3=SUCCEEDED 4=CANCELED 5=ABORTED)')
    print(f'RESULT status={st}')
    sys.exit(0 if st == 3 else 2)
except KeyboardInterrupt:
    _cancel_and_exit(130)
