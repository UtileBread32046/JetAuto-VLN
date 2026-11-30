#!/usr/bin/env python3
# info_bridge.py v2 — 相机三路桥 (11-16 大改)
# ── 历史 ──
# v1: 只重打 camera_info 戳配对 image (驱动 info/image 打戳差 ~270ms → rgbd 同步饿死).
# ── v2 根因 ──
# 11-16 实锤: 驱动 30fps 全速发 RGB+D (~55MB/s), rtabmap 只用 1Hz — DDS UDP 队列被
# 大流量图像挤爆, 小消息 TF 排队 4.5s → rtabmap 查图像戳时刻的 TF 全部 "extrapolation
# into the future" → 2 分钟建图只收 2 帧(点云 1.1 万点, 稀成筛子).
# ── v2 做法 ──
# rgb/depth 各限流到 ~5Hz 重发(原戳不动, 同步组内部仍互差10ms) + info 打戳同步.
# DDS 负载 55→9MB/s, TF 恢复实时, rtabmap 检测率跟上. launch remap 指向 *_sync 话题.
import time, sys, traceback
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo

MIN_INTERVAL = 0.5   # 2Hz 上限 (11-16: rtabmap 单帧处理 0.6s, 5Hz 喂不消反而积压)

rclpy.init()
n = Node('info_bridge')
pub_rgb = n.create_publisher(Image, '/depth_cam/rgb/image_sync', 5)
pub_dep = n.create_publisher(Image, '/depth_cam/depth/image_sync', 5)
pub_info = n.create_publisher(CameraInfo, '/depth_cam/rgb/camera_info_sync', 5)

info_cache = [None]
last = {'rgb': 0.0, 'dep': 0.0}
bridged = [0]

def throttled(ch, m):
    now = time.monotonic()
    if now - last[ch] < MIN_INTERVAL:
        return False
    last[ch] = now
    return True

def on_info(m):
    info_cache[0] = m

def on_rgb(m):
    # 单订阅双职责 (11-16 审查: 双订阅=同一份 27MB/s 流被 DDS 投递+反序列化两遍):
    # 过节流 → 转发 rgb_sync; 无论过否 → info 打该帧戳转发(与转发的 rgb 戳同帧同戳)
    info = info_cache[0]
    if throttled('rgb', m) and info is not None:
        info.header.stamp = m.header.stamp
        pub_info.publish(info)
        pub_rgb.publish(m)
        bridged[0] += 1
        if bridged[0] % 150 == 1:
            print(f'已桥 {bridged[0]} 条', flush=True)

def on_dep(m):
    if throttled('dep', m):
        pub_dep.publish(m)

n.create_subscription(CameraInfo, '/depth_cam/rgb/camera_info', on_info, 5)
n.create_subscription(Image, '/depth_cam/rgb/image_raw', on_rgb, 5)
n.create_subscription(Image, '/depth_cam/depth/image_raw', on_dep, 5)

# 抗崩 spin: spin 抛异常进程就死 = 三路同步无声断一路(同 server.py spin_forever 教训)
while rclpy.ok():
    try:
        rclpy.spin(n)
    except Exception:
        traceback.print_exc()
        sys.stdout.flush()
    time.sleep(0.5)
