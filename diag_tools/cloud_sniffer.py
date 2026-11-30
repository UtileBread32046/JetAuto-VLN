#!/usr/bin/env python3
# cloud_sniffer.py — /cloud_map 最新快照落盘守护 (root+UDP, 随 rtabmap 起)
# 根因: 网页"结束3D建图"时的渲染子进程 60s 收不到 /cloud_map (root发布+订阅时机
#       赌不中, 实测两次全饿死被 timeout 杀)。改为常驻订阅, 每次云图更新原子落盘,
#       结束时 render_cloud.py --from-file 直接读文件, 零DDS依赖。
import os
import time

import rclpy
from rclpy.node import Node
from rclpy.serialization import serialize_message
from sensor_msgs.msg import PointCloud2

CACHE = '/tmp/cloud_map_latest.bin'
TMP = CACHE + '.tmp'
THROTTLE = 5.0   # 两次落盘最小间隔(秒); 首条不节流


class Sniffer(Node):
    def __init__(self):
        super().__init__('cloud_sniffer')
        # 开新会话先清旧快照: 文件存在 == 本次会话出过至少一帧云图
        for f in (CACHE, TMP):
            try:
                os.remove(f)
            except FileNotFoundError:
                pass
        self.last_write = 0.0
        self.first = True
        self.n = 0
        self.create_subscription(PointCloud2, '/cloud_map', self.on_cloud, 1)
        self.get_logger().info('cloud_sniffer: /cloud_map → %s 上线' % CACHE)

    def on_cloud(self, msg):
        self.n += 1
        now = time.time()
        if not self.first and now - self.last_write < THROTTLE:
            return
        self.first = False
        self.last_write = now
        with open(TMP, 'wb') as f:
            f.write(serialize_message(msg))
        os.rename(TMP, CACHE)   # 原子: 读端永远看到完整文件
        if self.n % 20 == 1:
            self.get_logger().info(f'已快照 (第{self.n}条云图, {os.path.getsize(CACHE)//1024}KB)')


def main():
    rclpy.init()
    rclpy.spin(Sniffer())


if __name__ == '__main__':
    main()
