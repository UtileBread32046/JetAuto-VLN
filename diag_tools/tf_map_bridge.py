#!/usr/bin/env python3
# tf_map_bridge.py — slam 的 map→odom TF 转发心跳 (12-03)
# ── 根因 ──
#   车静止 >10s 后 slam 不再更新 map→odom, 其时间戳冻结 → 超出 tf2 buffer(10s
#   缓存窗口)被淘汰 → 所有 lookup map→base_footprint 报 "extrapolation into the
#   past" / 链断。12-03 探索结束时 VLN/投影/抓拍全部读不到位姿, 车一动又好了。
# ── 做法 (tf_fresh v2 同思路) ──
#   订阅 /tf 抓 slam 的 map→odom 最新值 → 10Hz 用 now 戳重发心跳:
#   - 车动时: slam 每次修正立刻转发(值新鲜, 戳=now, 语义≈"修正此刻生效")
#   - 车静止时: 心跳持续发最后修正值(buffer 里 latest 永远≈now, 链永不断)
#   - 与 slam 双发布者同链: buffer 取 latest, now 戳恒压过 slam 旧戳 → 行为=全量
#     接管该段, 值严格跟随 slam 修正
import os
import re
import subprocess
import sys
import threading

import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import TransformStamped
import tf2_ros


def _process_matches(pattern):
    """Return real process command lines, excluding this bridge itself."""
    regex = re.compile(pattern)
    result = []
    try:
        output = subprocess.check_output(['ps', '-eo', 'pid=,args='], text=True)
    except (OSError, subprocess.SubprocessError):
        return result
    for line in output.splitlines():
        parts = line.strip().split(None, 1)
        if len(parts) != 2:
            continue
        try:
            pid = int(parts[0])
        except ValueError:
            continue
        command = parts[1]
        if pid != os.getpid() and regex.search(command):
            result.append(command)
    return result


def locator_alive():
    """定位进程在线时让出 map→odom 心跳。"""
    matches = _process_matches(r'(?:^|/)(?:ekf_loc|mcl_loc)[.]py(?:$|\s)')
    if matches:
        print(f'[locator_alive] ps 命中: {matches[0][:200]}', flush=True)
    return bool(matches)


class MapBridge(Node):
    def __init__(self):
        super().__init__('tf_map_bridge')
        self.br = tf2_ros.TransformBroadcaster(self)
        self.lock = threading.Lock()
        self.last = None          # 最新 map→odom TransformStamped
        self.last_recv = None     # 最后抓到 map→odom 的时刻 (订阅失聪检测)
        self.n_fwd = 0
        self.n_heal = 0
        self.sub = self.create_subscription(TFMessage, '/tf', self.on_tf, 30)
        self.create_timer(0.1, self.beat)   # 10Hz 心跳
        self.create_timer(5.0, self.dump_state)  # 状态落盘 (失聪可观测)
        self.get_logger().info('tf_map_bridge: map→odom 转发心跳(10Hz now戳) 上线')

    def dump_state(self):
        import json
        with self.lock:
            st = {
                'n_fwd': self.n_fwd, 'n_heal': self.n_heal,
                'last_recv_ago': None if self.last_recv is None else
                (self.get_clock().now() - self.last_recv).nanoseconds / 1e9,
                'last_stamp': None if self.last is None else
                self.last.header.stamp.sec + self.last.header.stamp.nanosec * 1e-9,
            }
        try:
            json.dump(st, open('/tmp/tf_map_bridge_state.json', 'w'))
        except Exception:
            pass

    def on_tf(self, msg):
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                with self.lock:
                    self.last = t
                    self.last_recv = self.get_clock().now()
                    self.n_fwd += 1

    def beat(self):
        if locator_alive():
            self.get_logger().info('ekf/mcl 定位在线 → 桥让位退出')
            raise SystemExit(0)
        # 订阅自愈 (11-29 实锤: 常驻订阅失聪, 探针正常但进程收不到):
        # slam 在发(其样本戳新鲜)而我 >6s 没抓到 → 订阅死了 → 拆掉重建
        with self.lock:
            t = self.last
            last_recv = self.last_recv
        now = self.get_clock().now()
        if (t is not None and last_recv is not None
                and (now - last_recv).nanoseconds > 6e9):
            if self._slam_tf_fresh():
                self.get_logger().warn('6s 没抓到 slam 的 map→odom 但 slam 在发 → 订阅失聪, 重建', flush=True)
                with self.lock:
                    if self.sub is not None:
                        try:
                            self.destroy_subscription(self.sub)
                        except Exception:
                            pass
                    self.sub = self.create_subscription(TFMessage, '/tf', self.on_tf, 30)
                    self.last_recv = now   # 防重建窗口内连环触发
                    self.n_heal += 1
            return   # 本拍跳过, 下拍用新订阅
        if t is None:
            return   # slam 没发过就不伪造 (没修正=没定位, 查询失败是正确行为)
        out = TransformStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        out.child_frame_id = 'odom'
        out.transform = t.transform
        self.br.sendTransform(out)
        self.n_fwd += 1

    def _slam_tf_fresh(self):
        """slam 进程活着且 (粗判) 在发 TF → True。用 /tf 上任意样本最近 1s 是否有流量判定
        (轻量: 直接看 slam 进程存在 + 我们进程的 /tf 订阅计数兜底不可行, 进程存在即可)."""
        return bool(_process_matches(r'(?:async|sync)_slam_toolbox'))


def main():
    rclpy.init()
    rclpy.spin(MapBridge())


if __name__ == '__main__':
    main()
