#!/usr/bin/env python3
import rclpy, time
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
rclpy.init()
n = rclpy.create_node('tfcount')
stats = {}
def cb(msg):
    for t in msg.transforms:
        k = f"{t.header.frame_id}->{t.child_frame_id}"
        stats.setdefault(k, []).append(t.header.stamp.sec + t.header.stamp.nanosec*1e-9)
n.create_subscription(TFMessage, '/tf', cb, 20)
t0 = time.time()
while time.time() - t0 < 4:
    rclpy.spin_once(n, timeout_sec=0.1)
now = time.time()
print(f"host_now={now:.1f}")
for k, ts in sorted(stats.items()):
    span = ts[-1] - ts[0]
    print(f"{k}: {len(ts)}条/{span:.1f}s ≈ {len(ts)/max(span,0.01):.1f}Hz  最新时间戳滞后 {now-ts[-1]:.1f}s")
