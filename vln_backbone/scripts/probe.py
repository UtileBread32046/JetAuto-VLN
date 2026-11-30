#!/usr/bin/env python3
"""频率探针: 收 N 条即打印频率退出 (ros2 topic hz 的自然退出替代品)
用法: probe.py <topic> [N] [--field a.b[0].c] [--timeout S] [--type pkg/msg/Type]
  N 默认 20; --timeout 默认 15s
  --type 缺省时查内置映射; 映射外话题必须给 --type
  (实测: Discovery Server 模式下空端点参与者图查询拿不到话题类型, 必须显式给)
退出码: 0=收到数据, 1=超时
QoS: BEST_EFFORT+VOLATILE (兼容可靠/不可靠发布端)
"""
import sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rosidl_runtime_py.utilities import get_message

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                 durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=10)

KNOWN = {  # topic 后缀 -> (package, type)
    'odom': ('nav_msgs', 'Odometry'),
    'scan': ('sensor_msgs', 'LaserScan'),
    'battery': ('std_msgs', 'UInt16'),
    'imu': ('sensor_msgs', 'Imu'),
    'map': ('nav_msgs', 'OccupancyGrid'),
    'amcl_pose': ('geometry_msgs', 'PoseWithCovarianceStamped'),
    'pose': ('geometry_msgs', 'PoseWithCovarianceStamped'),
    'cmd_vel': ('geometry_msgs', 'Twist'),
    'joint_states': ('sensor_msgs', 'JointState'),
    'image_raw': ('sensor_msgs', 'Image'),
    'camera_info': ('sensor_msgs', 'CameraInfo'),
}


def dig(obj, field):
    for part in field.replace(']', '').split('.'):
        if '[' in part:
            name, idx = part.split('[')
            obj = getattr(obj, name)[int(idx)]
        else:
            obj = getattr(obj, part)
    return obj


def main():
    args = sys.argv[1:]
    if not args:
        print(__doc__); sys.exit(2)
    topic = args[0]
    n, timeout, field, type_str = 20, 15.0, None, None
    it = iter(args[1:])
    for a in it:
        if a == '--field':
            field = next(it)
        elif a == '--timeout':
            timeout = float(next(it))
        elif a == '--type':
            type_str = next(it)
        elif a.isdigit():
            n = int(a)
    if not type_str:
        tail = topic.rstrip('/').split('/')[-1]
        if tail in KNOWN:
            pkg, typ = KNOWN[tail]
            type_str = f'{pkg}/msg/{typ}'
    if not type_str:
        print(f'UNKNOWN-TYPE {topic}: 本机 DDS 图查询不可靠, 请给 --type pkg/msg/Type')
        sys.exit(2)

    rclpy.init()
    node = Node('probe_once')
    stamps, samples = [], []

    def cb(msg):
        stamps.append(time.monotonic())
        if field:
            try:
                samples.append(dig(msg, field))
            except Exception as e:
                samples.append(f'<field err: {e}>')
        elif len(stamps) == 1:
            samples.append(str(msg)[:300])

    node.create_subscription(get_message(type_str), topic, cb, QOS)
    t0 = time.monotonic()
    while len(stamps) < n and time.monotonic() - t0 < timeout:
        rclpy.spin_once(node, timeout_sec=0.2)

    if not stamps:
        print(f'NO-DATA {topic} type={type_str} ({timeout}s 内 0 条)')
        sys.exit(1)
    if len(stamps) > 1:
        gaps = [b - a for a, b in zip(stamps, stamps[1:])]
        span = stamps[-1] - stamps[0]
        rate = (len(stamps) - 1) / span if span > 0 else float('inf')
        print(f'TOPIC {topic} type={type_str}')
        print(f'N={len(stamps)} rate={rate:.2f}Hz '
              f'min_gap={min(gaps)*1000:.0f}ms max_gap={max(gaps)*1000:.0f}ms')
    else:
        print(f'TOPIC {topic} type={type_str} N=1 (只来了一条)')
    if field:
        try:
            nums = [float(s) for s in samples]
            print(f'field {field}: first={nums[0]:.4g} min={min(nums):.4g} max={max(nums):.4g}')
        except (ValueError, TypeError):
            print(f'field {field}: first={samples[0]}')
    else:
        print(f'first_msg: {samples[0]}')
    sys.exit(0)


if __name__ == '__main__':
    main()
