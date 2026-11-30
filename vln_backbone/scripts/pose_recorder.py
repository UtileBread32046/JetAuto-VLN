#!/usr/bin/env python3
"""C 阶段位姿记录器: 以 10Hz 采 map→base_footprint, 时长结束后输出 C-1/C-2 判读
用法: pose_recorder.py [秒数=90]
C-1: 相邻采样最大跳变 (<10cm 且 <5°)
C-2: 末姿态 vs 首姿态差 (推回原位后 <20cm; 人手停点误差另计)
"""
import sys, math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 and sys.argv[1].replace('.', '', 1).isdigit() else 90.0
    rclpy.init()
    n = Node('pose_recorder')
    buf = Buffer()
    TransformListener(buf, n)
    samples = []
    import time as _t
    t0 = _t.monotonic()
    last_print = 0
    while _t.monotonic() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.1)
        try:
            tr = buf.lookup_transform('map', 'base_footprint', Time())
            x, y = tr.transform.translation.x, tr.transform.translation.y
            th = yaw(tr.transform.rotation)
            samples.append((_t.monotonic() - t0, x, y, th))
            el = samples[-1][0]
            if el - last_print >= 5.0:
                last_print = el
                print(f'  t={el:5.1f}s pose=({x:+.3f},{y:+.3f},{math.degrees(th):+.1f}°)')
        except Exception:
            pass
    if len(samples) < 10:
        print(f'FAIL: 只采到 {len(samples)} 条位姿')
        sys.exit(1)
    print(f'共 {len(samples)} 条, 平均 {len(samples)/dur:.1f}Hz')
    jumps = [(math.hypot(b[1]-a[1], b[2]-a[2]), math.degrees(abs(wrap(b[3]-a[3]))))
             for a, b in zip(samples, samples[1:])]
    mj = max(jumps, key=lambda j: j[0] + j[1] / 50.0)
    print(f'C-1 最大跳变: {mj[0]*100:.1f}cm / {mj[1]:.1f}° → '
          f'{"PASS" if mj[0] < 0.10 and mj[1] < 5 else "FAIL"} (判据 <10cm/<5°)')
    first, last = samples[0], samples[-1]
    d = math.hypot(last[1]-first[1], last[2]-first[2])
    dy = math.degrees(abs(wrap(last[3]-first[3])))
    print(f'C-2 首末位姿差: {d*100:.1f}cm / {dy:.1f}° '
          f'(首 ({first[1]:+.3f},{first[2]:+.3f},{math.degrees(first[3]):+.1f}°) '
          f'末 ({last[1]:+.3f},{last[2]:+.3f},{math.degrees(last[3]):+.1f}°))')
    print(f'C-2 判读: {"PASS" if d < 0.20 else "FAIL"} (判据 <20cm; 人在停点上的手停误差另计)')
    with open('/home/ubuntu/vln_backbone/evidence/pose_recorder_last.csv', 'w') as f:
        for s in samples:
            f.write(f'{s[0]:.1f},{s[1]:.4f},{s[2]:.4f},{math.degrees(s[3]):.2f}\n')
    print('CSV → evidence/pose_recorder_last.csv')


if __name__ == '__main__':
    main()
