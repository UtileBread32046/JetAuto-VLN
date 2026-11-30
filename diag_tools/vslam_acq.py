#!/usr/bin/env python3
# vslam_acq.py — VSLAM 建图采集轨迹 v3 (11-14)
# v3 新增: 前向避障 — 之前是盲开(只发轨迹不看路), 用户要求"边建图边避障".
#   订阅 /scan, 正前扇区(±30°)最近距离 < 0.35m 刹停(零速脉冲), > 0.5m 恢复;
#   雷达半嵌(前±90°有效)罩住行进方向, 正前避障完全够用.
#   旋转段同样受保护(障碍贴脸时不转).
# 配方: 慢速≤0.2m/s、螺旋微前进(纯原地转=差速打滑, 轮速yaw积分乱 → 位姿先验脏).
# 用法: python3 vslam_acq.py [--spin]
import math
import sys
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu

# 阶段: (时长秒, 线速度, 角速度, 说明); --spin = 螺旋模式(转圈+微前进)
PLAN = [
    (6,   0.0,  0.0,  '静置, 等首帧/同步稳定'),
    (42,  0.15, 0.15, '右转360°(特征扫描)'),
    (4,   0.15, 0.0,  '前进0.6m'),
    (42,  0.15, -0.15, '左转360°(特征二次观测)'),
    (4,   0.15, 0.0,  '再前进0.6m'),
    (2,   0.0,  0.0,  '收尾静置'),
]
PLAN_SPIN = [
    (6,   0.0,  0.0,  '静置, 等首帧/同步稳定'),
    (4,   0.1,  0.0,  '前进0.35m(回特征区, 避障保护)'),
    (45,  0.0,  0.08, '原地右转360°(紧凑空间模式)'),
    (45,  0.0, -0.08, '原地左转360°(特征二次观测)'),
    (2,   0.0,  0.0,  '收尾静置'),
]

STOP_DIST = 0.35     # 前扇区最近距离 < 此值 → 刹停
GO_DIST = 0.50       # > 此值 → 恢复 (滞回, 防贴着阈值抖动)


class Driver(Node):
    def __init__(self):
        super().__init__('vslam_acq')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.front_min = 99.0       # 正前扇区最近距离(米)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 5)
        self.odom_pos = None        # 运动自检: 最新odom位置
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.gyro_int = 0.0         # IMU gyro_z 积分角度(rad) — 旋转段自检用
        self.gyro_t = None
        self.create_subscription(Imu, '/ros_robot_controller/imu_raw', self.on_imu, 5)

    def on_imu(self, m):
        z = m.angular_velocity.z
        now = time.time()
        if self.gyro_t is not None:
            self.gyro_int += z * (now - self.gyro_t)
        self.gyro_t = now

    def on_odom(self, m):
        p = m.pose.pose.position
        self.odom_pos = (p.x, p.y)

    def on_scan(self, m):
        # 正前 ±30° 扇区最近有效距离.
        # ⚠ 雷达 0° 指向车尾(安装旋转180°, 第4次咬人: 11-14 避障盲开撞墙实锤
        #   —— 0°扇区全是车壳死区 inf, 真实前向在 scan 角度 π 附近, 实测 3.68m vs inf).
        best = 99.0
        n = len(m.ranges)
        if n == 0 or m.angle_increment == 0:
            return
        for i in range(n):
            a = math.atan2(math.sin(m.angle_min + i * m.angle_increment),
                           math.cos(m.angle_min + i * m.angle_increment))
            da = abs(math.atan2(math.sin(a - math.pi), math.cos(a - math.pi)))
            if da < 0.52:                       # scan 180° 方向 ±30° = 车头正前
                r = m.ranges[i]
                if r > m.range_min and r < m.range_max and r < best:
                    best = r
        self.front_min = best

    def safe_vel(self, vx, wz):
        """避障裁决: 前方贴脸 → 零速; 近 → 减速; 否则原速. 返回 (Twist, 是否被拦)
        旋转段(vx=0)用更紧的 STOP_DIST(0.25m): 只防车角剐蹭, 别被前方正常
        距离的物体卡死旋转 (11-15 紧凑空间实测)."""
        msg = Twist()
        thresh = STOP_DIST if vx > 0 else 0.25
        if (vx > 0 or abs(wz) > 0) and self.front_min < thresh:
            if vx > 0:
                return msg, True                   # 前进段: 完全刹停
            msg.angular.z = 0.0                    # 旋转段: 只停旋转, 防剐蹭
            return msg, True
        if vx > 0 and self.front_min < GO_DIST:
            msg.linear.x = vx * 0.4                # 减速爬近
            msg.angular.z = wz
            return msg, False
        msg.linear.x = vx
        msg.angular.z = wz
        return msg, False


def main():
    rclpy.init()
    node = Driver()
    plan = PLAN_SPIN if '--spin' in sys.argv else PLAN
    total = sum(p[0] for p in plan)
    print(f'[acq] 总时长 {total}s · 避障: 前{STOP_DIST}m刹停/{GO_DIST}m减速 · 线程安全零速收尾', flush=True)
    blocked = False
    try:
        for dur, vx, wz, desc in plan:
            print(f'[acq] {desc} ({dur}s)', flush=True)
            plan_start_pos = node.odom_pos
            msg = Twist()
            msg.linear.x = float(vx)
            msg.angular.z = float(wz)
            t0 = time.time()
            moved_checked = False
            while time.time() - t0 < dur:
                rclpy.spin_once(node, timeout_sec=0.01)
                # 运动自检(v3修正): 前进段查位移; 旋转段查IMU gyro积分 —
                # 原地转的位移本来就是0, 用位移判断纯原地转=误杀(v3.1教训);
                # 打滑/被卡时轮速odom(开环积分)会谎报在转, 只有IMU陀螺仪是物理实测.
                if not moved_checked and abs(wz) > 0 and time.time() - t0 > 10:
                    if vx > 0 and node.odom_pos and plan_start_pos:
                        p0 = plan_start_pos
                        d = ((node.odom_pos[0]-p0[0])**2 + (node.odom_pos[1]-p0[1])**2) ** 0.5
                        if d < 0.08:
                            print(f'[acq] ✗ 运动自检失败: 10秒位移仅{d:.2f}m — 车没真动!', flush=True)
                            raise RuntimeError('车未真实运动(疑似被线缆约束)')
                    else:
                        turned = abs(node.gyro_int)
                        if turned < 0.26:      # 10秒@0.08rad/s应转0.8rad, 实测<0.26=没转
                            print(f'[acq] ✗ 运动自检失败: 10秒IMU实测仅转{math.degrees(turned):.0f}°'
                                  f' (指令应转~46°) — 轮子打滑或被卡!', flush=True)
                            raise RuntimeError('旋转未真实发生(打滑/被卡)')
                    moved_checked = True
                out, hit = node.safe_vel(vx, wz)
                if hit and not blocked:
                    print(f'[acq] ⚠ 避障: 前方{node.front_min:.2f}m 刹停 (轨迹时间照走)', flush=True)
                    blocked = True
                elif not hit and blocked:
                    print(f'[acq] 障碍解除({node.front_min:.2f}m) 恢复', flush=True)
                    blocked = False
                node.pub.publish(out)
                time.sleep(0.1)
        print('[acq] 轨迹完成, 归零停车', flush=True)
    finally:
        # 无论正常结束还是 Ctrl+C, 必须显式零速 (Ctrl+C不会停车!)
        msg = Twist()
        for _ in range(15):
            try:
                node.pub.publish(msg)
            except Exception:
                break
            time.sleep(0.1)
        print('[acq] 已零速', flush=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
