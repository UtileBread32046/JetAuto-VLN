#!/usr/bin/env python3
# auto_demo.py — 全自动激光SLAM样例
# 流程: 预检(电量/雷达) → 起async调优SLAM → 360°环扫 → 正方形自主探索回原点
#       → 停车存图 → 渲染轨迹图到 /img/auto_demo.png
# 安全: 每段前进前查前方净空(<0.7m自动截断), 全程慢速
import rclpy, subprocess, time, math, threading, sys, os
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import UInt16
from sensor_msgs.msg import LaserScan
import tf2_ros

ROS_ENV = ('source /opt/ros/humble/setup.bash && '
           'source /home/ubuntu/ros2_ws/install/setup.bash && ')

def LOG(msg): print(f'[demo] {msg}', flush=True)


class Demo(Node):
    def __init__(self):
        super().__init__('auto_demo')
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 5)
        self.create_subscription(Odometry, '/odom', self.on_odom, 1)
        self.create_subscription(UInt16, '/ros_robot_controller/battery', self.on_bat, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 1)
        self.buf = tf2_ros.Buffer()
        tf2_ros.TransformListener(self.buf, self)
        self.battery = 0.0
        self.scan = None
        self.traj = []

    def on_odom(self, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.traj.append((p.x, p.y, yaw))

    def on_bat(self, m): self.battery = m.data / 1000.0
    def on_scan(self, m): self.scan = m

    def front_clear(self):
        """前方±30°最近障碍(米), 经雷达安装TF修正朝向"""
        s = self.scan
        if s is None:
            return 0.0
        try:
            T = self.buf.lookup_transform('base_footprint', 'lidar_frame', rclpy.time.Time())
            q = T.transform.rotation
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            yaw = math.pi
        best = []
        a = s.angle_min
        for r in s.ranges:
            body = math.atan2(math.sin(a + yaw), math.cos(a + yaw))
            if s.range_min < r < s.range_max and abs(body) < 0.5:
                best.append(r)
            a += s.angle_increment
        return min(best) if best else 99.0

    def drive(self, lin, ang, sec):
        t0 = time.time()
        while time.time() - t0 < sec:
            m = Twist(); m.linear.x = lin; m.angular.z = ang
            self.cmd.publish(m); time.sleep(0.1)

    def stop(self, sec=1.0):
        t0 = time.time()
        while time.time() - t0 < sec:
            self.cmd.publish(Twist()); time.sleep(0.1)

    def rotate90(self):
        self.drive(0.0, 0.2, 7.9)   # 0.2rad/s × 7.9s ≈ 90°
        self.stop(1.2)

    def forward_safe(self, dist):
        """分段前进, 每段前查净空"""
        v, moved = 0.12, 0.0
        while moved < dist:
            c = self.front_clear()
            if c < 0.7:
                LOG(f'  [安全] 前方净空 {c:.2f}m 不足, 截断前进段')
                return False
            seg = min(0.25, dist - moved)
            self.drive(v, 0.0, seg / v)
            moved += seg
        return True


def run(cmd, timeout=120):
    return subprocess.run(['bash', '-c', cmd], capture_output=True, text=True, timeout=timeout)


def main():
    rclpy.init()
    n = Demo()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    # ── 0. 预检 (DDS发现慢, 最长等35秒) ──
    t0 = time.time()
    while (n.scan is None or n.battery < 1.0) and time.time() - t0 < 35:
        time.sleep(0.5)
    LOG(f'电量 {n.battery:.2f}V')
    if n.battery < 10.5:
        LOG('✗ 电量不足, 中止'); return 1
    if n.scan is None:
        LOG('✗ 雷达无数据, 先跑 ~/start_robot.sh, 中止'); return 1
    LOG(f'雷达OK(前方净空 {n.front_clear():.2f}m)')

    # ── 1. 起SLAM (async调优版) ──
    LOG('启动 SLAM...')
    subprocess.Popen(['bash', '-c', ROS_ENV + 'need_compile=False ros2 launch '
                      '/home/ubuntu/diag_tools/slam_async.launch.py'],
                     stdout=open('/tmp/demo_slam.log', 'w'), stderr=subprocess.STDOUT,
                     start_new_session=True)
    time.sleep(16)

    # ── 2. 自主探索: 原地360°环扫(给SLAM完整周边) ──
    LOG('原地 360° 环扫...')
    for i in range(4):
        n.rotate90()
        LOG(f'  {90 * (i + 1)}°')

    # ── 3. 正方形探索(回到原点, 顺带闭环检验) ──
    LOG('正方形探索...')
    for i in range(4):
        ok = n.forward_safe(1.0)
        n.stop(0.8)
        n.rotate90()
        if not ok:
            LOG(f'  第{i + 1}边被障碍截断, 走完剩余转向')
    n.stop(2.0)
    LOG(f'回到原点附近 (odom位移: '
        f'{math.hypot(n.traj[-1][0], n.traj[-1][1]):.2f}m)')

    # ── 4. 存图 ──
    path = time.strftime('/home/ubuntu/maps/demo_%m%d_%H%M%S')
    LOG('保存地图...')
    r = run(ROS_ENV + f'python3 /home/ubuntu/web_control/save_map.py {path}', 30)
    ok = os.path.exists(path + '.pgm')
    LOG(f'{"✓" if ok else "✗"} 地图 {path}')

    # ── 5. 停SLAM ──
    run("pkill -INT -f 'slam_async.launch.py'; sleep 3; "
        "pkill -9 -f 'async_slam_toolbox_node' 2>/dev/null", 15)
    LOG('SLAM 已停')

    # ── 6. 渲染轨迹图 ──
    if ok:
        try:
            render(path, n.traj)
        except Exception as e:
            LOG(f'渲染失败(不影响成果): {e}')
    LOG('演示完成')
    return 0


def render(path, traj):
    from PIL import Image, ImageDraw
    res, ox, oy = 0.05, 0.0, 0.0
    for ln in open(path + '.yaml'):
        if ln.startswith('resolution'):
            res = float(ln.split(':')[1])
        if ln.startswith('origin'):
            v = ln.split('[')[1].split(']')[0].split(',')
            ox, oy = float(v[0]), float(v[1])
    img = Image.open(path + '.pgm').convert('RGB')
    W0, H0 = img.size
    sc = min(900 / W0, 640 / H0)
    img = img.resize((int(W0 * sc), int(H0 * sc)))
    d = ImageDraw.Draw(img)

    def w2p(x, y):
        px = (x - ox) / res * sc
        py = H0 * sc - (y - oy) / res * sc
        return px, py

    if traj:
        pts = [w2p(x, y) for x, y, _ in traj]
        d.line(pts, fill=(0, 200, 80), width=3)
        sx, sy = w2p(*traj[0][:2])
        ex, ey = w2p(*traj[-1][:2])
        d.ellipse([sx - 6, sy - 6, sx + 6, sy + 6], outline=(0, 255, 0), width=3)
        d.ellipse([ex - 6, ey - 6, ex + 6, ey + 6], outline=(255, 60, 60), width=3)
    d.text((8, 6), 'AUTO SLAM DEMO  green=start  red=end', fill=(255, 255, 0))
    img.save('/home/ubuntu/web_control/img/auto_demo.png')
    LOG('轨迹图 → /img/auto_demo.png')


if __name__ == '__main__':
    sys.exit(main())
