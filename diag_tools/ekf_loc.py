#!/usr/bin/env python3
# ekf_loc.py — EKF 定位（替代 AMCL 提供 map->odom TF）
#
# 状态: (x, y, θ) = base_footprint 在 map 的位姿
# 预测: /odom 增量（差分运动模型, 麦克纳姆噪声系数取大）
# 更新: 局部相关扫描匹配出的位姿当观测 (H=I), R 随匹配质量自适应
# 门控: 匹配分过低 / 新息 3σ 超限 → 跳过更新（歧义区靠 odom 惯性滑行）
#
# 用法: nice -n 5 python3 ekf_loc.py <x> <y> <yaw_deg>
#   位姿来自 global_loc.py 的全局搜索结果
# 运行中收 /initialpose 可重置（set_pose.py 兼容）
import rclpy, math, time, sys, os
import numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from scipy.ndimage import distance_transform_edt

MIN_SCORE = 0.25    # 匹配分下限(0~1), 低于则视为歧义/失配, 不做更新
N_BEAMS = 90        # 参与匹配的波束数
SIG = 0.08          # likelihood field σ (与 AMCL 一致)
MAXD = 0.6
UPDATE_DT = 0.35    # 两次匹配更新最小间隔(秒)


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EkfLoc(Node):
    def __init__(self, x0, y0, yaw0):
        super().__init__('ekf_loc')
        self.x = np.array([x0, y0, yaw0])                    # 状态
        self.P = np.diag([0.15 ** 2, 0.15 ** 2, math.radians(10.0) ** 2])
        self.last_odom = None                                # 最近一帧 odom 位姿
        self.map_ok = False
        self.lidar_tf = None                                 # base->lidar 安装变换
        self.last_upd_t = 0.0
        self.acc = [0, 0]                                    # [接受, 尝试]
        self.last_score = -1.0
        self.br = TransformBroadcaster(self)

        qos_latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, qos_latch)
        self.create_subscription(Odometry, '/odom', self.on_odom, 1)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 1)
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose',
                                 self.on_initpose, 5)
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.get_logger().info(
            f'初始化 ({x0:.2f}, {y0:.2f}, {math.degrees(yaw0):.0f}°), 等待地图/雷达TF...')

    # ---------- 地图: 建 likelihood field ----------
    def on_map(self, m):
        if self.map_ok:
            return
        info = m.info
        g = np.array(m.data, dtype=np.int32).reshape(info.height, info.width)
        d_m = distance_transform_edt(g < 65) * info.resolution   # 每格到最近障碍的米距
        self.field = np.exp(-d_m * d_m / (2 * SIG * SIG)).astype(np.float32)
        self.field[d_m > MAXD] = 0.0
        self.W, self.H = info.width, info.height
        self.res = info.resolution
        self.ox = info.origin.position.x
        self.oy = info.origin.position.y
        self.map_ok = True
        self.get_logger().info(f'地图就绪 {self.W}x{self.H} field建好')

    # ---------- 预测: odom 增量 ----------
    def on_odom(self, msg):
        p = msg.pose.pose.position
        o = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
        if self.last_odom is not None and self.map_ok and self.lidar_tf is not None:
            dx = o[0] - self.last_odom[0]
            dy = o[1] - self.last_odom[1]
            dth = wrap(o[2] - self.last_odom[2])
            c, s = math.cos(self.last_odom[2]), math.sin(self.last_odom[2])
            bx = c * dx + s * dy          # odom系增量 → 上一步车身系
            by = -s * dx + c * dy
            self.predict(bx, by, dth)
        self.last_odom = o
        self.publish_tf(msg.header.stamp)

    def predict(self, bx, by, bth):
        x, y, th = self.x
        c, s = math.cos(th), math.sin(th)
        d = math.hypot(bx, by)
        st = 0.10 * d + 0.005                 # 平移噪声(打滑/麦轮)
        sv = 0.06 * d                          # 侧向噪声
        sr = 0.10 * abs(bth) + 0.05 * d        # 旋转噪声
        self.x = np.array([x + c * bx - s * by,
                           y + s * bx + c * by,
                           wrap(th + bth)])
        G = np.eye(3)
        G[0, 2] = -(s * bx + c * by)
        G[1, 2] = (c * bx - s * by)
        V = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
        Qu = np.diag([st * st, sv * sv, sr * sr])
        self.P = G @ self.P @ G.T + V @ Qu @ V.T

    # ---------- 更新: 扫描匹配 ----------
    def on_scan(self, sc):
        if not self.map_ok:
            return
        # 雷达安装 TF 只取一次(静态), 必须在节流门控之前!
        if self.lidar_tf is None:
            try:
                T = self.buf.lookup_transform('base_footprint', 'lidar_frame',
                                              rclpy.time.Time())
                t = T.transform.translation
                yaw = yaw_of(T.transform.rotation)
                self.lidar_tf = (t.x, t.y, math.cos(yaw), math.sin(yaw))
                self.get_logger().info('雷达安装TF已取到')
            except Exception:
                return
        now = time.time()
        if now - self.last_upd_t < UPDATE_DT:
            return
        self.last_upd_t = now

        # 有效点 → base 系
        ltx, lty, lc, ls = self.lidar_tf
        bx_l, by_l = [], []
        a = sc.angle_min
        for r in sc.ranges:
            if sc.range_min < r < min(sc.range_max, 6.0):
                lx, ly = r * math.cos(a), r * math.sin(a)
                bx_l.append(ltx + lx * lc - ly * ls)
                by_l.append(lty + lx * ls + ly * lc)
            a += sc.angle_increment
        if len(bx_l) < 20:
            return
        step = max(1, len(bx_l) // N_BEAMS)
        bx = np.asarray(bx_l[::step], dtype=np.float32)
        by = np.asarray(by_l[::step], dtype=np.float32)

        z, score = self.match(bx, by)
        self.last_score = score
        self.acc[1] += 1
        if score < MIN_SCORE:
            return                                  # 歧义: 只预测不纠正
        if self.update(z, score):
            self.acc[0] += 1

    def scan_score(self, cands, bx, by):
        """cands (N,3) → (N,) 平均似然"""
        cs = np.cos(cands[:, 2]); sn = np.sin(cands[:, 2])
        px = cands[:, 0:1] + bx[None, :] * cs[:, None] - by[None, :] * sn[:, None]
        py = cands[:, 1:2] + bx[None, :] * sn[:, None] + by[None, :] * cs[:, None]
        gx = ((px - self.ox) / self.res).astype(np.int32)
        gy = ((py - self.oy) / self.res).astype(np.int32)
        inb = (gx >= 0) & (gx < self.W) & (gy >= 0) & (gy < self.H)
        f = self.field[np.clip(gy, 0, self.H - 1), np.clip(gx, 0, self.W - 1)] * inb
        return f.mean(axis=1)

    def match(self, bx, by):
        """两级相关搜索: 粗 ±0.2m/±8° → 细 ±0.05m/±2°, 返回(位姿, 分)"""
        x, y, th = self.x
        # 粗
        xs = np.arange(x - 0.20, x + 0.21, 0.05)
        ys = np.arange(y - 0.20, y + 0.21, 0.05)
        ts = th + np.arange(-8, 8.1, 2.0) * math.pi / 180.0
        cands = np.array([(a, b, t) for t in ts for a in xs for b in ys])
        sc = self.scan_score(cands, bx, by)
        i = int(np.argmax(sc))
        # 细
        x2, y2, t2 = cands[i]
        xs = np.arange(x2 - 0.05, x2 + 0.051, 0.0125)
        ys = np.arange(y2 - 0.05, y2 + 0.051, 0.0125)
        ts = t2 + np.arange(-2, 2.1, 0.5) * math.pi / 180.0
        cands = np.array([(a, b, t) for t in ts for a in xs for b in ys])
        sc = self.scan_score(cands, bx, by)
        j = int(np.argmax(sc))
        return cands[j], float(sc[j])

    def update(self, z, score):
        """位姿观测 EKF 校正, 返回是否接受"""
        sig_p = 0.03 + 0.4 * (1.0 - score)          # 分高→观测紧
        sig_a = math.radians(1.5 + 25.0 * (1.0 - score))
        R = np.diag([sig_p * sig_p, sig_p * sig_p, sig_a * sig_a])
        S = self.P + R
        y = z - self.x
        y[2] = wrap(y[2])
        try:
            Si = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return False
        d2 = float(y @ Si @ y)
        if d2 > 16.0:                                # 4σ 门控: 拒绝野匹配
            return False
        K = self.P @ Si
        self.x = self.x + K @ y
        self.x[2] = wrap(self.x[2])
        I_K = np.eye(3) - K
        self.P = I_K @ self.P @ I_K.T + K @ R @ K.T   # Joseph 形式
        return True

    # ---------- 输出 ----------
    def publish_tf(self, stamp):
        if self.last_odom is None:
            return
        mx, my, mth = self.x
        ox, oy, oth = self.last_odom
        th = mth - oth
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = 'map'
        t.child_frame_id = 'odom'
        t.transform.translation.x = mx - (math.cos(th) * ox - math.sin(th) * oy)
        t.transform.translation.y = my - (math.sin(th) * ox + math.cos(th) * oy)
        t.transform.rotation.z = math.sin(th / 2.0)
        t.transform.rotation.w = math.cos(th / 2.0)
        self.br.sendTransform(t)

    def on_initpose(self, msg):
        p = msg.pose.pose.position
        self.x = np.array([p.x, p.y, yaw_of(msg.pose.pose.orientation)])
        self.P = np.diag([0.05 ** 2, 0.05 ** 2, math.radians(5.0) ** 2])
        self.acc = [0, 0]
        self.get_logger().info(
            f'重置 ({p.x:.2f}, {p.y:.2f}, {math.degrees(yaw_of(msg.pose.pose.orientation)):.0f}°)')


def main():
    if len(sys.argv) >= 4:
        x0, y0, yaw0 = (float(sys.argv[1]), float(sys.argv[2]),
                        math.radians(float(sys.argv[3])))
    else:
        print('用法: ekf_loc.py <x> <y> <yaw_deg>   (初值来自 global_loc.py)')
        return
    rclpy.init()
    n = EkfLoc(x0, y0, yaw0)
    import threading
    def reporter():
        t0 = time.time()
        while True:
            time.sleep(2.0)
            std = math.sqrt(max(n.P[0, 0], 0)), math.sqrt(max(n.P[1, 1], 0)), \
                math.degrees(math.sqrt(max(n.P[2, 2], 0)))
            print(f"[ekf] t={time.time()-t0:5.0f}s pose=({n.x[0]:+.2f},{n.x[1]:+.2f},"
                  f"{math.degrees(n.x[2]):+.0f}°) std=({std[0]:.2f}m,{std[1]:.2f}m,"
                  f"{std[2]:.0f}°) score={n.last_score:.2f} "
                  f"acc={n.acc[0]}/{n.acc[1]}", flush=True)
            # DDS 发现看门狗: 地图就绪但 25s 零扫描 → 自杀, 让启动脚本重拉重抽
            if n.map_ok and n.lidar_tf is None and time.time() - t0 > 25:
                print('[ekf] ⚠ 25s 无扫描(DDS发现失败), 退出待重试', flush=True)
                os._exit(3)
            # 看门狗2: 订到过但更新冻结(订一帧就断) → 同样退出重拉
            if n.acc[1] > 0 and n.acc[1] == getattr(reporter, '_last_acc', -1):
                reporter._stuck = getattr(reporter, '_stuck', 0) + 2
                if reporter._stuck >= 20:
                    print('[ekf] ⚠ 更新冻结20s(订阅半死), 退出待重试', flush=True)
                    os._exit(3)
            else:
                reporter._stuck = 0
            reporter._last_acc = n.acc[1]
            # 11-23: 位姿持久化 — 只在定位健康(接受率>30%且≥5次)时落盘,
            # 下次启动导航自动从这里续起 (车没被搬动的场景, 零人工).
            # acc=0 的错误起步(初始位姿锁错/车被挪) → 不写, 防污染 last_pose.
            if n.acc[0] >= 5 and n.acc[0] / max(n.acc[1], 1) > 0.3:
                now_t = time.time()
                if now_t - getattr(reporter, '_lp_t', 0) > 5.0:
                    reporter._lp_t = now_t
                    try:
                        import json as _json
                        tmp = '/home/ubuntu/maps/.last_pose.tmp'
                        with open(tmp, 'w') as f:
                            _json.dump({'x': round(float(n.x[0]), 3),
                                        'y': round(float(n.x[1]), 3),
                                        'yaw': round(math.degrees(float(n.x[2])), 1),
                                        't': int(now_t), 'src': 'ekf'}, f)
                        os.replace(tmp, '/home/ubuntu/maps/last_pose.json')
                    except Exception:
                        pass
    threading.Thread(target=reporter, daemon=True).start()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
