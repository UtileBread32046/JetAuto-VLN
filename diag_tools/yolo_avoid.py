#!/usr/bin/env python3
# yolo_avoid.py — 视觉避障 cmd_vel 网关 (补雷达盲区: 扫描面以下/以上的障碍物)
# ── 架构 ──
#   来源速度 ──► 本节点 ──► /cmd_vel_safety ──► cmd_vel_mux ──► /cmd_vel
#   引擎A 机器人端: 深度图几何 — 前进时统计视场近距像素 (即时, ~2ms/帧)
#   引擎B 浏览器端: YOLO(onnxruntime-web) 检出 bbox → WS→server→/yolo_dets
#           → 本节点用深度图对 bbox 中心区域测距 → 同一套阈值拦截
# ── 安全铁律 ──
#   - 只拦前进 (linear.x > +0.05): 原地转/倒车一律放行
#   - TRIPPED 触发: 立即主动发 (0,0) 顶掉底盘速度环里的最后一条前进命令
#     (否则底盘固件在 cmd_vel 超时前会一直执行旧速度 — 光靠"下一条被改写"不够)
#   - 深度流断/编码未知/节点异常 → 直通, 绝不挡车; 崩溃由 robot_watchdog 拉起
#   - 滞回: 连续 2 帧近距才 TRIPPED, 须 ≥CLEAR_MM 且持续 1s 才放行 — 不抽搐
# ── 使能 ──
#   /tmp/yolo_avoid.on  flag 文件 (server WS 写/删) — 不走 DDS, DDS 挂了开关仍可用
#   状态写 /tmp/yolo_avoid_state.json (server 轮读推网页, 同样不经 DDS)
import time, json, os, sys, threading, traceback
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import String

FLAG_ON   = '/tmp/yolo_avoid.on'
STATE_F   = '/tmp/yolo_avoid_state.json'
THRESH_F  = '/tmp/yolo_avoid_stopmm'   # 网页滑块写: 拦停距离(毫米) — flag 通道, DDS 挂了可调
STOP_MM   = 650    # 近距阈值默认(毫米) — 0.2m/s 走速下, 检测+延迟≈0.2s 才走 4cm, 余量足
CLEAR_GAP = 150    # 滞回放行间隙(毫米) = clear - stop, 恒跟随
MIN_PIX   = 400    # ROI 内近距像素下限 (ROI 的 ~0.6%) — 防深度噪点成片误报
MIN_LIN   = 0.05   # 超过才算"在前进"
CHECK_HZ  = 10.0   # 检测控频
YOLO_TTL  = 1.5    # 浏览器 YOLO 检测结果有效期(秒) — 断流自动失效
FRESH_S   = 1.0    # 深度图新鲜度上限 — 超龄视为深度离线 → 直通
COL_LO, COL_HI = 100, 220   # ROI 列: 中心 ~37% 宽 (车宽的保守投影)
ROW_LO, ROW_HI = 16, 224    # ROI 行: 保留上下边缘 — 太高/太低障碍物恰恰从边缘入画

def log(msg):
    print(time.strftime('[%H:%M:%S] ') + msg, flush=True)

class AvoidGate(Node):
    def __init__(self):
        super().__init__('yolo_avoid')
        qos_img = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_dep  = self.create_subscription(Image, '/depth_cam/depth/image_raw', self.on_depth, qos_img)
        self.sub_raw = [
            self.create_subscription(Twist, topic, self.on_raw, 5)
            for topic in ('/cmd_vel_teleop', '/cmd_vel_nav', '/cmd_vel_raw')
        ]
        self.sub_yolo = self.create_subscription(String, '/yolo_dets', self.on_yolo, 5)
        self.pub_cmd  = self.create_publisher(Twist, '/cmd_vel_safety', 5)
        self.depth_t = 0.0
        self.depth_np = None      # 最新深度图 (米, float32, 无效=0)
        self.enc = ''
        self.last_raw = None
        self.near_streak = 0      # 连续近距帧
        self.clear_streak = 0     # 连续清空帧
        self.tripped = False
        self.trip_mm = 0          # 触发时的最近距离 (显示用)
        self.yolo = []            # [(x,y,w,h,conf,cls,recv_t)] 归一化 0-1
        self.yolo_lock = threading.Lock()
        self.last_scan = 0.0
        self.dmin = None          # 最近一次扫描的最近障碍距离 (m)
        self.near_px = 0
        self.create_timer(0.1, self.tick)   # 10Hz 状态机

    # ---------- 引擎A: 深度图 ----------
    def on_depth(self, m):
        try:
            if m.encoding == '16UC1':
                a = np.frombuffer(m.data, dtype=np.uint16).reshape(m.height, m.width).astype(np.float32) / 1000.0
            elif m.encoding == '32FC1':
                a = np.frombuffer(m.data, dtype=np.float32).reshape(m.height, m.width)
            else:
                if self.enc != m.encoding:
                    self.enc = m.encoding
                    log(f'△ 不支持的深度编码: {m.encoding} → 引擎A离线(直通)')
                return
            self.enc = m.encoding
            self.depth_np = a
            self.depth_t = time.monotonic()
        except Exception:
            traceback.print_exc()

    # ---------- 引擎B: 浏览器 YOLO ----------
    def on_yolo(self, m):
        try:
            now = time.monotonic()
            dets = json.loads(m.data).get('dets', [])
            with self.yolo_lock:
                self.yolo = [(float(d['x']), float(d['y']), float(d['w']), float(d['h']),
                              float(d.get('conf', 0)), str(d.get('cls', '?')), now) for d in dets]
        except Exception:
            pass

    # ---------- 扫描 ----------
    def depth_scan(self):
        """雷达盲区主防线: ROI 内近距像素统计 → (像素数, 最近距离m)"""
        a = self.depth_np
        if a is None or a.shape[0] < ROW_HI or a.shape[1] < COL_HI:
            return None
        roi = a[ROW_LO:ROW_HI, COL_LO:COL_HI]
        valid = roi[(roi > 0.05) & (roi < 8.0)]
        if valid.size == 0:
            return (0, 0.0)
        near = valid[valid < STOP_MM / 1000.0]
        return (int(near.size), float(near.min()) if near.size else 0.0)

    def yolo_scan(self):
        """浏览器 YOLO bbox → 深度图测距 → 最近障碍距离(m) 或 None"""
        with self.yolo_lock:
            dets = [d for d in self.yolo if time.monotonic() - d[6] < YOLO_TTL]
        a = self.depth_np
        if not dets or a is None:
            return None
        H, W = a.shape
        best = None
        for (x, y, w, h, _c, _cls, _t) in dets:
            # 彩色 640x480 → 深度 ~320x240 (Astra 同视场 ~2:1), bbox 中心 50% 窗口抗标定误差
            cx0 = max(0, min(int((x + w * 0.25) * W), W - 2)); cx1 = max(cx0 + 1, min(int((x + w * 0.75) * W), W))
            cy0 = max(0, min(int((y + h * 0.25) * H), H - 2)); cy1 = max(cy0 + 1, min(int((y + h * 0.75) * H), H))
            win = a[cy0:cy1, cx0:cx1]
            v = win[(win > 0.1) & (win < 8.0)]
            if v.size < 30:
                continue
            d = float(np.median(v))
            if best is None or d < best:
                best = d
        return best

    # ---------- 状态机 (10Hz) ----------
    def tick(self):
        try:
            now = time.monotonic()
            stop_mm = STOP_MM
            try:
                with open(THRESH_F) as f:
                    stop_mm = max(150, min(2500, int(float(f.read().strip()))))
            except (OSError, ValueError):
                pass
            clear_mm = stop_mm + CLEAR_GAP
            # 使能开关实时生效: flag 被删 → 立即撤防放行 (DDS 挂了也不影响开关)
            if not os.path.exists(FLAG_ON):
                if self.tripped or self.near_streak:
                    self.tripped = False
                    self.near_streak = 0
                    log('⚪ 已撤防 (flag 移除) — 全量直通')
            moving = (self.last_raw is not None and self.last_raw.linear.x > MIN_LIN)
            if now - self.last_scan >= 1.0 / CHECK_HZ:
                self.last_scan = now
                self.dmin = None
                self.near_px = 0
                s = self.depth_scan()
                if s is not None:
                    self.near_px = s[0]
                    if s[0] >= MIN_PIX and s[1] < stop_mm / 1000.0:
                        self.dmin = s[1]                    # 引擎A: 几何近距
                ym = self.yolo_scan()
                if ym is not None and ym < stop_mm / 1000.0 and (self.dmin is None or ym < self.dmin):
                    self.dmin = ym                          # 引擎B: YOLO+深度测距
            near = self.dmin is not None
            depth_live = (now - self.depth_t) < FRESH_S
            enabled = os.path.exists(FLAG_ON)
            if not self.tripped:
                if near and moving and depth_live and enabled:
                    self.near_streak += 1
                    if self.near_streak >= 2:               # 连续 2 帧确认, 不抽搐
                        self.tripped = True
                        self.trip_mm = int(self.dmin * 1000)
                        self.clear_streak = 0
                        self.pub_cmd.publish(Twist())       # 立即顶掉底盘速度环
                        log(f'🛑 拦截 前方 {self.trip_mm/1000:.2f}m ({self.near_px}px 深度几何)')
                else:
                    self.near_streak = 0
            elif self.tripped and (not enabled or not near
                                   or self.dmin * 1000 >= clear_mm or not depth_live):
                self.clear_streak += 1
                if self.clear_streak >= CHECK_HZ:           # 持续 1s 清空才放行
                    self.tripped = False
                    self.near_streak = 0
                    log(f'✅ 放行 (障碍已离开, 触发时 {self.trip_mm/1000:.2f}m)')
            elif self.tripped:
                self.clear_streak = 0
                self.trip_mm = int(self.dmin * 1000)        # 持续逼近时刷新显示

            self.write_state()
        except Exception:
            traceback.print_exc()

    # ---------- 转发 ----------
    def on_raw(self, m):
        self.last_raw = m
        if self.tripped and os.path.exists(FLAG_ON) and m.linear.x > MIN_LIN:
            out = Twist()
            out.angular.z = m.angular.z    # 允许边转边绕, 不许进
            self.pub_cmd.publish(out)
            return
        self.pub_cmd.publish(m)

    # ---------- 状态落盘 (server 轮读推网页, 不经 DDS) ----------
    def write_state(self):
        st = {'on': os.path.exists(FLAG_ON),
              'depth_age': round(time.monotonic() - self.depth_t, 1) if self.depth_t else None,
              'enc': self.enc, 'tripped': self.tripped,
              'mm': self.trip_mm if self.tripped else None,
              'dmin': int(self.dmin * 1000) if self.dmin is not None else None,
              'near_px': self.near_px, 'yolo': len(self.yolo)}
        try:
            tmp = STATE_F + '.tmp'
            with open(tmp, 'w') as f:
                json.dump(st, f)
            os.replace(tmp, STATE_F)
        except Exception:
            pass

def main():
    rclpy.init()
    n = AvoidGate()
    log('yolo_avoid 网关上线: /cmd_vel_raw → /cmd_vel, 使能=' + str(os.path.exists(FLAG_ON)))
    # 抗崩 spin (info_bridge 同款): spin 抛异常进程死 = 全车失控, 必须原地续命
    while rclpy.ok():
        try:
            rclpy.spin(n)
        except Exception:
            traceback.print_exc()
            sys.stdout.flush()
        time.sleep(0.3)

if __name__ == '__main__':
    main()
