#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
JetAuto 网页键盘控制服务
- tornado: 静态页面 + WebSocket 接收键盘事件
- rclpy:   发布 /cmd_vel，订阅电池/odom 回显
安全设计:
- 按键松开/断连/心跳超时(1s)/页面隐藏 → 自动停车
- 服务器每 150ms 持续发布当前速度，指令永远新鲜
- 速度硬上限: 线速度 0.4 m/s, 角速度 1.5 rad/s
"""
import math
import os
import re
import shutil
import signal
import subprocess

import numpy as np
import cv2
import sys
import threading
import time
import json

sys.stdout.reconfigure(line_buffering=True)  # 日志实时刷新

import base64
import struct

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import UInt16, String
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan, Image
import tf2_ros
from tf2_msgs.msg import TFMessage

import tornado.ioloop
import tornado.web
import tornado.websocket

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ai_bridge   # 局域网 Ollama 推理网关(零依赖, 配置/模型/对话/VLN)

MAX_LIN = 0.4    # m/s 硬上限
MAX_ANG = 1.5    # rad/s 硬上限
PUB_PERIOD = 0.15


class RosBridge(Node):
    def __init__(self):
        super().__init__('web_keyboard_ctrl')
        # 12-02: 视觉避障上线 — 键盘改发 /cmd_vel_raw, 经 yolo_avoid 网关
        # (深度几何+浏览器YOLO) 审查后转发 /cmd_vel; 网关挂了=watchdog拉起
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_teleop', 10)
        # 浏览器端 YOLO 检测结果 → yolo_avoid 网关 (bbox+深度图测距 → 拦截判定)
        self.yolo_pub = self.create_publisher(String, '/yolo_dets', 5)
        self.battery_sub = self.create_subscription(
            UInt16, '/ros_robot_controller/battery', self.on_battery, 1)
        self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 1)
        # /map /scan 按需订阅:4.5万格的地图 5Hz 反序列化会吃 50%+ CPU,没客户端绝不订
        self.map_sub = None
        self.scan_sub = None
        # RLock 不是 Lock: _dyn_sub_off(持锁)内调 _cam_off_now(再取同一把锁),
        # Lock 非重入 → spin 线程自锁死 → 电量/地图/雷达订阅全冻结且 /health 仍活着
        # (watchdog 永远感知不到; 11-15 faulthandler 现场实锤, WS 实测电量冻结假值)
        self.node_lock = threading.RLock()
        # 订阅增删操作队列: 非 spin 线程调 create/destroy_subscription 会与
        # executor 内部锁死锁(11-14 实锤: 每2分钟挂死一次). 一律 enqueue →
        # 由 drain_ops timer(0.5s, spin 线程)排空执行 — rclpy 线程安全的唯一姿势.
        self.ops = []
        self.ops_lock = threading.Lock()
        self.create_timer(0.5, self.drain_ops)
        # 常驻订阅静默自愈: 底盘重启后旧 reader 对新 writer 失聪(battery/odom 长期
        # 无更新, 11-14 实锤: 网页电量0而命令行探针正常) → drain_ops 里检测并重建.
        self.battery_last = time.time()
        self.odom_last = time.time()
        self.tf_buf = tf2_ros.Buffer()
        self.tf_lst = tf2_ros.TransformListener(self.tf_buf, self)
        # 11-29 追加: tf2 lookup 在部分 RMW 组合下诡异失败 (消息在 buf 更新失败),
        # 直接订阅 /tf 手算 map→base 兜底 (on_tf_hand → update_pose 优先用)
        self.map_odom = None      # (x, y, yaw) EKF 发布
        self.odom_base = None     # (x, y, yaw) 底盘 odom_publisher 发布
        self.create_subscription(TFMessage, '/tf', self.on_tf_hand, 20)
        self.battery_mv = 0
        self.odom_lin = 0.0
        self.odom_ang = 0.0
        self.map_msg = None        # 最新地图原始消息(仅存引用,推送线程再编码)
        self.map_json = None       # 最新一帧地图(json字符串)
        self.map_stamp = None      # 已编码地图的时间戳
        self.pose = None           # (x, y, yaw) in map
        self.scan_msg = None       # 最新雷达原始消息
        self.scan_json = None
        self.cam_sub = None        # 实时相机订阅(按需)
        self.cam_jpg = None        # 最新压缩帧

    def dynamic_sub_on(self):
        """有网页客户端时才订阅重话题(/map /scan)
        v3: create_subscription 必须在 spin 线程执行 — 在 IOLoop/后台线程直接调
        会与 executor 内部锁死锁(11-14 实锤: 每2分钟挂死一次). 改为投递队列."""
        self.enqueue(self._dyn_sub_on)

    def _dyn_sub_on(self):
        with self.node_lock:
            if self.map_sub is None:
                self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, 1)
            if self.scan_sub is None:
                self.scan_sub = self.create_subscription(
                    LaserScan, '/scan', lambda m: self.__setattr__('scan_msg', m), 1)

    def dynamic_sub_off(self):
        """客户端全断 → 销毁订阅,还给 CPU (投递到 spin 线程, 同上)"""
        self.enqueue(self._dyn_sub_off)

    def _dyn_sub_off(self):
        with self.node_lock:
            if self.map_sub is not None:
                self.destroy_subscription(self.map_sub)
                self.map_sub = None
            if self.scan_sub is not None:
                self.destroy_subscription(self.scan_sub)
                self.scan_sub = None
            self._cam_off_now()

    # ---- 实时相机画面(图库打开才订阅; RGB 30Hz 900KB/帧, 常订会吃掉单核 10%) ----
    def cam_on(self):
        self.enqueue(self._cam_on_now)

    def ensure_cam_frame(self, timeout=6.0):
        """确保相机订阅开着并等到一帧, 返回 jpg bytes / None.
        耗时操作 — 只能在 executor 线程调 (AI chat/vln 取帧前自愈: 用户不必先点「📷 相机」)."""
        if not self.cam_jpg:
            self.cam_on()
            t0 = time.time()
            while not self.cam_jpg and time.time() - t0 < timeout:
                time.sleep(0.2)
        return self.cam_jpg

    def cam_off(self):
        self.enqueue(self._cam_off_now)

    def _cam_on_now(self):
        with self.node_lock:
            if self.cam_sub is None:
                self.cam_sub = self.create_subscription(
                    Image, '/depth_cam/rgb/image_raw', self.on_cam, 1)
                self.cam_last_t = 0.0
                self.cam_jpg = None

    def _cam_off_now(self):
        with self.node_lock:
            if self.cam_sub is not None:
                self.destroy_subscription(self.cam_sub)
                self.cam_sub = None
            self.cam_jpg = None

    def enqueue(self, fn):
        """把订阅增删操作投递给 spin 线程执行 (rclpy 线程安全的唯一姿势)"""
        with self.ops_lock:
            self.ops.append(fn)

    def drain_ops(self):
        """0.5s timer 回调, 在 spin 线程里排空订阅操作队列 + 常驻订阅静默自愈"""
        with self.ops_lock:
            ops, self.ops = self.ops[:], []
        for fn in ops:
            try:
                fn()
            except Exception:
                import traceback
                traceback.print_exc()
        # 自愈: battery/odom >25s 无数据 = 底盘重启后 reader 对新 writer 失聪 → 重建
        now = time.time()
        if now - self.battery_last > 25:
            try:
                self.destroy_subscription(self.battery_sub)
                self.battery_sub = self.create_subscription(
                    UInt16, '/ros_robot_controller/battery', self.on_battery, 1)
                self.battery_last = now      # 给新订阅 25s 窗口, 别每0.5s重建
                print('[自愈] battery 订阅已重建')
            except Exception:
                pass
        if now - self.odom_last > 25:
            try:
                self.destroy_subscription(self.odom_sub)
                self.odom_sub = self.create_subscription(Odometry, '/odom', self.on_odom, 1)
                self.odom_last = now
                print('[自愈] odom 订阅已重建')
            except Exception:
                pass

    def on_cam(self, msg):
        # 30Hz 进来 2Hz 出: 回调里只做节流丢弃, 压缩在这里做(~15ms, 2Hz 摊薄可接受)
        now = time.time()
        if now - getattr(self, 'cam_last_t', 0) < 0.5:
            return
        self.cam_last_t = now
        try:
            import cv2
            import numpy as np
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, -1)
            if 'rgb' in msg.encoding:
                img = img[:, :, ::-1]           # rgb8 → bgr(cv2)
            ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 60])
            if ok:
                self.cam_jpg = buf.tobytes()
        except Exception:
            pass

    def on_battery(self, msg):
        self.battery_mv = msg.data
        self.battery_last = time.time()

    def on_odom(self, msg):
        self.odom_lin = msg.twist.twist.linear.x
        self.odom_ang = msg.twist.twist.angular.z
        self.odom_last = time.time()

    def on_map(self, msg):
        # 热路径优化:回调只存引用(4.5万格/帧×5Hz 的逐字节编码会吃满 CPU)
        self.map_msg = msg

    def encode_map(self):
        """在推送线程里低频调用:地图 → json(每格+1 存字节,页面再-1 还原)"""
        m = self.map_msg
        if m is None or m.header.stamp == self.map_stamp:
            return
        # rtabmap(3D会话)也发 /map, 但那是点云压的粗糙投影, 推到 2D 画布只会被当成
        # "2D建图坏了/全是bug" — 3D 会话期间拦掉, 画布交给页面显示状态提示
        if vslam_running() and not slam_running():
            self.map_stamp = m.header.stamp   # 标记已消费, 下次新图再判断
            return
        self.map_stamp = m.header.stamp
        raw = bytes((c + 1) & 0xff for c in m.data) if m.data else b''
        self.map_json = json.dumps({
            'type': 'map',
            'w': m.info.width, 'h': m.info.height,
            'res': m.info.resolution,
            'ox': m.info.origin.position.x, 'oy': m.info.origin.position.y,
            'data': base64.b64encode(raw).decode(),
        })

    def encode_scan(self):
        """在推送线程里低频调用:雷达点直接变换到 map 世界坐标
        (用扫描自身时间戳的 TF map->lidar_frame, 修正雷达180°安装朝向;
        页面拿到的就是贴墙的世界点, 不再做任何角度运算)"""
        s = self.scan_msg
        if s is None:
            return
        try:
            stamp = rclpy.time.Time(seconds=s.header.stamp.sec,
                                    nanoseconds=s.header.stamp.nanosec)
            T = self.tf_buf.lookup_transform('map', 'lidar_frame', stamp)
        except Exception:
            return
        tr = T.transform
        tx, ty = tr.translation.x, tr.translation.y
        q = tr.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        c_, s_ = math.cos(yaw), math.sin(yaw)
        pts = []
        a = s.angle_min
        for i, r in enumerate(s.ranges):
            if i % 4 == 0 and s.range_min < r < s.range_max:
                lx, ly = r * math.cos(a), r * math.sin(a)
                pts.append((round(tx + lx * c_ - ly * s_, 3),
                            round(ty + lx * s_ + ly * c_, 3)))
            a += s.angle_increment
        self.scan_json = json.dumps({'type': 'scan', 'pts': pts})

    def on_tf_hand(self, msg):
        # /tf 手算缓存 (tf2 lookup 失败的兜底数据源)
        for t in msg.transforms:
            if t.header.frame_id == 'map' and t.child_frame_id == 'odom':
                q = t.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.map_odom = (t.transform.translation.x, t.transform.translation.y, yaw)
            elif t.header.frame_id == 'odom' and t.child_frame_id == 'base_footprint':
                q = t.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self.odom_base = (t.transform.translation.x, t.transform.translation.y, yaw)

    def update_pose(self):
        # 优先手算: map→odom (EKF) ⊕ odom→base_footprint (底盘) — tf2 lookup 失败的兜底
        mo, ob = self.map_odom, self.odom_base
        if mo is not None and ob is not None:
            c, s = math.cos(mo[2]), math.sin(mo[2])
            x = c * ob[0] - s * ob[1] + mo[0]
            y = s * ob[0] + c * ob[1] + mo[1]
            yaw = math.atan2(math.sin(mo[2] + ob[2]), math.cos(mo[2] + ob[2]))
            self.pose = (x, y, yaw)
            return
        # 兜底失败 → 回退 tf2 lookup
        try:
            t = self.tf_buf.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            q = t.transform.rotation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                             1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.pose = (t.transform.translation.x, t.transform.translation.y, yaw)
        except Exception:
            # 11-25: TF 断(未校准/导航停) → 显式置 None. 残留旧位姿会在切换底图时
            # 画出错位箭头 ("图翻180°"体验的一部分), 宁可短暂无箭头也不错位.
            self.pose = None

    def publish_cmd(self, lin_x, lin_y, ang_z):
        t = Twist()
        t.linear.x = max(-MAX_LIN, min(MAX_LIN, lin_x))
        t.linear.y = max(-MAX_LIN, min(MAX_LIN, lin_y))
        t.angular.z = max(-MAX_ANG, min(MAX_ANG, ang_z))
        self.cmd_pub.publish(t)

    def stop_burst(self, n=5):
        for _ in range(n):
            self.publish_cmd(0.0, 0.0, 0.0)
            time.sleep(0.02)


ros = None            # type: RosBridge
keys_down = set()     # 当前按住的键
lin_scale = 0.25      # 页面可调线速度
ang_scale = 0.9       # 页面可调角速度
last_msg_time = 0.0   # 最后一次收到客户端消息的时间
clients = set()       # 已连接的 WebSocket


def current_twist():
    x = y = z = 0.0
    if 'w' in keys_down: x += lin_scale
    if 's' in keys_down: x -= lin_scale
    if 'a' in keys_down: y += lin_scale
    if 'd' in keys_down: y -= lin_scale
    if 'arrowleft' in keys_down:  z += ang_scale
    if 'arrowright' in keys_down: z -= ang_scale
    return x, y, z


def emergency_stop():
    keys_down.clear()
    try:
        ros.stop_burst(8)
    except Exception as e:
        # context失效(rclpy节点死亡家族病)时publish必抛 — 吞掉, 别炸穿IOLoop线程
        print(f'[安全] 停车指令异常(节点失效): {e}')
    # 11-25 修正: 页面断连/刷新只清键盘停车, **不取消导航目标** —
    # 导航是系统级任务, 页面重连后继续看 (之前每次刷新页面导航就被掐, 实锤)
    # 导航取消只走: 显式 cancel / nav-stop / 手动接管(按键)
    print('[安全] 触发停车')


# ===== SLAM 建图管理（网页按钮控制）=====
MAPS_DIR = '/home/ubuntu/maps'
SLAM_LOG = '/tmp/slam_web.log'
ROS_ENV = ('source /opt/ros/humble/setup.bash && '
           'source /home/ubuntu/ros2_ws/install/setup.bash && '
           'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && ')

slam_busy = False      # 正在执行 start/save/stop（页面按钮据此禁用）
slam_msg = ''          # 最近一次操作结果，推给页面显示
slam_proc = None       # 本服务启动的 slam 子进程（重启后接管用 pgrep 探测）
_slam_run_cache = (False, 0.0)   # (running, 查询时间) 2s 缓存，别在推送线程里频繁 fork


def slam_running():
    global _slam_run_cache
    if slam_proc is not None and slam_proc.poll() is None:
        return True
    now = time.time()
    if now - _slam_run_cache[1] < 2.0:
        return _slam_run_cache[0]
    try:
        r = subprocess.run(['pgrep', '-f', 'slam_(base|async)\\.launch\\.py'],
                           capture_output=True, timeout=5)
        running = (r.returncode == 0)
    except Exception:
        running = False
    _slam_run_cache = (running, now)
    return running


def _kill_slam():
    """杀掉 slam（async 调优版或旧 sync 版都清, 含孤儿节点兜底）"""
    for pat in ('slam_(base|async)\\.launch\\.py',
                'sync_slam_toolbox_node', 'async_slam_toolbox_node'):
        try:
            subprocess.run(['pkill', '-INT', '-f', pat], timeout=5)
        except Exception:
            pass
    t0 = time.time()
    while time.time() - t0 < 10:
        try:
            if subprocess.run(['pgrep', '-f',
                               'slam_(base|async)\\.launch\\.py|slam_toolbox_node'],
                              capture_output=True, timeout=5).returncode != 0:
                break
        except Exception:
            break
        time.sleep(0.5)
    for pat in ('sync_slam_toolbox_node', 'async_slam_toolbox_node'):
        try:
            subprocess.run(['pkill', '-9', '-f', pat], timeout=5)
        except Exception:
            pass


def _save_map_blocking():
    """存 pgm+yaml（save_map.py 用 TRANSIENT_LOCAL 订阅，秒取 latched 帧），返回 (ok, 消息, 路径前缀)"""
    os.makedirs(MAPS_DIR, exist_ok=True)
    path = os.path.join(MAPS_DIR, time.strftime('map_%m%d_%H%M%S'))
    try:
        r = subprocess.run(
            ['bash', '-c', ROS_ENV + f'python3 /home/ubuntu/web_control/save_map.py {path}'],
            timeout=25, capture_output=True)
    except subprocess.TimeoutExpired:
        return False, '✗ 保存超时（>25s）', None
    if os.path.exists(path + '.pgm'):
        return True, f'✓ 地图已保存 {os.path.basename(path)}', path
    tail = (r.stdout or b'').decode(errors='replace').strip()
    return False, f'✗ 保存失败 {tail[:150]}', None


def _promote_main_map(path_prefix):
    """把刚存的图提交为导航底图 main_map（时间戳原件即是备份，直接覆盖）.
    11-20 实锤断点: 存图只落时间戳文件, main_map 永远停在旧图 — 导航用的
    还是老地图, 用户浑然不知. 返回 None=成功, 否则错误文案.
    注意: 导航若在跑, map_server 已加载旧图, 重启导航才生效."""
    try:
        shutil.copyfile(path_prefix + '.pgm', os.path.join(MAPS_DIR, 'main_map.pgm'))
        with open(path_prefix + '.yaml') as f:
            txt = f.read()
        txt = re.sub(r'^image: .*$', 'image: main_map.pgm', txt, flags=re.M)
        with open(os.path.join(MAPS_DIR, 'main_map.yaml'), 'w') as f:
            f.write(txt)
        return None
    except Exception as e:
        return str(e)


def slam_state():
    return {'running': slam_running(), 'busy': slam_busy, 'msg': slam_msg}


def push_slam_stat():
    if IO_LOOP:
        IO_LOOP.add_callback(_push_all, json.dumps({'type': 'slam', **slam_state()}))


# ===== VSLAM 三维建图管理（rtabmap, 网页按钮; 2026-11-13 打通后加）=====
VSLAM_DB = '/root/.ros/rtabmap.db'
VSLAM_PNG = '/home/ubuntu/web_control/img/rtabmap_3d.png'
VSLAM_CLOUD_CACHE = '/tmp/cloud_map_latest.bin'
# 快照渲染: 读 cloud_sniffer.py 落盘的最新云图, 不碰DDS, 秒出, 任何用户可跑
RENDER_FILE_CMD = 'python3 /home/ubuntu/diag_tools/render_cloud.py --from-file'
# DDS兜底: 直订 /cloud_map (root发布, 须sudo+UDP; 时机赌不中会饿死, 仅作快照缺失时兜底)
RENDER_CMD = ('sudo env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp '
              'bash -c "source /opt/ros/humble/setup.bash >/dev/null 2>&1; '
              'source /home/ubuntu/ros2_ws/install/setup.bash >/dev/null 2>&1; '
              'timeout 60 python3 /home/ubuntu/diag_tools/render_cloud.py"')

VSLAM_PNG_FULL_OCC = '/home/ubuntu/web_control/img/rtabmap_3d_full_occ.png'


def _render_full_cloud():
    """从最新 db 备份导出全库点云渲染三视图(伪占据/TOP/SIDE).
    全库组装云是运行时 /cloud_map 的 ~3 倍(11-14 实测 72532 vs 7662 点),
    且 export 参数 --decimation 2 --voxel 0.01 + z 过滤出图明显更可读.
    读的是 ~/maps/vslam_*.db 备份(stop_rtabmap 已 chown ubuntu), 零 sudo."""
    import glob
    dbs = sorted(glob.glob('/home/ubuntu/maps/vslam_*.db'))
    if not dbs:
        return False, '无 db 备份'
    db = dbs[-1]
    base = os.path.basename(db)[:-3]          # vslam_MMDD_HHMMSS
    exp_dir = '/tmp/vslam_export'
    try:
        os.makedirs(exp_dir, exist_ok=True)
        for old in ('map_cloud.ply', 'map_poses.txt'):
            try:
                os.remove(os.path.join(exp_dir, old))
            except OSError:
                pass
        r = subprocess.run(['/opt/ros/humble/bin/rtabmap-export',
                            '--output_dir', exp_dir, '--poses', '--poses_format', '11',
                            '--output', 'map', '--decimation', '1', '--voxel', '0.01',   # 11-16: decimation 1 = 导出点数×4
                            '--filter_ceiling', '1.8', db],
                           capture_output=True, text=True, timeout=240)
        ply = os.path.join(exp_dir, 'map_cloud.ply')
        if not os.path.exists(ply):
            return False, ((r.stderr or '') + (r.stdout or ''))[-150:]
        # 第二段: 导出建图原始照片+深度+标定(对照卡/相册的数据源)
        subprocess.run(['/opt/ros/humble/bin/rtabmap-export', '--images_id',
                        '--output_dir', exp_dir, db],
                       capture_output=True, text=True, timeout=240)
        r2 = subprocess.run(['python3', '-I', '/home/ubuntu/diag_tools/render_ply.py', ply,
                             os.path.join(exp_dir, 'map_poses.txt')],
                            capture_output=True, text=True, timeout=180)
        # 第三段: 照片vs点云对照卡 + 全局等距视角(原始深度直读, 比 Grid 云全5倍)
        rgb_dir = os.path.join(exp_dir, base + '_rgb')
        dep_dir = os.path.join(exp_dir, base + '_depth')
        if os.path.isdir(rgb_dir) and os.path.isdir(dep_dir):
            subprocess.run(['python3', '-I', '/home/ubuntu/diag_tools/render_view2.py',
                            rgb_dir, dep_dir, os.path.join(exp_dir, 'map_poses.txt'),
                            '/home/ubuntu/web_control/img'],
                           capture_output=True, text=True, timeout=600)
        ok = os.path.exists(VSLAM_PNG_FULL_OCC)
        return ok, ((r2.stdout or '') + (r2.stderr or '')).strip()[-120:]
    except Exception as e:
        return False, str(e)


vslam_busy = False
vslam_msg = ''
_vslam_cache = (False, 0.0)


def vslam_running():
    global _vslam_cache
    now = time.time()
    if now - _vslam_cache[1] < 2.0:
        return _vslam_cache[0]
    try:
        r = subprocess.run(['pgrep', '-f', 'rtabmap_slam/rtabmap'],
                           capture_output=True, timeout=5)
        running = (r.returncode == 0)
    except Exception:
        running = False
    _vslam_cache = (running, now)
    return running


def vslam_state():
    return {'running': vslam_running(), 'busy': vslam_busy, 'msg': vslam_msg}


def push_vslam():
    if IO_LOOP:
        IO_LOOP.add_callback(_push_all, json.dumps({'type': 'vslam', **vslam_state()}))


def _db_mb():
    try:
        r = subprocess.run(['sudo', 'stat', '-c%s', VSLAM_DB],
                           capture_output=True, timeout=5, text=True)
        return int(r.stdout.strip()) / 1048576.0
    except Exception:
        return 0.0


def vslam_worker(cmd):
    """后台线程: start=相机重启+配对抽奖(最长约8分钟) / stop=先渲染再优雅退出(自动存db)"""
    global vslam_busy, vslam_msg
    if vslam_busy:
        return
    vslam_busy = True
    push_vslam()
    try:
        if cmd == 'start':
            if nav_running():
                vslam_msg = '✗ 导航运行中，先停导航再开 3D 实景建图'
            elif slam_running():
                vslam_msg = '✗ 平面建图运行中，先结束它再开 3D 实景建图（两者抢 map TF）'
            else:
                v = ros.battery_mv / 1000.0
                if 0 < v < 10.0:
                    vslam_msg = f'✗ 电量 {v:.2f}V 已到分水岭：再跑会欠压整机重启白干一场，先充电'
                else:
                    vslam_msg = '⏳ 3D 实景建图启动中（相机+数据桥拉起，约30秒）…完成后可开图库看实时画面'
                    push_vslam()
                    ok, m = _run_script_stream(['rtabmap-bg'], 180, _vslam_progress)
                    if ok:
                        vslam_msg = ('✓ 已启动！配对确认在后台跑（通常15~40秒）。'
                                     '现在开图库就能看实时画面；配好会自动提示，届时再动车')
                        push_vslam()
                        threading.Thread(target=_vslam_pairing_watch, daemon=True).start()
                    else:
                        vslam_msg = f'✗ 启动失败: {m}'
        elif cmd == 'stop':
            if not vslam_running():
                vslam_msg = '3D 实景建图没在跑'
            else:
                # 11-16 保护: 53 秒的会话只攒 1-2 节点(点云 900 点=啥也没有),
                # 白跑一轮相机复位+配对 2 分钟. 不足 3 分钟直接拒绝.
                try:
                    sess = os.path.getmtime('/tmp/vslam_pairing_status')
                    elapsed = time.time() - sess
                except OSError:
                    elapsed = 9999
                if elapsed < 45:
                    vslam_msg = f'✗ 才建了 {int(elapsed)} 秒 — 配对刚成功, 再点也要等它吃几秒数据'
                    push_vslam()
                    vslam_busy = False
                    push_vslam()
                    return
                vslam_msg = '⏳ 渲染点云图 + 优雅存库中（最长约1分钟，db越大越久）…'
                push_vslam()
                # 顺序铁律: 必须先渲染——rtabmap一停 /cloud_map 就没了
                # 首选快照文件(cloud_sniffer 常驻落盘, 零DDS依赖, 2秒出图);
                # 快照缺失(整场没出过云图)才赌一次 DDS 直订
                rendered = False
                try:
                    r = subprocess.run(['bash', '-c', RENDER_FILE_CMD],
                                       capture_output=True, timeout=60, text=True)
                    rendered = '已渲染' in (r.stdout or '')
                    if not rendered:
                        print('[VSLAM] 快照渲染失败 stdout=%r' % ((r.stdout or '')[-200:],))
                except Exception as e:
                    print(f'[VSLAM] 快照渲染异常: {e}')
                if not rendered:
                    try:
                        r = subprocess.run(['bash', '-c', RENDER_CMD],
                                           capture_output=True, timeout=80, text=True)
                        rendered = '已渲染' in (r.stdout or '')
                        if rendered:
                            # root 写的 PNG 会挡住以后 ubuntu 快照渲染的覆盖, 还回去
                            subprocess.run(['sudo', 'chown', 'ubuntu:ubuntu', VSLAM_PNG],
                                           timeout=10)
                    except Exception as e:
                        print(f'[VSLAM] DDS兜底渲染异常: {e}')
                ok, m = _run_script(['rtabmap-stop'], 120)
                mb = _db_mb()
                full_note = ''
                if mb > 0.1:
                    # 全库高清三视图(伪占据/TOP/SIDE): 从备份 db 导出, ~1分钟
                    vslam_msg = '⏳ 生成全库高清三视图（约1分钟）…'
                    push_vslam()
                    fok, fmsg = _render_full_cloud()
                    full_note = ('· 高清三视图已出（/img/rtabmap_3d_full_occ.png 等3张）' if fok
                                 else f'· 高清渲染失败: {fmsg}')
                if rendered and mb > 0.1:
                    vslam_msg = f'✓ 3D点云图已更新（点「看3D图」按钮）· 地图库 {mb:.1f}MB 已保存{full_note}'
                elif mb > 0.1:
                    vslam_msg = f'△ 渲染失败但地图库 {mb:.1f}MB 已保存（可命令行补渲染）{full_note}'
                else:
                    if ok:
                        vslam_msg = ('✗ 本轮没配上对（地图库空、无云图）——多半是没等到'
                                     '「✓ 配对成功」就停了。充满电后重点「开始 3D 实景建图」')
                    else:
                        vslam_msg = f'✗ 收尾异常: {m}'
    except Exception as e:
        vslam_msg = f'✗ 出错: {e}'
    finally:
        vslam_busy = False
        push_vslam()


# ===== 服务管理面板（网页按钮 → start_robot.sh 子命令, 单一事实源）=====
START_SH = '/home/ubuntu/start_robot.sh'
svc_busy = False
svc_msg = ''
_svc_cache = {}       # pat -> (running, 查询时间) 2s 缓存


def _pg_cached(pat):
    now = time.time()
    c = _svc_cache.get(pat)
    if c and now - c[1] < 2.0:
        return c[0]
    try:
        r = subprocess.run(['pgrep', '-f', pat], capture_output=True, timeout=5)
        running = (r.returncode == 0)
    except Exception:
        running = False
    _svc_cache[pat] = (running, now)
    return running


def nav_running():
    # 11-20 起导航 launch 换独立进程版 nav_standalone.launch.py (兼容旧名)
    return _pg_cached('nav_(ekf|standalone)\\.launch\\.py')


def svc_state():
    return {'chassis': _pg_cached('controller.launch.py'),
            'lidar': _pg_cached('lidar.launch.py'),
            'camera': _pg_cached('camera_container'),
            'nav': nav_running(),
            'ekf': _pg_cached('ekf_loc.py'),
            'busy': svc_busy, 'msg': svc_msg}


def _push_svc():
    if IO_LOOP:
        IO_LOOP.add_callback(_push_all, json.dumps({'type': 'svc', **svc_state()}))


def _run_script(args, timeout=240):
    """跑 start_robot.sh 子命令, 返回 (ok, 最后一行输出)"""
    try:
        r = subprocess.run(['bash', START_SH] + args, capture_output=True,
                           timeout=timeout, text=True)
        out = (r.stdout or '').strip()
        return r.returncode == 0, (out.splitlines()[-1] if out else '')
    except subprocess.TimeoutExpired:
        return False, f'超时(>{timeout}s)'


_ANSI_RE = re.compile(r'\x1b\[[0-9;]*m')


def _run_script_stream(args, timeout, on_line):
    """跑 start_robot.sh 子命令并逐行回调(页面实时显示进度), 返回 (ok, 最后一行).
    start_robot.sh 的长任务(vslam start 最坏~12分钟)必须流式推进,
    否则用户面对一条'启动中'提示黑盒等一刻钟."""
    try:
        p = subprocess.Popen(['bash', START_SH] + args, stdout=subprocess.PIPE,
                             stderr=subprocess.STDOUT, text=True, bufsize=1)
    except Exception as e:
        return False, str(e)
    last = ''
    t0 = time.time()
    try:
        for line in p.stdout:
            last = line.strip()
            if last:
                try:
                    on_line(_ANSI_RE.sub('', last))
                except Exception:
                    pass
        remain = max(10, timeout - (time.time() - t0))
        rc = p.wait(timeout=remain)
        return rc == 0, last
    except subprocess.TimeoutExpired:
        p.kill()
        return False, f'超时(>{timeout}s)'


def _vslam_pairing_watch():
    """轮询 /tmp/vslam_pairing_status (rtabmap-bg 异步确认的产出), 把结果推给页面.
    vslam start 改走 rtabmap-bg 后, 用户点完按钮几秒即见实时画面,
    配对在后台确认, 这条线程负责把 ✓/✗ 结果送达页面."""
    global vslam_msg
    import os as _os
    deadline = time.time() + 720          # 最长看 12 分钟(9轮兜底的上限)
    last = ''
    while time.time() < deadline:
        time.sleep(3)
        try:
            with open('/tmp/vslam_pairing_status') as f:
                st = f.read().strip()
        except OSError:
            continue
        if st == last:
            continue
        last = st
        if st == 'success':
            vslam_msg = ('✓ 配对成功！慢速开动（≤0.2m/s），多转弯让特征丰富；'
                         '一轮别超15分钟')
            push_vslam()
            return
        if st == 'fail':
            vslam_msg = '✗ 配对失败(后台9轮兜底也没成)——看 /tmp/rtabmap.log，或重新点开始'
            push_vslam()
            return
    vslam_msg = '△ 配对确认超时(>12分钟), 服务可能异常——点一次「重新开始」重试'
    push_vslam()


def _vslam_progress(line):
    """把 start_robot.sh rtabmap 的输出行映射成页面进度提示"""
    global vslam_msg
    if '冷启动深度相机' in line:
        vslam_msg = '⏳ 相机冷启动（USB硬复位，约45秒）…'
    elif '热复用' in line:
        vslam_msg = '⏳ 相机热复用（跳过冷启动）→ 起数据桥…'
    elif '相机 OK' in line:
        vslam_msg = '⏳ 相机就绪，起数据桥…'
    elif '启动桥' in line:
        vslam_msg = '⏳ 起数据桥（info戳/TF新鲜/云图快照）…'
    elif 'TF链故障' in line:
        vslam_msg = '⚠ 检出TF链路问题，自动重拉桥自愈…'
    elif '重拉桥仍不通' in line or '冷重启相机后全套' in line:
        vslam_msg = '⏳ 数据链不通，冷重启相机+桥…'
    elif '启动 rtabmap' in line:
        vslam_msg = '⏳ rtabmap 配对中（Nano上首轮同步较慢属正常，自动重试）…'
    elif '断电硬复位相机' in line or ('6轮均未配对' in line):
        vslam_msg = '⏳ 前几轮未配对，冷重启相机再战3轮…'
    elif ('轮' in line) and ('没配上' in line or '暴毙' in line):
        vslam_msg = '⏳ ' + line.strip()
    elif '9轮均未配对' in line:
        vslam_msg = '✗ 9轮均未配对…'
    elif '配对成功' in line:
        vslam_msg = '✓ 配对成功！'
    else:
        return
    push_vslam()


def svc_worker(cmd):
    """后台线程执行服务操作 —— 绝不堵 IOLoop"""
    global svc_busy, svc_msg
    if svc_busy:
        return
    svc_busy = True
    _push_svc()
    try:
        if cmd == 'restart_chassis':
            svc_msg = '⏳ 底盘重启中…'; _push_svc()
            ok, m = _run_script(['chassis'], 150)
            svc_msg = '✓ 底盘已重启(odom清零属正常)' if ok else f'✗ 底盘重启失败: {m}'
        elif cmd == 'restart_lidar':
            svc_msg = '⏳ 雷达重启中(含USB自愈, 最长约1分钟)…'; _push_svc()
            ok, m = _run_script(['lidar'], 200)
            svc_msg = '✓ 雷达已重启' if ok else f'✗ 雷达重启失败: {m}'
        elif cmd == 'start_nav':
            if slam_running():
                svc_msg = '✗ 建图运行中, 先结束建图再开导航'
            elif vslam_running():
                svc_msg = '✗ 3D 实景建图运行中, 先结束它再开导航'
            else:
                # 11-23: 自动全局定位在本房间多解歧义(锁错→地图漂移), 已移除.
                # 只起栈; 定位人工校准: 地图「📍校准位置」→ set_pose → nav-loc
                svc_msg = '⏳ 导航栈 + 蒙特卡洛全局定位启动中(约2分钟)…'; _push_svc()
                ok, m = _run_script(['nav'], 300)
                svc_msg = ('✓ 导航就绪 (蒙特卡洛初定位 + EKF 融合) — 可点图导航'
                           if ok else f'✗ 导航启动失败: {m} — 可试「📍校准位置」人工指认')
        elif cmd == 'stop_nav':
            ok, m = _run_script(['nav-stop'], 60)
            svc_msg = '✓ 导航已停止' if ok else f'✗ 停止失败: {m}'
        elif cmd == 'start_cam':
            # 12-02: 独立相机开关 — 不用再绕道图库才能给 AI/避障喂帧
            if _pg_cached('camera_container'):
                svc_msg = '✓ 相机已在运行'
            else:
                svc_msg = '⏳ 相机冷启动 (USB 硬复位, 约 60 秒)…'; _push_svc()
                r = subprocess.run(['bash', START_SH, 'camera-heal'],
                                   capture_output=True, timeout=240)
                if _pg_cached('camera_container'):
                    svc_msg = '✓ 相机已启动'
                else:
                    svc_msg = '✗ 相机启动异常 — 看服务消息/相机日志, 可重试一次'
            ros.cam_on()                # JPEG 流订阅 (AI 带相机帧/AI避障都吃这份)
        elif cmd == 'stop_cam':
            ros.cam_off()
            try:
                os.remove('/tmp/robot_camera_required')
            except OSError:
                pass
            subprocess.run(['bash', '-c',
                            "sudo pkill -9 -f 'astra[.]launch[.]py'; "
                            "sudo pkill -9 -f 'camera[_]container'"], timeout=15)
            svc_msg = '✓ 相机已停止 (省CPU; AI视觉/避障要用时再开)'
        elif cmd == 'reboot_all':
            svc_msg = '⏳ 全部重启中(约1分钟), 页面会自动重连…'; _push_svc()
            # 脱离进程组: 脚本会杀掉本服务, 子进程必须活下来把剩下的启动完
            with open('/tmp/reboot_all.log', 'w') as log:
                subprocess.Popen(['bash', START_SH, 'full'],
                                 stdout=log, stderr=subprocess.STDOUT,
                                 start_new_session=True)
            return                      # 本进程即将被脚本重启, 不走 finally
    except Exception as e:
        svc_msg = f'✗ 出错: {e}'
    finally:
        svc_busy = False
        _push_svc()


# ===== 点图导航 (网页点地图/3D场景 → nav2 NavigateToPose) =====
NAV_GOAL_PY = '/home/ubuntu/diag_tools/nav_goal.py'
MAIN_MAP_YAML = '/home/ubuntu/maps/main_map.yaml'   # nav2 实际加载的底图(start_robot.sh MAP 同款)
nav_proc = None        # 在跑的 nav_goal.py 子进程 (同一时间最多一个目标)
nav_msg = ''           # 最近导航状态 → 页面
nav_goal = None        # 当前目标 (x, y) → 页面画标记
_nav_lock = threading.Lock()
_nav_map_cache = None  # (yaml_mtime, 解析结果) — 底图不改就不重读



# ===== 空间记忆模块 (11-25): 地标绑定地图坐标 + 轨迹持久化 =====
# 用途: ①车"知道自己在哪" — MCL/EKF 位姿 + 语义地标(机器人/玻璃门/工位...)
#      ②降低复盘成本 — agent/用户直接读 maps/spatial_memory.json 即得全部空间知识
MEM_FILE = '/home/ubuntu/maps/spatial_memory.json'

def mem_load():
    try:
        with open(MEM_FILE) as f:
            return json.load(f)
    except Exception:
        return {'landmarks': {}, 'trail': []}

def mem_save(mem):
    try:
        tmp = MEM_FILE + '.tmp'
        with open(tmp, 'w') as f:
            json.dump(mem, f, ensure_ascii=False, indent=1)
        os.replace(tmp, MEM_FILE)
    except Exception:
        pass

def mem_add_landmark(name, x, y, yaw=None, note=''):
    mem = mem_load()
    lm = mem.setdefault('landmarks', {})
    lm[name] = {'x': round(x, 3), 'y': round(y, 3),
                'yaw': None if yaw is None else round(yaw, 1),
                'note': note, 't': int(time.time())}
    mem['map_fingerprint'] = os.path.getmtime(MAIN_MAP_YAML + '.pgm') if os.path.exists(MAIN_MAP_YAML + '.pgm') else None
    mem_save(mem)
    _push_svc()

def mem_set_pose_note(x, y, yaw, note=''):
    """当前位姿 + 可选备注 → 记录轨迹点(与 landmarks 分开, 环形500点)"""
    mem = mem_load()
    tr = mem.setdefault('trail', [])
    tr.append({'t': int(time.time()), 'x': round(x, 3), 'y': round(y, 3),
               'yaw': round(yaw, 1) if yaw is not None else None, 'note': note})
    if len(tr) > 500:
        mem['trail'] = tr[-500:]
    mem_save(mem)

def mem_state():
    mem = mem_load()
    lms = mem.get('landmarks', {})
    return {'landmarks': lms, 'n_landmarks': len(lms)}

def nav_state():
    return {'msg': nav_msg, 'goal': nav_goal,
            'active': bool(nav_proc is not None and nav_proc.poll() is None)}


def push_nav():
    if IO_LOOP:
        IO_LOOP.add_callback(_push_all, json.dumps({'type': 'nav', **nav_state()}))


def _nav_map_loaded():
    """读 nav2 底图 (main_map.yaml+pgm) → {'w','h','res','ox','oy','cells'}.
    cells: -1未知/0自由/100占用, 行序同 OccupancyGrid. 按 mtime 缓存."""
    global _nav_map_cache
    try:
        mt = os.path.getmtime(MAIN_MAP_YAML)
        if _nav_map_cache and _nav_map_cache[0] == mt:
            return _nav_map_cache[1]
        import yaml as _yaml
        with open(MAIN_MAP_YAML) as f:
            cfg = _yaml.safe_load(f)
        pgm = os.path.join(os.path.dirname(MAIN_MAP_YAML), str(cfg['image']))
        with open(pgm, 'rb') as f:
            raw = f.read()
        m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(?:#[^\n]*\n\s*)*(\d+)\s+'
                     rb'(?:#[^\n]*\n\s*)*(\d+)\s', raw)
        if not m:
            return None
        w, h = int(m.group(1)), int(m.group(2))
        data = raw[m.end():]
        if len(data) < w * h:
            return None
        # 11-25 关键修复: PGM 行0 = 图像顶部 = 地图 y **最大**边 (save_map.py 写时
        # 做过行序翻转), 而 OccupancyGrid/页面渲染约定行0 = y **最小**边 —
        # 不翻行序, nav 底图整张上下颠倒 (扑克牌翻转, 11-25 实锤), 且
        # nav_goal_check 的 y 查到镜像位置. 翻回来再逐字节映射.
        rows = data[:w * h]
        flipped = b''.join(rows[r * w:(r + 1) * w] for r in range(h - 1, -1, -1))
        # pgm 是 save_map.py 写的: 254=自由 0=占用 205/其余=未知
        # (未知内部存 255 — bytes 容不下 -1, 出口处再映射回协议值)
        cells = bytes(0 if b == 254 else (100 if b == 0 else 255) for b in flipped)
        info = {'w': w, 'h': h, 'res': float(cfg['resolution']),
                'ox': float(cfg['origin'][0]), 'oy': float(cfg['origin'][1]),
                'cells': cells}
        _nav_map_cache = (mt, info)
        return info
    except Exception:
        return None


def nav_map_json():
    """底图 → 页面同款 map json.
    导航期间 map_server 只在 activate 时发一帧 /map (TRANSIENT_LOCAL),
    本服务的 volatile 订阅收不到 → 页面会一直冻在建图期的旧图上;
    旧图若与新图原点不同, 点图导航坐标就全错. 直接从盘上合成, 所见即所点."""
    inf = _nav_map_loaded()
    if not inf:
        return None
    # 协议: 页面 charCodeAt-1 还原 occupancy → 自由0→1 占用100→101 未知(内部255)→0
    payload = base64.b64encode(
        bytes(0 if c == 255 else c + 1 for c in inf['cells'])).decode('ascii')
    return json.dumps({'type': 'map', 'w': inf['w'], 'h': inf['h'], 'res': inf['res'],
                       'ox': inf['ox'], 'oy': inf['oy'], 'data': payload})


def nav_goal_check(x, y):
    """目标点体检: 出图界/撞墙 → 返回拒绝文案; None=放行 (未知区让 nav2 自己判断)"""
    inf = _nav_map_loaded()
    if not inf:
        return None
    cx = int((x - inf['ox']) / inf['res'])
    cy = int((y - inf['oy']) / inf['res'])
    if not (0 <= cx < inf['w'] and 0 <= cy < inf['h']):
        return f'✗ 目标 ({x:.2f}, {y:.2f}) 在导航地图范围之外'
    if inf['cells'][cy * inf['w'] + cx] == 100:
        return f'✗ ({x:.2f}, {y:.2f}) 是墙/障碍 — 请点空地'
    return None


def _nav_kill():
    """掐掉在跑的 nav_goal.py: SIGINT → 它向 nav2 请求取消目标后退出.
    附带 pkill: server 重启期间遗留的孤儿执行器也一并清."""
    global nav_proc
    p = nav_proc
    nav_proc = None
    if p is not None and p.poll() is None:
        try:
            os.killpg(os.getpgid(p.pid), signal.SIGINT)
        except Exception:
            pass
    try:
        subprocess.run(['pkill', '-INT', '-f', r'nav_goal[.]py'], timeout=5)
    except Exception:
        pass


def nav_cancel(reason, always=False):
    """取消当前导航目标 (任意线程可调: 只 killpg+赋值, 绝不碰 rclpy).
    always=False 时若本就没有在跑的目标则保持沉默 — emergency_stop 会被高频调, 不能刷屏."""
    global nav_goal, nav_msg
    had = nav_proc is not None or nav_goal is not None
    _nav_kill()
    nav_goal = None
    if had or always:
        nav_msg = reason
        push_nav()


_RESULT_PATS = (
    ('服务器不可用', '✗ nav2 没就绪 — 到「服务」页重启导航'),
    ('目标被拒绝', '✗ 目标被 nav2 拒绝 (多半落在代价地图致命区)'),
    ('RESULT status=3', '✓ 已到达目标点'),
    ('RESULT status=4', '⏹ 导航被取消'),
    ('RESULT status=', '△ nav2 未确认到达(status≠3) — 车已停在目标附近, 换个更开阔的点可一次到位'),
    ('超时', '⏱ 等待超时, 目标已自动取消'),
)


def nav_worker(cmd, x=0.0, y=0.0, reason='⏹ 已取消导航目标'):
    """后台线程: 校验目标点 → 派 nav_goal.py → 追读输出推页面. 绝不堵 IOLoop"""
    global nav_proc, nav_msg, nav_goal
    with _nav_lock:
        if cmd == 'cancel':
            nav_cancel(reason, always=True)
            return
        if slam_running():
            nav_msg = '✗ 平面建图运行中不能点图导航 — 先「结束并存图」'
            push_nav()
            return
        if vslam_running():
            nav_msg = '✗ 3D 建图运行中不能点图导航 — 先结束它'
            push_nav()
            return
        if not nav_running():
            nav_msg = '✗ 导航没启动 — 到「服务」页点「▶ 启动导航」'
            push_nav()
            return
        if ros.pose is None:
            # TF 不存在 = 还没人工校准 (自动全局定位已移除)
            nav_msg = '✗ 还没校准位置 — 点地图上「📍校准位置」: 点车在哪, 拖出朝向'
            push_nav()
            return
        bad = nav_goal_check(x, y)
        if bad:
            nav_msg = bad
            push_nav()
            return
        pose = ros.pose
        if pose:
            if math.hypot(x - pose[0], y - pose[1]) < 0.15:
                nav_msg = '△ 目标离车不到 0.15m, 忽略'
                push_nav()
                return
            yaw = math.degrees(math.atan2(y - pose[1], x - pose[0]))
        else:
            yaw = 0.0
        _nav_kill()   # 新目标顶掉旧目标 (重定向, 不用先点取消)
        p = None
        try:
            p = subprocess.Popen(
                ['python3', '-u', NAV_GOAL_PY,
                 f'{x:.3f}', f'{y:.3f}', f'{yaw:.1f}', '300'],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, start_new_session=True)
            # 11-26 取证: nav_goal 全输出落盘 (status=4 中断原因排查)
            try:
                tee = open('/tmp/nav_goal_last.log', 'w')
                tee.write(f'=== {time.strftime("%m-%d %H:%M:%S")} 目标 ({x},{y}) yaw {yaw:.1f}\n')
                tee.flush()
                threading.Thread(target=lambda pr: [tee.write(l) or tee.flush() for l in pr],
                                 args=(p.stdout,), daemon=True).start()
            except Exception:
                pass
        except Exception as e:
            nav_msg = f'✗ 目标发送失败: {e}'
            push_nav()
            return
        nav_proc = p
        nav_goal = (round(x, 2), round(y, 2))
        nav_msg = f'⏳ 目标 ({x:.2f}, {y:.2f}) 发送中…'
        push_nav()
    # 锁外追读输出 — 读循环会持续几分钟, 占着锁会挡住下一次点击改目标
    for line in p.stdout:
        line = _ANSI_RE.sub('', line.strip())
        if not line:
            continue
        if '目标已接受' in line:
            g = nav_goal
            if g:
                nav_msg = f'🚗 导航中 → ({g[0]:.2f}, {g[1]:.2f})'
                push_nav()
            continue
        hit = next((txt for pat, txt in _RESULT_PATS if pat in line), None)
        if hit:
            nav_msg = hit
            nav_goal = None
            push_nav()
    rc = p.wait()
    if nav_proc is p:
        # 只有全局句柄还认得这个进程才算"剧本内退出" — 被 nav_cancel/重定向
        # SIGINT 掉的旧读进程走到这里时, nav_goal 已是新目标, 不能动它
        nav_proc = None
        if rc != 0 and nav_goal is not None:
            # 没按剧本退出(被外部杀/崩): 目标多半还挂在 nav2 里, 说清楚别装没事
            nav_goal = None
            nav_msg = f'△ 导航进程异常退出(rc={rc}), 目标可能仍在执行'
            push_nav()





def mem_landmark_worker(name, lx, ly, note):
    """地标绑定: 坐标缺省时用 EKF 当前位姿; 没有定位则拒绝 (防绑定到未知)"""
    if lx is None or ly is None:
        deadline = time.time() + 3
        while ros.pose is None and time.time() < deadline:
            time.sleep(0.5)
        if ros.pose is None:
            svc_msg = '✗ 地标需要定位 — 当前无 TF, 先「▶启动导航」或「📍校准位置」'
            _push_svc()
            return
        lx, ly = ros.pose[0], ros.pose[1]
    yaw = ros.pose[2] if ros.pose else None
    mem_add_landmark(name, lx, ly, yaw, note)
    print(f'[mem] 地标已记: {name} ({lx:.2f}, {ly:.2f}) {note}', flush=True)

def nav_pose_worker(x, y, yaw_deg):
    """人工校准位姿: 以 (x,y,yaw°) 经 nav-loc 重启 ekf_loc (map->odom TF 源).
    11-23: 替代不可靠的自动全局定位. 绝不堵 IOLoop"""
    global svc_msg
    if slam_running() or vslam_running():
        svc_msg = '✗ 建图运行中不能校准定位'
        _push_svc()
        return
    svc_msg = f'⏳ 按你指的位置 ({x:.2f}, {y:.2f}, {yaw_deg:.0f}°) 校准定位中…'
    _push_svc()
    ok, m = _run_script(['nav-loc', f'{x:.2f}', f'{y:.2f}', f'{yaw_deg:.0f}'], 30)
    if not ok:
        svc_msg = f'✗ 校准失败: {m}'
        _push_svc()
        return
    # ekf 起步约 10s 内 TF 出现; map_pusher 会持续刷新 ros.pose
    deadline = time.time() + 25
    while time.time() < deadline and ros.pose is None:
        time.sleep(1)
    if ros.pose is not None:
        svc_msg = (f'✓ 定位已校准 — 车在 ({ros.pose[0]:.2f}, {ros.pose[1]:.2f}), '
                   '地图稳定后即可点图导航')
    else:
        svc_msg = '△ EKF 已启动但 TF 未出 — 若地图仍漂, 把车挪正后再校准一次'
    _push_svc()


def slam_worker(cmd):
    """后台线程执行 start/save/stop —— map_saver 要几十秒，绝不能堵 IOLoop"""
    global slam_busy, slam_msg, slam_proc
    if slam_busy:
        return
    slam_busy = True
    push_slam_stat()
    try:
        if cmd == 'start':
            if nav_running():
                slam_msg = '✗ 导航运行中，先停止导航再建图（两者抢 map→odom TF）'
            elif vslam_running():
                slam_msg = '✗ 3D 实景建图运行中，先结束它再开平面建图（两者抢 map TF）'
            else:
                _kill_slam()
                # 3D建图结束后相机保持热态; 2D建图吃CPU(坏图根因=满载丢帧), 顺手杀掉腾资源
                subprocess.run(['bash', '-c',
                                "sudo pkill -9 -f 'astra[.]launch[.]py'; sudo pkill -9 -f 'camera[_]container'"],
                               timeout=15)
                slam_proc = None
                with open(SLAM_LOG, 'ab', 0) as log:
                    # 2026-11-12 SLAM对比测试胜出方案: async节点+调优参数
                    # (同等贴墙率94%, 噪点更少, 覆盖更全, CPU持平, 抗CPU抖动)
                    slam_proc = subprocess.Popen(
                        ['bash', '-c', ROS_ENV +
                         'need_compile=False ros2 launch '
                         '/home/ubuntu/diag_tools/slam_async.launch.py'],
                        stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
                time.sleep(8)   # Nano 上 launch 冷启动慢，8s 后确认进程还活着
                if slam_proc.poll() is None:
                    slam_msg = '✓ 全新建图已启动，开动小车探索吧（前进为主，慢速）'
                else:
                    slam_msg = f'✗ 启动失败，日志 {SLAM_LOG}'
        elif cmd == 'save':
            if not slam_running():
                slam_msg = '✗ 建图没在跑，没有地图可保存'
            else:
                ok, m, path = _save_map_blocking()
                if ok and path:
                    err = _promote_main_map(path)
                    m += ('，已设为导航底图（重启导航后生效）' if err is None
                          else f'，但提交导航底图失败: {err}')
                slam_msg = m + ('（建图继续）' if ok else '')
        elif cmd == 'stop':
            if slam_running():
                ok, m, path = _save_map_blocking()
                if ok and path:
                    err = _promote_main_map(path)
                    m += ('，已设为导航底图' if err is None
                          else f'；提交导航底图失败: {err}')
                _kill_slam()
                slam_proc = None
                slam_msg = (m + '，SLAM 已停止') if ok else (m + '；SLAM 已停止（地图没保上）')
            else:
                _kill_slam()
                slam_proc = None
                slam_msg = 'SLAM 未在运行'
    except Exception as e:
        slam_msg = f'✗ 出错: {e}'
    finally:
        slam_busy = False
        push_slam_stat()


class WSHandler(tornado.websocket.WebSocketHandler):
    def check_origin(self, origin):
        return True  # 局域网内任意来源

    def open(self):
        clients.add(self)
        ros.dynamic_sub_on()
        print(f'[连接] {self.request.remote_ip} 已接入 (共{len(clients)}个)')

    def on_message(self, raw):
        global last_msg_time, lin_scale, ang_scale
        last_msg_time = time.time()
        try:
            msg = json.loads(raw)
        except Exception:
            return
        kind = msg.get('type')
        if kind == 'key':
            k = str(msg.get('key', '')).lower()
            if k == ' ':            # 空格急停
                emergency_stop()
            elif k in ('w', 'a', 's', 'd', 'arrowleft', 'arrowright'):
                if msg.get('down'):
                    keys_down.add(k)
                    # 手动接管: 任何方向键按下都取消在跑的导航目标
                    # (否则键盘 cmd_vel 和 nav2 输出打架, 车一抽一抽)
                    if nav_goal is not None or (nav_proc and nav_proc.poll() is None):
                        threading.Thread(target=nav_worker, args=('cancel',),
                                         kwargs={'reason': '🎮 手动接管, 导航已取消'},
                                         daemon=True).start()
                else:
                    keys_down.discard(k)
        elif kind == 'beat':        # 心跳
            pass
        elif kind == 'speed':
            try:
                lin_scale = min(0.4, max(0.05, float(msg.get('lin', 0.25))))
                ang_scale = min(1.5, max(0.2, float(msg.get('ang', 0.9))))
            except Exception:
                pass
        elif kind == 'stop':
            emergency_stop()
        elif kind == 'slam':        # 网页建图控制按钮
            cmd = msg.get('cmd')
            if cmd in ('start', 'save', 'stop'):
                threading.Thread(target=slam_worker, args=(cmd,), daemon=True).start()
        elif kind == 'vslam':       # 网页3D建图(rtabmap)控制按钮
            cmd = msg.get('cmd')
            if cmd in ('start', 'stop'):
                threading.Thread(target=vslam_worker, args=(cmd,), daemon=True).start()
        elif kind == 'svc':         # 网页服务管理按钮
            cmd = msg.get('cmd')
            if cmd in ('restart_chassis', 'restart_lidar', 'start_cam', 'stop_cam',
                       'start_nav', 'stop_nav', 'reboot_all'):
                threading.Thread(target=svc_worker, args=(cmd,), daemon=True).start()
        elif kind == 'set_landmark':   # 📌 语义地标: 名字+可选坐标(缺省=当前位姿)
            name = str(msg.get('name', ''))[:20]
            if not name:
                return
            try:
                lx = float(msg.get('x')) if msg.get('x') is not None else None
                ly = float(msg.get('y')) if msg.get('y') is not None else None
            except (TypeError, ValueError):
                lx = ly = None
            threading.Thread(target=mem_landmark_worker,
                             args=(name, lx, ly, str(msg.get('note', ''))[:60]),
                             daemon=True).start()
        elif kind == 'set_pose':    # 📍人工校准位姿: 地图点车位置+拖朝向 → 起ekf_loc
            try:
                sx = float(msg.get('x'))
                sy = float(msg.get('y'))
                syaw = float(msg.get('yaw', 0))
            except (TypeError, ValueError):
                return
            threading.Thread(target=nav_pose_worker, args=(sx, sy, syaw), daemon=True).start()
        elif kind == 'nav_goal':    # 点图导航: 平面地图/3D场景点击 → goto / cancel
            cmd = msg.get('cmd', 'goto')
            try:
                gx = float(msg.get('x', 0.0))
                gy = float(msg.get('y', 0.0))
            except (TypeError, ValueError):
                return
            threading.Thread(target=nav_worker, args=(cmd, gx, gy), daemon=True).start()
        elif kind == 'camreq':      # 图库打开/关闭 → 相机画面订阅开关
            # rclpy 订阅操作丢后台线程 — 在 IOLoop 线程里调 create/destroy_subscription
            # 会与 spin 线程竞争 executor 锁(13:48 两次 IOLoop 挂死的头号嫌疑)
            on = bool(msg.get('on'))
            threading.Thread(target=ros.cam_on if on else ros.cam_off,
                             daemon=True).start()
        elif kind == 'avoid':       # 👁 视觉避障开关 (flag文件 + 相机进程拉起)
            on = bool(msg.get('on'))
            threading.Thread(target=avoid_worker, args=(on,), daemon=True).start()
        elif kind == 'avoid_thresh':  # 🎚 拦停距离(毫米) — 写文件, 网关 1s 内热生效
            try:
                mm = int(float(msg.get('mm')))
            except (TypeError, ValueError):
                return
            mm = max(150, min(2500, mm))
            try:
                with open('/tmp/yolo_avoid_stopmm', 'w') as f:
                    f.write(str(mm))
            except OSError:
                pass
        elif kind == 'yolo_dets':   # 浏览器端 YOLO 检测 → 网关用深度图测距后拦截
            try:
                dets = msg.get('dets', [])
                m = String()
                m.data = json.dumps({'dets': dets[:8]})   # 最多 8 目标防刷屏
                ros.yolo_pub.publish(m)                   # publish 不碰 executor 锁, 直调安全
            except Exception:
                pass
        elif kind == 'vln_start':   # 🧭 VLN 任务: 写指令文件 + 拉起执行器(常驻, 已在跑就只换指令)
            instruction = str(msg.get('instruction', ''))[:200]
            if not instruction:
                return
            threading.Thread(target=vln_start_worker, args=(instruction,), daemon=True).start()
        elif kind == 'vln_stop':    # 🧭 中止当前 VLN 任务 (执行器进程保留, 下次免冷启)
            try:
                open('/tmp/vln_quit', 'w').close()
            except OSError:
                pass

    def on_close(self):
        clients.discard(self)
        print(f'[断开] {self.request.remote_ip} (剩{len(clients)}个) → 停车')
        # A second browser tab must not stop the first tab's control stream.
        # Only the final client leaving removes the teleop lease.
        if not clients:
            emergency_stop()
            ros.dynamic_sub_off()


class PageHandler(tornado.web.RequestHandler):
    def get(self):
        # no-store: 页面常改(方向/文案), 浏览器缓存旧版=用户看到的和代码对不上
        # 直接读文件不走 render: tornado 模板有编译缓存(无 debug 不重载), 改了
        # index.html 刷新页面也拿旧 JS (12-02 键盘屏蔽修复被它吃掉实锤); 且模板
        # 转义可能吃 JS 语法 — 同 View3DHandler 的理由
        self.set_header('Cache-Control', 'no-store')
        with open('/home/ubuntu/web_control/index.html', 'rb') as f:
            self.write(f.read())


class View3DHandler(tornado.web.RequestHandler):
    """GET /3d — 交互式点云查看器(纯静态, 不走 tornado 模板防 JS 语法被误处理)"""
    def get(self):
        self.set_header('Cache-Control', 'no-store')
        with open('/home/ubuntu/web_control/view3d.html', 'rb') as f:
            self.write(f.read())
        self.set_header('Content-Type', 'text/html; charset=utf-8')


class HealthHandler(tornado.web.RequestHandler):
    """GET /health — 看门狗探活端点(轻量, 走 IOLoop; IOLoop 挂死时它超时=触发自愈)"""
    def get(self):
        self.write('ok')


# 相机实验台: 刷新链后台进程句柄 (同一时刻只跑一条链)
CAM_REFRESH = {'proc': None, 'rc': None}


class CamPageHandler(tornado.web.RequestHandler):
    """GET /cam — 相机实验台 (RGB/深度/3D转2D切片/地图叠加)"""
    def get(self):
        self.set_header('Cache-Control', 'no-store')
        with open('/home/ubuntu/web_control/cam.html', 'rb') as f:
            self.write(f.read())
        self.set_header('Content-Type', 'text/html; charset=utf-8')


class CamDataHandler(tornado.web.RequestHandler):
    """GET /api/cam_data — 相机实验台数据: 抓帧摘要/内参/车位姿/图片时间戳/刷新状态"""
    def get(self):
        out = {'frames': None, 'info': None, 'pose': None, 'files': {}}
        for name, path in (('frames', '/tmp/cam_data/frames.json'),
                           ('info', '/tmp/cam_data/camera_info.json'),
                           ('pose', '/tmp/cam_data/pose.json')):
            try:
                out[name] = json.load(open(path))
            except Exception:
                pass
        for key, fn in (('rgb', 'cam_rgb.png'), ('depth', 'cam_depth_colormap.png'),
                        ('grid', 'cam_grid_body.png'), ('overlay', 'cam_overlay.png')):
            try:
                out['files'][key] = int(os.path.getmtime(f'/home/ubuntu/web_control/img/{fn}'))
            except OSError:
                out['files'][key] = None
        running = bool(CAM_REFRESH['proc'] and CAM_REFRESH['proc'].poll() is None)
        if CAM_REFRESH['proc'] and not running:
            CAM_REFRESH['rc'] = CAM_REFRESH['proc'].poll()   # 落定退出码 (只在此处写回)
        out['refresh'] = {'running': running}
        if not running and CAM_REFRESH['rc'] is not None:
            out['refresh']['rc'] = CAM_REFRESH['rc']
        self.set_header('Content-Type', 'application/json; charset=utf-8')
        self.write(json.dumps(out, ensure_ascii=False))


class CamRefreshHandler(tornado.web.RequestHandler):
    """POST /api/cam_refresh — 重跑 抓帧→3D转2D切片→地图叠加 全链路 (后台, 前端轮询)"""
    def post(self):
        if CAM_REFRESH['proc'] and CAM_REFRESH['proc'].poll() is None:
            self.set_header('Content-Type', 'application/json')
            self.write(json.dumps({'status': 'busy'}))
            return
        cmd = ('export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; '
               'source /opt/ros/humble/setup.bash; '
               'source /home/ubuntu/ros2_ws/install/setup.bash >/dev/null 2>&1; '
               'python3 /home/ubuntu/diag_tools/cam_grab.py && '
               'python3 -I /home/ubuntu/diag_tools/depth_to_grid.py && '
               'python3 /home/ubuntu/diag_tools/map_overlay.py')
        CAM_REFRESH['proc'] = subprocess.Popen(
            ['bash', '-c', cmd], stdout=open('/tmp/cam_refresh.log', 'w'),
            stderr=subprocess.STDOUT)
        CAM_REFRESH['rc'] = None
        self.set_header('Content-Type', 'application/json')
        self.write(json.dumps({'status': 'started'}))


class ImagesHandler(tornado.web.RequestHandler):
    """GET /api/images — 列 img/ 目录全部图片, 页面图库浮层用.
    动态扫目录: 以后任何脚本往 img/ 扔 PNG 都会自动出现在图库, 不用改代码.
    11-16 改: 按 mtime 聚类分成"建图会话"组(间隔>15分钟算新一轮),
    每组内再按文件名分成 成果图/诊断图 两档 — 用户不用在几十张里翻."""
    IMG_DIR = '/home/ubuntu/web_control/img'
    RESULT_PAT = ('rtabmap_3d', 'rtabmap_3d_full', 'vslam_overview')

    def get(self):
        try:
            items = []
            for fn in os.listdir(self.IMG_DIR):
                if fn.lower().endswith(('.png', '.jpg', '.jpeg', '.webp')):
                    st = os.stat(os.path.join(self.IMG_DIR, fn))
                    items.append({'name': fn, 'mtime': int(st.st_mtime),
                                  'human': time.strftime('%m-%d %H:%M', time.localtime(st.st_mtime)),
                                  'kb': st.st_size // 1024})
            items.sort(key=lambda x: -x['mtime'])
            # 系列图(vslam_photo_NN/pair_NN)的顺序稳定性由 render_view2.py 尾部的
            # 按编号递增 touch 保证 — 每轮覆盖拷贝后重新错开时间戳
            # ---- 会话聚类: 相邻图片间隔 >15 分钟 = 新一轮建图 ----
            groups = []
            for it in items:
                if not groups or groups[-1]['ts'] - it['mtime'] > 900:
                    lab = time.strftime('%m-%d %H:%M', time.localtime(it['mtime']))
                    groups.append({'ts': it['mtime'], 'label': lab, 'result': [], 'diag': []})
                is_result = it['name'].startswith(self.RESULT_PAT)
                (groups[-1]['result'] if is_result else groups[-1]['diag']).append(it)
            self.set_header('Content-Type', 'application/json; charset=utf-8')
            self.write(json.dumps({'groups': groups}))
        except Exception as e:
            self.set_status(500)
            self.write(json.dumps({'error': str(e)}))


class MemoryHandler(tornado.web.RequestHandler):
    """GET /api/memory — 空间记忆全文 (地标/轨迹/足迹/当前定位), 网页展示用"""
    def get(self):
        mem = mem_load()
        vshape = None
        try:
            v = cv2.imread('/home/ubuntu/maps/visited_grid.png', cv2.IMREAD_GRAYSCALE)
            if v is not None:
                vshape = [int(v.shape[1]), int(v.shape[0])]
                vis_cells = int((v > 0).sum())
            else:
                vis_cells = 0
        except Exception:
            vis_cells = 0
        pose = ros.pose if ros else None
        self.set_header('Content-Type', 'application/json; charset=utf-8')
        self.write(json.dumps({
            'landmarks': mem.get('landmarks', {}),
            'trail': mem.get('trail', []),
            'visited_cells': vis_cells,
            'visited_shape': vshape,
            'pose': None if not pose else {'x': round(pose[0], 3), 'y': round(pose[1], 3),
                                           'yaw_deg': round(math.degrees(pose[2]), 1)},
        }, ensure_ascii=False, indent=1))


class AiHandler(tornado.web.RequestHandler):
    """GET /api/ai  — AI 配置+连通探测+模型列表 一把抓(页面打开时)
       POST /api/ai — action 分发: save_config / ping / models / chat / vln
    推理是长阻塞调用(小模型几十秒): 一律 run_in_executor 丢线程池,
    绝不在 IOLoop 里等 — 否则整个控制台(含开车)一起卡死"""

    async def _run(self, fn):
        return await tornado.ioloop.IOLoop.current().run_in_executor(None, fn)

    def _json(self, obj, status=200):
        self.set_status(status)
        self.set_header('Content-Type', 'application/json; charset=utf-8')
        self.write(json.dumps(obj, ensure_ascii=False))

    async def get(self):
        def probe():
            ping = ai_bridge.ai_ping()
            models, err = ai_bridge.ai_list_models()
            return ping, models, err
        ping, models, err = await self._run(probe)
        self._json({'config': ai_bridge.ai_get_cfg(), 'ping': ping,
                    'models': models or [], 'models_error': err})

    async def post(self):
        try:
            msg = json.loads(self.request.body)
        except Exception:
            self._json({'error': '请求体不是 JSON'}, 400)
            return
        action = msg.get('action')

        if action == 'save_config':
            patch = msg.get('config') or {}
            r = await self._run(lambda: {'ok': True,
                                         'config': ai_bridge.ai_save_cfg(patch)})

        elif action == 'ping':
            r = await self._run(ai_bridge.ai_ping)

        elif action == 'models':
            def f():
                ms, err = ai_bridge.ai_list_models()
                return {'ok': err is None, 'models': ms or [], 'error': err}
            r = await self._run(f)

        elif action == 'chat':          # 推理测试: 文本 / 可选附相机帧(视觉模型)
            prompt = str(msg.get('prompt', '')).strip()[:2000]
            if not prompt:
                self._json({'ok': False, 'error': 'prompt 为空'}, 400)
                return
            model = msg.get('model') or None     # 前端可临时指定, 缺省用配置
            use_cam = bool(msg.get('use_cam'))

            def f():
                imgs = None
                if use_cam:
                    jpg = ros.ensure_cam_frame()  # 自动开订阅等帧(取不到=相机服务没起/无流)
                    if not jpg:
                        return {'ok': False,
                                'error': '相机无帧 — 到「服务」页签点「📷 相机」开启, 再勾"带相机帧"'}
                    imgs = [base64.b64encode(jpg).decode('ascii')]
                return ai_bridge.ai_chat(prompt, images_b64=imgs, model_override=model)
            r = await self._run(f)

        elif action == 'vln':           # 视觉语言导航决策(预留接口, 先通测试链路)
            instruction = str(msg.get('instruction', '')).strip()[:200]
            if not instruction:
                self._json({'ok': False, 'error': '指令为空'}, 400)
                return

            def f():
                jpg = ros.ensure_cam_frame()  # 同 chat: 自动开订阅等帧
                frame = base64.b64encode(jpg).decode('ascii') if jpg else None
                pose = ros.pose         # (x, y, yaw) map 坐标系
                pose_t = None if not pose else (pose[0], pose[1],
                                                math.degrees(pose[2]))
                # 双地标源: 网页手记(mem) + 打标器语义库(vln_semantic) — 模型两头都能指
                lms = dict(mem_load().get('landmarks', {}))
                for lm in (_load_json_file(SEM_DB) or {}).get('landmarks', []):
                    nm = lm.get('name', '')
                    if lm.get('aliases'):
                        nm += '(' + '/'.join(lm['aliases'][:3]) + ')'
                    lms.setdefault(nm, {'x': lm.get('x'), 'y': lm.get('y'),
                                        'note': lm.get('note', '')})
                return ai_bridge.ai_vln(instruction, frame_b64=frame,
                                        pose=pose_t, landmarks=lms)
            r = await self._run(f)
        else:
            self._json({'ok': False, 'error': f'未知 action: {action}'}, 400)
            return
        self._json(r)


class CloudHandler(tornado.web.RequestHandler):
    """GET /api/cloud — 返回最新点云(view3d.html 交互查看器用).
    两级数据源 (11-16 改: 建图中打开不再白等):
      1. /tmp/vslam_export/map_cloud.ply — 结束建图后的完整地图 (首选)
      2. /tmp/cloud_map_latest.bin — cloud_sniffer 常驻实时快照 (建图中可看)
    打包成 base64(float32×6: x y z r g b) — 5万点≈1.4MB, 局域网秒级."""
    PLY = '/tmp/vslam_export/map_cloud.ply'
    SNAP = '/tmp/cloud_map_latest.bin'

    def get(self):
        import base64 as b64
        try:
            use_ply = os.path.exists(self.PLY)
            if use_ply:
                # 11-16 审查修: 上轮遗留的 PLY(mtime 早于本轮开始)不得遮蔽本轮实时云
                try:
                    if os.path.getmtime(self.PLY) < os.path.getmtime('/tmp/vslam_pairing_status'):
                        use_ply = False
                except OSError:
                    pass
            if use_ply:
                with open(self.PLY, 'rb') as f:
                    data = f.read()
                end = data.index(b'end_header\n') + len(b'end_header\n')
                header = data[:end].decode(errors='replace')
                n = int(next(l.split()[-1] for l in header.splitlines()
                             if l.startswith('element vertex')))
                # 11-16 教训: PLY 的 property 归属 element(vertex/camera), 必须只
                # 统计 vertex 的属性算 stride (camera 的 view_px 等每相机一行,
                # 不占点记录) — 混算=103B 错位=随机彩色. vertex 实际 31B/点.
                sizes = {'float': 4, 'float32': 4, 'double': 8, 'uchar': 1,
                         'uint8': 1, 'char': 1, 'int': 4, 'uint': 4}
                offs, off, cur_el, stride = {}, 0, None, 0
                for l in header.splitlines():
                    if l.startswith('element'):
                        if cur_el == 'vertex':
                            stride = off          # vertex 段结束, 锁定 stride
                        cur_el = l.split()[-2]; off = 0
                    elif l.startswith('property') and cur_el == 'vertex':
                        _, t, name = l.split()[:3]
                        if name in ('x', 'y', 'z', 'red', 'green', 'blue'):
                            offs[name] = off
                        off += sizes.get(t, 4)
                if cur_el == 'vertex':
                    stride = off                  # PLY 只有 vertex 一个 element 时
                arr = np.zeros((n, 6), dtype=np.float32)
                off = end
                xs = np.ndarray((n,), dtype='<f4', buffer=data, offset=off + offs['x'], strides=(stride,))
                ys = np.ndarray((n,), dtype='<f4', buffer=data, offset=off + offs['y'], strides=(stride,))
                zs = np.ndarray((n,), dtype='<f4', buffer=data, offset=off + offs['z'], strides=(stride,))
                rs = np.ndarray((n,), dtype=np.uint8, buffer=data, offset=off + offs['red'], strides=(stride,))
                gs = np.ndarray((n,), dtype=np.uint8, buffer=data, offset=off + offs['green'], strides=(stride,))
                bs = np.ndarray((n,), dtype=np.uint8, buffer=data, offset=off + offs['blue'], strides=(stride,))
                arr[:, 0], arr[:, 1], arr[:, 2] = xs, ys, zs
                arr[:, 3], arr[:, 4], arr[:, 5] = rs, gs, bs
                payload = b64.b64encode(arr.tobytes()).decode('ascii')
                self.set_header('Content-Type', 'application/json; charset=utf-8')
                self.write(json.dumps({'n': n, 'data': payload, 'source': 'full'}))
            elif os.path.exists(self.SNAP):
                # 实时快照: cloud_sniffer 落盘的是 CDR 序列化的 PointCloud2 (11-16 审查
                # 抓到: 旧写法按 float32×6 直发 = 一屏乱码), 反序列化后解字段拼 float32×6
                from rclpy.serialization import deserialize_message
                from sensor_msgs.msg import PointCloud2
                with open(self.SNAP, 'rb') as f:
                    raw = f.read()
                msg = deserialize_message(raw, PointCloud2)
                step = msg.point_step
                fo = {f.name: f.offset for f in msg.fields}
                n_all = len(msg.data) // step
                xs = np.ndarray((n_all,), dtype='<f4', buffer=msg.data, offset=fo['x'], strides=(step,))
                ys = np.ndarray((n_all,), dtype='<f4', buffer=msg.data, offset=fo['y'], strides=(step,))
                zs = np.ndarray((n_all,), dtype='<f4', buffer=msg.data, offset=fo['z'], strides=(step,))
                if 'rgb' in fo:
                    rgbu = np.ndarray((n_all,), dtype=np.uint32, buffer=msg.data, offset=fo['rgb'], strides=(step,))
                    rr, gg, bb = (rgbu >> 16) & 255, (rgbu >> 8) & 255, rgbu & 255
                else:
                    rr = np.ndarray((n_all,), dtype=np.uint8, buffer=msg.data, offset=fo.get('r', 0), strides=(step,))
                    gg = np.ndarray((n_all,), dtype=np.uint8, buffer=msg.data, offset=fo.get('g', 0), strides=(step,))
                    bb = np.ndarray((n_all,), dtype=np.uint8, buffer=msg.data, offset=fo.get('b', 0), strides=(step,))
                ok = np.isfinite(xs) & np.isfinite(ys) & np.isfinite(zs)
                xs, ys, zs, rr, gg, bb = xs[ok], ys[ok], zs[ok], rr[ok], gg[ok], bb[ok]
                n = len(xs)
                arr = np.zeros((n, 6), dtype=np.float32)
                arr[:, 0], arr[:, 1], arr[:, 2] = xs, ys, zs
                arr[:, 3], arr[:, 4], arr[:, 5] = rr, gg, bb
                payload = b64.b64encode(arr.tobytes()).decode('ascii')
                self.set_header('Content-Type', 'application/json; charset=utf-8')
                self.write(json.dumps({'n': n, 'data': payload, 'source': 'live'}))
            else:
                self.set_status(404)
                self.write(json.dumps({'error': 'no_cloud',
                                       'hint': '点云还没生成 — 开始3D建图后(实时)或结束后(全图)才有'}))
        except Exception as e:
            self.set_status(500)
            self.write(json.dumps({'error': str(e)}))


def status_pusher():
    """每 0.5s 向页面推送状态；同时做心跳超时看护（跨线程经 IOLoop 投递）"""
    while IO_LOOP is None:          # 等 IOLoop 就绪
        time.sleep(0.05)
    while True:
        time.sleep(0.5)
        try:
            if clients and time.time() - last_msg_time > 1.2:
                emergency_stop()          # 页面僵死/断网 → 停车
        except Exception as e:
            if 'context is invalid' in str(e):
                print('[fatal] rclpy context 死亡 → 自杀交看门狗重启')
                os._exit(1)
            import traceback; traceback.print_exc()
        payload = json.dumps({
            'type': 'status',
            'battery_v': round(ros.battery_mv / 1000.0, 2),
            'odom_lin': round(ros.odom_lin, 2),
            'odom_ang': round(ros.odom_ang, 2),
            'clients': len(clients),
            'slam': slam_state(),
            'svc': svc_state(),
            'vslam': vslam_state(),
            'nav': nav_state(),
            'mem': mem_state(),
        })
        IO_LOOP.add_callback(_push_all, payload)


def cam_pusher():
    """图库打开时 2Hz 推实时相机帧(JPEG base64)"""
    while IO_LOOP is None:
        time.sleep(0.05)
    while True:
        time.sleep(0.5)
        jpg = ros.cam_jpg
        if jpg and clients:
            payload = json.dumps({'type': 'cam',
                                  'jpg': base64.b64encode(jpg).decode('ascii')})
            IO_LOOP.add_callback(_push_all, payload)


# ---------- 视觉避障 (yolo_avoid 网关) ----------
# 网关进程由 start_robot.sh 常驻拉起; 这边只管: 开关 flag + 相机进程 + 状态推送
# 状态走 /tmp 文件交换 — DDS 挂死时开关与显示仍然可用 (11-16 断流教训)
AVOID_FLAG = '/tmp/yolo_avoid.on'
AVOID_STATE_F = '/tmp/yolo_avoid_state.json'
avoid_msg = ''


avoid_busy = threading.Lock()


def avoid_worker(on):
    """开关处理线程: on=拉起相机+订JPEG流; off=删flag(网关10Hz轮询, 即时撤防)
    互斥锁: 两个 on 并发 = 两个 cam_start 同时折腾 USB = 相机/底盘连环死 (12-02 实测踩雷)"""
    global avoid_msg
    if on:
        if not avoid_busy.acquire(blocking=False):
            avoid_msg = '⏳ 避障开启进行中, 请勿重复点击'
            push_avoid()
            return
    try:
        if on:
            with open(AVOID_FLAG, 'w') as f:
                f.write('1')
            avoid_msg = '⏳ 检查相机…'
            push_avoid()
            r = subprocess.run(['pgrep', '-f', 'camera_container'],
                               capture_output=True, timeout=10)
            if r.returncode != 0:
                avoid_msg = '⏳ 相机冷启动 (USB 硬复位, 约 60 秒)…'
                push_avoid()
                subprocess.run(['bash', START_SH, 'camera-heal'],
                               capture_output=True, timeout=240)
            # JPEG 流订阅 (浏览器 YOLO 的输入; 深度流由网关自己订)
            ros.cam_on()
            # race 防护: 冷启耗时 60s, 期间用户可能已关掉 (flag 被删) — 别谎报"已开启"
            if os.path.exists(AVOID_FLAG):
                avoid_msg = '✓ 视觉避障开启 (深度几何+YOLO, 拦 <0.65m)'
            else:
                avoid_msg = '相机已就绪 — 避障在等待中被关闭, 再点一次开关开启'
        else:
            try:
                os.remove(AVOID_FLAG)
            except OSError:
                pass
            avoid_msg = '已关闭 — cmd_vel 全量直通'
    except Exception as e:
        avoid_msg = f'✗ 避障开关异常: {e}'
    finally:
        if on:
            avoid_busy.release()
    push_avoid()


def avoid_state():
    st = {'type': 'avoid', 'on': os.path.exists(AVOID_FLAG), 'msg': avoid_msg}
    try:
        with open(AVOID_STATE_F) as f:
            st.update(json.load(f))
    except Exception:
        pass
    return st


def push_avoid():
    if IO_LOOP is not None:
        IO_LOOP.add_callback(_push_all, json.dumps(avoid_state()))


def avoid_pusher():
    """0.5s 轮询网关状态文件, 变化才推 (拦停/放行即时可见)"""
    while IO_LOOP is None:
        time.sleep(0.05)
    last = None
    while True:
        time.sleep(0.5)
        try:
            j = json.dumps(avoid_state())
            if j != last:
                IO_LOOP.add_callback(_push_all, j)
                last = j
        except Exception:
            pass


# ---------- VLN (决策执行器) + 语义打标 + YOLO 地图标点 ----------
# 三者状态全走 /tmp 文件交换 (DDS 挂了照样可见), 1s 轮询变化才推
VLN_STATE_F = '/tmp/vln_state.json'
LABELER_STATE_F = '/tmp/labeler_state.json'
MARKS_F = '/tmp/yolo_map_marks.json'
SEM_DB = '/home/ubuntu/vln_semantic/semantic_landmarks.json'
VLN_AGENT_CMD = ['setsid', 'python3', '/home/ubuntu/diag_tools/vln_agent.py']


def proc_alive(pat):
    try:
        return subprocess.run(['pgrep', '-f', pat],
                              capture_output=True, timeout=5).returncode == 0
    except Exception:
        return False


def _load_json_file(path):
    try:
        with open(path) as f:
            return json.load(f)
    except Exception:
        return None


def vln_start_worker(instruction):
    """执行器没跑就先拉起(带 DDS 配方), 等它就绪后再写指令 — 顺序不能反:
    执行器启动时不清指令文件, 但先写后拉会在拉起前留下窗口(旧执行器删过/新执行器读到陈旧 t)"""
    if not proc_alive('vln_agent[.]py'):
        try:
            try:
                os.remove('/tmp/vln_quit')
            except OSError:
                pass
            env = dict(os.environ)
            env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
            with open('/tmp/vln_agent.log', 'ab', 0) as lg:
                subprocess.Popen(VLN_AGENT_CMD, stdout=lg, stderr=subprocess.STDOUT,
                                 env=env, start_new_session=True)
            print('[vln] 执行器进程已拉起, 等待就绪…', flush=True)
            for _ in range(25):          # 最多等 10s: 状态文件出现=主循环已转起来
                time.sleep(0.4)
                if os.path.exists(VLN_STATE_F):
                    break
        except Exception as e:
            print(f'[vln] 执行器拉起失败: {e}', flush=True)
    cmd = {'instruction': instruction, 't': time.time()}
    try:
        with open('/tmp/vln_cmd.json.tmp', 'w') as f:
            json.dump(cmd, f, ensure_ascii=False)
        os.replace('/tmp/vln_cmd.json.tmp', '/tmp/vln_cmd.json')
    except Exception as e:
        print(f'[vln] 指令写入失败: {e}', flush=True)


def vln_state():
    st = _load_json_file(VLN_STATE_F) or {
        'phase': 'idle', 'instruction': None, 'round': 0,
        'log': [], 'result': None,
        'agent_alive': proc_alive('vln_agent[.]py')}
    st['agent_alive'] = proc_alive('vln_agent[.]py')
    st['labeler'] = _load_json_file(LABELER_STATE_F) or {'running': False}
    st['labeler_alive'] = proc_alive('semantic_labeler[.]py')
    st['capture_alive'] = proc_alive('semantic_capture[.]py')
    st['proj'] = _load_json_file('/tmp/yolo_proj_state.json') or {}
    marks = _load_json_file(MARKS_F)
    st['marks'] = (marks or {}).get('marks', [])
    st['sem_lms'] = ( _load_json_file(SEM_DB) or {}).get('landmarks', [])
    st['type'] = 'vln'
    return st


def vln_pusher():
    """1s 轮询 VLN/打标/标点状态, 变化才推"""
    while IO_LOOP is None:
        time.sleep(0.05)
    last = None
    n = 0
    while True:
        time.sleep(1.0)
        try:
            n += 1
            j = json.dumps(vln_state(), ensure_ascii=False)
            if j != last or n % 30 == 0:     # 兜底 30s 强推一次 (进程存活位会变)
                IO_LOOP.add_callback(_push_all, j)
                last = j
        except Exception:
            pass




def map_pusher():
    """地图低频(2s一帧) + 雷达/位姿高频(10Hz) + 最后位姿持久化(5s)"""
    while IO_LOOP is None:
        time.sleep(0.05)
    last_map_t = 0.0
    last_lp_write = 0.0
    while True:
        time.sleep(0.1)
        ros.update_pose()
        # 11-23: 建图(2D slam)期间的最后位姿落盘 — 建图结束时的位姿即新图坐标系
        # 的真值, 下次导航从这里续起. 导航期间的记录由 ekf_loc 自己写 (它有 acc
        # 健康判据, 错误解不落盘); 3D建图(rtabmap)期间排除 — 另一套坐标系.
        now2 = time.time()
        if (ros.pose is not None and now2 - last_lp_write > 5.0
                and slam_running() and not vslam_running()):
            last_lp_write = now2
            try:
                px_, py_, pyaw_ = ros.pose
                tmp = '/home/ubuntu/maps/.last_pose.tmp'
                with open(tmp, 'w') as f:
                    json.dump({'x': round(px_, 3), 'y': round(py_, 3),
                               'yaw': round(math.degrees(pyaw_), 1), 't': int(now2)}, f)
                os.replace(tmp, '/home/ubuntu/maps/last_pose.json')
            except Exception:
                pass
        if not clients:
            continue
        now = time.time()
        if now - last_map_t > 2.0:
            last_map_t = now
            if nav_running():
                # 导航期 /map 只有 activate 时一帧(latched), volatile 订阅收不到
                # → 直接从盘上推 nav2 底图, 页面"所见即所点"
                j = nav_map_json()
            else:
                ros.encode_map()
                j = ros.map_json
                if j is None:
                    # 没建过图/服务重启过 → 底图兜底, 点图导航有图可点
                    j = nav_map_json()
            if j:
                IO_LOOP.add_callback(_push_all, j)
        ros.encode_scan()
        if ros.pose is not None:
            x, y, yaw = ros.pose
            IO_LOOP.add_callback(_push_all, json.dumps(
                {'type': 'pose', 'x': round(x, 3), 'y': round(y, 3), 'yaw': round(yaw, 3)}))
        if ros.scan_json:
            IO_LOOP.add_callback(_push_all, ros.scan_json)


def _push_all(payload):
    """在 IOLoop 线程里执行真正的推送"""
    for c in list(clients):
        try:
            c.write_message(payload)
        except Exception:
            clients.discard(c)


def cmd_publisher():
    """有按键才发布；全部松开→短零速脉冲后静默，把 /cmd_vel 让给 nav2
    (否则每 150ms 的常发零速会和 nav2 的输出打架，导航时车一抽一抽)"""
    was_active = False
    while True:
        x, y, z = current_twist()
        if keys_down:
            ros.publish_cmd(x, y, z)
            was_active = True
        elif was_active:
            ros.stop_burst(3)   # 松键停车脉冲
            was_active = False
        time.sleep(PUB_PERIOD)


IO_LOOP = None  # type: tornado.ioloop.IOLoop


def local_ips():
    """自动探测本机局域网 IPv4（排除回环/容器内网）"""
    import subprocess
    ips = []
    try:
        out = subprocess.check_output(
            "ifconfig 2>/dev/null | grep -oE 'inet [0-9.]+' | awk '{print $2}'",
            shell=True, timeout=3).decode().split()
        ips = [i for i in out
               if not i.startswith('127.') and not i.startswith('172.1')]
    except Exception:
        pass
    return ips or ['<本机IP>']


def spin_forever(node):
    """Run one executor and recover individual callback failures.

    Recreating executors after every exception can leave the node associated
    with the previous executor, which turns the recovery path into another
    deadlock. ``spin_once`` keeps ownership stable and lets the loop continue.
    """
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(node)
    try:
        while rclpy.ok():
            try:
                ex.spin_once(timeout_sec=1.0)
            except Exception:
                import traceback
                traceback.print_exc()
                time.sleep(0.2)
    finally:
        ex.remove_node(node)
        ex.shutdown()


def main():
    global ros, IO_LOOP
    rclpy.init()
    # 死锁现场抓取: 每120s向文件dump全部线程栈 — 再挂死时最后的dump就是案发组合拳
    try:
        import faulthandler
        faulthandler.dump_traceback_later(120, repeat=True,
                                          file=open('/tmp/web_stacks.log', 'a'))
    except Exception:
        pass
    ros = RosBridge()
    threading.Thread(target=spin_forever, args=(ros,), daemon=True).start()
    threading.Thread(target=cmd_publisher, daemon=True).start()
    threading.Thread(target=status_pusher, daemon=True).start()
    threading.Thread(target=map_pusher, daemon=True).start()
    threading.Thread(target=cam_pusher, daemon=True).start()
    threading.Thread(target=avoid_pusher, daemon=True).start()
    threading.Thread(target=vln_pusher, daemon=True).start()

    app = tornado.web.Application([
        (r'/', PageHandler),
        (r'/ws', WSHandler),
        (r'/api/images', ImagesHandler),
        (r'/api/cloud', CloudHandler),
        (r'/api/memory', MemoryHandler),
        (r'/api/ai', AiHandler),
        (r'/3d', View3DHandler),
        (r'/cam', CamPageHandler),
        (r'/api/cam_data', CamDataHandler),
        (r'/api/cam_refresh', CamRefreshHandler),
        (r'/health', HealthHandler),
        # 诊断图/截图直供浏览器 (http://<车IP>:8090/img/xxx.png)
        (r'/img/(.*)', tornado.web.StaticFileHandler,
         {'path': '/home/ubuntu/web_control/img'}),
    ],
        # 半开连接杀手: CPU饱和/WiFi瞬断后, 双方都觉得连着实际黑洞, 浏览器要死等
        # TCP超时15分钟, 页面看似在线按键全丢. 服务端每5s ping, 15s没pong立即踢
        websocket_ping_interval=5, websocket_ping_timeout=15)
    app.listen(8090)
    IO_LOOP = tornado.ioloop.IOLoop.current()
    print('=' * 46)
    print(' JetAuto 网页键盘控制已启动')
    print(' 浏览器访问:')
    for ip in local_ips():
        print(f'   http://{ip}:8090')
    print('=' * 46)
    try:
        tornado.ioloop.IOLoop.current().start()
    finally:
        ros.stop_burst(3)
        ros.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
