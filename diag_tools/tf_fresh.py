#!/usr/bin/env python3
# tf_fresh.py — /odom 位姿即时重发为 odom→base_footprint TF (v2, 11-14 根因修复)
#
# 根因史:
#   v1(11-13): 底盘TF发布环打戳落后0.7~2.7s(Nano满载), 改订/odom用其自身戳重发TF.
#   v1的坑(11-14实锤): /odom自身戳在满载时会恶化到落后wall clock 2~4秒(底盘驱动
#   发布管线饥饿), 而相机图像戳接近实时 → rtabmap按图像戳查TF = "extrapolation
#   into the future" → 每帧 "Could not convert rgb/depth msgs" → db永远空 →
#   配对9轮全败. 同步明明通了, 死在查TF这一步.
#
# v2 做法: 位姿用最新odom的, 戳一律打 now —— 即"把最新已知位姿当作当前位姿广播":
#   - TF缓冲里 latest 永远≈now, rtabmap按图像戳(<now)查询永远落在过去方向, 必成;
#   - odom断流时心跳仍在发, 查询同样不炸(位姿冻结, 原行为也是用旧条目);
#   - 代价: 位姿实际新鲜度=最新odom那一刻, 满载落后1~2s×车速0.2m/s≈0.2~0.4m误差,
#     只会进rtabmap的里程计先验(视觉配准会拉回), 换来的是"每帧必成" vs "每帧必炸".
#   - 10Hz心跳重发: 即使odom发得慢, buffer里条目不断, 且latest贴now.
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from rclpy.duration import Duration
import tf2_ros


TF_AHEAD = Duration(seconds=1.5)


class TFFresh(Node):
    def __init__(self):
        super().__init__('tf_fresh')
        self.br = tf2_ros.TransformBroadcaster(self)
        self.n = 0
        self.last_odom = None      # 最新odom位姿缓存 (header + pose)
        self.create_subscription(Odometry, '/odom', self.on_odom, 30)
        # 相机的静态TF(光学坐标系)由驱动一次性锁存发在 /tf_static 上 —— 对 UDP-only
        # 读者(rtabmap/桥全是)永远投不出去(11-14 实锤: tf2_echo 直接报 frame 不存在,
        # rtabmap 每帧 "Could not convert rgb/depth msgs"). 周期性重播在 /tf
        # (volatile 周期发=实测可靠). 5Hz: 1Hz在rtabmap刚加入的头几秒存在查询窗口
        # 间隙("two or more unconnected trees"), 5Hz把间隙压到0.2秒内.
        # 三条链拼出完整 TF 树:
        #   odom→base_footprint(URDF树)→…→depth_cam_link ⇒camera_link ⇒ 光学系
        self.statics = []
        for parent, child in (('depth_cam_link', 'camera_link'),
                              ('camera_link', 'camera_color_optical_frame'),
                              ('camera_link', 'camera_depth_optical_frame')):
            t = TransformStamped()
            t.header.frame_id = parent
            t.child_frame_id = child
            # 恒等(depth_cam_link≡camera_link) + 标准光学旋转(ROS体坐标→光学Z朝前)
            if child.endswith('_optical_frame'):
                t.transform.rotation.x = -0.5
                t.transform.rotation.y = 0.5
                t.transform.rotation.z = -0.5
                t.transform.rotation.w = 0.5
            else:
                t.transform.rotation.w = 1.0
            self.statics.append(t)
        self.create_timer(0.2, self.beat_statics)   # 5Hz
        # 11-16 二次修正: 曾改 TF 戳前瞻 1.5s 对冲 DDS 延迟 — 灾难性错误: 只算了
        # 平移(0.3m)漏算旋转, 转圈建图时 0.3rad/s×1.5s=26° 朝向误差 → 一面墙 3-4 个
        # 重影/整幅散架(实锤). 回归 odom 自身戳(位姿-戳语义严格一致, buffer=真实时间轴,
        # 插值零畸变). future 帧由 rtabmap wait_for_transform=2s 内等 odom 50Hz 到达解决,
        # DDS 极端拥塞时宁丢帧不歪位姿 — 位姿对 > 帧数多.
        self.create_timer(0.1, self.beat_odom)      # 10Hz 心跳
        self.get_logger().info('tf_fresh v2: /odom→TF(now戳+10Hz心跳) + 相机静态TF 5Hz重播 上线')

    def beat_statics(self):
        # 恒等变换无位姿语义 → now 戳. 注意 rclpy Time 才能做 Duration 运算(msg Time
        # 不行, 直接赋 header 还须 .to_msg() — 11-16 两次踩实)
        now = self.get_clock().now() + TF_AHEAD
        for t in self.statics:
            t.header.stamp = now.to_msg()
            self.br.sendTransform(t)

    def beat_odom(self):
        # 心跳: 把最新已知位姿按 now 戳持续广播. 没收到过odom就不发(别伪造位姿).
        if self.last_odom is not None:
            self._send_tf(self.last_odom, self.last_odom.header.stamp)

    def on_odom(self, m):
        self.last_odom = m
        self._send_tf(m, m.header.stamp)   # odom 自身戳: 位姿-戳语义一致, 拼接不重影
        self.n += 1
        if self.n % 500 == 0:
            self.get_logger().info(f'已桥 {self.n} 条')

    def _send_tf(self, m, stamp):
        t = TransformStamped()
        t.header.stamp = stamp
        t.header.frame_id = m.header.frame_id or 'odom'
        t.child_frame_id = m.child_frame_id or 'base_footprint'
        t.transform.translation.x = m.pose.pose.position.x
        t.transform.translation.y = m.pose.pose.position.y
        t.transform.translation.z = m.pose.pose.position.z
        t.transform.rotation = m.pose.pose.orientation
        self.br.sendTransform(t)


def main():
    rclpy.init()
    rclpy.spin(TFFresh())


if __name__ == '__main__':
    main()
