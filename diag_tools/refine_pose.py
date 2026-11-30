#!/usr/bin/env python3
# 局部精匹配: 以 AMCL 当前位姿为中心 ±1.2m/±30° 搜索最优, 回答两个问题:
# 1) AMCL 位姿偏差多大  2) 这片地图能支撑的最高贴墙率(地图质量上限)
import rclpy, math, time
import numpy as np
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
import tf2_ros
from scipy.ndimage import distance_transform_edt

rclpy.init()
node = rclpy.create_node('refine')
st = {}
qos_latch = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE)
node.create_subscription(OccupancyGrid, '/map', lambda m: st.setdefault('map', m), qos_latch)
node.create_subscription(LaserScan, '/scan', lambda m: st.setdefault('scan', m), 1)
buf = tf2_ros.Buffer()
tf2_ros.TransformListener(buf, node)

t0 = time.time()
while time.time() - t0 < 8 and ('map' not in st or 'scan' not in st):
    rclpy.spin_once(node, timeout_sec=0.2)
t0 = time.time()
while time.time() - t0 < 2.5:
    rclpy.spin_once(node, timeout_sec=0.2)

m, s = st['map'], st['scan']
W, H, res = m.info.width, m.info.height, m.info.resolution
ox, oy = m.info.origin.position.x, m.info.origin.position.y
g = np.array(m.data, dtype=np.int32).reshape(H, W)
dist = np.minimum(distance_transform_edt(g < 65).astype(np.float32), 20.0)

# AMCL 给的雷达位姿
T = buf.lookup_transform('map', 'lidar_frame', rclpy.time.Time())
lx0 = T.transform.translation.x; ly0 = T.transform.translation.y
q = T.transform.rotation
yaw0 = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
print(f'AMCL 雷达位姿: ({lx0:.2f}, {ly0:.2f}, {math.degrees(yaw0):.0f}°)')

# 扫描点(雷达系)
sel = np.arange(0, len(s.ranges), 2)
rr = np.array(s.ranges, dtype=np.float32)[sel]
aa = s.angle_min + np.arange(len(s.ranges), dtype=np.float32)[sel] * s.angle_increment
ok = (rr > s.range_min) & (rr < min(s.range_max, 8.0))
px_ = (rr * np.cos(aa))[ok]; py_ = (rr * np.sin(aa))[ok]
N = len(px_)

def cost_at(x, y, yaw):
    c, sn = math.cos(yaw), math.sin(yaw)
    gx = ((x + px_*c - py_*sn - ox) / res).astype(np.int32)
    gy = ((y + px_*sn + py_*c - oy) / res).astype(np.int32)
    inb = (gx >= 0) & (gx < W) & (gy >= 0) & (gy < H)
    d = np.where(inb, dist[np.clip(gy, 0, H-1), np.clip(gx, 0, W-1)], 20.0)
    # 贴墙率: 距离<=1.5格
    on_wall = (inb & (d <= 1.5)).sum()
    return d.mean(), on_wall / N

base_cost, base_wall = cost_at(lx0, ly0, yaw0)
print(f'当前: 平均代价 {base_cost:.2f} 格, 贴墙率 {base_wall*100:.0f}%')

best = (1e9, None)
for dy in np.arange(-1.2, 1.21, 0.15):
    for dx in np.arange(-1.2, 1.21, 0.15):
        for dyaw in np.arange(-0.5, 0.51, 0.09):
            c_, w_ = cost_at(lx0+dx, ly0+dy, yaw0+dyaw)
            if c_ < best[0]:
                best = (c_, (lx0+dx, ly0+dy, yaw0+dyaw, w_))
bc, (bx, by, byaw, bw) = best
print(f'局部最优: ({bx:.2f}, {by:.2f}, {math.degrees(byaw):.0f}°) 代价 {bc:.2f}, 贴墙率 {bw*100:.0f}%')
print(f'偏差: dx={bx-lx0:+.2f}m dy={by-ly0:+.2f}m dyaw={math.degrees(byaw-yaw0):+.0f}°')

# 雷达位姿 → 车身位姿 (TF: lidar 在 base 前 0.096m, 雷达朝向 = 车朝向+180°)
base_yaw = byaw + math.pi
cx, cy = bx - 0.096 * math.cos(base_yaw), by - 0.096 * math.sin(base_yaw)
print(f'车身位姿: ({cx:.2f}, {cy:.2f}, {math.degrees(base_yaw):.0f}°) → 发布 /initialpose')
pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
msg = PoseWithCovarianceStamped()
msg.header.frame_id = 'map'
msg.header.stamp = node.get_clock().now().to_msg()
msg.pose.pose.position.x = cx
msg.pose.pose.position.y = cy
msg.pose.pose.orientation.z = math.sin(base_yaw / 2)
msg.pose.pose.orientation.w = math.cos(base_yaw / 2)
cv = [0.0] * 36
cv[0] = cv[7] = 0.02      # 初值可信, 小协方差防止 update 拉飞
cv[35] = 0.02
msg.pose.covariance = cv
for _ in range(3):
    pub.publish(msg); time.sleep(0.1)
print('已发布 ×3')
