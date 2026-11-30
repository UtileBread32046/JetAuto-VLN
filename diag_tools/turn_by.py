#!/usr/bin/env python3
# turn_by.py 度数 — IMU闭环转向: 陀螺仪yaw积分到目标角即停 (误差<3度)
import rclpy, time, math, sys
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist

target_deg = float(sys.argv[1])
sign = 1.0 if target_deg >= 0 else -1.0
WZ = 0.4
rclpy.init()
n = rclpy.create_node("turn_by")
pub = n.create_publisher(Twist, "/cmd_vel", 10)
yaw_int = [0.0]
last_w = [None]
last_t = [None]

def on_imu(m):
    w = m.angular_velocity.z
    t = time.time()
    if last_w[0] is not None:
        yaw_int[0] += (w + last_w[0]) / 2 * (t - last_t[0])   # 梯形积分
    last_w[0] = w; last_t[0] = t

n.create_subscription(Imu, "/ros_robot_controller/imu_raw", on_imu, 10)

# 等IMU流
t0 = time.time()
while last_w[0] is None and time.time() - t0 < 8:
    rclpy.spin_once(n, timeout_sec=0.2)
if last_w[0] is None:
    print("TURN_FAIL 无IMU数据"); sys.exit(2)

# 闭环转向 (减速逼近: 剩余<20度降到0.15)
turned = 0.0
m = Twist(); m.angular.z = sign * WZ
pub.publish(m)
t0 = time.time()
while time.time() - t0 < abs(target_deg) / math.degrees(WZ) + 4:
    rclpy.spin_once(n, timeout_sec=0.02)
    turned = abs(math.degrees(yaw_int[0]))
    remain = abs(target_deg) - turned
    if remain < 20:
        mm = Twist(); mm.angular.z = sign * max(0.12, WZ * remain / 20)
        pub.publish(mm)
    if remain <= 2.5:
        break
for _ in range(6):
    pub.publish(Twist()); time.sleep(0.03)
print(f"TURN_DONE 实转 {turned:.1f}度 (目标 {target_deg}) 残差 {abs(target_deg)-turned:.1f}度", flush=True)
