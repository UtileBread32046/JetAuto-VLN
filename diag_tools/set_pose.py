#!/usr/bin/env python3
# 发送指定位姿到 /initialpose: python3 set_pose.py x y yaw_deg
import sys, math, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped

x, y, deg = float(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
yaw = math.radians(deg)
rclpy.init()
n = rclpy.create_node('setpose')
pub = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
time.sleep(0.5)
m = PoseWithCovarianceStamped()
m.header.frame_id = 'map'
m.header.stamp = n.get_clock().now().to_msg()
m.pose.pose.position.x = x
m.pose.pose.position.y = y
m.pose.pose.orientation.z = math.sin(yaw/2)
m.pose.pose.orientation.w = math.cos(yaw/2)
cv = [0.0]*36; cv[0] = cv[7] = 0.02; cv[35] = 0.02
m.pose.covariance = cv
for _ in range(3):
    pub.publish(m); time.sleep(0.1)
print(f'已发布 ({x}, {y}, {deg}°)')
