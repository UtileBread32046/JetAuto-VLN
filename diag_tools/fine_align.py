#!/usr/bin/env python3
# 精调: 顺时针(wz+)转95度 对准机器腿, 停, 拍验证帧
import rclpy, time, math
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
import cv2
import numpy as np

rclpy.init()
n = rclpy.create_node("fine_align")
latest = {"img": None}
n.create_subscription(Image, "/depth_cam/rgb/image_raw", lambda m: latest.update(img=m), 3)
pub = n.create_publisher(Twist, "/cmd_vel", 10)

t0 = time.time()
while latest["img"] is None and time.time() - t0 < 15:
    rclpy.spin_once(n, timeout_sec=0.2)

WZ = 0.3
DUR = 95.0 / (math.degrees(WZ))    # 95度所需秒数
m = Twist(); m.angular.z = WZ
pub.publish(m)
t0 = time.time()
while time.time() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.05)
for _ in range(6):
    pub.publish(Twist()); time.sleep(0.03)
print("[fine] 旋转完成, 停稳, 拍验证帧", flush=True)
time.sleep(1.0)
rclpy.spin_once(n, timeout_sec=0.5)
img = latest["img"]
if img is not None:
    arr = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, -1)
    bgr = arr[:, :, ::-1] if "rgb" in img.encoding else arr
    cv2.imwrite("/tmp/rot_frames/final_check.jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
    print("[fine] final_check.jpg 已存", flush=True)
