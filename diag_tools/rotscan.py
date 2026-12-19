#!/usr/bin/env python3
# 360度旋转录帧: cmd_vel 0.3rad/s 转一圈, 每~20度存一帧JPEG
import rclpy, time, math, os, sys
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
import cv2
import numpy as np

WZ = 0.25                 # rad/s 原地转速
DUR = 2*math.pi/WZ + 1.0 # 转一圈+余量
SNAP_EVERY_DEG = 30
outdir = "/tmp/nav_look"
os.makedirs(outdir, exist_ok=True)

rclpy.init()
n = rclpy.create_node("rotscan")
latest = {"img": None}
n.create_subscription(Image, "/depth_cam/rgb/image_raw",
    lambda m: latest.update(img=m), 3)
pub = n.create_publisher(Twist, "/cmd_vel", 10)

def spin_for(dur):
    t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.05)
        pub.publish(Twist()) if False else None

def drive(wz):
    m = Twist(); m.angular.z = wz
    pub.publish(m)

def stop():
    for _ in range(5):
        pub.publish(Twist()); time.sleep(0.03)

# 等首帧
print("[rot] 等相机首帧...", flush=True)
t0 = time.time()
while latest["img"] is None and time.time() - t0 < 20:
    rclpy.spin_once(n, timeout_sec=0.2)
if latest["img"] is None:
    print("[rot] FAIL 20s 无图像", flush=True); sys.exit(2)
print("[rot] 图像流 OK, 开始旋转录帧", flush=True)

m = Twist(); m.angular.z = WZ
snap_t = time.time()
deg = 0.0
saved = 0
t0 = time.time()
pub.publish(m)
while time.time() - t0 < DUR:
    rclpy.spin_once(n, timeout_sec=0.05)
    img = latest["img"]
    now = time.time()
    deg = (now - t0) * math.degrees(WZ)
    if img is not None and now - snap_t >= SNAP_EVERY_DEG / math.degrees(WZ):
        snap_t = now
        arr = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, -1)
        bgr = arr[:, :, ::-1] if "rgb" in img.encoding else arr
        fn = f"{outdir}/scan3_{int(deg):03d}.jpg"
        cv2.imwrite(fn, bgr, [cv2.IMWRITE_JPEG_QUALITY, 80])
        saved += 1
        print(f"[rot] {int(deg)}度 已存帧", flush=True)
stop()
print(f"[rot] 完成: 转360度, 存{saved}帧", flush=True)
