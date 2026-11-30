#!/usr/bin/env python3
# look.py — 拍一帧存 /tmp/nav_look/
import rclpy, time, sys
from rclpy.node import Node
from sensor_msgs.msg import Image
import cv2, numpy as np
idx = sys.argv[1] if len(sys.argv) > 1 else "0"
rclpy.init()
n = rclpy.create_node("look")
latest = {"img": None}
n.create_subscription(Image, "/depth_cam/rgb/image_raw", lambda m: latest.update(img=m), 3)
t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)
img = latest["img"]
if img is None:
    print("LOOK_FAIL 无图像"); sys.exit(2)
arr = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, -1)
bgr = arr[:, :, ::-1] if "rgb" in img.encoding else arr
cv2.imwrite(f"/tmp/nav_look/L_{idx}.jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
print(f"LOOK_OK L_{idx}.jpg")
