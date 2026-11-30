#!/usr/bin/env python3
# walk_look.py 左转角度 前进米数 — 边走边拍
import rclpy, time, math, sys
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
import cv2, numpy as np

turn_deg = float(sys.argv[1]); dist = float(sys.argv[2]); idx0 = int(sys.argv[3])
VX = 0.12
WZ = 0.3
rclpy.init()
n = rclpy.create_node("walklook")
latest = {"img": None}
n.create_subscription(Image, "/depth_cam/rgb/image_raw", lambda m: latest.update(img=m), 3)
pub = n.create_publisher(Twist, "/cmd_vel_auto", 10)

def snap(name):
    img = latest["img"]
    if img is None: return
    arr = np.frombuffer(img.data, np.uint8).reshape(img.height, img.width, -1)
    bgr = arr[:, :, ::-1] if "rgb" in img.encoding else arr
    cv2.imwrite(f"/tmp/nav_look/{name}", bgr, [cv2.IMWRITE_JPEG_QUALITY, 85])
    print(f"WALK {name} 已存", flush=True)

# 等首帧
t0 = time.time()
while latest["img"] is None and time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)

# 转向 (左转=+wz)
if abs(turn_deg) > 3:
    dur = abs(turn_deg) / math.degrees(WZ)
    m = Twist(); m.angular.z = WZ if turn_deg > 0 else -WZ
    pub.publish(m); t0 = time.time()
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.05)
    m = Twist(); pub.publish(m); time.sleep(0.3)
    print(f"WALK 转向完成 {turn_deg:.0f}度", flush=True)

# 前进+沿途拍帧
snap(f"L_{idx0:03d}.jpg")
m = Twist(); m.linear.x = VX
pub.publish(m); t0 = time.time()
done = 0
while done < int(dist / 0.75):
    rclpy.spin_once(n, timeout_sec=0.05)
    if time.time() - t0 >= 0.75 * (done + 1) / VX:
        done += 1
        snap(f"L_{idx0 + done:03d}.jpg")
    if time.time() - t0 > dist / VX + 2:
        break
for _ in range(6):
    m = Twist(); pub.publish(m); time.sleep(0.03)
print("WALK 段完成", flush=True)
