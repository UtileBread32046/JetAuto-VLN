#!/usr/bin/env python3
"""Return success only when RGB, depth and RGB CameraInfo all deliver frames."""
import sys
import time
import rclpy
from sensor_msgs.msg import Image, CameraInfo
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('camera_health_probe')
counts = {'rgb': 0, 'depth': 0, 'info': 0}
node.create_subscription(Image, '/depth_cam/rgb/image_raw', lambda m: counts.__setitem__('rgb', counts['rgb'] + 1), qos_profile_sensor_data)
node.create_subscription(Image, '/depth_cam/depth/image_raw', lambda m: counts.__setitem__('depth', counts['depth'] + 1), qos_profile_sensor_data)
node.create_subscription(CameraInfo, '/depth_cam/rgb/camera_info', lambda m: counts.__setitem__('info', counts['info'] + 1), qos_profile_sensor_data)
started = time.time()
while time.time() - started < 7 and min(counts.values()) < 3:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.shutdown()
sys.exit(0 if min(counts.values()) >= 3 else 1)
