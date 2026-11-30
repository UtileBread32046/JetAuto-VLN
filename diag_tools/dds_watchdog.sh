#!/usr/bin/env python3
# dds_watchdog.sh — Discovery Server 功能探测看护 (11-15)
# 根因: FastDDS Discovery Server 长跑 + 大量 kill -9 幽灵参与者 → server 状态膨胀,
#       新 CLIENT 匹配失效(症状: 话题探针收0条但发布者活着; 重启server立刻恢复).
# 做法: 每 5 分钟做一次"功能性探测"(起CLIENT收/odom, 6s内收到=健康);
#       失败 → 重启 server (建图中/配对中跳过, 避免打断).
import os
import subprocess
import time

ENVS = dict(os.environ)
ENVS['FASTRTPS_DEFAULT_PROFILES_FILE'] = '/home/ubuntu/diag_tools/udp_only.xml'
ENVS['ROS_DISCOVERY_SERVER'] = '127.0.0.1:11811'
LOG = '/tmp/dds_watchdog.log'
SETUP = 'source /opt/ros/humble/setup.bash >/dev/null 2>&1'

def log(msg):
    with open(LOG, 'a') as f:
        f.write(f"{time.strftime('%m-%d %H:%M:%S')} {msg}\n")

def busy():
    """建图/配对进行中 → 不重启 server (CLIENT 会自动重连, 但中断会丢帧)"""
    for pat in ('rtabmap_slam', 'vslam_pairing_status.tmp', 'pairing_bg'):
        if subprocess.run(['pgrep', '-f', pat], capture_output=True).returncode == 0:
            return True
    try:
        with open('/tmp/vslam_pairing_status') as f:
            pass
    except OSError:
        pass
    # camera_cold_start 进行中(USB复位连坐期)也不动
    if subprocess.run(['pgrep', '-f', 'camera_cold|usb_prep'], capture_output=True).returncode == 0:
        return True
    return False

def probe():
    """功能性探测: CLIENT 收 /odom, 6秒内收到=server正常"""
    code = f'''
import rclpy, time
from nav_msgs.msg import Odometry
rclpy.init()
n = rclpy.create_node('dw')
c = [0]
n.create_subscription(Odometry, '/odom', lambda m: c.__setitem__(0, 1), 5)
t0 = time.time()
while time.time() - t0 < 6 and not c[0]:
    rclpy.spin_once(n, timeout_sec=0.3)
n.destroy_node(); rclpy.shutdown()
exit(0 if c[0] else 1)
'''
    r = subprocess.run(['sudo', 'env', f"FASTRTPS_DEFAULT_PROFILES_FILE={ENVS['FASTRTPS_DEFAULT_PROFILES_FILE']}",
                        f"ROS_DISCOVERY_SERVER={ENVS['ROS_DISCOVERY_SERVER']}",
                        'bash', '-c', f"{SETUP}; timeout 9 python3 -c '{code}'"],
                       capture_output=True, timeout=12)
    return r.returncode == 0

def restart_server():
    subprocess.run("for p in $(pgrep -f '[f]ast-discovery-server'); do kill -9 $p 2>/dev/null; done",
                   shell=True)
    time.sleep(2)
    subprocess.Popen(
        "cd /home/ubuntu && setsid nohup sudo env FASTRTPS_DEFAULT_PROFILES_FILE="
        "/home/ubuntu/diag_tools/udp_only.xml bash -c "
        "'source /opt/ros/humble/setup.bash >/dev/null 2>&1 && "
        "exec fastdds discovery -i 0 -l 0.0.0.0 -p 11811' # 11-21 plan9 同步"
        "> /tmp/dds_server.log 2>&1 &", shell=True)
    time.sleep(4)

log('dds看护上线')
while True:
    time.sleep(300)
    if probe():
        continue
    if busy():
        log('探测失败但建图/配对进行中 → 跳过重启, 下轮再看')
        continue
    log('探测失败 → 重启 Discovery Server')
    restart_server()
