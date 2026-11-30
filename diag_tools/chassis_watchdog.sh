#!/bin/bash
# chassis_watchdog.sh — 底盘 odom 流看护 (11-15)
# 背景: odom_publisher(rclpy) 长跑后会出现"进程活/不干活"的内部死亡(与 web server
# IOLoop 挂死同款家族病) — odom 断流 → tf_fresh 冻结 → rtabmap 位姿冻结 → 建图白跑.
# 做法: 每 30s 探 /odom 流(CLIENT域, 带DDS_ENV), 6s 内 0 条 = 断流 → 重启 chassis.
# 由 start_chassis 拉起(幂等, setsid).
DDS_ENV='FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/diag_tools/udp_only.xml ROS_DISCOVERY_SERVER=127.0.0.1:11811'
LOG=/tmp/chassis_watchdog.log
probe() {
    # 6 秒收不到任何 odom → 断流
    timeout 8 sudo env $DDS_ENV bash -c "source /opt/ros/humble/setup.bash >/dev/null 2>&1; \
        timeout 6 python3 -c \"
import rclpy, time
from nav_msgs.msg import Odometry
rclpy.init()
n = rclpy.create_node('cw')
c = [0]
n.create_subscription(Odometry, '/odom', lambda m: c.__setitem__(0, 1), 5)
t0 = time.time()
while time.time() - t0 < 5 and not c[0]:
    rclpy.spin_once(n, timeout_sec=0.3)
n.destroy_node(); rclpy.shutdown()
exit(0 if c[0] else 1)
\"" >/dev/null 2>&1
}
echo "$(date '+%m-%d %H:%M:%S') chassis看护上线" >> $LOG
while true; do
    sleep 30
    if probe; then
        continue
    fi
    echo "$(date '+%m-%d %H:%M:%S') odom 断流 → 重启 chassis" >> $LOG
    bash /home/ubuntu/start_robot.sh chassis >> $LOG 2>&1
    echo "$(date '+%m-%d %H:%M:%S') → chassis 重启完成" >> $LOG
done
