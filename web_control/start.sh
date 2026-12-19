#!/bin/bash
# JetAuto 网页控制启动脚本（含底盘驱动 + 网页服务）
# DDS 统一配方与 start_robot.sh 的 DDS_ENV 同份: SHM禁用 + Discovery Server 单播发现
# (缺环的进程跟别人互相看不见, 别删)
DDS_ENV='RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
cd "$(dirname "$0")"
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash

# Discovery Server 常驻 (超轻量; CLIENT 模式参与者必须能找到它)
if ! pgrep -f '[f]astdds discovery' > /dev/null; then
    echo "[start] 起 DDS Discovery Server :11811"
    setsid nohup sudo env $DDS_ENV fastdds discovery -i 0 -l 127.0.0.1 -p 11811 \
        > /tmp/dds_server.log 2>&1 &
    sleep 2
fi

# 底盘串口别名（USB 重新插拔后需重建）
[ -e /dev/rrc ] || sudo ln -sf /dev/ttyACM0 /dev/rrc
sudo chmod 666 /dev/ttyACM0 2>/dev/null

# 1. 底盘驱动（若未运行）
if ! pgrep -f '[r]os_robot_controller' > /dev/null; then
    echo "[start] 拉起底盘驱动..."
    setsid nohup env $DDS_ENV need_compile=False LIDAR_TYPE=A1 MACHINE_TYPE=JetAuto \
        DEPTH_CAMERA_TYPE=AstraPlus ROS_LOG_DIR=/tmp/roslog \
        ros2 launch controller controller.launch.py > /tmp/controller.log 2>&1 &
    sleep 15
fi

# 2. 网页控制服务（若未运行）
if ! pgrep -f '[w]eb_control/server.py' > /dev/null; then
    echo "[start] 拉起网页控制服务 :8090"
    setsid nohup env $DDS_ENV python3 /home/ubuntu/web_control/server.py > /tmp/webctrl.log 2>&1 &
    sleep 2
fi

IPS=$(ifconfig 2>/dev/null | grep -oE 'inet [0-9.]+' | awk '{print $2}' | grep -vE '^127\.|^172\.1')
echo "完成。浏览器打开："
for ip in $IPS; do echo "  http://$ip:8090"; done
