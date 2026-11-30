#!/bin/bash
# rosboard 一键启动(JetAuto 容器内)
# 用法: nohup /home/ubuntu/jetauto_ws/plan/start_rosboard.sh > /tmp/rosboard.log 2>&1 &
# 网页: http://<车IP>:8888   (车 IP 见 /home/ubuntu/jetauto_ws/plan/docs/ENVIRONMENT.md)
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
exec /home/ubuntu/.local/bin/rosboard_node
