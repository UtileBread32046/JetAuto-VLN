#!/bin/bash
# DDS 标准配方前缀 (plan-car-01 v2 附注①): 所有 ros2 CLI/脚本必须 source 本文件
source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/diag_tools/udp_only.xml
export ROS_DISCOVERY_SERVER=127.0.0.1:11811
export RCUTILS_COLORIZED_OUTPUT=0
