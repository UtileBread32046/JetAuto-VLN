#!/bin/bash
# 当前项目统一 ROS 环境。不要在此加入 FastDDS 或 Discovery Server 变量。
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash 2>/dev/null || true
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export RCUTILS_COLORIZED_OUTPUT=0
