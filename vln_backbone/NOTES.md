# 车机执行附注

本文件只保留当前可执行的环境和诊断规则。历史 DDS、USB 和探针流水账已删除。

## ROS 环境

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

`/home/ubuntu/vln_backbone/scripts/rosenv.sh` 提供同样的环境。项目不使用 `ROS_DISCOVERY_SERVER`、`FASTRTPS_DEFAULT_PROFILES_FILE` 或 FastDDS Discovery Server。

## 一次性探针

```bash
python3 ~/vln_backbone/scripts/probe.py /odom 20 --type nav_msgs/msg/Odometry
python3 ~/vln_backbone/scripts/probe.py /scan 20 --type sensor_msgs/msg/LaserScan
python3 ~/vln_backbone/scripts/probe.py /ros_robot_controller/battery 8 --type std_msgs/msg/UInt16
```

探针只负责在有限时间内收集样本。它不能启动恢复动作，也不能被周期性并发拉起。

## 启停边界

- 统一使用 `~/start_robot.sh`。
- 需要恢复时先让 `start_robot.sh` 暂停 supervisor，再进行模块清理和重启。
- 不直接运行历史 `dds_watchdog.sh`、`robot_watchdog.sh`、`chassis_watchdog.sh` 或 `web_watchdog.sh`。
- 不手动启动第二个底盘、雷达、相机或网页实例。

## 硬件限制

电机 ID 1 已确认损坏，软件保持零速隔离。相机冷复位可能使同一 USB 链上的设备重新枚举，因此恢复后必须重新检查 `/scan`、`/odom` 和相机三路数据流。
