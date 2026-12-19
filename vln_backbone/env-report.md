# 当前环境报告

## 运行环境

- Ubuntu 22.04 容器
- ROS 2 Humble
- 工作区 `/home/ubuntu/ros2_ws`
- RMW `rmw_cyclonedds_cpp`
- 底盘串口 `/dev/rrc`
- 雷达别名 `/dev/lidar`

## 当前主链

- controller launch 负责底盘、IMU、odom 和舵机控制
- lidar launch 负责 `/scan`
- Astra launch 负责 RGB、Depth、CameraInfo
- web server 监听 8090
- robot supervisor 负责有限频率的数据流检查和单模块恢复

## 验收结果

最近一次运行检查确认底盘、IMU、雷达、相机和网页均有数据或健康响应，进程保持单实例。相机和雷达检查使用真实消息流，不使用进程存在作为唯一判据。电机 ID 1 始终保持零速。

## 不再采用的环境记录

历史文件中关于 FastDDS、Discovery Server、`udp_only.xml`、FastDDS SHM 锁和多个 watchdog 并发恢复的内容属于旧架构。它们不应再写入环境变量或启动命令。

## 待现场验证

- 电机更换后的三轮联动和着地行驶
- 带负载的完整建图、定位、导航闭环
- 长时间运行下的 USB 设备稳定性
- 局域网图像模型离线和恢复期间的 VLN 队列续跑
