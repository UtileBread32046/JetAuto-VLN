# JetAuto 当前依赖拓扑

本文件描述当前代码的唯一数据和生命周期边界。旧的双控制链、Discovery Server 和并发 watchdog 方案已废弃。

## 数据流

```text
Astra 相机 ───────────────► RGB/Depth/CameraInfo
RPLIDAR ──────────────────► /scan_raw ─► /scan
ros_robot_controller ─────► IMU、电池、串口执行
odom_publisher ───────────► /odom、底盘 TF

网页 /cmd_vel_teleop ─┐
导航 /cmd_vel_nav     ├─► controller/cmd_vel_mux ─► /cmd_vel ─► odom_publisher
旧工具来源话题       ┘

slam_toolbox ─────────────► /map + map→odom（建图时）
map_server + ekf_loc ─────► /map + map→odom（导航时）
VLN/Ollama ───────────────► 语义地标和导航请求
```

## 唯一所有者

| 资源 | 唯一所有者 | 约束 |
|---|---|---|
| `/dev/rrc` | `ros_robot_controller` | 其他程序不得打开 |
| `/cmd_vel` | `controller/cmd_vel_mux` | 其他节点只能发布来源话题 |
| `map→odom` | 当前建图或定位会话 | 建图与导航互斥 |
| 网页 8090 | `web_control/server.py` | 只允许一个实例 |
| 相机容器 | `astra.launch.py` | 只允许一个实例 |
| 雷达驱动 | `peripherals/lidar.launch.py` | 只允许一个实例 |
| 健康恢复 | `robot_supervisor.sh` | 只允许一个实例，带锁和冷却 |

## 生命周期

`start_robot.sh` 是唯一生命周期入口。模块恢复会先暂停 supervisor，清理 launch 壳和孤儿节点，再启动并检查真实数据流。恢复动作按模块串行执行，禁止看护脚本、手动脚本和网页同时重启同一模块。

## 设计规则

1. 所有硬件异常必须隔离在驱动边界，不能杀死整个 ROS 进程。
2. 所有一次性健康检查必须有超时并自动退出。
3. 进程存在不等于功能正常，健康判定必须读取消息流或 HTTP 健康接口。
4. 相机、雷达的 USB 复位属于高风险操作，只有数据流确认失败时才执行。
5. 电机 ID 1 在更换硬件前保持零速隔离。
