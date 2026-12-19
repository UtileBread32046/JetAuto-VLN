# JetAuto VLN 项目总入口

这是项目的第一入口。第一次接触项目的人或 AI agent 先读本文件，再按“推荐阅读顺序”打开对应文档。当前运行说明以本文件、`AGENTS.md` 和 `PROJECT_GUIDE.md` 为准。

> 旧日期流水账、未经复现的“实锤”和历史恢复命令已经从当前说明中移除。`vln_backbone/evidence/` 只保存实验背景，不能作为当前配置来源。

## 快速开始

```bash
~/start_robot.sh full      # 启动底盘、雷达、网页、相机和单一 supervisor
~/start_robot.sh status    # 检查真实数据流和网页健康接口
~/start_robot.sh stop      # 停止全部服务
```

网页地址为 `http://<车机IP>:8090`。当前默认状态不启动导航和建图。

常用操作：

```bash
~/start_robot.sh chassis       # 恢复底盘
~/start_robot.sh lidar         # 恢复雷达
~/start_robot.sh web           # 恢复网页
~/start_robot.sh camera-heal   # 恢复相机真实数据流
~/start_robot.sh lidar-heal    # 雷达 USB 硬件复位
~/start_robot.sh nav           # 启动导航和定位
~/start_robot.sh nav-stop      # 停止导航和定位
~/start_robot.sh rtabmap       # 启动 3D 建图
```

`full` 可以重复执行。启动器会先停止旧实例，再按底盘、雷达、网页、相机、supervisor 的顺序启动。

## 推荐阅读顺序

| 顺序 | 文档 | 用途 |
|---|---|---|
| 1 | [`AGENTS.md`](./AGENTS.md) | AI agent 和自动化脚本必须遵守的项目边界 |
| 2 | [`PROJECT_GUIDE.md`](./PROJECT_GUIDE.md) | 面向人和 AI 的完整项目地图、源码入口和排障流程 |
| 3 | [`DEPENDENCY_MAP.md`](./DEPENDENCY_MAP.md) | 数据流、唯一资源所有者和模块依赖 |
| 4 | [`vln_backbone/NOTES.md`](./vln_backbone/NOTES.md) | ROS 环境和一次性诊断探针 |
| 5 | [`vln_backbone/env-report.md`](./vln_backbone/env-report.md) | 当前环境、设备别名和已确认运行状态 |
| 6 | [`vln_semantic/WORKFLOW.md`](./vln_semantic/WORKFLOW.md) | VLN 语义建图、局域网模型和任务队列 |
| 7 | [`DOCUMENT_AUDIT.md`](./DOCUMENT_AUDIT.md) | 旧文档审计、删除内容和复测证据 |
| 8 | [`vln_backbone/REPORT.md`](./vln_backbone/REPORT.md) | 当前验收结论和仍需现场验证的项目 |

`vln_backbone/plan-v1.md`、`plan-v2.md` 和 `vln_backbone/evidence/` 是历史归档。`github_backup/` 是旧备份，`third_party_ros2/` 是第三方代码，两者都不能覆盖当前架构。

## 当前架构边界

- ROS 2 Humble，工作区为 `/home/ubuntu/ros2_ws`。
- 所有 ROS 进程统一使用 `rmw_cyclonedds_cpp`。项目不使用 FastDDS Discovery Server、`ROS_DISCOVERY_SERVER` 或 `FASTRTPS_DEFAULT_PROFILES_FILE`。
- `/dev/rrc` 只由 `ros_robot_controller` 持有。其他节点不得直接打开串口或调用电机 SDK。
- `controller/cmd_vel_mux` 是速度唯一出口。网页使用 `/cmd_vel_teleop`，导航使用 `/cmd_vel_nav`，最终只有 `/cmd_vel` 进入底盘。
- 电机 ID 1 已确认硬件损坏。运动学层和串口层都保持该电机零速隔离。
- `robot_supervisor.sh` 只允许一个实例，按数据流检查并恢复单个模块。
- 建图和导航不能同时运行，因为两者都会提供 `map -> odom`。

## 健康检查

`status` 必须显示底盘、雷达、网页为运行中，并显示 `/odom`、IMU、`/scan` 正常。相机启用后还必须显示 RGB、Depth、CameraInfo 正常。

推荐使用有界的一次性探针：

```bash
source ~/vln_backbone/scripts/rosenv.sh
python3 ~/vln_backbone/scripts/probe.py /odom 20 --type nav_msgs/msg/Odometry
python3 ~/vln_backbone/scripts/probe.py /scan 20 --type sensor_msgs/msg/LaserScan
python3 ~/diag_tools/camera_health_probe.py
```

探针收到足够样本或达到超时后退出。一次探针失败只能说明该窗口没有收到数据，不能单独证明硬件损坏。

## 故障恢复顺序

1. `~/start_robot.sh status`
2. 底盘问题使用 `~/start_robot.sh chassis`
3. 雷达问题使用 `~/start_robot.sh lidar`
4. 相机问题使用 `~/start_robot.sh camera-heal`
5. 网页问题使用 `~/start_robot.sh web`
6. 仍未恢复时使用 `~/start_robot.sh stop`，再使用 `~/start_robot.sh full`

不要同时运行手动启动器、旧 watchdog 或多个恢复脚本。相机冷复位可能影响同一 USB 链上的雷达或串口设备，恢复后必须重新检查 `/scan` 和 `/odom`。

## 建图、导航和 VLN

```bash
bash ~/diag_tools/start_mapping_stack.sh
python3 ~/diag_tools/save_map.py ~/maps/<name>
~/start_robot.sh nav
```

建图和导航必须分时运行。更换地图后，语义地标坐标需要重新核对。局域网图像模型不可用时，抓拍队列应保留，模型恢复后继续处理，不能阻塞底盘控制。

## 已确认的风险和限制

- 旧 FastDDS、Discovery Server 和 SHM 锁记录不属于当前运行前提。
- 只检查进程是否存在会产生假健康，必须检查真实消息流或网页健康接口。
- 多个恢复器同时操作同一模块会造成进程互杀，当前只保留一个 supervisor。
- 电机 ID 1 在更换硬件和重新标定前不能恢复输出。
- 轮子着地后的完整导航、更换电机后的运动学标定、长时间 USB 稳定性和模型离线恢复仍需现场验证。
