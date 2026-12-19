# JetAuto VLN 项目总说明书

这份说明书帮助第一次接触项目的人或 AI agent 快速定位源码、文档、启动入口和风险边界。它描述当前架构，不延续旧的日期化踩坑流水账。

## 1. 项目目标

项目运行在 JetAuto 小车上，目标是将底盘控制、激光建图、视觉感知、语义地标和自然语言导航串成 VLN 流程。

```text
自然语言指令
    -> VLN 决策
    -> 语义地标或导航目标
    -> Nav2 / cmd_vel_nav
    -> cmd_vel_mux
    -> odom_publisher
    -> ros_robot_controller
    -> 电机和传感器
```

## 2. 第一次接手的阅读顺序

```text
README_启动.md
    -> AGENTS.md
    -> DEPENDENCY_MAP.md
    -> vln_backbone/NOTES.md
    -> vln_backbone/env-report.md
    -> vln_semantic/WORKFLOW.md
    -> DOCUMENT_AUDIT.md
    -> 相关源码和 launch 文件
```

如果任务涉及底盘，优先读驱动和控制器文档。如果任务涉及 VLN，先读语义工作流，再看网页和决策节点。如果任务涉及启动或恢复，先读 `start_robot.sh` 和 `robot_supervisor.sh`。

## 3. 目录地图

| 路径 | 内容 | 修改注意 |
|---|---|---|
| `/home/ubuntu/start_robot.sh` | 唯一生命周期入口 | 修改后必须做完整启动和状态回归 |
| `/home/ubuntu/diag_tools/` | 启动、恢复、探针、建图和导航工具 | 不要新增第二套恢复器 |
| `/home/ubuntu/diag_tools/robot_supervisor.sh` | 单一健康看护 | 只能有一个实例，必须使用数据流检查 |
| `/home/ubuntu/ros2_ws/src/driver/controller/` | 里程计、速度仲裁、底盘控制器 | 最终速度必须经过 `cmd_vel_mux` |
| `/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/` | 串口和板卡服务 | 只有这里可以持有 `/dev/rrc` |
| `/home/ubuntu/ros2_ws/src/controller/` | 舵机控制器、轨迹 action 和管理器 | 硬件异常应返回失败，不得杀死节点 |
| `/home/ubuntu/web_control/` | 8090 网页和 WebSocket 网关 | 网页只能发布控制来源话题 |
| `/home/ubuntu/vln_semantic/` | 抓拍、标注、地标和 VLN 决策 | 模型失败不能阻塞底盘 |
| `/home/ubuntu/vln_backbone/` | 环境记录、探针、报告和历史实验 | 历史文件不能覆盖当前架构 |
| `/home/ubuntu/third_party_ros2/` | 第三方 ROS 包 | 除非任务明确要求，不要把第三方文档当项目设计 |
| `/home/ubuntu/github_backup/` | 历史备份 | 只能参考，不能复制回当前工作区 |

## 4. 关键资源的唯一所有者

| 资源 | 所有者 | 当前规则 |
|---|---|---|
| `/dev/rrc` | `ros_robot_controller` | 禁止其他节点直接打开 |
| `/cmd_vel` | `controller/cmd_vel_mux` | 只有 mux 发布最终速度 |
| `map -> odom` | 当前建图或定位会话 | 建图和导航互斥 |
| `/scan` | 雷达 launch | 保持单实例 |
| RGB、Depth、CameraInfo | Astra 相机容器 | 健康检查必须读取真实流 |
| 8090 | `web_control/server.py` | 保持单实例 |
| 恢复动作 | `robot_supervisor.sh` | 保持单实例并按模块串行恢复 |

## 5. 当前控制链

```text
网页 /cmd_vel_teleop ┐
导航 /cmd_vel_nav     ├─> controller/cmd_vel_mux ─> /cmd_vel
旧工具来源话题       ┘                              |
                                                   v
                                          odom_publisher
                                                   |
                                                   v
                                       ros_robot_controller
                                                   |
                                                   v
                                                /dev/rrc
```

新增避障、遥控或 AI 控制模块时，只能接入 mux 的来源话题。不能订阅 `/cmd_vel` 后绕开 mux 写串口。

电机 ID 1 已确认硬件损坏。它在运动学层和串口层均被隔离为零速。解除隔离前必须完成电机更换、方向确认和低速单轮测试。

## 6. 启动和恢复

### 正常启动

```bash
~/start_robot.sh full
~/start_robot.sh status
```

### 单模块恢复

```bash
~/start_robot.sh chassis
~/start_robot.sh lidar
~/start_robot.sh web
~/start_robot.sh camera-heal
```

启动器会暂停 supervisor、清理旧 launch 壳和孤儿节点、启动目标模块、检查数据流，然后恢复 supervisor。不要在此期间手动启动同一个模块。

### 最后手段

```bash
~/start_robot.sh stop
~/start_robot.sh full
```

相机冷复位或雷达 USB 复位后，必须重新检查底盘和雷达。USB 复位属于恢复动作，不应作为周期性健康检查。

## 7. 健康验证

推荐使用一次性探针：

```bash
source ~/vln_backbone/scripts/rosenv.sh
python3 ~/vln_backbone/scripts/probe.py /odom 20 --type nav_msgs/msg/Odometry
python3 ~/vln_backbone/scripts/probe.py /scan 20 --type sensor_msgs/msg/LaserScan
python3 ~/vln_backbone/scripts/probe.py /ros_robot_controller/battery 8 --type std_msgs/msg/UInt16
python3 ~/diag_tools/camera_health_probe.py
```

健康判定需要同时考虑进程、消息流和网页接口。高负载时不要并行启动几十个 rclpy 探针，也不要把 `ros2 topic hz` 作为常驻看护。

## 8. 建图、导航和语义流程

### 2D 建图

```bash
bash ~/diag_tools/start_mapping_stack.sh
python3 ~/diag_tools/save_map.py ~/maps/<name>
```

### 导航

准备 `~/maps/main_map.yaml` 后运行：

```bash
~/start_robot.sh nav
```

建图和导航必须分时运行。两套栈都可能发布 `map -> odom`，同时运行会造成 TF 和地图冲突。

### VLN 语义流程

详细说明在 [`vln_semantic/WORKFLOW.md`](./vln_semantic/WORKFLOW.md)。其核心边界是：

- 相机抓拍和定位写入语义队列
- 局域网模型只负责图像理解
- 模型失败时保留任务和图片队列
- VLN 决策通过导航来源话题进入 mux
- 语义节点不能直接控制串口

## 9. 已确认的坑和正确处理

### 多个恢复器互相杀进程

这是旧架构中真实存在的结构性问题。当前只保留 `robot_supervisor.sh`，模块恢复时先暂停 supervisor，并使用锁和冷却时间。

### 只看进程会出现假健康

相机或雷达进程存在时，数据流仍可能已经停止。当前检查读取真实 ROS 消息。网页检查使用 `/health`。

### 相机冷复位影响 USB 链

这是需要保留的硬件风险。相机恢复后必须复查 `/scan` 和 `/odom`。不能把 USB 复位做成周期性探针动作。

### supervisor 锁文件会导致看护静默退出

当前系统曾复现旧锁文件无法获得 flock 的问题。锁已迁移到 `/tmp/robot_supervisor.v2.lock`，重复启动应保持一个 supervisor。

### 电机 ID 1 损坏

这是硬件限制，不是待软件猜测的问题。软件保持零速隔离，不能为了测试导航强行打开。

### 旧 DDS 记录误导启动

FastDDS Discovery Server、`ROS_DISCOVERY_SERVER`、`FASTRTPS_DEFAULT_PROFILES_FILE` 和旧 SHM 处理属于废弃架构。当前只使用 CycloneDDS。

## 10. 文档可信度分级

### 当前规范

- `README_启动.md`
- `AGENTS.md`
- `PROJECT_GUIDE.md`
- `DEPENDENCY_MAP.md`
- `vln_backbone/NOTES.md`
- `vln_semantic/WORKFLOW.md`

### 当前验证记录

- `DOCUMENT_AUDIT.md`
- `vln_backbone/env-report.md`
- `vln_backbone/REPORT.md`

### 历史背景

- `vln_backbone/plan-v1.md`
- `vln_backbone/plan-v2.md`
- `vln_backbone/evidence/`
- `github_backup/`

历史背景文件中的结论必须重新测试，不能直接复制命令或参数。

## 11. 修改和验收清单

1. 先确认修改影响的数据流和唯一资源所有者。
2. 修改 shell 后运行 `bash -n`。
3. 修改 Python 后运行编译检查和对应运行测试。
4. 启动链修改后运行 `~/start_robot.sh status`。
5. 检查 controller、lidar、camera、web、supervisor 均为单实例。
6. 检查 `/odom`、IMU、`/scan`、相机流和网页健康接口。
7. 如果修改控制链，检查来源超时是否回到零速。
8. 如果修改串口或硬件边界，检查单个硬件失败不会杀死整个节点。
9. 把未验证的现场条件写入“待验证”，不要写成已完成。
