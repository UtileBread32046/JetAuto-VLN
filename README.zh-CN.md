# JetAuto-VLN

**版本 1.5 · 运行鲁棒性与文档架构整合版**

JetAuto-VLN 是运行在 JetAuto 小车上的 ROS 2 Humble 视觉语言导航项目，集成麦克纳姆底盘、激光雷达、RGB-D 相机、建图、导航、语义地标、局域网视觉语言模型和网页控制台。

## 相比 v1.0 的主要变化

v1.0 交付了几何骨干。v1.5 重点解决运行链的可恢复性、可检查性和后续扩展安全性。

- 统一使用 CycloneDDS
- 强制 `/dev/rrc` 只有一个串口所有者
- 强制最终速度只经过 `controller/cmd_vel_mux`
- 对已损坏的电机 ID 1 进行软件隔离
- 加固串口接收、写锁、退出流程和硬件异常隔离
- 重构舵机控制器 timer、action 取消、时间戳和非法目标处理
- 增加带锁、冷却时间和有界探针的单一 supervisor
- 使用真实数据流检查底盘、雷达、相机和网页健康状态
- 从当前文档中移除 Discovery Server 和并发 watchdog 旧架构
- 增加面向人和 AI agent 的完整项目导航手册
- 重写中英文项目文档和运行说明

## 快速启动

```bash
~/start_robot.sh full
~/start_robot.sh status
```

网页控制台监听 8090 端口。启动和恢复命令见 [`README_启动.md`](./README_启动.md)。

## 当前架构规则

- 只有 `ros_robot_controller` 可以持有 `/dev/rrc`。
- 只有 `controller/cmd_vel_mux` 可以发布最终 `/cmd_vel`。
- 建图和导航不能同时运行，因为两者都可能发布 `map -> odom`。
- 电机 ID 1 在更换硬件并完成底盘重新标定前始终保持零速。
- 进程存在不能单独证明模块健康，必须检查真实 ROS 消息或网页健康接口。
- 旧 FastDDS Discovery Server 环境变量和旧 watchdog 脚本不属于当前支持的运行方式。

## 文档导航

- [`README_启动.md`](./README_启动.md) — 当前启动和恢复入口
- [`README.md`](./README.md) — 英文项目概览
- [`AGENTS.md`](./AGENTS.md) — AI agent 和自动化规则
- [`PROJECT_GUIDE.md`](./PROJECT_GUIDE.md) — 完整项目地图和交接说明
- [`DEPENDENCY_MAP.md`](./DEPENDENCY_MAP.md) — 数据流和资源所有者
- [`vln_backbone/NOTES.md`](./vln_backbone/NOTES.md) — ROS 环境和诊断探针
- [`vln_semantic/WORKFLOW.md`](./vln_semantic/WORKFLOW.md) — 语义 VLN 工作流
- [`DOCUMENT_AUDIT.md`](./DOCUMENT_AUDIT.md) — 文档审计和复测记录

## 验证状态

当前基础运行链已验证底盘、IMU、雷达、相机数据流、网页健康接口、supervisor 单实例行为和电机 ID 1 隔离。轮子着地后的导航、更换电机后的重新标定、长时间 USB 稳定性和模型完全离线恢复仍需现场验证。

## 许可证和第三方代码

仓库同时包含项目代码和第三方 ROS 包。重新分发前请检查各第三方包目录中的许可证文件。
