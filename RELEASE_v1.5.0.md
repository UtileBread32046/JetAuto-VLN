# v1.5.0 Release Notes

## English

Version 1.5.0 hardens the JetAuto-VLN runtime and replaces the old troubleshooting scrapbook with a single, verifiable architecture.

### Highlights

- Unified ROS 2 runtime on CycloneDDS
- Single serial owner for `/dev/rrc`
- Single final velocity path through `controller/cmd_vel_mux`
- Motor ID 1 hardware quarantine at the kinematics and serial boundaries
- Hardened serial receive, write locking, shutdown, and hardware-error isolation
- Fixed servo controller timer, action cancellation, timestamp, and invalid-goal paths
- Added a single-owner supervisor with bounded data-flow probes and recovery cooldowns
- Added real RGB, depth, LiDAR, odometry, IMU, and web health checks
- Removed legacy Discovery Server, concurrent watchdog, and unverified pitfall records from the active release
- Added `AGENTS.md` and `PROJECT_GUIDE.md` for human and AI-agent handoff
- Added bilingual operational documentation and release navigation

### Validation

The base runtime was tested with chassis, IMU, LiDAR, camera streams, web health, supervisor single-instance behavior, and motor ID 1 isolation. Wheel-on-ground navigation, replacement-motor calibration, long-duration USB stability, and complete offline-model recovery remain field-validation items.

## 中文

v1.5.0 重点加固 JetAuto-VLN 的运行链，并用单一、可验证的架构替代旧的踩坑流水账。

### 主要变化

- ROS 2 统一使用 CycloneDDS
- `/dev/rrc` 只有一个串口所有者
- 最终速度统一经过 `controller/cmd_vel_mux`
- 在运动学层和串口层隔离损坏的电机 ID 1
- 加固串口接收、写锁、退出流程和硬件异常隔离
- 修复舵机控制器 timer、action 取消、时间戳和非法目标路径
- 增加带有界数据流探针和恢复冷却时间的单一 supervisor
- 增加 RGB、深度、雷达、odom、IMU 和网页真实健康检查
- 从当前 Release 中移除旧 Discovery Server、并发 watchdog 和未经验证的踩坑记录
- 增加面向人和 AI agent 的 `AGENTS.md` 与 `PROJECT_GUIDE.md`
- 增加中英文运行文档和 Release 导航

### 验证状态

当前基础运行链已验证底盘、IMU、雷达、相机数据流、网页健康、supervisor 单实例行为和电机 ID 1 隔离。轮子着地后的导航、更换电机后的重新标定、长时间 USB 稳定性和模型完全离线恢复仍需现场验证。


The historical `v1.5` tag remains unchanged. This document describes the normalized `v1.5.0` release.

历史 `v1.5` 标签保持不变。本文件描述规范化后的 `v1.5.0` 发布。
