# JetAuto 项目 AI Agent 规则

本文件是给 AI agent、自动化脚本和接手项目的工程师看的最小规则集。完整说明见 [`PROJECT_GUIDE.md`](./PROJECT_GUIDE.md)。

## 接手项目时

1. 先读 `README_启动.md`、`PROJECT_GUIDE.md`、`DEPENDENCY_MAP.md`。
2. 再读与当前任务直接相关的 `vln_backbone/NOTES.md`、`vln_semantic/WORKFLOW.md` 或源码模块说明。
3. `plan-v1.md`、`plan-v2.md`、`evidence/`、`github_backup/` 只当历史背景，不可当配置、接口或故障事实。
4. 历史文档中的日期、性能数字和“实锤”必须重新复测后才能写入当前结论。

## 绝对边界

- 不要直接打开 `/dev/rrc`，也不要绕过 `ros_robot_controller` 调用电机 SDK。
- 不要直接发布最终 `/cmd_vel`。新增控制器只能发布来源话题并接入 `controller/cmd_vel_mux`。
- 不要恢复 FastDDS Discovery Server、`ROS_DISCOVERY_SERVER`、`FASTRTPS_DEFAULT_PROFILES_FILE` 或旧 watchdog。
- 不要同时运行多个底盘、雷达、相机、网页、supervisor、建图或定位实例。
- 不要让建图和导航同时发布 `map -> odom`。
- 电机 ID 1 在硬件更换并完成标定前必须保持零速。
- 不要因为进程存在就判断模块健康，必须检查真实消息流或 HTTP 健康接口。
- 不要并行启动大量 rclpy 探针或编译任务。一次性探针必须有超时并自动退出。

## 修改后的最低验证要求

- Shell 修改后运行 `bash -n`。
- Python 修改后至少运行 `python3 -m py_compile`，再做对应模块的运行测试。
- 启动链修改后运行 `~/start_robot.sh status`，检查数据流和单实例数量。
- 速度控制修改后确认唯一 `/cmd_vel` 出口和来源超时停车逻辑。
- 串口或驱动修改后确认硬件异常不会杀死整个 ROS 节点。
- 任何“已修复”结论都要写出实际命令、结果和仍未验证的边界。

## 安全恢复顺序

```text
status -> 单模块恢复 -> 再次 status -> full 重启
```

相机冷复位和雷达 USB 复位属于高风险动作。执行后必须复查 `/odom`、`/scan` 和相机流。
