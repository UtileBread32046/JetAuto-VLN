# 文档审计与复测记录

审计范围为当前项目目录 `/home/ubuntu` 下与 JetAuto、VLN、ROS、启动和诊断有关的文档。`third_party_ros2` 和 `github_backup` 没有作为当前配置来源使用。

## 处理结果

| 文件 | 原问题 | 动作 |
|---|---|---|
| `AGENTS.md` | 项目边界分散在历史文档中，AI agent 容易绕过控制和串口所有者 | 新增最小规则集和验收要求 |
| `PROJECT_GUIDE.md` | 缺少面向新接手者的完整导航和源码地图 | 新增总说明书，集中描述文档、源码、命令和风险 |
| `README_启动.md` | 按日期堆叠大量“坑”和互相冲突的恢复命令 | 重写为当前启动、健康判据和恢复流程 |
| `DEPENDENCY_MAP.md` | 同时描述双速度链、旧 watchdog 和多个 TF 所有者 | 重写为单一所有者和当前数据流 |
| `vln_backbone/NOTES.md` | 把 FastDDS Discovery Server 当成必需环境 | 重写为 CycloneDDS 和当前启停边界 |
| `vln_backbone/env-report.md` | 使用旧环境变量和未复核的频率快照 | 重写为当前环境和明确的待验证事项 |
| `vln_backbone/REPORT.md` | 将历史实验结果写成验收结论 | 重写为当前已验证项和未闭环项 |
| `vln_backbone/plan-v1.md`、`plan-v2.md` | 旧计划包含已废弃 DDS 和配置 | 改为历史归档提示 |
| `vln_backbone/evidence/*` | 历史实验摘录容易被误当作现行事实 | 保留文件名，改为明确的历史参考声明 |
| `vln_semantic/WORKFLOW.md` | 语义模块可能绕过底盘控制边界 | 重写为通过 `cmd_vel_mux` 的当前工作流 |
| `vln_backbone/scripts/rosenv.sh` | 仍导出 FastDDS 和 Discovery Server 变量 | 改为统一 CycloneDDS 环境 |
| `vln_backbone/scripts/probe.py` | 错误地把 Discovery Server 行为写进通用探针说明 | 删除旧因果描述，保留显式类型和有界探针 |

## 重新复测的结论

- `start_robot.sh full` 完整执行成功，底盘、雷达、网页和相机均恢复。
- `start_robot.sh status` 返回底盘、IMU、雷达、相机三路图像信息和网页健康均正常。
- `start_robot.sh web` 在已有底盘、雷达和相机时只重启网页，恢复后没有产生第二个 supervisor。
- supervisor 旧锁文件在本机可复现为无法获得 flock，导致看护脚本立即退出。锁文件改为 `/tmp/robot_supervisor.v2.lock` 后，supervisor 常驻且重复启动保持单实例。
- 进程清点保持一个底盘 launch、一个雷达 launch、一个相机容器、一个网页和一个 supervisor。
- 当前不存在 FastDDS Discovery Server 或历史 watchdog 进程。

## 不能在当前环境宣称已验证的内容

- 轮子着地后的长距离导航闭环
- 更换损坏电机后的运动学标定
- 长时间 USB 稳定性统计
- 图像模型断线后的跨重启任务恢复

这些事项必须在对应硬件和场地条件下重新测试，不能从旧日志或静态检查推断。
