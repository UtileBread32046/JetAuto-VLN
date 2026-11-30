# NOTES.md — 执行附注（车机侧维护，plan-car-01 v2 附注①）

> 所有 ros2 CLI / python 节点 **必须**带下面的标准前缀，否则=组播域里瞎跑，什么都看不见（11-15/11-21 两次实锤）。

## DDS 标准配方（每条命令的标准前缀）

```bash
source /home/ubuntu/vln_backbone/scripts/rosenv.sh
# 等价于手工:
#   source /opt/ros/humble/setup.bash
#   export FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/diag_tools/udp_only.xml
#   export ROS_DISCOVERY_SERVER=127.0.0.1:11811
```

- 需要车上包（jetauto 驱动/slam/ekf_loc）时再叠加 `source /home/ubuntu/ros2_ws/install/setup.bash`
- 探针一律 `scripts/probe.py <topic> [N]`（收 N 条即退）；**禁用** `ros2 topic hz` 等常驻命令
- ⚠️ 实测（11-21）：Discovery Server 模式下，**空端点新参与者的图查询（get_topic_names_and_types）拿不到话题**——`ros2 topic list` 同理不可信；probe.py 必须先带具体消息类型建订阅（话题类型映射已内置，映射外的用 `--type pkg/msg/Type`）

## Discovery Server 现状（plan9 跨机改造快照，2026-11-21）

- **改造前快照**：`start_robot.sh` `ensure_ddsserver` 以
  `sudo env $DDS_UDP bash -c "$ROS_SETUP && exec fastdds discovery -i 0 -l 127.0.0.1 -p 11811"`
  nohup 后台拉起，日志 `/tmp/dds_server.log`。另一个可能拉起点：`diag_tools/dds_watchdog.sh:65`。
- **改造**：两处 `-l 127.0.0.1` → `-l 0.0.0.0`（已改 + 已重启生效）。备份（回滚件）：
  - `~/start_robot.sh.bak-21-dds`
  - `~/diag_tools/dds_watchdog.sh.bak-21-dds`
  - 回滚动作：恢复备份文件 → `pkill -f fast-discovery-server`（sudo）→ `bash start_robot.sh chassis`
- **实测**：socket 层 11811 本来就绑 0.0.0.0（`-l` 只影响宣告地址）；server 重启对存量进程无感（客户端两两直连已建立）。车端回归 PASS：/odom 30Hz、battery 11.55V 重启后正常。
- **PC 侧接入（人类执行）**：
  ```bash
  export ROS_DISCOVERY_SERVER=192.168.31.51:11811
  export ROS_LOCALHOST_ONLY=0
  export FASTRTPS_DEFAULT_PROFILES_FILE=<跟车机要同一份 udp_only.xml>
  ```
  然后 `ros2 topic list`（PC 侧允许用）应见 `/scan` `/map`。防火墙：车端实测无 ufw/iptables 拦截规则；PC 连不上先查 PC 侧防火墙。
- **铁律**：PC 掉线不影响车端任何功能。跨机只是观测通道。

## 车端既知事实（来自历史会话，不再重查）

- 平台: Orin Nano 4GB 容器（Ubuntu 22.04 + Humble），宿主 Ubuntu 18.04
- 电量话题 `/ros_robot_controller/battery` (UInt16, **mV**；<11000 警告，<10000 立即充电)
- `/scan` 14.1Hz frame=`lidar_frame`；`/odom` 30Hz frame=`odom`（2026-11-21 实测）
- 一键启动 `bash ~/start_robot.sh {all|chassis|lidar|web|nav|rtabmap|stop|status}`
- 停服后清 SHM 前必须全停；kill launch 后要显式清子节点
- cmd_vel 只能有一个主人：导航测试时网页控制页保持开着（占住遥控权）
