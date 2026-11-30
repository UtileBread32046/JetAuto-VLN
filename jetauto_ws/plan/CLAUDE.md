# JetAuto 语义目标探索 — 车载 Agent 交接简报

> 你是运行在 JetAuto 小车**容器内**的 Claude Code，负责本项目车端开发与运维。本文档由 PC 端 Claude 于 2026-11-10 交接（同日更新：rosboard 已装、驱动未启动）。
> 阅读顺序：通读本文 → 执行「§4 配置核对」→ 执行「§6 今日任务」。完整方案在 `docs/PLAN-v3.md`。

## 1. 项目使命（一句话）

输入语言指令（如"找沙发"）→ 小车在未知环境自主探索建图 → 到点抓帧调**云端 GLM-4V** 识别 → 写拓扑 JSON 记忆 → 命中目标停车。参考论文 AgentVLN（ECCV 2026, arXiv 2603.17670，VLM-as-Brain 范式）。

## 2. 已确认环境事实（勿重复调研）

- Jetson Nano 4GB（aarch64）。宿主机 18.04 + ROS1 Melodic；**你所在容器** = Ubuntu 22.04.4 + ROS2 Humble + Python 3.10.12，host 网络，用户 ubuntu（有 sudo）
- **当前车 IP：10.16.157.93**（DHCP，会变；建议在路由器做静态租约绑定）
- CUDA 10.2（无现代推理框架）；GPU 设备节点已映射进容器
- 磁盘可用 ~5.2G（红线 5G）；内存 3.9G、空闲 ~1.5G；负载 5.26/4 核来自宿主机
- 外网可达（pypi 走清华源）；AP 热点模式（192.168.149.1）下**无外网**
- 架构定案：全部代码住容器、单 ROS2 栈、不用 ros1_bridge；可视化 = PC 端 rviz2（DDS）+ **rosboard 网页**（跨设备）
- **用户已手动完成（2026-11-10）**：rosboard v1.3.1 已装（入口 `~/.local/bin/rosboard_node`，网页 http://车IP:8888 已验证连通）；`ros2 topic list` 当前只有 /parameter_events /rosout = **驱动未启动**

## 3. 硬约束（红线，任何操作前自检）

1. **禁止本地部署任何大模型**——VLM 走云端 GLM-4V API，ASR 同理走云端
2. **车上禁 RViz/GUI**（可视化 = PC rviz2 / rosboard 网页）
3. 装/编译任何东西前先 `df -h`；依赖白名单 <500MB（numpy / rclpy / Pillow / requests / zmq / rosboard 已装）；禁 torch、opencv 全家桶
4. `colcon build --parallel-workers 2`；算法必须 numpy 向量化；不跑实验时关非必要自启服务
5. **不删宿主机 ROS1**，不动出厂镜像关键服务
6. settings.json 的 deny 规则（shutdown/reboot/rm -rf）永远不要试图绕过

## 4. 第一步：配置核对（现在做，结果写 docs/HANDOFF-LOG.md）

| 项 | 期望值 | 核对命令 |
|---|---|---|
| Claude 语言 | `"language": "chinese"` | `cat ~/.claude/settings.json` |
| 权限配置 | allow：`ros2 *` `colcon *` `source *` `python3 *` `pip3 install *` `git *` `ls *` `cat *` `mkdir *` `cp *` `mv *` `Read`；deny：`shutdown *` `reboot *` `rm -rf *`；defaultMode：`acceptEdits` | 同上 |
| Node | v20.11.1（nvm） | `node -v` |
| ROS | humble | `echo $ROS_DISTRO` |
| ROS 自动加载 | `source /opt/ros/humble/setup.bash` 已在 ~/.bashrc（没有就加上） | `tail -3 ~/.bashrc` |
| 磁盘 | ≥5G 可用 | `df -h /` |
| 项目目录 | 存在且含 docs/（容器内 `~/share/jetauto_semantic_explore` ↔ 宿主机 `~/docker/tmp/jetauto_semantic_explore`） | `ls ~/share/jetauto_semantic_explore` |

settings.json 完整模板（缺项则补齐；必须合法 JSON，格式错会让整个文件失效）：

```json
{
  "language": "chinese",
  "permissions": {
    "defaultMode": "acceptEdits",
    "allow": ["Bash(ros2 *)","Bash(colcon *)","Bash(source *)","Bash(python3 *)","Bash(pip3 install *)","Bash(git *)","Bash(ls *)","Bash(cat *)","Bash(mkdir *)","Bash(cp *)","Bash(mv *)","Read"],
    "deny": ["Bash(shutdown *)","Bash(reboot *)","Bash(rm -rf *)"]
  }
}
```

核对结果三态汇报：一致 ✅ / 有差异（写明现状与期望）/ 已修复（写明改动）。

## 5. 里程碑现状

- M0 环境确认：大部分 ✅；**欠：驱动话题实测**（已知驱动未启动，见 §6-3）
- M-1 运维前置：⏳ 未做
- M1 官方 ROS2 建图 + Nav2：驱动跑通后开跑（PC 端 rviz2 已就绪）
- M2 frontier+调度 / M3 云端 VLM+拓扑记忆 / M4 恢复 / M5 语音（云端 ASR）/ M6 实验：详见 PLAN-v3

## 6. 今日任务（2026-11-10，按序执行）

1. **§4 配置核对** → 差异与修复写入 docs/HANDOFF-LOG.md
2. **M-1 运维**：`sudo apt clean`；清 /var/log/journal 与 ~/.ros 旧日志；`df -h /` 与 `free -h` 基线写入 docs/ENVIRONMENT.md；列出宿主机可疑自启服务（**只记录，不擅自停用**）
3. **驱动探测与启动（M0 收尾，当前最大欠账）**：
   - `ls ~/ros2_ws/src`、`find ~/ros2_ws/src -name "*.launch.py"`、`ros2 pkg list | grep -iE "lidar|servo|cam|jet|hiwonder"`
   - 识别三类驱动：底盘/舵机、激光雷达、相机 → 逐个 `ros2 launch` 启动（串口 Permission denied 用 sudo，保持 ROS 环境 source）
   - 验收：`ros2 topic list` 出现 `/scan`、`/cmd_vel`、相机话题；记录雷达 header.frame_id、相机话题名与帧率
   - 全部写入 docs/ENVIRONMENT.md，过程写 HANDOFF-LOG.md
4. **rosboard 整备**：确认 `~/.local/bin` 进 PATH（写 .bashrc）；写一个一键启动脚本 `start_rosboard.sh` 放项目目录；驱动跑通后验证网页 http://车IP:8888 能看到话题；相机画面若报 JPEG 编码错误，`pip3 install simplejpeg`（小包，装前 df -h，装后记录）
5. **待命**：用户在场时配合 SLAM launch（M1）；rviz2/rosboard 由 PC/浏览器看，**不要在车上开 GUI**

## 7. 协作规约

- 所有实测/决策/异常 → 追加写 `docs/HANDOFF-LOG.md`（每条带日期）；`docs/ENVIRONMENT.md` 只放环境事实
- 与 PLAN-v3 冲突时以 §3 红线为准，并在 HANDOFF-LOG.md 标注冲突点
- 用户会把 HANDOFF-LOG.md 带回给 PC 端 Claude 同步——每条记录按「做了什么 / 结果 / 下一步建议」三段写
- 内存或磁盘逼近红线：**停下手头操作，报告，等指示**
