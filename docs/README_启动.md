# JetAuto 一键启动说明

> 2026-11-12 整理。解决"每次重启机器人都要折腾半天"的问题。
> 深度踩坑分析见 `~/EXPERIENCE_踩坑记录.md`（两层原因+故障速查表）。

## 重启机器人后，只需要一条命令

```bash
~/start_robot.sh          # 底盘 + 雷达 + 网页控制，全自动
```

约 40 秒后看到全绿状态即成功，然后浏览器开 **http://192.168.31.51:8090**（IP 以输出为准）。

脚本会自动处理：停旧进程 → 清理 FastDDS 共享内存 → 关 USB 自动挂起 →
识别串口设备建别名 → 雷达硬件探测（不通就自动断电重插）→ 按顺序启动并逐项验证数据流。

## 子命令

| 命令 | 作用 |
|---|---|
| `~/start_robot.sh` | 全量启动（先自动停旧的） |
| `~/start_robot.sh nav` | 全量启动 + 导航（自动全局定位 + EKF） |
| `~/start_robot.sh stop` | 全停 + 清 SHM |
| `~/start_robot.sh status` | 查看各服务健康状态 |
| `~/start_robot.sh chassis` / `lidar` / `web` | 单独重启某一项 |
| `~/start_robot.sh nav-stop` | 只停导航和定位 |
| `~/start_robot.sh lidar-heal` | 雷达专救（断电重插） |

## 网页服务面板（不用 SSH 也能修车）

控制页（:8090）建图按钮下方新增一排**服务按钮**：

- **⟳ 底盘 / ⟳ 雷达**：对应服务异常（如电量没了、scan 断流）一键自愈，含 USB 断电重插
- **▶ 导航 / ⏹ 导航**：一键起停整套导航（起时自动全局定位 + EKF，约 1-2 分钟，期间车别动）
- **⟳⟳ 全部重启**：约 1 分钟，页面会自动重连（等价于跑一遍 `~/start_robot.sh`）
- 徽标实时显示 ●底盘 ●雷达 ●导航 三个服务的存活状态
- 建图和导航互斥（都抢 map→odom），面板会自动拦住同时开

### 3D 建图按钮（2026-11-13 新增，rtabmap 相机三维建图）

2D 建图条下面多了一排 **▲开始3D建图 / ⏹结束并出3D图 / 🗻看3D图**：

- **开始**：**全程约 1~2 分钟**（相机断电硬复位 + 起桥 + 配对），期间车完全别动。
  旧相机的静态 TF 会失联导致配不上对，所以每轮都自动硬复位相机——这是可靠性必需，不是多余动作。
  成功后页面提示「✓ 配对成功」，再开始**慢速**开（≤0.2m/s），一轮**别超 15 分钟**。
- **结束**：自动快照渲染**真彩色**俯视/侧视图（带 1m 网格），地图库存到 `/root/.ros/rtabmap.db`
  **并自动备份一份到 `~/maps/vslam_*.db`**，完成后点「看3D图」浏览器直接看 `rtabmap_3d.png`。
  想在电脑上看可旋转的带贴图 3D 模型：把 `~/maps/vslam_*.db` 拷过去用 RTAB-Map Database Viewer 打开。
- 电量 <10.0V 时开始会被拒绝（10V 是实测欠压分水岭，再低整机重启白干一场）。
- 与 2D 建图、导航互斥，同时只准开一个。
- 相机画面实时预览在 :8888（rosboard）。

## 之前每次重启都会踩的坑（已全部自动处理）

| 症状 | 根因 | 现在的对策 |
|---|---|---|
| `/dev/rrc` `/dev/lidar` 别名消失、ttyUSB 变号 | 无 udev（容器里 udevd 没跑，规则文件不生效） | 脚本按 USB 芯片型号（1a86:7523 雷达 / 1a86:55d4 扩展板）自动识别建别名 |
| 雷达 `SL_RESULT_OPERATION_TIMEOUT` | **USB 自动挂起**把空闲口断电，雷达失电卡死 | 脚本开机即关全部 USB autosuspend；仍失败则自动 `authorized` 断电重插 |
| 雷达第一次启动偶发失败 | 冷启动时序 | 自动重试 3 次 |
| 网页电量显示 0、建图漂移 | ① 底盘驱动**串口接收线程**遇 USB 瞬断直接崩溃（原厂无保护）② `pub_callback` 线程 unpack 到**残缺帧**（<24字节）抛异常死掉，电池/IMU/odom 全停发但进程还活着（相机重启引发 USB 重枚举后常见） | ① 已给 `recv_task` 打补丁 ② 已给全部 `get_*` 加兜底 except（丢帧不杀线程）；出现症状直接 `~/start_robot.sh chassis` |
| 网页电量显示 0 但 `ros2 hz` 正常 | 系统级 FastDDS **SHM 域损坏**（kill -9 残留锁），默认档位收不到本机话题 | web 服务已改用 UDP-only 配方启动（`udp_only.xml`）；手动诊断时也带 `FASTRTPS_DEFAULT_PROFILES_FILE=~/diag_tools/udp_only.xml` |
| AMCL/新节点收不到话题，但 hz 又正常 | `kill -9` 留下 FastDDS `/dev/shm/fastrtps_*` 死段 | 脚本全停后自动清理；**平时别用 `timeout`+ros2 CLI**（会硬杀进程留死段） |
| `ros2 topic list` 空 | daemon 卡死 | 无视即可（hz/echo 不走 daemon），或 `ros2 daemon stop` |
| launch 报 KeyError / 找不到文件 | 环境变量缺失（`need_compile=False LIDAR_TYPE=A1 MACHINE_TYPE=JetAuto DEPTH_CAMERA_TYPE=AstraPlus`） | 脚本内部统一带好 |

## 11-16 大修定则（watchdog v4 + stop 行为变更）

- **DDS Discovery Server 一旦起来就不停**：`stop` 不再杀它，看护**永不**重启它。
  server 重启 = 全体进程重新配对 = 制造断流（11-16 实锤 13h 死循环的引擎）。
- **看护 v4 原则**：连续 2 次探针失败（≥60s 真断流）才动手；动作阶梯 = 先重启底盘
  → 仍断则全量重启（stop+start 顺带清 SHM 治污染）。单次探针失败只记录。
- 诊断断流先跑 `python3 ~/diag_tools/uart_probe.py`（裸串口直测 STM32，
  分清"板子不发/驱动不收/内容坏"，12.45V 那次证明别急着赖电池）。
- 底盘串口帧"校验失败"刷屏 = 串口错位（高频重启底盘的副作用），重启后等它
  自动对齐即可，不是硬件坏。

## 注意事项

- **建图时**：网页点「开始建图」，慢速前进为主；建图期间别跑导航。
- **导航**：`~/start_robot.sh nav`（需已有 ~/maps/main_map.yaml）。它会起导航栈 →
  自动全局搜索初始位姿 → 起 EKF 定位。注意重复结构区域（桌子阵）自动定位可能歧义，
  看 `/tmp/ekf.log` 里 score（>0.35 可信）；不放心就手动 `python3 ~/diag_tools/ekf_loc.py x y yaw°` 重置。
- **发导航目标**：`python3 ~/diag_tools/nav_goal.py x y yaw角度`
- 手动重置定位：`python3 ~/diag_tools/set_pose.py x y yaw角度`
- 诊断工具全在 `~/diag_tools/`，经验记录在 Claude 记忆（jetauto-* 系列）。

## 磁盘与垃圾防复发（11-16 大扫除后立的规矩）

这台车 58G 盘常年 94% 满，垃圾有三个固定来源，定期照单清：

| 垃圾 | 来源 | 处理 |
|---|---|---|
| `~/.ros/log/` 每次 stop/start 攒几十个目录 | launch 历史日志 | 只留最近一天，更早的 `rm -rf`（出事故先考古再删） |
| `/tmp/*.xwd` | 用 xwd 截屏调试遗留 | 直接删 |
| `/tmp/rtabmap_copy.db` `/tmp/vslam_export/` | 渲染/导出临时物 | 直接删，跑 3D 建图会自动重建 |
| `/tmp/.trash_*` | 上次清理的回收站 | 确认没问题就整目录删 |
| `noetic_ws`（238M） | ROS1 源码，容器内零引用 | 可删（删前 grep 一遍引用） |
| 多个 ros2-daemon | ros2 CLI 反复拉起 | 全杀，下次 CLI 自动重建 1 个 |

**不会长垃圾的**：maps/（导航底图）、web_control/img/（3D 成果图库）、
start_robot_v1.sh.bak / robot_watchdog_v1.sh.bak（大修回滚点，动完架构稳定后再删）。

**进程防打架铁则**（11-16 定稿，违反过一次的都在这里）：
1. DDS Discovery Server 起来后**永不停、永不重启** —— 重启它 = 全体进程重新配对 = 制造断流
2. 看护 v4 连续 2 次探针失败才动手，单次失败只记录 —— 别把判定改灵敏
3. 杀进程用 `ps -ef | awk '/模式/ && !/awk/ && !/zsh/'`，**别用裸 pgrep|xargs kill**（会匹配到自己 shell 的 cmdline，自杀 exit 144）
4. watchdog 全部 spawn 点带 `9>&-`（fd 泄漏会把锁传给整棵子进程树）
5. 调试用过的截图/临时文件当天删，别留 /tmp 过夜
