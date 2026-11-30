# 计划书 01：几何骨干验收（slam_toolbox 建图 → ekf_loc 定位 → Nav2 导行）【v2】

- 执行环境：Hiwonder JetAuto（**Jetson Orin Nano 4GB**，单线 360° 激光雷达 `/dev/lidar`→ttyUSB1、A1@115200，轮式里程计，麦轮底盘，ROS 2 Humble 容器）
- 预计耗时：2–3 个晚上（A+B 一晚，C+D 一晚，E 半晚）
- 撰写：PC 端 agent（v1 2026-11-18；v2 2026-11-21 依车机侧审阅意见修订）
- 执行：车机 agent（已在容器内）｜收件：第 8 节报告发回 PC 端

## v2 修订记录（相对 v1）

1. **拍板③（建图）**：slam_toolbox async 定案——11-15 A/B 实测胜出（贴墙率 94%、CPU 7.5%、128m²；cartographer CPU 贵 5 倍），已是网页按钮默认。阶段 B 不再"找包"，只做配置存档 + 规定路线验收。
2. **拍板④（定位）**：主验自研 `ekf_loc.py` + `global_loc.py`；AMCL 只做**一次性对照**（同路线同判据），不为它搭长期配置。判定规则见阶段 C。
3. **拍板②（跨机）**：车端 Discovery Server 改监听 0.0.0.0:11811，PC 以 client 加入。硬约束：改动可回滚、**PC 掉线不影响车端任何功能**。
4. **校正⑤**：硬件名 Jetson Orin Nano 4GB（非 Jetson Nano）；删 docker 发现步骤；设备清单、third_party_ros2 的 21 个 launch、save_map.py 均直接用现成的。
5. **附注①**：所有 ros2 CLI 必须带 DDS 配方（`ROS_DISCOVERY_SERVER=127.0.0.1:11811` + udp_only.xml，以 A1 确认的实际配方为准）；频率探针一律用"收 N 条即退"的脚本，**禁用 ros2 topic hz** 等常驻命令。

## 0. 背景与目标（先读这个）

本项目在 JetAuto 上做语义目标探索（"找沙发"这类指令，机器人自主探索并导航到目标）。总体架构 v3 已定：

- **几何骨干 = LiDAR 2D SLAM（slam_toolbox async，已定）**，输出 OccupancyGrid `/map`
- 决策层（frontier 提取/选择、VLM 调用、拓扑记忆）**后续**才上，本次不做
- RTAB-Map 视觉 SLAM 已降为备选，本次不碰

已观测事实：官方建图 demo 能跑，rviz 里地图随机器人移动长大。**但"demo 能跑"≠"能当骨干"**。本计划目的：把 建图→定位→导航 三环逐一验收打通，产出可复现配置和量化证据。

**范围外（明确不做）**：VLM 云端调用、frontier 代码、拓扑记忆、RTAB-Map 修复、任何模型训练。

## 1. 执行纪律（必须遵守）

1. **官方文件只读不改**：厂家镜像里的 launch/参数/config 原样保留；要用的拷贝到自己的目录再改。
2. **我们的工作区**：`~/vln_backbone/`（产出结构见第 7 节）。
3. **DDS 配方**：每条 ros2 CLI 都在配方环境里跑（A1 确认后写入 NOTES.md 作为标准前缀）；裸命令看到"空话题"不代表雷达没起来。
4. **探针必须自然退出**：一切测量脚本收 N 条数据即打印退出；发现卡死常驻命令一律换写法。
5. **每完成一个阶段立即更新 REPORT.md**，防止中断丢进度。
6. **阻塞 40 分钟规则**：卡超 40 分钟，写清卡点后跳下一个独立项。
7. **不要**：换 apt 源、重装系统、升级内核、`rm` 官方目录、大体积 `apt install`。缺什么记什么。
8. **需要人配合的动作**（B2 推车走路线、C 手推车、D4 放纸箱）：执行到该步时**明确喊出"此刻需要人做什么"**，等人就位再动。
9. **安全（写给人类）**：车轮着地测试必须有人看护、场地清空、遥控/急停在手边；导航测试前先确认底盘限速为低速。

## 2. 阶段 A：环境盘点（约 20 分钟，纯只读）

已知项（v2 已确认，直接写进 env-report，不必重查）：Orin Nano 4GB / Humble / 容器内 / 激光 `/dev/lidar`→ttyUSB1（A1@115200）。

仍需盘点：
- **A1 DDS 配方确认**：`ROS_DISCOVERY_SERVER`、udp_only.xml 的实际路径与加载方式 → 写进 NOTES.md 作为"每条命令的标准前缀"；
- **A2 探针脚本**：写 `~/vln_backbone/scripts/probe.py`——订阅任意话题，收 N 条即打印频率并退出，后续频率测量全用它；
- **A3 TF 树**：`ros2 run tf2_tools view_frames`（带配方），确认 map→odom→base→laser 链，frames.pdf 存 evidence/；
- **A4 `/scan` `/odom`**：frame_id、频率（用 probe.py）；
- **A5 nav2 完整性**：`ros2 pkg list | grep nav2`——阶段 D 前提，缺了记录，**不要自行安装**。

产出：`~/vln_backbone/env-report.md` + `NOTES.md`（DDS 配方）+ `scripts/probe.py`。

## 3. 阶段 B：建图验收（slam_toolbox async，1 晚）

### B1 配置存档（不用找包，已定）
- 从 third_party_ros2 的 21 个 launch 中找出 slam_toolbox 建图 launch 及其 config，**原样拷贝**到 `~/vln_backbone/launch/`；
- 11-15 的 A/B 测试数据/参数文件路径收进 `evidence/`（报告直接引用：贴墙率 94%、CPU 7.5%、128m²，cartographer 5×CPU 落选）。

### B2 规定路线建图（需要人推车/遥控）
场地 ≥5m×5m。路线三要素：①沿墙完整一圈回起点（测闭环）；②中间横穿一次；③起点原地 360° 结束。

### B3 判据（全部满足 = PASS）
| # | 判据 | 不满足时 |
|---|---|---|
| B-1 | 回起点处墙无重影，错位 <10cm（5cm 分辨率 ≈2 格） | 拍照存 evidence/，量出错位厘米数 |
| B-2 | 墙为单条 ≈10cm 厚的线，无拖影/破碎 | 同上 |
| B-3 | `--field info` 读 /map 分辨率（期望 0.05，否则记实际值） | 记录 |
| B-4 | 地图覆盖全场地，未知区在外围 | 记录漏建区域 |

### B4 存图
用车上现成 `save_map.py`（TRANSIENT_LOCAL 坑已处理），存 `maps/test1`、`test2`（不同日/不同路线）。
（可选）rosbag 录 `/scan /odom /tf`，磁盘紧张跳过。

### B5 资源记录
建图运行时 top/pidstat 存档 CPU%、内存到 evidence/。

## 4. 阶段 C：定位验收（主验 ekf_loc，AMCL 一次性对照）

分叉已拍板：**主验自研 `ekf_loc.py` + `global_loc.py`**（将来实际要跑的）；**AMCL 只跑一次性对照**，给报告一个独立参照物，不搭长期配置。

### C1 主验 ekf_loc.py（用 maps/test1）
1. 起地图 + ekf_loc.py + global_loc.py；
2. 按 global_loc 流程给初始位姿；
3. **手推车**慢走 1–2m 回原位，rviz 全程看位姿（需人配合）；
4. 参数 dump / 源码默认值记录。

判据（PASS 线）：
- C-1 位姿连续跟踪，无跳变（单次 <10cm / 5°）；
- C-2 推回原位后偏差 <20cm；
- C-3 **必查**：ekf_loc 是否发布 nav2 需要的 **map→odom TF**（阶段 D 直接依赖）；
- C-4 记录 global_loc 全局重定位的触发方式与耗时。

### C2 对照 AMCL（约 30 分钟，一次性）
同一条手推车路线、同 C-1/C-2 判据，跑一遍 AMCL，结果与 C1 并排记录。

### C3 判定规则（写进 REPORT）
- 两套都过 → **骨干定位 = ekf_loc**（自研、报告价值、免维护两套）；
- ekf_loc 挂 / AMCL 过 → 骨干暂用 AMCL 顶上（探索循环不等修复），ekf_loc 进修复清单；
- 都挂 → 停下，报告发回 PC 端再定。

## 5. 阶段 D：导航验收（Nav2，1 晚）——**本计划最重要一环**

> 决策层将来靠"发目标点 → 车走过去 → **程序收到'到达'信号**"驱动探索循环（到点即停→抓帧）。定位用 **C3 判定通过的那套**。

### D1 跑起官方导航
从 third_party_ros2 找导航 launch，拷贝存档。记录：controller/planner 插件、costmap 分辨率与尺寸、**底盘限速参数**。

### D2 验收动作（rviz "2D Goal Pose" 或命令行；D4 需人放纸箱）
| # | 目标 | 通过线 |
|---|---|---|
| D-1 | 近距 goal（<1m） | 到达，停车点距目标 <15cm，无碰撞 |
| D-2 | 中距 goal（2–3m，需转向） | 同上，记录用时 |
| D-3 | 远距/跨房间 goal | 到达或合理失败（记录行为） |
| D-4 | 障碍：路中放纸箱 | 绕开或停住不撞（记录是哪种、哪个插件负责） |

### D3 到达信号的程序化获取（必须确认 + 最小示例）
- 确认 action（期望 `/navigate_to_pose`，nav2_msgs/action/NavigateToPose），status 含义记录；
- 写 ≤50 行 `scripts/send_goal.py`：发目标 → 阻塞等结果 → 打印 SUCCEEDED/FAILED + 终点误差。**这是将来 ③"导航到观察位"模块的雏形**。

## 6. 阶段 E：共存预算（半小时）

定位+导航全栈同跑：整机 CPU%、内存、节点排名。评估决策层余量（期望 ≥25%，不足只记录不调优）。

## 7. 交付物清单

```
~/vln_backbone/
├── NOTES.md                 # DDS 配方等执行附注（车机侧维护）
├── env-report.md            # 阶段 A
├── REPORT.md                # 总报告（第 8 节模板，随时更新）
├── launch/                  # 拷出的建图/定位/导航 launch+config（原样）
├── params/                  # 各节点参数 dump
├── maps/                    # test1/test2 (.pgm/.yaml)
├── scripts/probe.py         # 收 N 条即退的频率探针
├── scripts/send_goal.py     # 最小导航客户端
└── evidence/                # A/B 数据、截图、frames.pdf、top 输出、（可选）rosbag
```

## 8. 汇报模板（REPORT.md 用这个格式）

```markdown
# 几何骨干验收报告
## 结论一行：建图 [PASS/FAIL] · 定位 [ekf_loc/AMCL] [PASS/FAIL] · 导航 [PASS/FAIL] · CPU 余量 [xx%]
## 阶段B 建图
- launch/config 路径；B-1..B-4 逐项 [PASS/FAIL] + 证据文件 + 数值
## 阶段C 定位
- ekf_loc 与 AMCL 并排结果；C-1..C-4；C3 判定：骨干用哪套、为什么
## 阶段D 导航
- D-1..D-4 逐项 + 限速值 + 到达信号接口（action 名、状态含义）
## 阶段E
- CPU/内存数字
## 问题与建议
- 卡点列表（命令、报错、卡了多久、跳到哪）
- 给 PC 端三个答案：① 建图最终参数 ② 导航到达接口长什么样 ③ 还缺什么
```

## 9. 附：PC↔车 跨机观测（拍板②：Discovery Server 扩监听）

架构决定：车端 Discovery Server 从 127.0.0.1 改监听 **0.0.0.0:11811**，PC 以 discovery server client 加入。

车机侧（可回滚是硬要求）：
1. 快照当前 discovery server 启动方式（命令/服务单元）进 NOTES.md；
2. 改监听 0.0.0.0（127.0.0.1 既有连接不受影响）；
3. 回归验证：车端进程互相可见性不变 + 复测一条 B/C 判据。

PC 侧（人类执行）：
1. `export ROS_DISCOVERY_SERVER=<车IP>:11811`（+向车机要同款 udp_only 约束）；
2. PC `ros2 topic list` 能看到 `/scan` `/map` = PASS；rviz2 加 Map + LaserScan 远程围观；
3. 铁律：**PC 掉线不得影响车端任何功能**——跨机只是观测通道，永远不做车端依赖。

降级方案（仅当 discovery server 跨 WiFi 不稳时试，试完记录）：两侧改多播发现（同 ROS_DOMAIN_ID、关 ROS_LOCALHOST_ONLY、防火墙放行 UDP）。
