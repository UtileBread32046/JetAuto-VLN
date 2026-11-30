# 计划书 01：几何骨干验收（LiDAR 2D SLAM → AMCL → Nav2）

- 执行环境：Hiwonder JetAuto（Jetson Nano 4GB，单线 360° 激光雷达，轮式里程计，麦轮底盘，ROS 2 容器）
- 预计耗时：2–3 个晚上（阶段 A+B 一晚，C+D 一晚，E 半晚）
- 撰写：PC 端 agent（2026-11-18）｜执行：车机 agent｜收件：把第 8 节报告发回给 PC 端

## 0. 背景与目标（先读这个）

本项目在 JetAuto 上做语义目标探索（"找沙发"这类指令，机器人自主探索并导航到目标）。总体架构 v3 已定：

- **几何骨干 = LiDAR 2D SLAM**（gmapping / cartographer / slam_toolbox，以车上现成的为准），输出 OccupancyGrid `/map`
- 决策层（frontier 提取/选择、VLM 调用、拓扑记忆）**后续**才上，本次不做
- RTAB-Map 视觉 SLAM 已降为备选，本次不碰

已观测事实：官方建图 demo 能跑，rviz 里能看到地图随机器人移动长大（白色空闲区扩张、激光射线清空轨迹）。**但"demo 能跑"≠"能当骨干"**。本计划的全部目的：把 建图→定位→导航 三环逐一验收打通，产出可复现的配置和量化证据。

**范围外（明确不做）**：VLM 云端调用、frontier 代码、拓扑记忆、RTAB-Map 修复、任何模型训练。

## 1. 执行纪律（必须遵守）

1. **官方文件只读不改**：厂家镜像里的 launch/参数/config 一律原样保留；我们要用的拷贝到自己的目录再改。
2. **我们的工作区**：`~/vln_backbone/`（下文所有产出放这里，目录结构见第 7 节）。
3. **每完成一个阶段立即更新报告文件**（第 8 节模板），防止中途中断丢进度。
4. **阻塞 40 分钟规则**：任何一步卡超过 40 分钟，写清卡点后跳到下一个独立项，不要恋战。
5. **不要**：换 apt 源、重装系统、升级内核、`rm` 官方目录、大体积 `apt install`。缺什么就记录什么。
6. **安全（写给人类）**：车轮着地测试时必须有人看护、场地清空、遥控器/急停在手边；导航测试前先把底盘最大限速参数找出来并确认为低速。

## 2. 阶段 A：环境盘点（约 30 分钟，纯只读）

目的：搞清楚这台车"有什么"，后续一切判断的基准。全部命令在 ROS 2 容器内执行。

```bash
# A1 容器与发行版
sudo docker ps                     # 找到官方容器名
sudo docker exec -it <容器名> bash
echo $ROS_DISTRO                   # foxy / humble / galactic？

# A2 关键包
ros2 pkg list | grep -iE "slam|gmapping|cartographer|nav2|amcl|map_server|teb"

# A3 话题与频率（需先按官方方式把底盘+激光跑起来）
ros2 topic list
ros2 topic hz /scan                # 记录数值（正常 5–12 Hz）
ros2 topic echo /scan --once | head -20   # frame_id 是什么？range 范围？
ros2 topic hz /odom                # 轮式里程计有没有、多少 Hz

# A4 TF 树
ros2 run tf2_tools view_frames     # 生成 frames.pdf，确认 map→odom→base_footprint→laser 链
cp frames.pdf ~/vln_backbone/evidence/

# A5 传感器设备
ls -l /dev/ttyUSB* /dev/video*     # 记录存在哪些设备
```

**产出**：`~/vln_backbone/env-report.md`，内容含：ROS 发行版、容器名、SLAM/导航相关包清单（有/无逐项列）、`/scan` 与 `/odom` 的频率和 frame_id、TF 树描述、激光雷达型号推断。

**关键判定**：`nav2` 相关包是否齐全？若官方镜像只带了建图没带导航，记录下来（阶段 D 前需人工决定装不装，不要自行安装）。

## 3. 阶段 B：建图验收（1 晚）

### B1 找到并跑起官方建图
- 定位官方建图入口：app 一键建图背后是哪个 launch？在容器里找：
```bash
find / -name "*.launch.py" 2>/dev/null | grep -iE "slam|map|cartographer|gmapping" | head -20
find / -name "*.launch" 2>/dev/null | grep -iE "slam|map" | head -20
ros2 node list                     # 建图跑起来后看节点名（这就是"是谁在建图"的答案）
```
- 用官方方式建图。**把找到的 launch 和其引用的 config 全部拷贝**到 `~/vln_backbone/launch/`（保持目录结构），并记录：SLAM 算法名、关键参数（地图分辨率、里程计来源、loop closure 相关）。

### B2 规定路线建图（质量验收）
场地：选一个 ≥5m×5m 的房间或走廊环线。路线**必须包含**：
1. 沿墙完整一圈回到起点（测闭环）；
2. 中间横穿一次（测重定位一致性）；
3. 起点原地转 360° 结束。

### B3 判据（全部满足 = PASS）
| # | 判据 | 不满足时的记录 |
|---|---|---|
| B-1 | 回到起点处**墙无重影**，错位 < 10cm（5cm 分辨率下 ≈ 2 格） | 拍照存 `evidence/`，量出错位厘米数 |
| B-2 | 墙为**单条 ≈10cm 厚的线**，无拖影/破碎 | 同上 |
| B-3 | `ros2 topic echo /map --field info --once`：记录 resolution（期望 0.05，若不是记录实际值） | 记录实际值 |
| B-4 | 地图覆盖全场地，未知区(灰)在外围 | 记录漏建区域 |

### B4 存图
```bash
ros2 run nav2_map_server map_saver_cli -f ~/vln_backbone/maps/test1
# 产出 test1.pgm + test1.yaml；换一天/换路线再存一张 test2
```
（可选）`ros2 bag record /scan /odom /tf -o ~/vln_backbone/evidence/bag_test1 --max-bag-size 2000000000`，磁盘紧张就跳过。

### B5 资源记录
建图运行时：`top -b -n 1 | head -30` 或 `pidstat 5 3`，记录 SLAM 节点 CPU%、整机 CPU%、内存。存 `evidence/`。

## 4. 阶段 C：定位验收（AMCL，约 1 小时）

目的：证明"地图冻结后，车知道自己在哪"。用 B 存的图 + 官方导航/定位 demo（多数厂家镜像带；若没有，手写一个最小 launch：map_server + amcl，参数抄官方文件）。

```bash
# 记录实际生效的参数
ros2 param dump /amcl > ~/vln_backbone/params/amcl_dump.yaml
```

**验收动作**：
1. 启动 map_server + AMCL，加载 test1 地图；
2. 设初始位姿（rviz "2D Pose Estimate" 或 `ros2 topic pub /initialpose ...`）；
3. **手推车**慢走 1–2m 再回原位，全程看 rviz 中位姿。

**判据（PASS 线）**：
- C-1 位姿连续跟踪，无跳变（单次跳变 < 10cm/5°）；
- C-2 推回原位后，显示位姿与实际偏差 < 20cm；
- C-3 记录 AMCL 用到的 odom topic 与 scan topic、`set_initial_pose` 相关参数。

## 5. 阶段 D：导航验收（Nav2，1 晚）——**本计划最重要的一环**

> 决策层将来要靠"发一个目标点 → 车走过去 → **程序能收到'到达'信号**"来驱动探索循环（到点即停→抓帧）。所以 D 不只要"车会走"，还必须确认**程序接口**。

### D1 跑起官方导航
找官方导航 demo/launch（关键词 `nav`、`navigate`），拷贝到 `~/vln_backbone/launch/`。记录：controller / planner 插件名（DWB？Regulated Pure Pursuit？SMAC？）、local_costmap 分辨率与尺寸、速度上限参数。

### D2 验收动作（rviz "2D Goal Pose" 或命令行）
| # | 目标 | 通过线 |
|---|---|---|
| D-1 | 近距离 goal（< 1m） | 到达，停车点距目标 < 15cm，无碰撞 |
| D-2 | 中距离 goal（2–3m，需转向） | 同上，记录用时 |
| D-3 | 远距离/跨房间 goal | 到达或合理失败（记录失败时的行为） |
| D-4 | **障碍测试**：路中放纸箱 | 绕开或停止不撞（记录是哪种行为、由哪个插件负责） |

### D3 到达信号的程序化获取（必须确认并写成最小示例）
```bash
# 方式一：action 客户端（首选）
ros2 action list                      # 期望看到 /navigate_to_pose
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {...}}"
# 观察返回的 status：SUCCEEDED 才算到达

# 方式二：订阅 /goal_status 或 nav2 生命周期话题
```
写一个 ≤50 行的 Python 最小节点存 `~/vln_backbone/scripts/send_goal.py`：发目标 → 阻塞等结果 → 打印 SUCCEEDED/FAILED + 终点误差。**这个脚本就是将来 ③"导航到观察位"模块的雏形。**

## 6. 阶段 E：共存预算（半小时）

SLAM（或 AMCL+Nav2）全栈同跑时记录：整机 CPU%、内存占用、各节点排名。目的：评估决策层上机后还剩多少余量（期望余量 ≥ 25%，不足也只记录不调优）。

## 7. 交付物清单

```
~/vln_backbone/
├── env-report.md            # 阶段 A
├── REPORT.md                # 总报告（第 8 节模板，随时更新）
├── launch/                  # 从官方拷出的建图/定位/导航 launch+config（原样）
├── params/                  # 各节点 param dump
├── maps/                    # test1/test2 (.pgm/.yaml)
├── scripts/send_goal.py     # D3 的最小导航客户端
└── evidence/                # 截图、frames.pdf、top 输出、（可选）rosbag
```

## 8. 汇报模板（REPORT.md 用这个格式）

```markdown
# 几何骨干验收报告
## 结论一行：建图 [PASS/FAIL] · 定位 [PASS/FAIL] · 导航 [PASS/FAIL] · CPU 余量 [xx%]
## 阶段B 建图
- SLAM 算法与 launch 路径：
- B-1..B-4 逐项：[PASS/FAIL] + 证据文件名 + 数值
## 阶段C 定位
- C-1..C-3 逐项 + amcl 关键参数摘要
## 阶段D 导航
- D-1..D-4 逐项 + 速度上限 + 到达信号接口结论（action 名、状态含义）
## 阶段E
- CPU/内存数字
## 问题与建议
- 卡点列表（什么命令、什么报错、卡了多久、跳到了哪）
- 给 PC 端的三个答案：① 用哪个 SLAM 包 ② 导航接口长什么样 ③ 还缺什么
```

## 9. 附：PC 侧配合项（人类执行，可与阶段 B 同时做）

1. PC（WSL2 Ubuntu + rviz2 已装好）与车同网段；
2. 两侧统一 `export ROS_DOMAIN_ID=<同一个数>`（写入各自 ~/.bashrc）；
3. PC 上 `ros2 topic list` 能看到车的 `/scan` `/map` = DDS 验收 PASS，rviz2 加 Map + LaserScan 显示即可远程围观；
4. 若互相看不到：先互 ping，再查 `ROS_LOCALHOST_ONLY=0`、防火墙 UDP 35100-36000 放行。
