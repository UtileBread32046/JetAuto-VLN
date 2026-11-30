# 几何骨干验收报告（plan-car-01 v2）

> 执行: 车机 agent ｜ 开始: 2026-11-21 19:12 ｜ 持续更新中
> 状态行随阶段推进更新

## 结论一行：建图 [PASS*] · 定位 [未开始] · 导航 [未开始] · CPU 余量 [未测]
*覆盖仅 24m²（快速小环），B-4 全场覆盖待补一圈

---

## 阶段A 环境盘点 — 完成（2026-11-21 19:33）

- DDS 配方固化为 `scripts/rosenv.sh` 标准前缀（NOTES.md 有全文与坑位说明）
- probe.py 探针完成并自证可用（/odom /scan /battery 全部收满自然退出）
- TF 树底盘链齐全，map 帧待 B/C 复验；frames.pdf 在 evidence/
- `/odom` 30.28Hz · `/scan` 14.10Hz · 电量 11.58V 起测
- nav2 全家桶 + slam_toolbox + robot_localization **全部在位**，A5 PASS
- 详见 env-report.md

## 第9节 跨机改造（车机侧）— 完成（2026-11-21 19:38）

- 快照+改造+回滚件：见 NOTES.md「Discovery Server 现状」节
- `-l 127.0.0.1` → `-l 0.0.0.0`，server 重启生效；备份 `start_robot.sh.bak-21-dds` / `dds_watchdog.sh.bak-21-dds`
- 回归 PASS：重启后 /odom 30Hz、battery 11.55V 正常，存量进程无感（客户端两两直连不经过 server）
- 车端实测无防火墙拦截；**PC 侧动作（人类）**：`export ROS_DISCOVERY_SERVER=192.168.31.51:11811` + 同款 udp_only.xml + `ROS_LOCALHOST_ONLY=0`，`ros2 topic list` 见 /scan /map 即 PASS
- 铁律已落实：PC 掉线不影响车端（跨机纯观测通道，车端零依赖）

## 阶段B 建图 — 核心完成（2026-11-21 21:20），B-4 补圈待定

### B1 存档 ✓
- `launch/slam_async.launch.py` + `launch/slam_async_tuned.yaml`（=网页 2D建图按钮同一套，调优参数：map_update_interval 1.0、max_laser_range 8.0、minimum_travel 0.15、resolution 0.05）
- 11-15 A/B 数据：`evidence/slam_ab_11-15_摘录.md`（async 贴墙率 94%/CPU 7.5%/128m² 胜出，cartographer CPU×5 落选）

### B2 路线 ✓（2026-11-21 21:13 网页键盘控实测一圈，快速小环）
- 过程插曲（已定性）：行驶中"飘"= **定位栈(ekf_loc+map_server老图+nav2) 与建图抢 /map、抢 map→odom TF** —— 页面误点导航所致，已杀栈并隔离根因；另：slam 进程两次消失=网页「结束建图」按钮 SIGINT（该按钮设计=先存图再杀，非异常）
- 关键教训（给 PC 端）：**车端存在"第二主人"（server.py 按钮组），agent 手起的长驻 SLAM 进程会被页面按钮合法杀死** —— 后续阶段凡长驻进程优先走 server.py 既有入口，或与人类约定按钮禁区

### B3 判据逐项
| # | 判据 | 结果 | 证据 |
|---|---|---|---|
| B-1 | 回起点墙无重影 <10cm | **PASS** | 重影核心占比 **0.0%**（scripts/map_wall_analysis.py，阈值 3%） |
| B-2 | 墙单条 ≈10cm | **PASS** | 墙厚 93.3% ≤5cm + 6.7% ≤10cm，无更厚 |
| B-3 | 分辨率 0.05 | **PASS** | /map info.resolution=0.05000000074505806（probe.py 实测） |
| B-4 | 覆盖全场地 | **部分** | bbox 12.0×9.8m 但自由区仅 **24m²**、未知 77% —— 本次为快速闭环环，全场覆盖待补 |
- 可视化：`http://192.168.31.51:8090/img/map_check_main.png`（深灰=重影核心，本图无）
- 存图：`maps/test1.pgm/.yaml`（网页按钮存图自动提交为 main_map 导航底图，2026-11-21 21:13:48）；test2 按计划留待不同日补测

### B5 资源
- 快照被双栈污染（evidence/top_slam_mapping_21.txt 抓帧时 nav 栈还在跑），**待干净建图运行时补测**（E 阶段会顺带覆盖）

### B 阶段给 PC 端的初步结论
- slam_toolbox async + 调优参数**可当几何骨干**：闭环重影为零、墙线干净、CPU 预期 ~7.5%（待干净复测）
- ⚠️ B-4 若 PC 认为需要全场覆盖，需人补走一圈（不同日可顺带产出 test2）

## 阶段C 定位 — 未开始

## 阶段D 导航 — 未开始

## 阶段E 共存预算 — 未开始

## 问题与建议 — 待收尾汇总
