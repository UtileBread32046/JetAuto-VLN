<div align="center">

# 🤖 JetAuto 全自主建图导航机器人

**JetAuto Autonomous Mapping & Navigation Robot**

![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?logo=ros&logoColor=white)
![Platform](https://img.shields.io/badge/Jetson_Orin_Nano-4GB-76B900?logo=nvidia&logoColor=white)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![Status](https://img.shields.io/badge/Version-v1.5-success)
![Camera](https://img.shields.io/badge/3D_深度相机-AstraProPlus-FF6F00)

**🇨🇳 基于 Jetson Orin Nano 的全自主探索建图 + 记忆导航机器人。网页前端一键控制，frontier 算法自主探索建图，足迹记忆持久化，点图导航，3D 深度相机实时点云。**
<br>
**🇬🇧 A fully autonomous mapping & navigation robot on Jetson Orin Nano. Web-based console, frontier-exploration SLAM, persistent spatial memory, click-to-navigate, and real-time 3D point cloud from a depth camera.**

</div>

---

## 📸 实拍 Real Photos

<div align="center">
<table>
<tr>
<td align="center"><img src="docs/photos/v_front.jpg" width="280"/><br><sub>整车正面 Front View</sub></td>
<td align="center"><img src="docs/photos/v_top.jpg" width="280"/><br><sub>顶部传感器 Top Sensors</sub></td>
<td align="center"><img src="docs/photos/v_side.jpg" width="280"/><br><sub>侧面 Side View</sub></td>
</tr>
</table>
</div>

---

## ✨ 核心功能 Core Features

### 🖥️ 网页前端控制台 Web Console
**🇨🇳** 浏览器打开即用（零客户端安装）：WebSocket 键盘遥控、2D/3D 建图开关、点图导航、服务面板自愈、实时电量/位姿回传。
**🇬🇧** Zero-install browser console: WebSocket teleop, 2D/3D mapping toggles, click-to-navigate, self-healing service panel, live battery & pose telemetry.

### 🗺️ 自主建图 + 记忆导航 Autonomous Mapping & Memory Navigation
**🇨🇳** slam_toolbox frontier 自主探索：边界聚簇评分 → nav2 避障前往 → 足迹记忆（世界坐标网格，跨会话持久化）→ 探索完成自动返回原点存图。配套玻璃鬼影滤波、连通域边界过滤、围困脱困、电量护栏。
**🇬🇧** slam_toolbox frontier exploration: frontier clustering → nav2 planning → persistent footprint memory (world-grid, survives restarts) → auto return-to-origin & map saving. Includes glass-ghost filtering, connectivity-based frontier pruning, trap-escape maneuvers, and battery guards.

### 🧊 3D 深度相机点云 3D Depth Point Cloud
**🇨🇳** AstraProPlus 深度相机 RTAB-VSLAM 三维建图，实时点云 3D 查看器（浏览器零依赖渲染），相机信息打戳同步。
**🇬🇧** RTAB-VSLAM 3D mapping with AstraProPlus depth camera, real-time zero-dependency browser point-cloud viewer, and timestamp-synchronized camera info.

---

## 🏗️ 项目结构 Project Structure

```
📦 JetAuto
├── 🌐 web_control/        # 网页控制台 Web console (server.py + index.html + view3d)
├── 🧠 diag_tools/         # 探索/定位/诊断工具集 Exploration & diagnosis toolkit
│   ├── explorer2.py       #   frontier 自主探索器 (含脱困/电量护栏/回原点)
│   ├── ekf_loc.py         #   EKF 定位 (扫描匹配 + 融合跟踪)
│   ├── mcl_loc.py         #   蒙特卡洛全局定位 (21万假设全图搜索)
│   ├── map_stabilizer.py  #   固定尺寸地图稳定器 (根治 costmap resize 崩溃)
│   ├── escape_home.py     #   反射式回家兜底 (scan 避障直控)
│   └── ...
├── 🚀 start_robot.sh      # 一键启动 (底盘/雷达/web/nav 全自动 + 子命令)
├── 📦 ros2_ws/src/        # ROS2 工作空间源码 (driver/controller/peripherals/...)
├── 🔧 third_party/src/    # 第三方驱动源码 Vendor drivers (sllidar/ Orbbec ...)
├── 🗺️ maps/               # 栅格地图 + 空间记忆 OccupancyGrid maps + spatial memory
├── 🖼️ docs/photos/        # 整车实拍 Real photos
├── 🎬 share_arm_pc/       # 出厂动作组 Factory action groups
├── 📚 vln_backbone/       # 视觉语言导航骨干 VLN backbone
└── 📄 README_启动.md      # 启动手册 Boot manual (中文)
```

---

## ⚙️ 环境 Environment

| 组件 Component | 规格 Spec |
|---|---|
| 主板 Board | Jetson Orin Nano 4GB · Ubuntu 22.04 (Docker) |
| 系统 System | ROS2 Humble · CycloneDDS · Python 3.10 |
| 底盘 Chassis | JetAuto (mini STM32F407, FreeRTOS 电机 PID) |
| 雷达 LiDAR | RPLIDAR A1 (量程滤波 4m, 抗玻璃鬼影) |
| 深度相机 Depth Cam | Orbbec AstraProPlus (UVC) |
| 电池 Battery | 11.1V 6000mAh LiPo |
| 交互 Interaction | 网页 WebSocket 控制台 (端口 8090) |

---

## 🚀 快速开始 Quick Start

```bash
# 一键启动 (底盘+雷达+网页控制台) One-shot boot
bash start_robot.sh

# 常用子命令 Sub-commands
bash start_robot.sh nav        # 定位导航模式 (MCL自动定位) Localization mode
bash start_robot.sh nav-stop   # 停导航
bash start_robot.sh status     # 看服务状态
```

浏览器打开 `http://<机器人IP>:8090` → 键盘遥控 / 2D建图 / 3D建图 / 点图导航。
Open `http://<robot-ip>:8090` in your browser → teleop / 2D map / 3D map / click-to-navigate.

**自主探索 Autonomous exploration:**
```bash
bash diag_tools/explore_run.sh   # 全流程: 建图→探索→自动回原点→存图
```

---

## 🏆 v1.0 版本成果 What's in v1.0

- ✅ **网页前端控制台** — 键盘遥控 / 建图 / 点图导航 / 服务自愈面板 / 实时遥测
- ✅ **自主建图 + 记忆导航** — frontier 探索器 + 世界坐标足迹记忆（跨会话持久）+ 自动回原点存图
- ✅ **3D 深度相机点云** — RTAB-VSLAM 实时三维建图 + 浏览器零依赖点云查看器
- ✅ **玻璃鬼影滤波** — 雷达量程收紧 4m，根治穿透玻璃假墙导致的建图崩坏与定位分裂
- ✅ **地图稳定器** — 固定尺寸中间图，根治 nav2 costmap 动态 resize 段错误
- ✅ **纯流水线导航 BT** — 移除恢复循环，探索场景零崩溃
- ✅ **围困脱困算法** — ABORT 风暴识别 + 转 180° 倒车脱困 + 0.5m 网格黑名单
- ✅ **反射式回家兜底** — nav2 失效时 scan 直控返航
- ✅ **三合一健康看护** — odom/imu/web/DDS/USB 自动自愈

---

## 🔧 v1.5 运行加固 Runtime Hardening

- ✅ **底层资源单一所有者** — `/dev/rrc` 只由底盘控制器持有，最终速度统一经过 `controller/cmd_vel_mux`。 / **Single low-level owners** — `/dev/rrc` has one chassis owner and final velocity goes through `controller/cmd_vel_mux`.
- ✅ **损坏电机隔离** — 当前损坏的电机 ID 1 在运动学和串口边界保持零速，避免拖垮其余轮子。 / **Failed motor isolation** — Motor ID 1 remains at zero at the kinematics and serial boundaries so the other wheels can run.
- ✅ **驱动和恢复加固** — 串口、舵机、相机、雷达和网页健康检查增加了退出保护、真实数据流检查和恢复冷却。 / **Driver and recovery hardening** — Serial, servo, camera, LiDAR, and web checks now use guarded shutdown, real data-flow probes, and recovery cooldowns.
- ✅ **运行环境统一** — ROS 2 运行链统一使用 CycloneDDS，并保留原有网页控制、建图、导航和点云功能。 / **Unified runtime** — The ROS 2 runtime uses CycloneDDS while retaining the original web control, mapping, navigation, and point-cloud features.

## 📄 许可 License

教学与实验用途，仅供学习交流。For educational & experimental use only.
