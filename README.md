<div align="center">

# 🤖 JetAuto — Autonomous Mapping & Navigation Robot

[![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/Jetson_Orin_Nano-4GB-76B900?logo=nvidia&logoColor=white)](https://www.nvidia.com/en-us/autonomous-machines-robotics/embedded-systems/jetson-orin/)
[![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Version](https://img.shields.io/badge/Version-v1.0-success)](https://github.com/UtileBread32046/JetAuto-VLN/releases/tag/v1.0)
[![Depth Cam](https://img.shields.io/badge/Depth_Cam-AstraProPlus-FF6F00)](https://www.orbbec.com/)

**Fully autonomous frontier-exploration mapping, persistent spatial memory, click-to-navigate,
and real-time 3D point cloud — all driven from a zero-install web console.**

**English** | **[简体中文](README.zh-CN.md)**

<img src="docs/photos/v_front.jpg" width="420" alt="JetAuto front view"/>

</div>

---

## ✨ Core Features

### 🖥️ Web Console
Zero-install browser console over WebSocket: keyboard teleop, 2D/3D mapping toggles,
click-to-navigate on the live map, a self-healing service panel, and real-time battery & pose telemetry.

### 🗺️ Autonomous Mapping + Memory Navigation
`slam_toolbox` frontier exploration: frontier clusters are scored, nav2 plans an obstacle-aware
path to each, and every visited cell is stamped into a **world-coordinate footprint memory** that
survives restarts. When exploration finishes, the robot drives back to its origin and saves the map
automatically. Hardened for a real lab: glass-ghost LiDAR filtering, connectivity-based frontier
pruning, trap-escape maneuvers, and battery guards.

### 🧊 3D Depth Point Cloud
RTAB-VSLAM 3D mapping with an Orbbec AstraProPlus depth camera and a real-time,
zero-dependency browser point-cloud viewer.

---

## 🏆 What's in v1.0

- ✅ **Web console** — teleop / 2D·3D mapping / click-to-navigate / self-healing services / live telemetry
- ✅ **Autonomous mapping + memory navigation** — frontier explorer + persistent footprint memory + auto return-to-origin
- ✅ **3D depth point cloud** — RTAB-VSLAM + browser viewer
- ✅ **Glass-ghost LiDAR filtering** — range capped at 4 m; fixes phantom walls that broke mapping and split localization
- ✅ **Map stabilizer** — fixed-size intermediate map; eliminates nav2 costmap-resize segfaults
- ✅ **Recovery-free navigation BT** — pure pipeline; zero controller crashes in exploration
- ✅ **Trap-escape algorithm** — ABORT-storm detection + 180° spin-back-out + 0.5 m grid blacklist
- ✅ **Reflective homing fallback** — scan-driven direct-control return when nav2 is unusable
- ✅ **Triple watchdog** — odom / IMU / web / DDS / USB auto-healing

---

## 🏗️ Project Layout

```
📦 JetAuto-VLN
├── 🌐 web_control/       # Web console (server.py + index.html + 3D viewer)
├── 🧠 diag_tools/        # Exploration, localization & diagnosis toolkit
│   ├── explorer2.py      #   Frontier explorer (escape moves, battery guards, return-to-origin)
│   ├── ekf_loc.py        #   EKF localization (scan matching + fused tracking)
│   ├── mcl_loc.py        #   Monte-Carlo global localization (213k hypotheses)
│   ├── map_stabilizer.py #   Fixed-size map stabilizer (kills costmap-resize segfaults)
│   ├── escape_home.py    #   Reflective homing fallback (direct scan-driven control)
│   └── ...
├── 🚀 start_robot.sh     # One-shot boot (chassis + LiDAR + web + nav, sub-commands)
├── 📦 ros2_ws/src/       # ROS2 workspace sources (driver / controller / peripherals / ...)
├── 🔧 third_party/src/   # Vendor driver sources (sllidar, Orbbec, YDLidar-SDK)
├── 🗺️ maps/              # OccupancyGrid maps + spatial memory
├── 🖼️ docs/photos/       # Real photos
├── 🎬 share_arm_pc/      # Factory action groups
├── 📚 vln_backbone/      # Vision-Language-Navigation backbone
└── 📄 docs/README_启动.md # Boot manual (中文)
```

---

## ⚙️ Hardware & Environment

| Component | Spec |
|---|---|
| Board | Jetson Orin Nano 4GB · Ubuntu 22.04 (Docker) |
| System | ROS2 Humble · CycloneDDS · Python 3.10 |
| Chassis | JetAuto (mini STM32F407, FreeRTOS motor PID) |
| LiDAR | RPLIDAR A1 (range-filtered to 4 m, glass-ghost proof) |
| Depth Camera | Orbbec AstraProPlus (UVC) |
| Battery | 11.1 V 6000 mAh LiPo |
| Interface | Web WebSocket console (port 8090) |

---

## 🚀 Quick Start

```bash
# One-shot boot (chassis + LiDAR + web console)
bash start_robot.sh

# Sub-commands
bash start_robot.sh nav        # Localization mode (auto MCL) + click-to-navigate
bash start_robot.sh nav-stop   # Stop navigation
bash start_robot.sh status     # Service status
```

Open `http://<robot-ip>:8090` in a browser → teleop / 2D map / 3D map / click-to-navigate.

**Autonomous exploration:**
```bash
bash diag_tools/explore_run.sh   # Full pipeline: map → explore → return to origin → save
```

---

<div align="center">

**English** | **[简体中文](README.zh-CN.md)**

*For educational & experimental use only.*

</div>
