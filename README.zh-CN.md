<div align="center">

# 🤖 JetAuto-VLN — 视觉语言导航机器人

[![ROS2](https://img.shields.io/badge/ROS2-Humble-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/humble/)
[![Platform](https://img.shields.io/badge/Jetson_Orin_Nano-4GB-76B900?logo=nvidia&logoColor=white)](https://www.nvidia.com/en-us/autonomous-machines-robotics/embedded-systems/jetson-orin/)
[![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![Version](https://img.shields.io/badge/里程碑-几何骨干v1.0-success)](https://github.com/UtileBread32046/JetAuto-VLN/releases/tag/v1.0)
[![Depth Cam](https://img.shields.io/badge/深度相机-AstraProPlus-FF6F00)](https://www.orbbec.com/)

**目标：给机器人一句自然语言指令（"去找沙发"），让它自主探索、语义理解、导航到目标——跑在 Jetson Orin Nano 上的视觉语言导航系统。**

**[English](README.md)** | **简体中文**

<img src="docs/photos/v_front.jpg" width="420" alt="JetAuto 正面实拍"/>

</div>

---

## 📸 整车实拍

<div align="center">

### 整车 Vehicle

<table>
<tr>
<td align="center"><img src="docs/photos/v_front.jpg" width="270"/><br><sub>正面</sub></td>
<td align="center"><img src="docs/photos/v_back.jpg" width="270"/><br><sub>背面</sub></td>
<td align="center"><img src="docs/photos/v_side.jpg" width="270"/><br><sub>侧面</sub></td>
<td align="center"><img src="docs/photos/v_top.jpg" width="270"/><br><sub>顶部 (A1 雷达 + AstraProPlus)</sub></td>
</tr>
</table>

### 平台细节 Platform Details

<table>
<tr>
<td align="center"><img src="docs/photos/p_front.jpg" width="270"/><br><sub>正面</sub></td>
<td align="center"><img src="docs/photos/p_side.jpg" width="270"/><br><sub>侧面</sub></td>
<td align="center"><img src="docs/photos/p_back.jpg" width="270"/><br><sub>背面</sub></td>
<td align="center"><img src="docs/photos/p_top.jpg" width="270"/><br><sub>顶部</sub></td>
</tr>
</table>

</div>

---

## 🗺️ 路线图

```
VLN 系统总体架构 v3
│
├── ✅ v1.0 几何骨干（本里程碑，已交付）
│      LiDAR SLAM 建图 → EKF/MCL 定位 → Nav2 导航
│      + frontier 自主探索 + 足迹记忆持久化
│      + 网页控制台 + 3D 深度点云
│
├── 🔜 决策层（下一里程碑）
│      语义边界选择 · VLM 云端调用 · 拓扑记忆
│      "找沙发" → 理解 → 探索 → 识别 → 到达
│
└── 🔜 集成
        语言指令解析 → 语义目标锚定 → VLN 端到端
```

---

## ✨ v1.0 — 几何骨干（已交付）

### 🖥️ 网页前端控制台
浏览器打开即用（零客户端安装），WebSocket 通信：键盘遥控、2D/3D 建图开关、地图上点图导航、服务面板自动自愈、电量与位姿实时回传。

### 🗺️ 自主建图 + 记忆导航
`slam_toolbox` frontier 自主探索：边界簇聚评分 → nav2 规划避障前往 → 车走过的每个格子记入**世界坐标足迹记忆**（重启不丢）。探索完成后自动返回原点并存图。针对真实实验室环境加固：玻璃鬼影滤波、连通域边界剪枝、围困脱困动作、电量护栏。

### 🧊 3D 深度相机点云
Orbbec AstraProPlus 深度相机 + RTAB-VSLAM 三维建图，浏览器零依赖实时点云查看器。

<details>
<summary><b>📦 v1.0 完整实战修复清单</b></summary>

- ✅ **玻璃鬼影滤波** — 雷达量程收紧 4m，根治穿透玻璃假墙导致的建图崩坏与定位分裂
- ✅ **地图稳定器** — 固定尺寸中间图，根治 nav2 costmap 动态 resize 段错误
- ✅ **纯流水线导航 BT** — 移除恢复循环，探索场景零控制器崩溃
- ✅ **围困脱困算法** — ABORT 风暴识别 + 转 180° 倒车脱困 + 0.5m 网格黑名单
- ✅ **反射式回家兜底** — nav2 失效时 scan 直控返航
- ✅ **三合一健康看护** — odom / IMU / web / DDS / USB 自动自愈

</details>

---

## 🏗️ 项目结构

```
📦 JetAuto-VLN
├── 🌐 web_control/       # 网页控制台 (server.py + index.html + 3D 查看器)
├── 🧠 diag_tools/        # 探索、定位与诊断工具集
│   ├── explorer2.py      #   frontier 自主探索器 (脱困/电量护栏/自动回原点)
│   ├── ekf_loc.py        #   EKF 定位 (扫描匹配 + 融合跟踪)
│   ├── mcl_loc.py        #   蒙特卡洛全局定位 (21 万假设全图搜索)
│   ├── map_stabilizer.py #   固定尺寸地图稳定器 (根治 costmap resize 段错误)
│   ├── escape_home.py    #   反射式回家兜底 (scan 直控)
│   └── ...
├── 🚀 start_robot.sh     # 一键启动 (底盘/雷达/网页/导航, 支持子命令)
├── 📦 ros2_ws/src/       # ROS2 工作空间源码 (driver / controller / peripherals / ...)
├── 🔧 third_party/src/   # 第三方驱动源码 (sllidar, Orbbec, YDLidar-SDK)
├── 🗺️ maps/              # 栅格地图 + 空间记忆
├── 🖼️ docs/photos/       # 整车实拍
├── 📚 vln_backbone/      # VLN 几何骨干计划书/报告/证据
├── 🎬 share_arm_pc/      # 出厂动作组
└── 📄 README_启动.md     # 启动手册
```

---

## ⚙️ 硬件与环境

| 组件 | 规格 |
|---|---|
| 主板 | Jetson Orin Nano 4GB · Ubuntu 22.04 (Docker) |
| 系统 | ROS2 Humble · CycloneDDS · Python 3.10 |
| 底盘 | JetAuto (mini STM32F407, FreeRTOS 电机 PID) |
| 雷达 | RPLIDAR A1 (量程滤波 4m, 抗玻璃鬼影) |
| 深度相机 | Orbbec AstraProPlus (UVC) |
| 电池 | 11.1V 6000mAh LiPo |
| 交互 | 网页 WebSocket 控制台 (端口 8090) |

---

## 🚀 快速开始

```bash
# 一键启动 (底盘 + 雷达 + 网页控制台)
bash start_robot.sh

# 子命令
bash start_robot.sh nav        # 定位导航模式 (MCL 自动定位) + 点图导航
bash start_robot.sh nav-stop   # 停导航
bash start_robot.sh status     # 服务状态
```

浏览器打开 `http://<机器人IP>:8090` → 键盘遥控 / 2D 建图 / 3D 建图 / 点图导航。

**自主探索：**
```bash
bash diag_tools/explore_run.sh   # 全流程: 建图 → 探索 → 自动回原点 → 存图
```

---

<div align="center">

**[English](README.md)** | **简体中文**

*仅供学习交流使用。*

</div>
