# JetAuto 模块依赖拓扑图 (11-26 生成)
# 用途: 改任何模块前先查这张图 — 顺着箭头找到所有"应该跟着改/会被牵连"的地方
# 规则: A → B 表示 A 的输出是 B 的输入; 改 A 的接口/语义时, 顺着箭头检查下游

## 总览: 一辆车 = 定位层 + 通信层 + 控制层 + 感知层 + 界面层

```
┌─────────────── 通信层 (DDS) ───────────────┐
│ Fast DDS + discovery server (127.0.0.1:11811) │
│ ⚠ 长跑1-2天必退化(服务端点丢失/数据面断流)    │
│ 疗法: stop_all 重启(连 DDS server 一起重置)   │
│ 混跑警告: 部分进程 FastDDS 部分 Cyclone =      │
│          互相看不见(11-26 全天故障根因)        │
└────────────────────────────────────────────┘
        ↑ 所有进程的 env 必须带同一份 DDS_ENV
        │
┌─────── 感知层 ──────────────────────────┐
│ 雷达 lidar.launch → /scan              │
│ 相机 astra.launch → RGB/深度 (易断流,   │
│   冷启动脚本 cam_usb_prep+重启可救)      │
│ 底盘 controller.launch → /odom /battery │
│   ↳ 串口连 MCU; 重启=串口重连=强制停车   │
└────────────────────────────────────────┘
        ↓
┌─────── 定位层 ──────────────────────────┐
│ slam_toolbox (建图时): /map + map→odom   │
│ map_server (导航时): 静态图 → /map       │
│   ⚠ 参数 unknown_cost_value=205 必须     │
│     (否则 82% 灰区被读成"已知自由")       │
│ ekf_loc.py (导航时): scan匹配+odom →     │
│   map→odom TF; last_pose.json 持久化     │
│ ⚠ 房间对称 → scan 匹配多解(两次差6米)     │
│   → MCL 全局定位不可信, 依赖 last_pose   │
└────────────────────────────────────────┘
        ↓ /map + TF(map→base)
┌─────── 控制层 ──────────────────────────┐
│ nav_standalone.launch (9节点):          │
│   map_server → costmap(static layer)    │
│   planner/controller → cmd_vel_nav      │
│   velocity_smoother → /cmd_vel          │
│ safety_bubble.py: /cmd_vel_raw → /cmd_vel│
│   (键盘链避障气囊; <0.35m硬停)           │
│ ⚠ 双链汇入 /cmd_vel → 底盘 odom_publisher│
│   → 串口 → MCU                          │
│ ⚠ MCU 无失联刹停: 软件卡死=轮子永转      │
│   (物理停车 = USB 断电复位控制板)         │
└────────────────────────────────────────┘
        ↑ cmd_vel 有两个主人(键盘链/导航链)
        │ server 设计: 有按键才发, 让路给导航
┌─────── 界面层 ──────────────────────────┐
│ server.py (8090): tornado+rclpy 网关     │
│  ├─ WS 协议 ←→ index.html               │
│  │   key/speed → /cmd_vel_raw (键盘链)   │
│  │   nav_goal → nav_goal.py → nav2       │
│  │   set_landmark → spatial_memory.json  │
│  │   set_pose → nav-loc → ekf_loc        │
│  │   slam/vslam → 建图玩法(与 nav 互斥!) │
│  ├─ 网页地图 = /map 底图 + pose 箭头      │
│  │   ⚠ nav_map_json 必须翻转 pgm 行序    │
│  │     (不翻 = 扑克牌上下颠倒 11-25 修)   │
│  └─ 每次刷新页面 = WS 重连               │
│      (不再取消导航, 11-25 修正)           │
└────────────────────────────────────────┘

## 记忆/存储结构
spatial_memory.json    地标+轨迹 (📌按钮写入; MCL/ekf 健康位姿更新)
last_pose.json         最后健康位姿 (ekf 写; nav-loc 启动读)
visited_grid.png       探索足迹栅格 (explorer 写; 需 /map 有 unknown 才有意义)
main_map.pgm/.yaml     nav 底图 (slam 建图存档提交; 换图 = 地标坐标全部重审)

## 改动牵连速查表 (改前必查)
| 改动 | 必须跟着改/检查 |
|---|---|
| RMW/DDS_ENV | 全部进程重启(混跑=互相看不见); /tmp 探针脚本 |
| map_server 参数 | explorer/ekf/nav_goal_check(都消费 /map 或 pgm); MCL field |
| cmd_vel 话题名 | safety_bubble↔odom_publisher 两侧对齐 |
| server.py WS 协议 | index.html 对应处理(双向) |
| emergency_stop | 确认是否级联取消导航(11-25 曾过度取消) |
| 建图 slam 重启 | visited/landmark 的图系坐标是否仍有效(换图=全部重审) |
| start_robot.sh DDS_ENV | watchdog/server/所有手动探针同步 |
| /etc/zsh/zshrc | 不要覆盖; ROS source 是全机环境基础(11-23 误删实锤) |

## 已知互斥/冲突
- slam_toolbox ↔ nav2 (抢 map→odom TF, 不可共存)
- 2D slam ↔ 3D rtabmap (抢 TF/相机)
- cmd_vel 双主人: 键盘(server) vs nav2 — server 有按键才发
- 多个 ekf_loc 实例并存 = TF 双发布灾难(重启前先 pkill 全部)

## 稳定运行守则
1. 调试期固定最小进程集, 不反复起停一次性探针(participant churn 加速 DDS 劣化)
2. 统一 RMW, 严禁混跑
3. DDS 退化症状: 节点可见但服务端点丢失 / 数据面断流 → 疗法=stop_all 全量重启
4. 物理紧急停车: USB 断电复位控制板 / 电源开关
EOF
echo 拓扑图已生成: /home/ubuntu/DEPENDENCY_MAP.md