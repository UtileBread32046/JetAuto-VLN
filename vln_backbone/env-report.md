# env-report.md — 阶段 A 环境盘点（2026-11-21）

## 已知项（v2 直接采纳，未重查）
- Jetson Orin Nano 4GB，容器 Ubuntu 22.04 + ROS 2 Humble，宿主 Ubuntu 18.04
- 激光雷达 `/dev/lidar`→ttyUSB1，RPLIDAR A1 @115200（sllidar_ros2 驱动，third_party_ws）
- 底盘 ros2_ws（jetauto 官方 SDK + 11-20 打过的 7 处补丁）

## A1 DDS 配方
- 确认：`FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/diag_tools/udp_only.xml`（UDPv4-only，禁 SHM 内建传输）
- + `ROS_DISCOVERY_SERVER=127.0.0.1:11811`（fastdds discovery -i 0 单播发现）
- 已固化为标准前缀：`~/vln_backbone/scripts/rosenv.sh`（全文见 NOTES.md）
- 坑（本次实测）：空端点参与者图查询拿不到话题类型 → probe.py 必须 `--type`/内置映射

## A2 探针脚本
- `~/vln_backbone/scripts/probe.py`：收 N 条即打印频率/最大间隔退出；BEST_EFFORT 订阅兼容一切发布端；退出码 0/1
- 自检验证：/odom 20 条、/scan 20 条、/battery 8 条全部自然退出

## A3 TF 树（底盘栈，建图/定位未起）
- 现存链：`odom → base_footprint(30.2Hz) → base_link → lidar_link → lidar_frame`
- URDF 静态链：base_link 下 depth_cam_link(11.9Hz 动态)、imu_link、wheel_*_link 等齐全
- **map 帧暂缺**（本阶段无 SLAM/定位，正常）；map→odom 链在 B/C 阶段起 slam_toolbox/ekf_loc 后复验
- 证据：`evidence/frames_2026-11-21_19.22.39.pdf`

## A4 话题频率（2026-11-21 实测，probe.py）
| 话题 | 类型 | 频率 | frame_id | 备注 |
|---|---|---|---|---|
| `/odom` | nav_msgs/Odometry | 30.28Hz | `odom` | min/max gap 27/35ms |
| `/scan` | sensor_msgs/LaserScan | 14.10Hz | `lidar_frame` | min/max gap 60/76ms |
| `/ros_robot_controller/battery` | std_msgs/UInt16 | 0.95Hz | - | **11580mV=11.58V（健康）** |

## A5 nav2 完整性
- `/opt/ros/humble/share/` 下 **nav2 全家桶齐**：amcl、behavior_tree、behaviors、bringup、bt_navigator、collision_monitor、controller、costmap_2d、dwb_controller、lifecycle_manager、map_server、mppi_controller、msgs、navfn_planner、planner、regulated_pure_pursuit_controller、rviz_plugins、simple_commander、smac_planner、smoother、theta_star_planner、util、velocity_smoother、waypoint_follower 等
- `slam_toolbox`、`robot_localization` 也在
- third_party_ws 另有：teb_local_planner、rf2o_laser_odometry、costmap_converter 等
- **结论：阶段 D 前提满足，无需安装任何包**

## 执行期环境状态
- 起栈后进程：底盘 controller.launch（含 odom_publisher/ekf_filter_node/servo_controller 等）、雷达 lidar.launch、web :8090、watchdog 三合一、DDS discovery server
- 电量曲线：19:15 11.58V → 19:33 11.55V（静止，正常缓降）
