# ENVIRONMENT — JetAuto 车端环境事实

> 只放环境事实(简报 §7 规约)。实测过程见 `/home/ubuntu/jetauto_ws/plan/docs/HANDOFF-LOG.md`。
> 基线日期:2026-11-10(§6-2 清理后)。

## 1. 硬件与系统

| 项 | 值 |
|---|---|
| 主机 | NVIDIA Jetson Nano Developer Kit(aarch64),主机名 `jetauto` |
| CPU | 4 × Cortex-A57 @ 最高 1.479 GHz |
| 内存 | 3.9 GiB |
| 宿主机系统 | Ubuntu 18.04 + ROS1 Melodic(L4T 内核 4.9.337-tegra),rootfs 在 SD 卡 `/dev/mmcblk1p1`(58G 分区) |
| 容器 | Docker(宿主机 `docker.service`),host 网络,特权模式(块设备可见、免密 sudo),用户 `ubuntu`(uid 1000) |
| 容器系统 | Ubuntu 22.04.4 + ROS2 Humble(`ros-humble-ros-base 0.10.0-1jammy`,apt 装 491 包,`ros2 pkg list` 437 个) |
| Python / GCC / Node | 3.10.12 / 11.4.0 / v20.11.1(nvm) |
| CUDA | 10.2(`/usr/local/cuda-10.2`,nvcc 不在默认 PATH);GPU 节点 `/dev/nvhost-gpu`、`/dev/nvmap` 已映射进容器 |

## 2. 资源基线(2026-11-10 12:10 清理后)

| 指标 | 值 | 备注 |
|---|---|---|
| 磁盘 `/` | 58G 总量,已用 50G,**可用 5.2G(91%)** | 红线 5G,余量仅 ~0.2G,装任何东西前必查 |
| 内存 | 总 3.9G,已用 1.8G,**available 1.8G** | Swap 3.9G |
| 温度 | 39.5–51 °C | 正常 |
| 容器↔宿主机文件通道 | `/home/ubuntu/share/{tmp,arm_pc,lab_tool}`(bind mount);应急只读通道:`sudo debugfs -R 'dump <宿主路径> <容器路径>' /dev/mmcblk1p1` | 宿主机 rootfs 即 mmcblk1p1 |

## 3. 网络

- 车 IP:**10.16.157.93**(DHCP,会变;简报建议路由器静态租约)
- 其他地址:192.168.149.1(AP 热点模式,**此模式下无外网**)、172.17.0.1(docker 网桥)
- 外网:可达(pypi 走清华源)

## 4. 宿主机自启服务清单(2026-11-10 只读盘点,未做任何改动)

来源:`/etc/systemd/system/multi-user.target.wants/`(经 debugfs 只读读取);`/etc/rc.local` 无有效内容。

**出厂/系统必需(不动)**:`ssh` `docker` `containerd` `NetworkManager` `networking` `wpa_supplicant` `nvargus-daemon`(相机守护,必需)`nvzramconfig` `nvpmodel` `nvphs` `nv-l4t-*` `nvfb*` `nvweston` `nvgetty` `nvs-service` `nv.service` `jtop` `hw_wifi` `hw_find` `hw_button_scan` `hw_remote` `clear_log` `rsyslog` `cron` `ntp` `systemd-resolved` `avahi-daemon` `nxserver`(NoMachine,用户在用)

**可关注(疑似占资源,待用户决定,未停用)**:
- `snapd` 全家桶 7 个: snapd / snapd.seeded / snapd.apparmor / snapd.core-fixup / snapd.autoimport / snapd.recovery-chooser-trigger / snapd.aa-prompt-listener(Nano 上基本无用)
- `ModemManager`(无蜂窝模块)
- `nfs-client` + `rpcbind` + `rsync`(若不用 NFS/rsync)
- `ubuntu-fan` `pppd-dns` `dns-clean`(拨号时代遗留)
- `start_app_node.service`(Hiwonder 出厂 app 自启节点,宿主机负载 5.26/4 核的嫌疑之一)——**2026-11-10 已由用户 stop**(它占相机 RGB 模组与底盘串口,见 §5-3);重启车会自启恢复,是否 disable 待用户决定

## 5. 驱动状态(M0)

### 5-1 ROS2 环境与工作空间(2026-11-10 盘点)

- 系统安装:`/opt/ros/humble`(ros-humble-ros-base;`ros2 pkg list` 437 包)
- 工作空间 overlay(均已 colcon 构建,有 `install/setup.bash`):
  - `~/ros2_ws` — 出厂主空间,16 包:app / calibration / controller / example / interfaces / jetauto_description / kinematics(+msgs) / navigation / peripherals / ros_robot_controller(+msgs) / sdk / servo_controller(+msgs) / slam / xf_mic_asr_offline(+msgs)。**`~/.bashrc` 自动 source**,链式引入 humble
  - `~/third_party_ros2/orbbec_ws` — orbbec_camera(+msgs / description),41 个 launch
  - `~/third_party_ros2/third_party_ws` — apriltag_ros、ascamera_listener、ldlidar_stl_ros2、moveit_task_constructor、rf2o_laser_odometry、sllidar_ros2、teb_local_planner、web_video_server、ydlidar_ros2_driver 等,21 个 launch
  - `~/third_party_ros2/ros1_bridge_ws` — ros1_bridge(架构定案不用)
  - 以上三个第三方空间**不自动 source**,用时需手动 `source .../install/setup.bash`
- `~/noetic_ws` = ROS1 Noetic 源码,与本容器 ROS2 栈无关;`~/jetauto_ws` = 本项目文档目录,非 ROS 空间
- apt 另装有 `realsense2_camera`(有无对应硬件待 `lsusb` 确认)

### 5-2 launch 文件清单(主空间 `~/ros2_ws/src` 下 66 个,install 副本一致)

| 类别 | 文件(相对 `~/ros2_ws/src/`) | 说明 |
|---|---|---|
| 底盘/舵机 | `driver/ros_robot_controller/launch/ros_robot_controller.launch.py` | 底盘控制板(串口),底座入口 |
| | `driver/servo_controller/launch/servo_controller.launch.py` | 舵机(机械臂/云台) |
| | `driver/controller/launch/controller.launch.py` | 轮式运动控制 |
| | `driver/controller/launch/{init_pose,odom_publisher,rf2o_laser_odometry}.launch.py` | 初始位姿 / 里程计发布 / 激光里程计 |
| | `driver/kinematics/launch/kinematics_node.launch.py` | 运动学解算 |
| 激光雷达 | `peripherals/launch/lidar.launch.py`、`lidar_view.launch.py` | 雷达总入口 / 可视化 |
| | `peripherals/launch/include/{sllidar_a1,ydlidar_g4,ldlidar_LD19}.launch.py` | 三种型号(实际装配待实测) |
| 相机 | `peripherals/launch/depth_camera.launch.py` | 深度相机总入口 |
| | `peripherals/launch/usb_cam.launch.py` | USB 相机 |
| | `peripherals/launch/include/{astra,dabai_dcw}.launch.py` | Orbbec 型号 |
| 其他外设 | `peripherals/launch/{imu_filter,imu_view,joystick_control,teleop_key_control}.launch.py` | IMU / 手柄 / 键盘遥控 |
| SLAM | `slam/launch/slam.launch.py`(include:`slam_base` `robot` `rtabmap`) | RTABMap 建图;另有 `rtabmap_slam` `rviz_slam` 等 |
| 导航 | `navigation/launch/navigation.launch.py`(include:`bringup` `localization` `navigation_base` `rtabmap`) | Nav2;另有 `rtabmap_navigation` `rviz_navigation` 等 |
| 标定 | `calibration/launch/{angular_calib,linear_calib}.launch.py` | 角度 / 线性标定 |
| 例程 | `example/example/` 下 20 个(body_control、color_detect、color_sorting、garbage_classification、hand_gesture、self_driving、navigation_transport 等) | 上层应用示例 |
| 语音 | `xf_mic_asr_offline/launch/` 下 10 个(mic_init、voice_control_*) | 本地离线语音(红线 1:改走云端,不用) |
| 仿真 | `simulations/jetauto_description/launch/{display,robot_description,rviz}.launch.py` | URDF 模型(红线 2:车上禁 GUI,仅 PC 端用) |
| app | `app/launch/{lidar_node,line_following_node,object_tracking_node}.launch.py` | 出厂顶层应用 |

### 5-3 实测结论(2026-11-10 12:5x):三大件已接入,四驱动全部跑通 ✅

> 注:12:1x 时 USB 总线上无任何串口/雷达/相机(见 HANDOFF-LOG),推测当时硬件未上电;12:27 后设备全部出现,以下为 12:33–12:51 实测真值。

| 驱动 | 硬件/接口(USB 真值) | 节点 | 关键话题 | 实测 |
|---|---|---|---|---|
| 激光雷达 | **RPLIDAR A1**(CH340 `1a86:7523`,usb 1-2.3.4,`/dev/lidar`→ttyUSB1,115200) | `sllidar_node` + `scan_to_scan_filter_chain` | `/scan_raw`→`/scan` | **13.5 Hz**,frame_id=`lidar_frame`,Sensitivity 模式 |
| 深度相机 | **AstraProPlus**(深度 `2bc5:060f` + RGB `2bc5:050f`,libuvc,无 /dev/video) | `/depth_cam/depth_cam`(orbbec 组件) | `/depth_cam/{rgb,depth,ir}/image_raw`、`depth/points` 等 19 个 | RGB **30.1 Hz**、depth **29.1 Hz** |
| 底盘控制板 | STM32(cdc_acm,`/dev/rrc`→ttyACM2,1000000) | `ros_robot_controller` | `set_motor`、`bus_servo/*`、`pwm_servo/*`、`battery`、`imu_raw`、`joy`、`set_{led,oled,buzzer}` | IMU **87 Hz**,电池 9.796 V |
| 运动链 | — | `controller` + `odom_publisher` + `ekf_filter_node` + `robot_state_publisher` + `joint_state_publisher` | `/cmd_vel`、`/controller/cmd_vel`、`/odom_raw`、`/odom`、`/odom_rf2o`、`/set_odom`、`/tf` | `/odom_raw` **47.3 Hz** |

**启动命令(容器内,4 个终端或后台依次执行)**:

```bash
source /opt/ros/humble/setup.bash && source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.bash   # 雷达 sllidar
source /home/ubuntu/third_party_ros2/orbbec_ws/install/setup.bash        # 相机 orbbec
export need_compile=True LIDAR_TYPE=A1 DEPTH_CAMERA_TYPE=AstraProPlus MACHINE_TYPE=JetAuto
ros2 launch peripherals lidar.launch.py          # 雷达
ros2 launch peripherals depth_camera.launch.py   # 相机
ros2 launch ros_robot_controller ros_robot_controller.launch.py  # 底盘
ros2 launch controller controller.launch.py      # 运动链(xacro 依赖上述类型变量)
```

**环境事实**:
- 类型变量真值来自宿主机 `/home/jetauto/jetauto_ws/.typerc`(经 debugfs 读取):`LIDAR_TYPE=A1`、`DEPTH_CAMERA_TYPE=AstraProPlus`、`MACHINE_TYPE=JetAuto`(非 Pro);`.typerc` 同时确认雷达可选 A1/A2/C1/G4/S2L/LD14P
- 型号判定链:udev `lidar.rules` 绑 usb 1-2.3.4 → CH340;115200 下发 RPLIDAR `GET_INFO`(0xA5 0x50)收到 `5a a5` 描述符响应(排除 YDLidar 55AA / LD19 无响应)→ 与 `.typerc` A1 一致。230400 下读到的 `06 00 fe 7e` 为波特率错误的乱码
- `/dev/lidar`、`/dev/rrc` 符号链接由宿主机 udev 规则创建,lidar.rules(1-2.3.4)、99-ttyACM0.rules(ttyACM*→rrc)、xf_mic.rules(1-2.3.1.1→ring_mic,麦克风当前未插)
- **相机 RGB 曾被宿主机 `start_app_node`(ROS1 depth_cam)占用导致 orbbec 整体初始化失败(uvc_open -6 BUSY)**;该服务已于 2026-11-10 由用户 stop,RGB/深度模组 usbfs 占用随之释放。`enable_color:=false`/`product_id` 均无法绕过(SDK 对 AstraPro 双模组强制开 RGB)。**重启车该服务会自启恢复,若确认 ROS2 栈全通建议 disable(待用户决定)**
- 已知残留 bug:`controller.launch.py` 尾部 include 报 `get_package_share_directory is not defined`(launch 进程 exit 1),但主节点链全部存活,不影响功能;后续可修 launch 文件或拆用 `odom_publisher.launch.py`
- 六麦环形麦克风(ring_mic)未插,xf_mic 相关暂不可测(架构定案语音走云端,不用)

## 6. 可视化与工具(2026-11-10)

- **一键启动 `/home/ubuntu/jetauto_ws/plan/bringup.sh`**(`start|stop|restart|status`):6 组件 = 雷达/相机/底盘/运动链 4 驱动 + rosboard(8888)+ web_video_server(8080);幂等(已运行则跳过),日志 `plan/logs/*.log`,ROS_LOG_DIR 重定向到该目录;环境变量已固化(`need_compile/LIDAR_TYPE/DEPTH_CAMERA_TYPE/MACHINE_TYPE`);status 可查组件 PID、5 个关键话题、双端口。**注意:启动前宿主机 `start_app_node` 必须 stop**(见 §5-3)
- rosboard v1.3.1(可视化主入口):网页 `http://<车IP>:8888`;面板订阅 `/depth_cam/rgb/image_raw/compressed` 看相机(CompressedImage 直接透传),`/scan` `/odom_raw` 等看数值曲线;simplejpeg 1.9.0 已装(2026-11-10,装前 df 5.2G),raw Image 也可显示
- web_video_server(third_party_ws 构建,2026-11-10 13:4x 修复后可用):RGB MJPEG 流 `http://<车IP>:8080/stream?topic=/depth_cam/rgb/image_raw&type=ros_compressed`,实测 48 帧/6s。**修了出厂 4 处 bug**:源码里"话题表遍历遇多类型话题 `break`"(本意 continue)——本机 `/depth_cam/*/image_raw/compressed` 因 rosboard 的 Image 类型订阅端点成为双类型话题且按字母序排在目标前,导致 ros_compressed 查找恒失败 + mjpeg fallback 的 `inactive_` 恒真 → 浏览器白屏零报错;改法=删 4 处防护块,`colcon build --packages-select web_video_server --parallel-workers 2`(Nano 上约 12 分钟)。depth 画面不走此路(compressedDepth 非标准 jpeg/png),用 rosboard 或 PC rviz2。**运维坑**:重启 wvs 必须杀真正的 C++ 进程(`install/.../web_video_server` 路径的进程),只杀 `ros2 run` 包装进程会端口残留旧实例
- `~/.local/bin` 已进 PATH:`/home/ubuntu/.bashrc` 与 `/home/ubuntu/.zshrc` 各追加 `export PATH="$HOME/.local/bin:$PATH"`(原仅 `~/.profile`,zsh 不读)
- 2026-11-10 13:2x 总验收:6 组件全 ✅、5 话题全 ✅、8888/8080 全开放;ekf_node 有 "Failed to meet update rate" 警告(Nano 算力紧,非致命,后续可降 ekf 频率)
- 出厂 launch 修复:`servo_controller.launch.py` 缺 `get_package_share_directory` import(controller.launch.py include 它导致 launch exit 1、状态检测失真)——已在 src 与 install(symlink)补上,共修 3 个文件(另两个 imu_view/lidar_view 顺手);install 为 symlink-install,改 src 即生效

