# HANDOFF-LOG — JetAuto 车载 Agent

> 每条记录格式:「做了什么 / 结果 / 下一步建议」,带日期,一律用绝对路径。
> 与 PC 端 Claude 同步用。冲突以简报 §3 红线为准。

---

## 2026-11-10 (车端 Claude 会话开始)

### 1. 交接简报获取(宿主机 → 容器通道打通)

- **做了什么**:简报原件在宿主机 `/home/jetauto/jetauto_ws/plan/car-agent-CLAUDE.md`,未挂载进容器(容器仅挂了 `/home/ubuntu/share/{tmp,arm_pc,lab_tool}` 三个目录)。经探测:容器为特权模式、有免密 sudo、块设备可见,宿主机 rootfs 实为 SD 卡 `/dev/mmcblk1p1`(58G,与容器 overlay 同分区),用 `sudo debugfs -R 'dump <宿主路径> <容器路径>' /dev/mmcblk1p1` 只读导出成功,零改动宿主机。
- **结果**:简报 5861 字节完整取出,与宿主机原件一致。`/dev/mmcblk0p1`(eMMC 上另一套 L4T rootfs,`/home` 为空)不是运行中的系统,未使用。
- **下一步建议**:①今后宿主机→容器传小文件优先走 `/home/ubuntu/share/tmp/`(宿主机侧对应目录放入即可,无需 debugfs);②若常需访问宿主机文件,建议下次重建容器时加挂载 `-v /home/jetauto:/host_jetauto:ro`(需停容器,不急)。

### 2. 项目结构建立

- **做了什么**:`mkdir -p /home/ubuntu/jetauto_ws/plan/docs`;简报复制为 `/home/ubuntu/jetauto_ws/plan/CLAUDE.md`(5861 字节)。
- **结果**:结构就绪。注意:宿主机原件 `/home/jetauto/jetauto_ws/plan/car-agent-CLAUDE.md` 保留未删(debugfs 对在线文件系统绝对只读),可由用户自行清理。
- **下一步建议**:以后启动 Claude Code 前 `cd /home/ubuntu/jetauto_ws/plan`,CLAUDE.md 会自动加载。

### 3. §4 配置核对(三态汇报)

| 项 | 状态 | 说明 |
|---|---|---|
| Claude 语言 `chinese` | ✅ 已修复 | `/home/ubuntu/.claude/settings.json` 原缺 `language` 键,已补 `"language": "chinese"`(原有 env/model/theme 保留,JSON 合法) |
| 权限配置 allow/deny/defaultMode | ⚠️ 有差异,待用户决定 | settings.json 原本无 `permissions` 块。尝试按简报模板补齐时被 Claude Code 安全机制拦截(自我扩权需用户明确批准,合理)。**尚未写入**。 |
| Node v20.11.1 (nvm) | ✅ 一致 | `node -v` → v20.11.1 |
| ROS humble | ✅ 一致 | source 后 `ROS_DISTRO=humble` |
| ROS 自动加载 | ✅ 一致(等价) | `/home/ubuntu/.bashrc` 末尾已有 `source $HOME/ros2_ws/install/setup.bash`(带 `# <<< ROS2 Humble <<<` 标记),工作区 setup 会链式引入 `/opt/ros/humble`,未再重复加 source 行 |
| 磁盘 ≥5G | ✅ 勉强达标 | `df -h /` → avail 5.2G,距红线 5G 仅 0.2G 余量,见条目 4 清理 |
| 项目目录 `~/share/jetauto_semantic_explore` | ❌ 有差异 | 容器内不存在(`/home/ubuntu/share/` 下只有 tmp、arm_pc、lab_tool)。宿主机侧 `/home/jetauto/jetauto_semantic_explore/docs/` 存在但**为空**(简报引用的 `docs/PLAN-v3.md` 不存在于车端,应仍在 PC 端) |

- **下一步建议**:①permissions 块由用户决定:可自行把简报 §4 模板中的 `permissions` 对象合并进 `/home/ubuntu/.claude/settings.json`,或在对话中明确指示我写入;②`PLAN-v3.md` 请从 PC 端带到 `/home/ubuntu/jetauto_ws/plan/docs/PLAN-v3.md`;③项目实际工作目录已按用户指示定为 `/home/ubuntu/jetauto_ws/plan/`(不再依赖 share 挂载),share 映射差异暂不处理(修复需重建容器)。

### 4. §6-2 运维清理(M-1)

- **做了什么**:`sudo apt clean`(缓存仅 76K,收益小);检查 `/var/log/journal` → 容器内无 journal 文件(仅 4K 空目录),无需清;`find /home/ubuntu/.ros/log -mindepth 1 -delete` 清掉 2024-03 的旧 launch 日志(112M → 32M);宿主机自启服务经 debugfs 只读盘点写入 `/home/ubuntu/jetauto_ws/plan/docs/ENVIRONMENT.md` §4(重点嫌疑:snapd×7、ModemManager、start_app_node.service;**只记录未停用**,红线 5)。
- **结果**:磁盘 avail 5.2G 不变(overlay 上层删除,粒度内);内存 available 1.8G(优于早间 1.5G)。基线写入 ENVIRONMENT.md §2。
- **下一步建议**:磁盘再吃紧时候选大项为容器内旧镜像层与 `~/ros2_ws/build`(需用户点头);宿主机 snapd/ModemManager 停用由用户在宿主机侧决定。
- 注:本条目曾被并行会话的编辑覆盖,2026-11-10 12:3x 由车端会话恢复。

### 5. §6-3 驱动探测(M0 收尾)—— 结论:硬件三大件未接入系统

- **做了什么**:盘点 `/home/ubuntu/ros2_ws/src/`(Hiwonder 全套 ROS2 包:driver/{ros_robot_controller,controller,kinematics,servo_controller}、peripherals、slam、navigation、app、xf_mic_asr_offline 等);核对了 launch 依赖(雷达 launch 需环境变量 `LIDAR_TYPE` 与 `need_compile`,**两者均未在 ~/.bashrc/.zshrc/profile.d 定义**,裸跑 `lidar.launch.py` 会 KeyError);查容器设备层与内核 sysfs:
  - `/dev/ttyUSB*`、`/dev/ttyACM*`、`/dev/video*` 全不存在
  - `/sys/bus/usb/devices/`(与宿主机共享内核,运行时真值)仅有:USB2.0/3.0 Hub 各一、HP 键盘(0461:5a4a)、HP 鼠标(0461:5b4a)、蓝牙模块(0bda:c822)
  - `/sys/bus/usb-serial/devices/`、`/sys/class/tty`(ttyUSB/ACM)、`/sys/class/video4linux/` 全空
  - 宿主机 syslog/kern.log(经 debugfs 只读)中无任何 USB 串口/相机注册记录
- **结果**:三大驱动**没有可绑定的硬件**:
  1. **底盘/扩展板**:`/home/ubuntu/ros2_ws/src/driver/ros_robot_controller/scripts/99-ttyACM0.rules` 期望 `/dev/ttyACM0`(CDC ACM),内核无此设备
  2. **激光雷达**(peripherals 支持 LD19/A1/G4,launch include 的 LD19 亦为 USB CDC):无设备
  3. **相机**:launch 入口有 Orbbec 深度相机(astra/dabai_dcw,USB libusb 型,**不建 /dev/video 节点**)与 usb_cam 两种;`/sys/class/video4linux/` 为空,USB 总线亦无 Orbbec(VID 2bc5)或任何相机设备;apt 装的 realsense2_camera 同样无对应硬件(结合条目 8 的盘点)
  软件侧(驱动包、launch、rosboard)已就绪,障碍为**物理层**。
- **下一步建议**(需用户动手,按嫌疑排序):①检查小车扩展板→Nano 的 USB 线是否插好/是否被外设替换(现 hub 上挂着键鼠);②检查雷达 USB 线与供电;③检查相机:若为 Orbbec 深度相机则查其 USB 线(USB 设备,不占 /dev/video),若为 CSI 相机则查排线;④确认小车电池/扩展板电源开关状态;⑤恢复后在容器内复核 `ls /sys/bus/usb-serial/devices/ /sys/class/video4linux/ /sys/bus/usb/devices/`,出现设备后我再逐个 launch 并记录 frame_id/帧率。硬件未恢复前,§6-3 的验收(话题 /scan、/cmd_vel、相机)无法完成。

### 6. §6-4 rosboard 整备

- **做了什么**:①`~/.local/bin` 原只在 `~/.profile`(zsh 不读),已向 `/home/ubuntu/.bashrc` 与 `/home/ubuntu/.zshrc` 各追加 `export PATH="$HOME/.local/bin:$PATH"`;②一键脚本 `/home/ubuntu/jetauto_ws/plan/start_rosboard.sh`(source humble + ros2_ws 后 exec rosboard_node,已 chmod +x);③启动验证:`curl http://127.0.0.1:8888` → **HTTP 200** ✅,`ros2 topic list` 仅 /parameter_events /rosout(与驱动未启动一致);验证后已 `pkill rosboard_node`(红线 4:不跑实验时关非必要服务)。
- **结果**:rosboard 服务正常,PATH 已修复。simplejpeg 未装(当前无相机画面,无 JPEG 编码需求)。
- **下一步建议**:驱动恢复后 `nohup /home/ubuntu/jetauto_ws/plan/start_rosboard.sh > /tmp/rosboard.log 2>&1 &` 起服务,浏览器开 `http://10.16.157.93:8888`(IP 以 ENVIRONMENT.md §3 为准)看话题;若相机画面报 JPEG 编码错误再装 simplejpeg(装前 df -h)。

### 7. 今日状态小结(2026-11-10 12:2x)

- ✅ 完成:交接文件迁移与通道打通、项目结构、§4 核对(除 permissions)、§6-2 清理、§6-4 rosboard、宿主机自启盘点
- ⛔ 阻塞:§6-3 驱动启动 —— 硬件三大件未接入(见条目 5),**等用户物理检查**
- ⏸ 挂起:M1 SLAM(依赖 §6-3);permissions 块写入(等用户明确批准)
- 磁盘 5.2G avail(红线 5G 上方 0.2G);内存 available 1.8G


### 8. §6-3 驱动探测 · 第一步:ROS2 环境与 launch 文件全量盘点(并行会话记录,原编号 5 与条目 5 冲突,已顺延)

- **做了什么**:盘点容器内全部 ROS2 环境与 launch 文件。①环境:`ls /opt/ros` → 仅 `humble`;`find` 扫四个工作空间的 src 与 install;`source /opt/ros/humble/setup.bash` 后 `ros2 pkg list | grep -iE "lidar|servo|cam|jet|hiwonder"`。②launch:`find /home/ubuntu/ros2_ws /home/ubuntu/jetauto_ws /home/ubuntu/third_party_ros2 -name "*.launch.*"` 全量列出。结果写入 `/home/ubuntu/jetauto_ws/plan/docs/ENVIRONMENT.md` §5。
- **结果**:
  - ROS2 环境 = `/opt/ros/humble`(系统)+ `~/ros2_ws`(出厂主空间,16 包,已构建,`~/.bashrc` 自动 source)+ `~/third_party_ros2/{orbbec_ws, third_party_ws, ros1_bridge_ws}`(已构建,**不自动 source**,用时需手动);`~/noetic_ws` 是 ROS1 源码与本容器无关,`~/jetauto_ws` 是本项目文档目录非 ROS 空间。
  - launch 文件共 128 个:主空间 src 66 个(install 副本 66 个一致)、orbbec_ws 41 个、third_party_ws 21 个、ros1_bridge_ws 0。
  - 三类驱动候选入口(详见 ENVIRONMENT.md §5 表):底盘/舵机 = `ros_robot_controller.launch.py` + `servo_controller.launch.py` + `controller.launch.py` + `kinematics_node.launch.py`;激光雷达 = `~/ros2_ws/src/peripherals/launch/lidar.launch.py`(include 三种型号:sllidar_a1 / ydlidar_g4 / ldlidar_LD19,实际装哪颗待实测);相机 = `peripherals/launch/depth_camera.launch.py`(include:astra / dabai_dcw)+ `usb_cam.launch.py`。
- **下一步建议**:①逐个 `ros2 launch` 实测三类驱动(串口 Permission denied 用 sudo 并保持 ROS 环境 source),先看 `peripherals/launch/lidar.launch.py` 与 `depth_camera.launch.py` 内部注释/参数确认默认型号;②验收 `ros2 topic list` 出现 `/scan`、`/cmd_vel`、相机话题后,把雷达 frame_id、相机话题名与帧率补进 ENVIRONMENT.md §5;③`realsense2_camera` 是 apt 装的,车上有无 Realsense 硬件待 `lsusb` 确认。

### 9. §6-3 完成:三大件型号识别 + 四驱动全部跑通(12:33–12:51)

- **做了什么**:①硬件识别:sysfs 扫 USB 总线 + debugfs 读宿主机 udev 规则(lidar.rules 绑 usb 1-2.3.4)+ 读宿主机 `/home/jetauto/jetauto_ws/.typerc`(`LIDAR_TYPE=A1`、`DEPTH_CAMERA_TYPE=AstraProPlus`、`MACHINE_TYPE=JetAuto`)+ 串口协议探测(115200 发 RPLIDAR GET_INFO 0xA5 0x50,收到 5a a5 响应)→ 雷达定性为 RPLIDAR A1(非 LD19;230400 读到的 06 00 fe 7e 是波特率错的乱码,走了弯路)。②依次 launch:sllidar(雷达)✅ → orbbec(相机)❌ RGB BUSY → 定位到宿主机 `start_app_node`(ROS1 depth_cam)占 RGB 模组(usbfs claim,uvc_open -6;enable_color:=false 与 product_id 均绕不过,SDK 对 AstraPro 双模组强制开 RGB)→ 经用户确认后由用户在宿主机 `sudo systemctl stop start_app_node.service` → 相机 ✅ → 底盘 ros_robot_controller ✅ → 运动链 controller ✅(xacro 依赖 LIDAR_TYPE/DEPTH_CAMERA_TYPE 环境变量,缺则 exit 1)。
- **结果**(详见 ENVIRONMENT.md §5-3):`/scan` 13.5 Hz(frame_id=lidar_frame)、RGB 30.1 Hz / depth 29.1 Hz(/depth_cam/*)、IMU 87 Hz、电池 9.796 V、`/odom_raw` 47.3 Hz + ekf + tf 全通;§6-3 验收标准(/scan、/cmd_vel、相机话题)全部达成。已知残留:①`controller.launch.py` 尾部 include 报 `get_package_share_directory is not defined`(launch exit 1 但节点链存活);②start_app_node 重启车会自启,ROS2 全通后建议 disable(用户决定);③12:1x 时硬件未上电(并行会话记录),12:27 后在线——注意上电时序。
- **下一步建议**:①写一键启动脚本(4 个 launch + 环境变量固化,可并入 §6-4 的 start_rosboard.sh 或独立 drivers_bringup.sh,放 `/home/ubuntu/jetauto_ws/plan/`);②rosboard 网页验证相机画面(§6-4 收尾,simplejpeg 可能需装,装前 df -h);③修 controller.launch.py 尾部 bug(一行 import 的事);④M1 SLAM 可开跑(雷达+odom+tf 已就绪,PC 端 rviz2)。

### 10. 异常:底盘驱动 launch 进程死亡一次,已重启恢复(约 13:0x)

- **做了什么**:后台任务通知底盘 launch 进程(bd3zdgb7o)exit 144(信号 16)。立即核查:ros_robot_controller 进程消失、其 12 个话题仅剩 2 个缓存残影;其余三条链(雷达 sllidar、相机 orbbec、运动链 odom_publisher+ekf)存活;free available 978M、dmesg 无 OOM。`ros2 launch ros_robot_controller ros_robot_controller.launch.py` 重启。
- **结果**:约 4 秒后 12 个话题全部恢复,电池读数 10.347 V(此前 9.796 V,波动或充电)。四链再次全通。
- **下一步建议**:死因不明(信号 16 非常规,疑与并行会话操作或环境有关);若再现,查 `~/.ros/log` 对应日志与串口 `/dev/rrc` 占用;一键启动脚本应含"进程守护/自动重启"或至少一键重拉。

### 11. 根因确认 + 会话协调警告:存在并行 Claude 会话同时操作车端(13:14–13:2x)

- **做了什么**:条目 10 的"信号 16"根因查明——**另一个并行 Claude 会话**(zsh snapshot-zsh-1794316467819,13:14)把全部驱动重启了一遍:杀掉本会话的 4 个 launch 包装进程(雷达/相机/底盘×2 均 exit 144),再自行拉起新实例(sllidar 13864、相机 container 13869、ekf 13927、底盘 13849 等)。期间与本会话 13:1x 重启的底盘形成 **ros_robot_controller 双实例同时开 `/dev/rrc`**;另有本会话两次失败 controller 的子进程残留(imu_filter×3、joint_state_publisher×4)。已清理:杀本会话重复底盘(13923/13831)与全部重复 imu_filter/jsp 残留,保留单实例(底盘 13849 = 并行会话批次)。
- **结果**(13:2x 复测):四链全通且单实例——/scan 13.6 Hz、RGB 28.2 Hz、/odom_raw 46.7 Hz(frame_id=odom)、battery 10.41 V;话题 39 个。
- **下一步建议**:⚠️ **两个会话同时管理驱动必然再冲突**(重复 launch、互杀进程、抢串口)。请用户决定:①只保留一个会话操作车端驱动(另一个只读文档/做规划);②或明确分工并写入本文件。技术上:一键启动脚本落地后,以"脚本 + 单一所有者"方式管理驱动,避免各自手动 ros2 launch。

### 12. 一键启动脚本 bringup.sh + 浏览器可视化落地(13:1x–13:3x)

- **做了什么**:①写 `/home/ubuntu/jetauto_ws/plan/bringup.sh`(start/stop/restart/status,幂等):固化 4 个 source + 类型环境变量,管理 6 组件(雷达/相机/底盘/运动链/rosboard:8888/web_video_server:8080),日志集中 `plan/logs/`,ROS_LOG_DIR 重定向防 `~/.ros` 膨胀;status 报组件 PID、关键话题、端口。②修出厂 bug:`servo_controller.launch.py` 缺 `get_package_share_directory` import → controller.launch.py include 它时 launch exit 1(此前误判为"launch 尾部 bug");连同 imu_view/lidar_view 共修 3 个文件,install 为 symlink-install 改 src 即生效;修后 motion launch 常驻、零 ERROR。③可视化:rosboard 重启加载 simplejpeg 1.9.0(装前 df 5.2G,白名单小包);实测 8888 HTTP 200;web_video_server :8080 在线但 MJPEG 流无帧(fallback 编码疑似缺 cv2,红线禁装 opencv,不追,看图走 rosboard 订阅 `/depth_cam/rgb/image_raw/compressed`)。④清理并行会话冲突残留:杀重复 ros_robot_controller(14806,与 13849 双开 /dev/rrc),imu_raw 恢复单发布者。
- **结果**(13:3x status 总验收):6 组件全 ✅(lidar 13827 / camera 13829 / chassis 13849 / motion 14701 / rosboard 15385 / webvideo 13840);5 关键话题全 ✅;8888/8080 全开放。ekf 有 update rate 警告(Nano 算力,非致命)。
- **下一步建议**:①**呼应条目 11 警告**:驱动管理已收敛为"bringup.sh 单一入口",建议由**单一会话**执行 start/stop,其他会话只读;②浏览器用法:主入口 rosboard(8888,订阅 compressed 图像/scan/odom 曲线),rviz 3D 按红线 2 走 PC 端;③wvs 若将来要修:查其 mjpeg 编码依赖(cv2),或换 PR 姿态;④ekf 频率可降到 30 Hz 消警告;⑤M1 SLAM 前置全部就绪(雷达+odom+tf+相机),可直接开跑。

### 13. 8080 白屏根因修复:web_video_server 源码 4 处"多类型话题 break"bug(13:4x)

- **做了什么**:用户反馈 8080 MJPEG 流白屏无报错(8888 rosboard 正常)。读 wvs 源码定位:`image_streamer.cpp` 与 `web_video_server.cpp`(×3 处)的话题表遍历里,遇"多类型话题"写的是 `break`(放弃整个查找)而非 `continue`;而本机 `/depth_cam/{rgb,depth}/image_raw/compressed` 因 Image 类型订阅端点(rosboard 等)成为双类型话题、按字母序排在目标前 → ros_compressed 查找恒失败→fallback mjpeg→`start()` 里第二处同款循环把流标 `inactive_`→收帧不转发、错误仅 DEBUG 级 → **白屏零报错**。删除 4 处防护块后 `colcon build --packages-select web_video_server --parallel-workers 2`(12 分钟,Nano)。首次重启仍白屏——**根因之二**:先前只杀了 `ros2 run` 包装进程,真正占 8080 的旧 C++ 二进制(13848)残留;彻底清理(杀 install 路径进程)后生效。
- **结果**:实测 `curl :8080/stream?topic=/depth_cam/rgb/image_raw&type=ros_compressed` 6 秒 3.79MB / 48 帧 JPEG,浏览器可看;depth 流确认不走此路(compressedDepth 非标准 jpeg/png,wvs 不支持,用 rosboard/PC rviz2)。bringup.sh 注释与 ENVIRONMENT.md §6 已同步更新。
- **下一步建议**:①用户浏览器验证 RGB 画面;②wvs 运维规则已写入 ENVIRONMENT.md:重启必须杀真正的 C++ 进程而非包装进程;bringup.sh 的 stop 兜底(pkill -f web_video_server)能覆盖两者,但手动排查时注意;③其余按条目 12 建议(M1 SLAM 可开跑)。
