# JetAuto 踩坑全记录（经验教训）

> 2026-11-11 ~ 11-12，从网页控制、SLAM 建图到 EKF 导航的实战踩坑沉淀。
> 每一条都是真实付出过时间的。配套：`~/README_启动.md`（操作手册）、`~/start_robot.sh`（一键启动）。

---

## 一、硬件层

### 1. USB 自动挂起会杀雷达 ⭐最阴的坑
- **症状**：雷达驱动 `SL_RESULT_OPERATION_TIMEOUT`，换端口重装都没用
- **根因**：内核对空闲 USB 口断电（`power/control=auto`），雷达失电后卡死；且**断电不会复位扩展板**（板子由电池供电）
- **解法**：全 hub 链 `echo on > power/control`；雷达卡死时 `authorized` 写 0 再写 1 做"软拔插"（设备会重新枚举，可能从 ttyUSB0 变 ttyUSB1/2！）
- **教训**：重插后必须按芯片 ID（雷达 1a86:7523 / 扩展板 1a86:55d4）重新找设备建 `/dev/lidar` 别名，不能写死 ttyUSB 号

### 2. 雷达冷启动偶发握手失败
- 第一次 launch 有时超时，**重试一次就好**——脚本已做 3 次自动重试

### 3. 容器里没有 udev/systemd/cron
- `/etc/udev/rules.d/` 写了也**不生效**（udevd 没跑）；开机自启没戏，只能手动跑 `~/start_robot.sh`
- PID1 是 zsh，一切"服务化"的常规手段全废

---

## 二、驱动层

### 4. 串口接收线程裸奔，崩了没人知道 ⭐
- **原厂 bug**：`ros_robot_controller_sdk.py` 的 `recv_task` 没包 try，USB 瞬断抛 `SerialException` 直接杀死线程
- **症状极具迷惑性**：电量/IMU/手柄全部静默断供，但**电机还能动、odom 还在跳**——因为 odom 是 cmd_vel 积分的开环值（不是编码器！），发送方向也不受接收线程影响
- **解法**：recv_task 加 try/except 重试（已打补丁）；**健康检查金标准 = `/ros_robot_controller/imu_raw` 有没有数据**（电量 1Hz 太慢不适合自检）

### 5. 诊断要看数据不要看表象
- "电量显示坏了" → 实际是整个接收链路死了。**先裸串口探测**（直接发 A5 50 看应答）分清"板子不发"还是"驱动不收"，一层层剥

---

## 三、系统层（ROS2/Docker）

### 6. FastDDS 共享内存污染 ⭐
- **症状**：话题 hz 正常但新订阅者收不到数据（"雷达 14Hz 但 AMCL 收不到 scan"）；`topic list` 空但 echo 正常
- **根因**：`kill -9` 和 `timeout` 硬杀进程留下 `/dev/shm/fastrtps_*` 死段，新参与者发现机制抽风
- **铁律**：①清 SHM 前**必须全停 ROS**（活着的时候 rm 反而弄断在跑的通信！踩过）②少用 kill -9 ③**别用 `timeout` + ros2 CLI**（每次都硬杀泄漏）——用干净退出的 python 小脚本代替
- 恢复流程：全停 → `rm /dev/shm/fastrtps_* /dev/shm/sem.fastrtps*` → 按 底盘→雷达→web→nav 顺序重启

### 7. kill launch 不会连带杀子节点 ⭐
- 杀掉 `ros2 launch` 后 `laser_filters` 等子进程可能变孤儿（PPID=0）继续跑
- **事故**：一个幽灵 filter 和新 filter **双发 `/scan`**（同圈数据俩时间戳）→ SLAM"一启动就漂"
- **铁律**：杀服务必须显式清理已知子节点模式；检查 `ps -o ppid` 看 PPID=0 的孤儿

### 8. numpy 重计算是实时链路杀手
- 全图搜索类脚本（global_loc/amcl_sim）裸跑能把 4 核 Nano 打满 → 饿死 EKF/odom TF → AMCL message filter 永久卡死
- 必须 `nice -n 19`，必要时 `taskset -c 2,3`

### 9. 环境变量与 shell 坑
- launch 必带：`need_compile=False LIDAR_TYPE=A1 MACHINE_TYPE=JetAuto DEPTH_CAMERA_TYPE=AstraPlus`（缺一个就 KeyError）
- zsh 里 `source setup.bash` 有相对路径坑，**一律 bash -c 包裹**
- 容器里 build 目录是 src 的软链，改 python 源码即时生效
- QoS：slam_toolbox / map_server 的 `/map` 是 TRANSIENT_LOCAL，订阅必须配同款 QoS 否则一帧都收不到（map_saver_cli 在 humble 上因此废掉，用自写的 save_map.py）

---

## 四、显示层（网页）

### 10. 地图画布上下翻转 ⭐潜伏最久的 bug
- ROS 地图行 0 = 世界最低行，画到 canvas 顶部就是整图镜像
- **车在图中央时根本看不出来**（镜像还是张合理的图）；车从图角落起步立刻穿帮（箭头怼进 4.8m 外的墙里，像"漂移上天"）
- 修法：锚定世界左下角 + `scale(s, -s)` 翻转画

### 11. 雷达 180° 安装朝向坑了三次 ⭐⭐
雷达 TF `base→lidar` yaw=π（0°=车尾）。同一个坑咬了三回：
1. 全局匹配脚本没变换 → 找的初始位姿全是镜像的
2. AMCL 对比实验没变换 → 误判 AMCL 收敛错误
3. **网页画雷达点没变换** → 点云镜像不贴墙、移动"速度不对劲"
- **铁律**：scan 角度是雷达系的！任何消费方（匹配/投影/显示）必须先过 TF。最稳做法：**服务端直接变换成世界坐标再下发**（用扫描自身时间戳的 TF，顺带解决时间配对）

### 12. 验证文化 ⭐方法论
- 脚本健康检查出过"全绿假阳性"（`CAT` 大写 → 检查器是空文件 → 永远 exit 0）——**修完 bug 要验证检查器本身**
- "声明修好了"之前**先自己看渲染图**（复刻绘制逻辑 + 真实数据 + 视觉分析），别让用户当测试员
- 视觉分析要**中性提问**（带引导的问题会得到迎合性回答）；几何量（贴墙率 94%）比"看起来对"硬得多
- 玻璃门区域雷达点悬空是**物理特性**（穿透 vs 反射随机），代码治不了，建图绕开

---

## 五、SLAM 建图层

### 13. CPU 满载 = 坏图之母
- Nano 上 slam_toolbox + 双 filter + web 页面全开能把负载顶到 4+，丢帧→锯齿→漂移
- 建图时的操作守则：慢速、前进为主、少纯旋转（尾部 170° 盲区）、桌子区域多角度扫
- 网页 map 订阅做了动态开关（无客户端不订）、encode 降频（地图 2s/帧）

### 14. 锯齿与玻璃
- 掠射角稀疏采样 → 墙边锯齿；玻璃门 → 放射束+散点+穿透假自由区
- 修补地图：门外假数据擦未知(205)、门缝画实线(0)，对正常定位无影响

---

## 六、定位/导航层

### 15. 初始定位歧义是环境属性，不是算法 bug
- 桌子阵+玻璃+空旷区：各候选位姿得分挤在一起（AMCL 每束 6.0~6.5），**静态匹配无法自证**
- EKF（单假设）在歧义区会"自信地错"（std 缩到 0.03m 但差 0.85m）
- **终审手段是运动**：移动 2~3m 经过独特地标（门框、墙角）就能锁定；或固定起点（建图原点 (0,0,0)）
- 交叉验证：统一评分器（eval_pose.py）对比候选位姿，score>0.35 且贴墙率高才信

### 16. EKF 定位实现要点（ekf_loc.py）
- 预测：odom 增量差分模型（麦轮噪声系数放大：平移 10%/m + 旋转 10%）
- 观测：两级相关扫描匹配（粗 ±0.2m/±8° → 细 ±0.05m/±2°），R 随匹配分自适应
- **门控**：score<0.25 跳过更新（歧义区靠惯性）；新息 >4σ 拒绝野匹配
- 节流门控里放"还没取到 TF"判空 → 取 TF 代码永远走不到（死代码 bug，写门控顺序要小心）
- 静止时扫描匹配会"棘轮爬移"——正常收敛现象，别慌

### 17. cmd_vel 只能有一个主人
- web 键盘控常发零速会跟 nav2 打架（车一抽一抽）→ 改成"有按键才发"
- 心跳/断连自动停车是特性：导航时**保持页面开着**，锁屏=急停

---

## 七、SLAM 方案横向对比（2026-11-12 实测，统一驾驶动作）

| 方案 | 贴墙率 | 孤立噪点 | CPU | 覆盖 | 备注 |
|---|---|---|---|---|---|
| slam_toolbox sync（原配置） | 94% | 9 (3%) | 7% | 77m² | 基线 |
| **slam_toolbox async + 调优** | **94%** | **14 (2%)** | **7.5%** | **128m²** | **胜出，已设为网页按钮默认** |
| cartographer 2D | 没测成* | 6 (0%) | 36% | 150m² | 噪点最少、墙最实、CPU×5 |
| rtabmap 纯雷达 | 放弃 | - | - | - | 新进程订不上数据（DDS锁），且lidar-only非其主场 |

*carto 贴墙率因 SHM 端口锁未采到。调优要点：async 换 sync（CPU 抖动宽容）、map_update_interval 0.2→1.0（原值全图 5Hz 重发是 CPU 大户）、max_laser_range 12→8（砍玻璃远距乱反射）、travel 0.1→0.15。carto 配置存 `~/diag_tools/carto_cfg/`（要用就 `ros2 launch ~/diag_tools/cartographer_slam.launch.py`）。

**"DDS 订阅抽奖"真凶实锤**：不是随机——是 kill -9 死进程留下的 **SHM 端口文件锁**（`RTPS_TRANSPORT_SHM Error: Failed init_port ... open_and_lock_file failed`），新参与者建立订阅时撞锁失败。老药方不变：全停→清 SHM→按序重启。

**pgrep/pkill 自匹配第三形态**：交互 zsh 里跑 `pgrep -f xxx` 会匹配到自己 shell 的命令行文本 → 状态误报 + 误杀自身（exit 144）。start_robot.sh 的 pids_of() 已排除 $$/$PPID。

## 七点五、RTAB-VSLAM 13.1.5 复现战（11-12~13，硬件受阻）

**已打通**：`~/start_robot.sh rtabmap` 一键起相机+rtabmap（相机配方：无进程→解绑声卡×2+uvcvideo→sudo 起 astra.launch，libuvc 必须 root；彩色最低支持 640×480，深度 320×240@30 省带宽）。

**逐层拆掉的墙**：
1. snd-usb-audio 抢相机接口 → 解绑
2. uvc_open res=-6 → libuvc 要 root + 内核 uvcvideo 不能占彩色头（死容器留 usbfs 残留，只能断电重置清）
3. enable_ir 默认开而这台没 IR → 关
4. 底盘 EKF 的 TF 满载落后 1.1s → rtabmap 改走 /odom 话题（subscribe_odom），TF 错误归零
5. root↔ubuntu 跨用户 SHM 不通 → 相机/rtabmap 全 root + UDP-only 传输（udp_only.xml）
6. rgb image 与 camera_info 打戳差 268ms → info_bridge.py 重打戳桥（22Hz 工作中）

**卡死的两关（硬件优先）**：
1. **相机 USB 链路物理不稳**：深度头流撑不过 1 分钟；开车震动时整机 USB 掉线（dmesg ch341 disconnect）→ 需检查相机线/小集线器
2. depth 与 rgb 戳差还差一桥（同 info_bridge 思路重打 depth 的戳），修好硬件后继续

## 八、一图流：故障速查

| 症状 | 第一怀疑 |
|---|---|
| 雷达 handshake 超时 | USB 挂起/失电 → `~/start_robot.sh lidar-heal` |
| 电量 0 / IMU 没数据 | recv_task 崩了 → 看日志搜 recv_task，重启底盘 |
| hz 正常但收不到话题 | SHM 污染 → 全停清 SHM 重启 |
| 新进程订不上话题(报 init_port 锁) | kill -9 的 SHM 端口锁 → 全停清 SHM |
| SLAM 一启动就漂 | ①幽灵 filter 双发 scan ②IMU 断供 ③CPU 满载 |
| 网页地图看着怪 | 显示层先怀疑（翻转/雷达180°），拿数据验证贴墙率 |
| 导航初始位姿离谱 | 歧义区 → 开动 2-3m 让它自锁，或固定起点 |

## 九、VSLAM 端到端打通（11-13，换相机日）

**结局**：新相机双流 30Hz → rtabmap 配对 → 62 秒采集 db 13.2MB → 点云渲染成功（web :8090/img/rtabmap_3d.png）。8 坑全清。

1. **整机自己重启 = 欠压 brownout**：满载（相机双流+rtabmap+底盘）时电池 10.96V。无 panic/pstore 证据，特征就是"无声重置"。**重活前先充满电**。这次欠压把旧相机深度头打死了（USB error -71 device descriptor read，sysfs 空壳，断电重置救不回=硬件死）——用户换新相机解决。线没插错，颜色头过同一条线一直是好的。
2. **`source $ROS_SETUP` 传两个文件是静默 bug**：bash source 只吃一个文件，第二个变成位置参数被忽略。非 sudo 时靠登录环境继承侥幸正常，sudo env_reset 一刀切暴露（报 "Could not find requested resource in ament index"）。修法：变量里写成 `source a; source b`。
3. **root 发的话题 ubuntu 收不到，反过来也一样**：rosboard 用 ubuntu 起就空白/转圈。消费端也要 sudo + UDP profile；sudo 里 pip 包丢失 → 加 `PYTHONPATH=/home/ubuntu/.local/lib/python3.10/site-packages`。rosboard 端口是 **8888**（8080 是教程图片列表服务，假阳性）。
4. **两棵 TF 树从未相连**：底盘 URDF 树止于 `depth_cam_link`，相机驱动树始于 `camera_link`。rtabmap 报 "Could not convert rgb/depth msgs! Aborting" 的真凶。static_transform_publisher 恒等桥焊上即通，db 立刻开始涨。
5. **odom_frame_id 默认空串**：subscribe_odom=False 时必须显式给 `'odom_frame_id': 'odom'`，否则 canTransform 查 "空→base" 必炸。
6. **配对是抽奖**：同一输入，rtabmap 进程起 4 次约 1 次配对成功（approx_sync 跨进程在 Nano 上的非确定性）。判据：等满 30 秒数 `Did not receive` ≤6 条，或 db >98304B。start_robot.sh 已内置 6 轮自动重试。
7. **底盘 TF 发布环满载落后 0.7~2.7s**，而 `/odom` 话题戳只落后 ~0.4s → `tf_fresh.py` 把 /odom 原样重发为 TF，缓冲里就有新鲜条目可查。
8. **换相机碰了集线器 → USB 全体重枚举**：ttyACM0→1、ch341→ttyUSB2，recv_task 死（IMU/电量静默；odom 是 cmd_vel 开环积分"假活"）。**建图中勿重启底盘**（odom 清零会断图），停图后再 `~/start_robot.sh` 重启。

**采集/产物**：`/tmp/gentle_acq.py`（360° 原地 + 0.5m 前后）；db 在 `/root/.ros/rtabmap.db`；渲染 `~/diag_tools/render_cloud.py`（需 sudo+UDP）。首次渲染：13,332 点，z -1.00~1.64m，墙面/家具结构可辨——真实重建，覆盖小（只采了 62 秒）。

## 十、网页接 VSLAM 按钮日的两个新雷（11-13 下午）

1. **`pub_callback` 线程被残缺帧杀死（recv_task 补丁防不住的第二条路）**：
   USB 重枚举后串口错位，`imu_queue` 里进了 <24 字节的半帧，`get_imu()` 的
   `struct.unpack('<6f', ...)` 抛 `struct.error`，**pub_callback 整个线程死**——
   之后电池/IMU/odom 全部停发，但进程活着、EKF 还在跑，极难察觉（网页电量 0 是唯一线索）。
   已给 sdk 全部 `get_*`（battery/button/imu/gamepad/sbus）加兜底 except：丢帧打印一行，绝不杀线程。
   build 目录是 src 的软链，改 src 即生效。
2. **系统级 SHM 域损坏**：web server（默认 SHM+UDP 档）收不到底盘任何话题，
   `ros2 topic echo` 同样报 `fastrtps_port7421 open_and_lock_file failed` 且无数据；
   而带 `udp_only.xml` 的新进程秒收。kill -9 残留的 `/dev/shm/fastrtps_port7421*` 清掉只是治标，
   **治本 = web server 也用 UDP-only 配方启动**（start_robot.sh start_web 已带 env）。
3. **tornado 线程销毁 rclpy 订阅的竞态**：客户端断开时 `dynamic_sub_off()` 在 tornado 线程
   destroy 订阅，跟 spin 线程撞车（`InvalidHandle: cannot use Destroyable`），spin 线程一死
   电量/odom 显示永久冻结（键盘不受影响，publish 不走 executor）。
   修法：`spin_forever()` 换新 executor 重试循环，永不退场。
4. **渲染可靠性**：网页「结束3D建图」时起子进程直订 `/cloud_map` 60s 全饿死（timeout SIGTERM）。
   修法 = **cloud_sniffer.py 常驻快照**：root+UDP 守护持续把最新云图原子落盘
   `/tmp/cloud_map_latest.bin`，结束时 `render_cloud.py --from-file` 零 DDS 读文件，确定性成功。
5. **桥不随会话死，会×N堆叠（11-13 下午真实事故）**：start_rtabmap 起的 3 座桥（info_bridge/tf_fresh/cloud_sniffer）
   没人清，每次开始建图再叠一代（实测 5 代同堂=17 个 python 参与者），负载飙到 21、网页卡死、
   开车手感稀烂。修法：start_rtabmap 起桥前先 `pids_of 'info_bridge\.py|tf_fresh\.py|cloud_sniffer\.py'` 全清（sudo kill -9），
   stop_rtabmap 停完也把桥带走。诊断口诀：**开车卡/地图卡先 `uptime`，load>10 必有进程堆叠或 CPU 饱和**。
   另：rosboard 预览在建图期间可停（相机容器 58% CPU 里有它一份订阅序列化的税）。

## 十一、"实时地图坏了"其实是没在建图 + rtabmap /map 污染 2D 画布（11-13 下午2）

1. **rtabmap 也发 /map**：是点云压扁的粗糙投影，3D会话期间混进网页 2D 画布，看起来就像"2D建图全是bug"。server.py encode_map 已加闸门：vslam 在跑且 slam 没跑时拦掉不推。
2. **画布装死**：会话结束后没人发 /map，canvas 冻在最后一帧，用户以为坏了。页面加了 #mapdim 状态浮层（3D建图中/建图等待/未在建图三态，8s 无图触发）。
3. **launch 壳树堆叠**：stop 杀了 rtabmap 节点+相机+桥，但 sudo→bash→ros2 launch 壳和里面的 static_transform_publisher(depth_cam_link) 孤儿不退，一天堆了 5 代。start/stop_rtabmap 均已补 `pids_of 'rtabmap_rgbd[.]launch|depth_cam[_]link'` 清杀。

## 十二、"每回建图都要重启相机+配对等半天"根治（11-13 下午3）

1. **配对不是抽奖是慢热**：成功日志显示连成功轮前 40 秒也在挨饿——满载 Nano 上 DDS 发现+首轮同步就是慢，旧脚本 80 秒判死重开，把慢热误杀成"1/4 成功率"。改耐心轮询（每轮撑到 100 秒、每 5 秒查 db、db>98304B 立刻成功收工）后冷启动实测 **67 秒全程、第 1 轮 23 秒配对成功**。
2. **相机热复用**：stop 不再杀相机，start 见 cam_healthy 直接复用（省 USB 硬复位 15s + 起进程 30s，还免碰集线器连坐底盘 ttyACM/ttyUSB 重枚举）。配 15 秒"体检门"（cidx_alive 探 camera_info_sync，三路同步最脆的一路）：探不通→自动冷重启相机+桥，绝不在注定失败的配对上烧 10 分钟。
3. **并发实例互杀**（今天热路径假失败的真凶）：两个 start_robot.sh rtabmap 同时跑，各自的清杀模式会杀掉对方的 rtabmap/桥/静态TF——桥"无声暴毙"就是隔壁实例干的。教训：**动进程前先 pgrep 有没有别的实例在跑**；nohup 子进程不换进程组，前台命令超时被挪后台时全组连坐（tf_fresh 日志恰在超时秒停笔实锤）。
4. **stop 自动备份 db → ~/maps/vslam_*.db**（start 删库重建，不备份=丢地图）；2D 建图/导航启动自动杀热相机腾 CPU。
