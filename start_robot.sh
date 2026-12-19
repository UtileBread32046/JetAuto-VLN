#!/bin/bash
# =============================================================
# JetAuto 一键启动脚本  (single-owner runtime)
# 用法:
#   ~/start_robot.sh          全量启动(自动先停旧进程): 底盘+雷达+网页
#   ~/start_robot.sh nav      全量启动后, 再起导航(EKF定位, 自动全局搜位姿)
#   ~/start_robot.sh stop     全停并清理残留进程
#   ~/start_robot.sh status   查看各服务/传感器健康状态
#   ~/start_robot.sh lidar-heal   雷达专救(USB断电重插+重试)
#   ~/start_robot.sh camera-heal  相机专救(真实话题探针+USB冷重启)
#   ~/start_robot.sh supervisor   单一健康看护(只允许一个实例)
# 重启机器人后只需:  ~/start_robot.sh   然后开 http://<车IP>:8090
# =============================================================
set -u

# ---------- 常量 ----------
MAP=/home/ubuntu/maps/main_map.yaml
LOGDIR=/tmp
ROS_SETUP='source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash'
# ROS 2 统一使用 CycloneDDS。所有子进程继承同一个 RMW，避免混用中间件。
RMW_IMPL='RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
DDS_ENV="$RMW_IMPL"
# Hardware quarantine: motor ID 1 is confirmed failed. Keep it at zero at both
# the kinematics boundary and the serial-controller boundary until replacement.
DISABLED_MOTOR_IDS='DISABLED_MOTOR_IDS=1'
C_GREEN=$'\e[32m'; C_RED=$'\e[31m'; C_YEL=$'\e[33m'; C_OFF=$'\e[0m'
log()  { echo "${C_GREEN}[*]${C_OFF} $*"; }
warn() { echo "${C_YEL}[!]${C_OFF} $*"; }
err()  { echo "${C_RED}[✗]${C_OFF} $*"; }

# ---------- 进程工具 ----------
# 进程匹配统一排除当前脚本和直接父进程，避免误杀启动器。
pids_of() {
    pgrep -f "$1" 2>/dev/null | while read -r pid; do
        [ "$pid" = "$$" ] && continue
        [ "$pid" = "$PPID" ] && continue
        echo "$pid"
    done
}
alive()   { [ -n "$(pids_of "$1")" ]; }

ensure_ros_environment() {
    # 当前架构不需要 Discovery Server。保留这个门函数只为让启动流程显式表达环境边界。
    return 0
}

stop_pattern() {  # 优雅停 -> 强杀
    local pat="$1" p
    for p in $(pids_of "$pat"); do
        kill -INT "$p" 2>/dev/null || sudo kill -INT "$p" 2>/dev/null || true
    done
    for i in $(seq 1 6); do alive "$pat" || return 0; sleep 1; done
    for p in $(pids_of "$pat"); do
        kill -TERM "$p" 2>/dev/null || sudo kill -TERM "$p" 2>/dev/null || true
    done; sleep 2
    alive "$pat" || return 0
    warn "  $pat 仍未退, 强杀"
    for p in $(pids_of "$pat"); do
        kill -9 "$p" 2>/dev/null || sudo kill -9 "$p" 2>/dev/null || true
    done; sleep 2
}

ROS_PROCS='ros2 launch|component_container|sllidar_node|laser_filters|ekf_filter_node|ros_robot_controller|odom_publisher|cmd_vel_mux|servo_controller|robot_state_publisher|joint_state_publisher|imu_calib|imu_filter|complementary_filter|ekf_loc|info_bridge|tf_fresh|cloud_sniffer|rtabmap|sync_slam_toolbox|async_slam_toolbox|controller_server|planner_server|bt_navigator|behavior_server|velocity_smoother|smoother_server|waypoint_follower|nav2_map_server|map_server|amcl'

clean_legacy_fastrtps_artifacts() {
    local n
    n=$(ls /dev/shm/ 2>/dev/null | command grep -c fastrtps)
    if [ "$n" -gt 0 ]; then
        rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps* 2>/dev/null
        log "清理历史 FastDDS 残留 ${n} 段（当前运行不使用）"
    fi
}

stop_all() {
    log "停止全部服务 (优雅→强杀)..."
    # 只清理历史遗留进程，当前启动链不创建这些进程。
    stop_pattern 'robot_watchdog\.sh'
    stop_pattern 'chassis_watchdog\.sh'
    stop_pattern 'web_watchdog\.sh'
    stop_pattern 'dds_watchdog\.sh'
    stop_pattern 'server\.py'
    stop_pattern 'ekf_loc\.py'
    stop_pattern 'nav_ekf\.launch\.py'
    stop_pattern 'slam_base\.launch\.py'
    stop_pattern 'lidar\.launch\.py'
    stop_pattern 'controller\.launch\.py'
    # 扫尾: 上面没覆盖到的孤儿节点
    # sudo 必须带: 相机/桥/rtabmap 全是 root 属主, ubuntu 直接 kill 无效且错误被吞
    # 所有残留节点必须清理成功后再继续。
    local leftovers
    leftovers=$(pids_of "$ROS_PROCS" || true)
    if [ -n "${leftovers// /}" ]; then
        warn "发现孤儿节点, 清理: $(echo $leftovers | tr '\n' ' ')"
        echo "$leftovers" | xargs -r sudo kill -9 2>/dev/null; sleep 2
    fi
    local remaining
    remaining=$(pids_of "$ROS_PROCS" || true)
    if [ -n "${remaining// /}" ]; then
        err "仍有进程残留, 请检查: $(ps -o pid=,args= -p $(echo "$remaining" | tr '\n' ' ') 2>/dev/null | head -5)"
    else
        log "全部进程已停"
    fi
    clean_legacy_fastrtps_artifacts
}

# ---------- USB / 设备 ----------
usb_fix_power() {
    log "关闭全部 USB 设备自动挂起 (防雷达失电)..."
    for d in /sys/bus/usb/devices/*/power/control; do
        [ -w "$d" ] || d_sudo=1
        echo on 2>/dev/null > "$d" || echo on | sudo tee "$d" >/dev/null 2>&1
    done
}

find_dev() {  # $1=idProduct  $2=ttyUSB|ttyACM  → 输出 /dev/ttyXXX
    local d
    for d in /dev/$2*; do
        [ -e "$d" ] || continue
        if udevadm info -a -n "$d" 2>/dev/null | command grep -q "idProduct}==\"$1\""; then
            echo "$d"; return 0
        fi
    done
    return 1
}

link_devs() {
    local lidar_dev rrc_dev
    lidar_dev=$(find_dev 7523 ttyUSB) || lidar_dev=$(find_dev 7523 ttyACM)
    rrc_dev=$(find_dev 55d4 ttyACM)
    if [ -n "$lidar_dev" ]; then
        sudo ln -sf "$lidar_dev" /dev/lidar; sudo chmod 666 "$lidar_dev" 2>/dev/null
        log "雷达: $lidar_dev → /dev/lidar"
    else
        err "找不到雷达设备 (1a86:7523), 检查 USB 线/供电"
    fi
    if [ -n "$rrc_dev" ]; then
        sudo ln -sf "$rrc_dev" /dev/rrc; sudo chmod 666 "$rrc_dev" 2>/dev/null
        log "扩展板: $rrc_dev → /dev/rrc"
    else
        err "找不到扩展板设备 (1a86:55d4)"
    fi
    [ -n "$lidar_dev" ] && [ -n "$rrc_dev" ]
}

lidar_usb_path() {  # 雷达的 USB 物理路径 (authorized 断电用)
    local d
    d=$(find_dev 7523 ttyUSB) || d=$(find_dev 7523 ttyACM)
    [ -n "$d" ] || return 1
    udevadm info -q path -n "$d" 2>/dev/null | tr '/' '\n' \
        | command grep -E '^1-[0-9]+(\.[0-9]+)*$' | tail -1
}

lidar_probe() {  # 硬件直连探测, 0=应答正常
    python3 - "$1" <<'PYEOF' 2>/dev/null
import serial, sys, time
try:
    s = serial.Serial(sys.argv[1], 115200, timeout=1.0)
except Exception:
    sys.exit(2)
time.sleep(0.3); s.reset_input_buffer()
s.write(b'\xa5\x50'); time.sleep(0.7)
r = s.read(64)
try:
    s.write(b'\xa5\x25'); s.close()
except Exception:
    pass
sys.exit(0 if r.startswith(bytes([0x5a])) or r.startswith(bytes([0xa5])) else 1)
PYEOF
}

lidar_heal() {  # 断电软重插 + 重探测, 最多3轮
    local i dev path
    for i in 1 2 3; do
        dev=$(readlink -f /dev/lidar 2>/dev/null)
        if [ -n "$dev" ] && lidar_probe "$dev"; then
            log "雷达硬件应答正常 ($dev)"; return 0
        fi
        warn "雷达无应答 (第${i}轮), USB 断电重插..."
        path=$(lidar_usb_path)
        if [ -n "$path" ] && [ -d "/sys/bus/usb/devices/$path" ]; then
            echo 0 | sudo tee /sys/bus/usb/devices/$path/authorized >/dev/null
            sleep 2
            echo 1 | sudo tee /sys/bus/usb/devices/$path/authorized >/dev/null
            sleep 3
        else
            warn "找不到雷达 USB 路径"
        fi
        usb_fix_power >/dev/null
        link_devs >/dev/null
    done
    dev=$(readlink -f /dev/lidar 2>/dev/null)
    [ -n "$dev" ] && lidar_probe "$dev"
}

# ---------- ROS 话题健康检查 (干净退出的 python, 不用 ros2 CLI 防 SHM 污染) ----------
cat >/tmp/.robot_check.py <<'PYEOF'
import rclpy, sys, time
topic, mtype, timeout = sys.argv[1], sys.argv[2], float(sys.argv[3])
mod = {'odom': 'nav_msgs.msg', 'scan': 'sensor_msgs.msg', 'battery': 'std_msgs.msg', 'imu': 'sensor_msgs.msg'}[topic]
msg = __import__(mod, fromlist=['msg'])
name = {'odom': 'Odometry', 'scan': 'LaserScan', 'battery': 'UInt16', 'imu': 'Imu'}[topic]
Cls = getattr(msg, name)
rclpy.init()
n = rclpy.create_node('robot_check_%s' % topic)
cnt = [0]
n.create_subscription(Cls, '/' + topic, lambda m: cnt.__setitem__(0, cnt[0] + 1), 1)
t0 = time.time()
while time.time() - t0 < timeout and cnt[0] < 5:
    rclpy.spin_once(n, timeout_sec=0.5)
if topic == 'battery' and cnt[0]:
    pass
rclpy.shutdown()
sys.exit(0 if cnt[0] >= 5 else 1)
PYEOF

check_topic() {  # $1=odom|scan|battery $2=超时秒
    # 必须同 DDS_ENV: 探针是 CLIENT 参与者, 裸跑=组播域里探 CLIENT 域话题=永远探不到
    # DDS 首次发现和 Python 导入都可能占用数秒，给探针一个额外启动窗口，
    # 否则 status 会把短暂发现延迟误报成传感器死机。
    local probe_timeout=$(( $2 + 8 ))
    timeout "$probe_timeout" env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; exec python3 /tmp/.robot_check.py $1 ${1} $2" >/dev/null 2>&1
}


camera_topics_ok() {
    local probe=/tmp/.camera_check.py
    cat >"$probe" <<'PYEOF'
import rclpy, sys, time
from sensor_msgs.msg import Image, CameraInfo
from rclpy.qos import qos_profile_sensor_data
rclpy.init()
n = rclpy.create_node('camera_health_probe')
counts = {'rgb': 0, 'depth': 0, 'info': 0}
n.create_subscription(Image, '/depth_cam/rgb/image_raw', lambda m: counts.__setitem__('rgb', counts['rgb'] + 1), qos_profile_sensor_data)
n.create_subscription(Image, '/depth_cam/depth/image_raw', lambda m: counts.__setitem__('depth', counts['depth'] + 1), qos_profile_sensor_data)
n.create_subscription(CameraInfo, '/depth_cam/rgb/camera_info', lambda m: counts.__setitem__('info', counts['info'] + 1), qos_profile_sensor_data)
t0 = time.time()
while time.time() - t0 < 7 and min(counts.values()) < 3:
    rclpy.spin_once(n, timeout_sec=0.2)
n.destroy_node()
rclpy.shutdown()
sys.exit(0 if min(counts.values()) >= 3 else 1)
PYEOF
    timeout 15 env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; exec python3 $probe" >/dev/null 2>&1
}

# ---------- 启动 ----------
start_chassis() {
    ensure_ros_environment || return 1
    # 全车统一看护幂等拉起: odom断流/IMU死/web挂死/DDS膨胀/USB挂起回归, 全归它管
    # 必须用 alive()(判断输出)而非 pids_of 返回码: pgrep|while 管道恒 return 0,
    log "启动底盘 (controller.launch)..."
    setsid nohup env $DDS_ENV $DISABLED_MOTOR_IDS bash -c "$ROS_SETUP >/dev/null 2>&1 && \
        need_compile=False LIDAR_TYPE=A1 MACHINE_TYPE=JetAuto DEPTH_CAMERA_TYPE=AstraPlus \
        ros2 launch controller controller.launch.py" > $LOGDIR/chassis.log 2>&1 &
    # 冷启动含 IMU 标定, 全链就绪要 30~45s — 10s 假死是误报, 循环等到 60s
    sleep 10
    local okodom=0 i
    for i in 1 2 3 4 5 6 7 8 9 10; do
        if check_topic odom 8; then okodom=1; break; fi; sleep 3   # 8s里环境加载占~4s, 勿再缩
    done
    if [ $okodom -eq 1 ]; then
        log "底盘 OK (odom 收到)"
    else
        err "底盘 odom 无输出, 看 $LOGDIR/chassis.log"
        return 1
    fi
    # imu 是接收线程存活的金标准 (电量太慢不适合开机自检)
    if check_topic imu 8; then
        log "IMU OK (板子上报正常, 电量也会跟着来)"
    else
        err "IMU 无数据 → 板子接收线程可能又崩了, 看 $LOGDIR/chassis.log 搜 recv_task"
        return 1
    fi
}

start_lidar() {
    ensure_ros_environment || return 1
    local i
    for i in 1 2 3; do
        log "启动雷达 (第${i}次)..."
        setsid nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
            need_compile=False LIDAR_TYPE=A1 \
            ros2 launch peripherals lidar.launch.py" > $LOGDIR/lidar.log 2>&1 &
        sleep 9
        if check_topic scan 14; then
            log "雷达 OK (scan 收到)"
            return 0
        fi
        warn "雷达 launch 未出数据"
        stop_pattern 'lidar.launch.py'
        stop_pattern 'sllidar_node'
        stop_pattern 'laser_filters'
        lidar_heal
    done
    err "雷达 3 次均失败, 看 $LOGDIR/lidar.log"
    return 1
}

start_web() {
    ensure_ros_environment || return 1
    log "启动网页控制 (:8090)..."
    cd /home/ubuntu/web_control
    # web.log 改覆盖写: 追加模式下 grep '已启动' 会命中历史残行 → 假"网页 OK".
    setsid nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
        exec python3 server.py" > $LOGDIR/web.log 2>&1 &
    local tw=0
    until command grep -q '已启动' $LOGDIR/web.log 2>/dev/null || [ $tw -ge 15 ]; do sleep 1; tw=$((tw+1)); done
    if command grep -q '已启动' $LOGDIR/web.log 2>/dev/null && alive '[s]erver\.py'; then
        local ip
        ip=$(hostname -I 2>/dev/null | awk '{print $1}')
        log "网页 OK → http://${ip:-<车IP>}:8090"
    else
        err "网页服务启动异常, 看 $LOGDIR/web.log"
        return 1
    fi
}

start_supervisor() {
    if alive 'diag_tools/robot_supervisor[.]sh'; then
        log "健康看护已运行"
        return 0
    fi
    log "启动单一健康看护"
    setsid nohup env "$RMW_IMPL" bash /home/ubuntu/diag_tools/robot_supervisor.sh > /tmp/robot_supervisor.log 2>&1 &
}

stop_supervisor() {
    # 全量重启前必须先停看护, 否则它会在网页/雷达/底盘清理的间隙抢先拉起一套,
    # 造成 8090 端口冲突或重复 ROS 驱动. 仅匹配独立 supervisor 壳进程.
    local p
    for p in $(pgrep -f '^bash /home/ubuntu/diag_tools/robot_supervisor[.]sh$' 2>/dev/null || true); do
        sudo kill -TERM "$p" 2>/dev/null || true
    done
    sleep 1
    for p in $(pgrep -f '^bash /home/ubuntu/diag_tools/robot_supervisor[.]sh$' 2>/dev/null || true); do
        sudo kill -KILL "$p" 2>/dev/null || true
    done
}

start_nav() {
    if [ ! -f "$MAP" ]; then err "地图不存在: $MAP"; return 1; fi
    ensure_ros_environment || return 1
    # 3D建图结束后相机保持热态; 导航吃CPU, 顺手杀掉腾资源
    for p in $(pids_of 'astra.launch.py|camera_container'); do sudo kill -9 $p 2>/dev/null; done
    log "启动导航栈 (无AMCL, 全独立进程版, 不含自动定位)..."
    # 并发竞态在 Nano 上随缘卡死 (6 轮 3 成 3 败), 独立进程无此病
    nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
        need_compile=False \
        ros2 launch /home/ubuntu/diag_tools/nav_standalone.launch.py map:=$MAP" > $LOGDIR/nav_ekf.log 2>&1 &
    # 改人工校准: 网页地图「📍校准位置」点车位拖朝向 → set_pose → nav-loc 起 EKF.
    # 就绪判定只看 localization 组 (map_server, 不等TF); navigation 组等 TF
    local tw=0
    until command grep -aq 'lifecycle_manager_localization.*Managed nodes are active' $LOGDIR/nav_ekf.log 2>/dev/null || [ $tw -ge 60 ]; do
        sleep 3; tw=$((tw+3))
    done
    if ! command grep -aq 'lifecycle_manager_localization.*Managed nodes are active' $LOGDIR/nav_ekf.log 2>/dev/null; then
        err "map_server 未就绪(90s), 看 $LOGDIR/nav_ekf.log"; return 1
    fi
    log "导航栈就绪 — 请在网页地图「📍校准位置」点车位并拖出朝向"
}

show_status() {
    local c=0
    echo "════════ JetAuto 服务状态 ════════"
    for item in "底盘:controller.launch.py" "雷达:lidar.launch.py" "网页:server\.py" \
                "导航:nav_standalone.launch.py|nav2_" "定位:ekf_loc\.py" "建图:rtabmap_slam/rtabmap|slam_base.launch.py"; do
        local name="${item%%:*}" pat="${item#*:}"
        if [ "$name" = "网页" ]; then
            if alive "$pat" && curl -fsS --max-time 2 http://127.0.0.1:8090/health >/dev/null 2>&1; then
                echo "  ${C_GREEN}●${C_OFF} $name 运行中"
            else
                echo "  ${C_RED}○${C_OFF} $name 未运行或无响应"
            fi
        elif alive "$pat"; then
            echo "  ${C_GREEN}●${C_OFF} $name 运行中"
        else
            echo "  ${C_RED}○${C_OFF} $name 未运行"
        fi
    done
    echo "────────────────────────────────"
    if alive 'controller.launch.py'; then
        if check_topic odom 10; then echo "  ${C_GREEN}✓${C_OFF} odom 数据流正常"; else echo "  ${C_RED}✗${C_OFF} odom 无数据"; fi
        if check_topic imu 10; then echo "  ${C_GREEN}✓${C_OFF} imu 数据流正常"; else echo "  ${C_RED}✗${C_OFF} imu 无数据(接收线程死)"; fi
    fi
    if alive 'lidar.launch.py'; then
        if check_topic scan 14; then echo "  ${C_GREEN}✓${C_OFF} scan 数据流正常"; else echo "  ${C_RED}✗${C_OFF} scan 无数据"; fi
    fi
    if [ -f /tmp/robot_camera_required ] || alive 'camera_container'; then
        if camera_topics_ok; then echo "  ${C_GREEN}✓${C_OFF} camera RGB/depth/info 数据流正常"; else echo "  ${C_RED}✗${C_OFF} camera 数据流异常"; fi
    fi
    local shm
    shm=$(ls /dev/shm/ 2>/dev/null | command grep -c fastrtps)
    echo "  SHM 段数: $shm"
    local ip; ip=$(hostname -I 2>/dev/null | awk '{print $1}')
    echo "  网页: http://${ip:-?}:8090"
}

cam_usb_prep() {
    # 相机四件套: usbfs内核缓冲上限 + 声卡驱动抢接口 ×2 + 彩色头被uvcvideo占/usbfs残留
    # usbfs_memory_mb默认16MB: libuvc用户态深度流(isoc缓冲)1分钟内耗尽→深度流死,
    #   提到1000后实测30Hz满速活过2分钟; sysfs运行时参数, 重启即复位, 必须每次设
    if [ "$(cat /sys/module/usbcore/parameters/usbfs_memory_mb 2>/dev/null)" != "1000" ]; then
        echo 1000 | sudo tee /sys/module/usbcore/parameters/usbfs_memory_mb >/dev/null
        echo "  usbfs_memory_mb 16→1000 (深度流续命)"
    fi
    local i d
    for i in 1 2; do
        echo "1-2.2.1:1.$i" | sudo tee /sys/bus/usb/drivers/snd-usb-audio/unbind >/dev/null 2>&1
    done
    # 两个头都断电硬复位: 开机时snd-usb-audio绑过深度头音频接口, 仅解绑救不回
    # 固件状态(深度流零帧实测); 断电重置是唯一可靠复位. 复位后驱动会重绑, 再解绑.
    for dev in 1-2.2.1 1-2.2.2; do
        echo 0 | sudo tee /sys/bus/usb/devices/$dev/authorized >/dev/null 2>&1
        sleep 3
        echo 1 | sudo tee /sys/bus/usb/devices/$dev/authorized >/dev/null 2>&1
        sleep 4
    done
    for i in 1 2; do
        echo "1-2.2.1:1.$i" | sudo tee /sys/bus/usb/drivers/snd-usb-audio/unbind >/dev/null 2>&1
    done
    d=$(readlink /sys/bus/usb/devices/1-2.2.2:1.0/driver 2>/dev/null)
    if echo "$d" | command grep -q 'uvcvideo'; then
        echo '1-2.2.2:1.0' | sudo tee /sys/bus/usb/drivers/uvcvideo/unbind >/dev/null 2>&1
    fi
    echo '1-2.2.2:1.0' | sudo tee /sys/bus/usb/drivers/uvcvideo/unbind >/dev/null 2>&1
    usb_fix_power >/dev/null
}

cam_healthy() {
    # 判活只看真故障: RTPS_TRANSPORT 的 SHM init_port Failed 是 kill -9 残锁噪音,
    pgrep -f camera_container >/dev/null \
        && ! command grep 'Failed' $LOGDIR/camera.log 2>/dev/null | command grep -qv RTPS_TRANSPORT
}

camera_cold_start() {
    # 全冷启动: 杀旧容器(不死会占usbfs打架) + USB硬复位 + 清SHM死端口 + 起相机, 共约45秒
    for p in $(pids_of 'astra.launch.py|camera_container'); do sudo kill -9 $p 2>/dev/null; done
    cam_usb_prep
    # 只清 root 属主的 SHM 死端口(相机/桥/rtabmap 全是 root); ubuntu 属主的底盘在用, 别碰
    # 注意: 只能趁相机没起时清 — 相机活着时它的 root 端口文件也在里面, 误删=弄死热复用
    sudo find /dev/shm -maxdepth 1 -name 'fastrtps_port*' -user root -delete 2>/dev/null
    # 相机: libuvc 需要 root + 内核驱动不占接口; 彩色640x480是最低支持档, 深度320x240省USB
    log "冷启动深度相机 (USB硬复位约15秒 + 起进程, 共约45秒)..."
    nohup sudo env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
        need_compile=False ros2 launch \
        /home/ubuntu/ros2_ws/src/peripherals/launch/include/astra.launch.py \
        enable_ir:=false enable_point_cloud:=false \
        color_width:=640 color_height:=480 color_fps:=30 \
        depth_width:=320 depth_height:=240 depth_fps:=30" > $LOGDIR/camera.log 2>&1 &
    local t0=$(date +%s)
    until command grep -q 'Current node pid' $LOGDIR/camera.log 2>/dev/null \
          || [ $(( $(date +%s) - t0 )) -gt 40 ]; do sleep 2; done
    sleep 8
    if cam_healthy; then
        log "相机 OK ($(ps aux | command grep camera_container | command grep -v grep | awk '{print $3"%"}' | head -1) CPU)"
    else
        err "相机启动异常, 看 $LOGDIR/camera.log"; return 1
    fi
    # serial write Errno5 暴毙, 电量/IMU/odom 全静默, 极像"检测被搞没了") —
    # 冷启动完必查底盘, 死了自动拉起(此刻尚未配对建图, odom 清零无害)
    if ! check_topic odom 8; then
        warn "相机复位连坐底盘串口, 自动重启底盘..."
        bash "$0" chassis || { err "底盘自动重启失败, 手动跑: bash $0 chassis"; return 1; }
        log "底盘已恢复"
    fi
}


camera_heal() {
    if camera_topics_ok; then
        log "相机真实数据流正常, 无需恢复"
        return 0
    fi
    warn "相机容器或 RGB/Depth/CameraInfo 数据流异常, 执行冷重启"
    camera_cold_start || return 1
    camera_topics_ok || { err "相机冷重启后数据流仍异常"; return 1; }
    touch /tmp/robot_camera_required
    log "相机真实数据流已恢复"
}

pairing_rounds() {
    # $@=轮次号; 返回0=配对成功(db写入节点). 每轮: 杀旧(含壳树)→launch→等detection行→轮询db
    # 旧脚本80秒判死重开纯属误杀. 现在每轮耐心撑到100秒, db一写入立刻收工.
    #   死法A: 同步真挨饿(慢热, 值得等) → 日志只有 'Did not receive';
    #   死法B: 同步通了但查TF炸('Could not convert rgb/depth') → 值得立即重拉桥,
    #          等满100秒也修不好(tf_fresh桥死了不会再活过来).
    local round dbsz t0 hungry gaveup tfheals=0 cvt
    for round in "$@"; do
        for p in $(pids_of 'rtabmap_slam/rtabmap|rtabmap_rgbd[.]launch|depth_cam[_]link'); do
            sudo kill -9 $p >/dev/null 2>&1
        done
        sleep 2
        nohup sudo env $DDS_ENV \
            bash -c "$ROS_SETUP >/dev/null 2>&1 && need_compile=False \
            ros2 launch /home/ubuntu/diag_tools/rtabmap_rgbd.launch.py" > $LOGDIR/rtabmap.log 2>&1 &
        t0=$(date +%s)
        until command grep -qE 'detection rate|died' $LOGDIR/rtabmap.log 2>/dev/null \
              || [ $(( $(date +%s) - t0 )) -gt 30 ]; do sleep 1; done
        # 耐心轮询: db一超空库基线(98304B)立刻成功; 撑满100秒没动静/进程死了才算这轮输
        gaveup=0
        while [ $(( $(date +%s) - t0 )) -le 100 ]; do
            dbsz=$(sudo stat -c%s /root/.ros/rtabmap.db 2>/dev/null || echo 0)
            if [ "$dbsz" -gt 98304 ]; then
                log "  第${round}轮配对成功: db=$((dbsz/1024))KB 已写入节点 (耗时$(( $(date +%s) - t0 ))秒)"
                return 0
            fi
            # 快速失败: TF链故障检出 → 重拉桥, 杀本轮重开(全场最多自愈2次, 防打转).
            # 必须等轮内≥35秒才触发: rtabmap刚加入时TF握手窗内报几条convert错误是
            # 真故障(桥死)的错误会持续增长, 35秒后仍在涨才是自愈信号.
            cvt=$(command grep -c 'Could not convert' $LOGDIR/rtabmap.log 2>/dev/null || true)
            age=$(( $(date +%s) - t0 ))
            if [ "$cvt" -ge 6 ] && [ $age -ge 35 ] && [ $tfheals -lt 2 ]; then
                tfheals=$((tfheals+1))
                log "  第${round}轮检出TF链故障(同步已通但查TF炸×${cvt}) → 重拉桥自愈 (第${tfheals}/2次)"
                launch_bridges || return 1
                break
            fi
            if ! alive 'rtabmap_slam/rtabmap'; then gaveup=1; break; fi
            # 启动时的体检门管不到配对中 — 挨饿轮内探不到 camera_info_sync 就地冷重启
            local age2=$(( $(date +%s) - t0 ))
            if [ $age2 -ge 40 ] && ! cidx_alive; then
                log "  第${round}轮检出数据流僵死(cidx探不到) → 冷重启相机..."
                camera_cold_start || return 1
                launch_bridges || return 1
                break
            fi
            sleep 1
        done
        hungry=$(command grep -c 'Did not receive' $LOGDIR/rtabmap.log 2>/dev/null || true)
        if [ $gaveup -eq 1 ]; then
            log "  第${round}轮 rtabmap 进程暴毙, 重开..."
        else
            log "  第${round}轮没配上 (挨饿${hungry}条), 重试..."
        fi
    done
    return 1
}

launch_bridges() {
    # 三座桥: 相机info戳桥(戳差268ms) / 底盘TF新鲜桥(落后0.7~2.7s) / 云图快照守护(结束渲染用)
    for p in $(pids_of 'info_bridge\.py|tf_fresh\.py|cloud_sniffer\.py'); do sudo kill -9 "$p" 2>/dev/null; done
    sleep 2
    log "启动桥 (info_bridge + tf_fresh + cloud_sniffer)..."
    for bridge in info_bridge tf_fresh cloud_sniffer; do
        nohup sudo env $DDS_ENV \
            bash -c "$ROS_SETUP >/dev/null 2>&1 && python3 /home/ubuntu/diag_tools/$bridge.py" \
            > $LOGDIR/$bridge.log 2>&1 &
    done
    local nb=0 i2
    for i2 in $(seq 1 20); do
        nb=0
        for bridge in info_bridge tf_fresh cloud_sniffer; do
            pgrep -f "diag_tools/$bridge.py" >/dev/null && nb=$((nb+1))
        done
        [ $nb -eq 3 ] && break
        sleep 0.5
    done
    [ $nb -eq 3 ] && log "桥 OK (×3)" || { err "桥只起了 $nb/3, 看 $LOGDIR/{info_bridge,tf_fresh,cloud_sniffer}.log"; return 1; }
}

cidx_alive() {
    # (热相机2.5h后isoc深度流衰减, rgb/info仍活) 旧单路体检抓不到.
    # 用 python rclpy 探针不用 ros2 CLI: CLI 自身加载3~4s+CLIENT首发现0.9s 塞 5s timeout
    sudo env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && timeout 20 python3 -c \"
import rclpy, time
from sensor_msgs.msg import CameraInfo
rclpy.init()
n = rclpy.create_node(\\\"cidx_probe\\\")
got = [0]
n.create_subscription(CameraInfo, \\\"/depth_cam/rgb/camera_info_sync\\\", lambda m: got.__setitem__(0, 1), 5)
t0 = time.time()
while time.time() - t0 < 12 and not got[0]:
    rclpy.spin_once(n, timeout_sec=0.3)
n.destroy_node(); rclpy.shutdown()
exit(0 if got[0] else 1)
\"" >/dev/null 2>&1
}

start_rtabmap() {
    ensure_ros_environment || return 1
    for p in $(pids_of 'info_bridge\.py|tf_fresh\.py|cloud_sniffer\.py'); do sudo kill -9 "$p" 2>/dev/null; done
    for p in $(pids_of 'rtabmap_rgbd[.]launch|depth_cam[_]link'); do sudo kill -9 $p 2>/dev/null; done
    sleep 2
    # tf_fresh v2 覆盖 — 静态TF(camera_link⇒光学系)现在按5Hz周期重播在/tf(volatile),
    # 热相机照样能被 rtabmap 看见. 热复用省 USB硬复位15s+起进程30s (~45秒), 免碰集线器
    # (碰集线器会连坐底盘重枚举, 底盘recv_task死=IMU/电量静默). 体检门兜底照旧.
    if cam_healthy; then
        log "相机存活, 热复用 (跳过冷启动~45秒)"
    else
        camera_cold_start || return 1
    fi
    # CPU 调度: 降非关键(joint_state/web), 抬 TF/odom 之源(底盘+odom_publisher).
    # 实际反手降到最低档) → 满载时 odom 管线饥饿 → 位姿戳滞后 → rtabmap yaw 先验误差
    # 原地转一圈可累计十几度 → 点云错位重影 = 图"撕裂".
    for pat in 'joint_state_publisher' 'server\.py'; do
        for p in $(pids_of "$pat"); do sudo renice 15 -p $p >/dev/null 2>&1; done
    done
    for pat in 'ros_robot_controller' 'odom_publisher' 'ekf_filter_node'; do
        for p in $(pids_of "$pat"); do sudo renice -5 -p $p >/dev/null 2>&1; done
    done
    launch_bridges || return 1
    # 体检门: 15秒内探不到 camera_info_sync → 热相机就地冷重启(相机+桥全套), 冷相机则报错.
    local probe_t0=$(date +%s)
    until cidx_alive || [ $(( $(date +%s) - probe_t0 )) -gt 15 ]; do sleep 2; done
    if ! cidx_alive; then
        log "camera_info 桥不通 → 重拉桥再检一次..."
        launch_bridges || return 1
        sleep 5
        if ! cidx_alive; then
            # 热复用场景: 桥重拉了还探不通 = 旧相机进程活着但数据流已僵死, 冷重启兜底
            log "桥重拉仍不通 → 冷重启相机后全套再检..."
            camera_cold_start || return 1
            launch_bridges || return 1
            sleep 5
            cidx_alive || { err "camera_info_sync 无发布 (桥/相机异常), 看 $LOGDIR/info_bridge.log"; return 1; }
        fi
    fi
    # rtabmap 配对: 慢热是常态(见 pairing_rounds 注释), 耐心等+自动重试;
    # 热相机若 6 轮全败 = 疑似进程活着但数据流卡死 → 冷重启相机再战3轮兜底
    log "启动 rtabmap (RGB-D, 耐心配对 + 自动重试)..."
    sudo rm -f /root/.ros/rtabmap.db
    if [ "${BG:-0}" = "1" ]; then
        # 异步模式(用户要"几秒"): 准备段完成即返回, 配对确认后台跑,
        # 结果写 /tmp/vslam_pairing_status (progress→success/fail), 页面轮询该文件.
        echo progress > /tmp/vslam_pairing_status
        setsid nohup bash "$0" rtabmap-confirm > $LOGDIR/pairing_bg.log 2>&1 &
        log "rtabmap 已拉起, 配对确认在后台 (进度: cat /tmp/vslam_pairing_status)"
        return 0
    fi
    if ! pairing_rounds 1 2 3 4 5 6; then
        log "6轮均未配对 → 相机/USB可能僵死, 断电硬复位相机+重拉桥再战3轮..."
        camera_cold_start || return 1
        launch_bridges || return 1
        pairing_rounds 7 8 9 || { err "9轮均未配对, 看 $LOGDIR/rtabmap.log"; return 1; }
    fi
    log "rtabmap 配对成功, 可以开动小车了 (慢速)"
}

rtabmap_confirm() {
    # 后台配对确认 (rtabmap-bg 的异步尾段): 结果原子写 status 文件
    local status=${2:-/tmp/vslam_pairing_status}
    echo progress > "$status"
    if pairing_rounds 1 2 3 4 5 6; then
        echo success > "$status"
        log "rtabmap 配对成功, 可以开动小车了 (慢速)"
        return 0
    fi
    log "6轮均未配对 → 相机/USB可能僵死, 断电硬复位相机+重拉桥再战3轮..."
    camera_cold_start || { echo fail > "$status"; return 1; }
    launch_bridges || { echo fail > "$status"; return 1; }
    if pairing_rounds 7 8 9; then
        echo success > "$status"
        log "rtabmap 配对成功, 可以开动小车了 (慢速)"
    else
        echo fail > "$status"
        err "9轮均未配对, 看 $LOGDIR/rtabmap.log"
        return 1
    fi
}

stop_rtabmap() {
    # SIGINT → 等自然退出(rtabmap收尾要存db, db越大越久) → 备份; 30秒不退才强杀.
    log "停 rtabmap (优雅退出会自动存 db 到 /root/.ros/, 最长等30秒)..."
    for p in $(pids_of 'rtabmap_slam/rtabmap'); do sudo kill -INT $p 2>/dev/null; done
    local i dbsz bak killed=0
    for i in $(seq 1 30); do alive 'rtabmap_slam/rtabmap' || break; sleep 1; done
    if alive 'rtabmap_slam/rtabmap'; then
        killed=1
        warn "rtabmap 30秒未自然退出, 强杀 (db可能写到一半)"
        for p in $(pids_of 'rtabmap_slam/rtabmap'); do sudo kill -9 $p 2>/dev/null; done
        sleep 2
    fi
    # 成果自动备份: 每轮结束把 db 存进 ~/maps/vslam_*.db (start 会删库重建, 不备份=丢地图)
    dbsz=$(sudo stat -c%s /root/.ros/rtabmap.db 2>/dev/null || echo 0)
    if [ "$dbsz" -gt 98304 ]; then
        bak=/home/ubuntu/maps/vslam_$(date +%m%d_%H%M%S).db
        sudo cp /root/.ros/rtabmap.db "$bak" && sudo chown ubuntu:ubuntu "$bak" \
            && log "地图库已备份 → $bak ($((dbsz/1024))KB)"
        [ $killed -eq 1 ] && warn "该db是强杀所得, 用 RTAB-Map Database Viewer 打开验证"
    fi
    # — 热复用是伪优化, 停机冷重启相机是必要成本(45s). 换来的是配对确定15s.
    log "停相机..."
    for p in $(pids_of 'astra.launch.py|camera_container'); do sudo kill -INT $p 2>/dev/null; done
    sleep 4
    for p in $(pids_of 'astra.launch.py|camera_container'); do sudo kill -9 $p 2>/dev/null; done
    log "停桥 (info_bridge/tf_fresh/cloud_sniffer, 快照文件保留给渲染用)..."
    for p in $(pids_of 'info_bridge\.py|tf_fresh\.py|cloud_sniffer\.py'); do sudo kill -9 "$p" 2>/dev/null; done
    log "停 launch 壳树 (rtabmap_rgbd launch + static TF 孤儿, 不杀会逐轮堆叠)..."
    for p in $(pids_of 'rtabmap_rgbd[.]launch|depth_cam[_]link'); do sudo kill -9 $p 2>/dev/null; done
    log "RTAB-VSLAM 已停"
}

# ---------- 主流程 ----------
case "${1:-all}" in
    stop)
        stop_supervisor
        rm -f /tmp/robot_camera_required
        stop_all ;;
    status)
        show_status ;;
    lidar-heal)
        usb_fix_power; lidar_heal ;;
    camera-heal)
        camera_heal ;;
    supervisor)
        exec /home/ubuntu/diag_tools/robot_supervisor.sh ;;
    full)
        stop_supervisor
        bash "$0" all || exit 1
        camera_heal || exit 1
        touch /tmp/robot_camera_required
        start_supervisor
        show_status ;;
    chassis)
        supervisor_was_running=0
        alive 'diag_tools/robot_supervisor[.]sh' && supervisor_was_running=1
        stop_supervisor
        stop_pattern 'controller.launch.py'
        # launch 死了子节点不一定跟着死 — 失败重启会叠双层栈(双IMU/双odom污染EKF+锁SHM端口)
        for pat in ekf_filter_node ros_robot_controller odom_publisher cmd_vel_mux servo_controller \
                   'imu_calib|apply_calib' complementary_filter robot_state_publisher joint_state_publisher; do
            stop_pattern "$pat" >/dev/null 2>&1
        done
        usb_fix_power; link_devs; start_chassis
        [ "$supervisor_was_running" -eq 1 ] && start_supervisor
        ;;
    lidar)
        supervisor_was_running=0
        alive 'diag_tools/robot_supervisor[.]sh' && supervisor_was_running=1
        stop_supervisor
        stop_pattern 'lidar.launch.py'
        # launch 死了子节点不一定跟着死 — 必须显式清, 否则出"幽灵filter双发/scan"害死SLAM
        stop_pattern 'sllidar_node'; stop_pattern 'laser_filters'
        usb_fix_power; link_devs; lidar_heal; start_lidar
        [ "$supervisor_was_running" -eq 1 ] && start_supervisor
        ;;
    web)
        supervisor_was_running=0
        alive 'diag_tools/robot_supervisor[.]sh' && supervisor_was_running=1
        stop_supervisor
        stop_pattern 'server\.py'; start_web
        [ "$supervisor_was_running" -eq 1 ] && start_supervisor
        ;;
    nav)
        bash "$0" nav-stop
        # 底盘/雷达没跑就先全量启动再导航
        if ! alive 'controller.launch.py' || ! alive 'lidar.launch.py'; then
            warn "底盘/雷达未运行, 先全量启动..."
            bash "$0" all || { err "全量启动失败"; exit 1; }
        fi
        # 但脚本直调没有 → slam_toolbox 5Hz 发图把 ekf 的匹配场污染, acc 永远 0.
        # 起导航前先清两种建图(不存图 — 导航的前提就是建图已结束存好图)
        if alive 'slam_(base|async)[.]launch[.]py' || alive 'rtabmap_slam/rtabmap'; then
            warn "检测到建图在跑, 先停建图再导航 (两者不能共存)..."
            stop_pattern 'slam_(base|async)[.]launch[.]py'
            stop_pattern 'async_slam_toolbox_node'
            stop_pattern 'rtabmap_slam/rtabmap'
            sleep 2
        fi
        start_nav || exit 1
        # 全图粗搜→细搜, 静止可用, 区分度极好 — 全图均值0.056 vs 真值0.84).
        # 成功 → 该位姿接 EKF 融合跟踪; 失败 → 人工校准兜底.
        mout=""
        mout=$(nice -n 15 env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; \
            timeout 90 python3 /home/ubuntu/diag_tools/mcl_loc.py" 2>/dev/null \
            | command grep -a 'MCL_RESULT' | tail -1)
        if [[ -z "$mout" || "$mout" == *FAIL* ]]; then
            err "蒙特卡洛定位失败 — 请网页地图「📍校准位置」人工指认一次"
            exit 1
        fi
        read -r _ mx my myaw mconf <<< "$mout"
        case "$mx$my$myaw" in *[!0-9.-]*|'') err "MCL 输出解析异常: $mout"; exit 1;; esac
        log "蒙特卡洛定位成功: ($mx, $my, ${myaw}°) 置信 $mconf → 切换 EKF 融合"
        nohup nice -n 5 env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
            python3 /home/ubuntu/diag_tools/ekf_loc.py $mx $my $myaw" > $LOGDIR/ekf.log 2>&1 &
        sleep 14
        if ! command grep -qE 'acc=[1-9]' $LOGDIR/ekf.log 2>/dev/null; then
            warn "EKF 尚未确认收敛(不阻塞, MCL 位姿已可信)"
        fi
        # TF 就位 → navigation 组自动完成 activate
        tw2=0
        until [ "$(command grep -ac 'Managed nodes are active' $LOGDIR/nav_ekf.log 2>/dev/null)" -ge 2 ] || [ $tw2 -ge 60 ]; do
            sleep 3; tw2=$((tw2+3))
        done
        log "导航就绪 (蒙特卡洛初定位 + EKF 融合跟踪) — 可点图导航" ;;
    nav-loc)
        # 人工校准定位: nav-loc x y yaw° → 以该位姿起 ekf_loc (发 map->odom TF)
        if [ $# -lt 4 ]; then err "用法: start_robot.sh nav-loc x y yaw°"; exit 1; fi
        stop_pattern 'ekf_loc\.py'
        sleep 1
        nohup nice -n 5 env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
            python3 /home/ubuntu/diag_tools/ekf_loc.py $2 $3 $4" > $LOGDIR/ekf.log 2>&1 &
        log "EKF 定位已按 ($2, $3, $4°) 启动 — 地图稳定后即可点图导航" ;;
    nav-stop)
        stop_pattern 'ekf_loc\.py'
        stop_pattern 'nav_ekf\.launch\.py'
        stop_pattern 'nav_standalone\.launch\.py'
        # → 下轮同名冲突/组件加载卡死. container 与 nav2 独立节点都显式清.
        stop_pattern 'component_container_isolated'
        stop_pattern 'nav2_'
        log "导航/定位已停止" ;;
    rtabmap)
        if ! alive 'controller.launch.py'; then
            # 不再自动 bash $0 all: all 会 stop_all 杀掉调用方(server.py 触发时=流程自杀,
            err "底盘未运行 — 先跑 ~/start_robot.sh, 再开3D建图"
            exit 1
        fi
        stop_pattern 'slam_(base|async)\.launch\.py'
        # cam_usb_prep 不在这里调了: 相机热复用时跳过, 冷启动路径由 camera_cold_start 内部调
        start_rtabmap ;;
    rtabmap-bg)
        # 异步启动: 准备段(相机/桥/体检)完成即返回, 配对确认后台跑.
        # 网页按钮走这条路 — 用户点完几秒就见到实时画面, 配好自动推消息.
        if ! alive 'controller.launch.py'; then
            err "底盘未运行 — 先跑 ~/start_robot.sh, 再开3D建图 (不自动全量启动, 见 rtabmap 分支注释)"
            exit 1
        fi
        stop_pattern 'slam_(base|async)\.launch\.py'
        BG=1 start_rtabmap ;;
    rtabmap-confirm)
        # 后台配对确认 (由 rtabmap-bg 拉起), $2=status 文件
        rtabmap_confirm "$@" ;;
    rtabmap-stop)
        stop_rtabmap ;;
    all|*)
        stop_supervisor
        stop_all
        # The base stack starts without a camera. Remove the old health marker
        # before its intermediate status check. `full` recreates it after the
        # camera stream has been verified.
        rm -f /tmp/robot_camera_required
        usb_fix_power
        link_devs || { err "设备识别失败, 先排查 USB"; exit 1; }
        lidar_heal || warn "雷达硬件探测不过, 仍然尝试启动..."
        # 多为 DDS 冷启动窗口内探针超时误报(底盘进程实际已活), robot_watchdog 每30s
        # 探流兜底, 断流自动重启底盘.
        start_chassis || warn "底盘未就绪(多为DDS冷启动探针误报) — 继续, 看护将自动探测兜底"
        start_lidar || warn "雷达失败 — 可稍后 ~/start_robot.sh lidar 单独重试"
        start_web
        if [ "${1:-}" = nav ]; then start_nav; fi
        echo
        log "════ 完成 ════"
        show_status
        ;;
esac
