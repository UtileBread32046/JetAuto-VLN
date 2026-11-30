#!/bin/bash
# robot_watchdog.sh — 全车看护 v4 (11-16 重写, 极简哲学)
# =============================================================
# v3 的教训(11-15~16 实锤 13h 死循环):
#   1. 单次探针失败就动手 → 探针偶发失败率>0 时永远在重启, 越重启越乱
#   2. 一断流就重启 Discovery Server → server 重启破坏全体 participant
#      配对, 制造新的断流 → 自持死循环 (10:11/10:13/10:16 三次全是帮倒忙)
#   3. 无宽限期 → 重启后初始化窗口内再次误判
#   4. 双实例互相踩 (alive() 防重有竞态)
#
# v4 原则:
#   - 连续 2 次探针失败(≥60s 真断流)才动手, 单次失败只记录
#   - 永不重启 DDS Server (它是常驻地基, 重启=全楼断电)
#   - 动作阶梯: 连2次失败→重启底盘; 重启后仍连2次失败→全量重启(stop+start,
#     顺带清 SHM 治污染 — 这是唯一被实测证明有效的恢复动作)
#   - 每个动作后宽限期内只等不判 (时间戳落盘, 跨实例生效)
#   - flock 单实例硬互斥; 所有 spawn 点 9>&- (fd 无 close-on-exec, 不关则
#     锁被子进程树继承, watchdog 死后新实例永远起不来 — 11-16 实锤泄漏一遍)
# =============================================================
exec 9>>/tmp/robot_watchdog.lock
flock -n 9 || exit 0

DDS_ENV='FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/diag_tools/udp_only.xml ROS_DISCOVERY_SERVER=127.0.0.1:11811'
ROS_SETUP='source /opt/ros/humble/setup.bash >/dev/null 2>&1; source /home/ubuntu/ros2_ws/install/setup.bash >/dev/null 2>&1'
LOG=/tmp/robot_watchdog.log
START_SH=/home/ubuntu/start_robot.sh
TS_FILE=/tmp/robot_watchdog_ts
GRACE_CHASSIS=100; GRACE_WEB=60; GRACE_FULL=150
ROUND=30   # 轮询间隔秒

log() { echo "$(date '+%m-%d %H:%M:%S') $*" >> "$LOG"; }

# ---- 宽限时间戳 (落盘跨实例) ----
last_chassis_ts=0; last_web_ts=0; last_full_ts=0
[ -f "$TS_FILE" ] && read -r last_chassis_ts last_web_ts last_full_ts < "$TS_FILE" 2>/dev/null
mark_ts() {
    case "$1" in
        chassis) last_chassis_ts=$(date +%s) ;;
        web)     last_web_ts=$(date +%s) ;;
        full)    last_full_ts=$(date +%s) ;;
    esac
    echo "$last_chassis_ts $last_web_ts $last_full_ts" > "$TS_FILE" 2>/dev/null
}
in_grace() { [ $(( $(date +%s) - ${!1} )) -lt "$2" ]; }

# ---- 建图/导航进行中 → 只记录不动手 (打断=丢帧/断图) ----
busy_protect() {
    pgrep -f 'slam_toolbox_node|rtabmap_slam/rtabmap|ekf_loc\.py' >/dev/null && return 0
    [ -f /tmp/vslam_pairing_status ] && [ "$(cat /tmp/vslam_pairing_status 2>/dev/null)" = "progress" ] && return 0
    return 1
}

# ---- 探针: rclpy 自然退出, 限时收2条算健康 ----
probe_topic() {  # $1=话题 $2=odom|imu|battery $3=限时秒
    env $DDS_ENV bash -c "$ROS_SETUP; exec python3 - \"$1\" \"$2\" \"$3\"" 9>&- <<'PYEOF'
import rclpy, time, sys
topic, kind, limit = sys.argv[1], sys.argv[2], float(sys.argv[3])
if kind == 'odom':
    mod, name = 'nav_msgs.msg', 'Odometry'
elif kind == 'battery':
    mod, name = 'std_msgs.msg', 'UInt16'
else:
    mod, name = 'sensor_msgs.msg', 'Imu'
Cls = getattr(__import__(mod, fromlist=['msg']), name)
rclpy.init()
n = rclpy.create_node('wd_probe')
c = [0]
n.create_subscription(Cls, topic, lambda m: c.__setitem__(0, c[0] + 1), 5)
t0 = time.time()
while time.time() - t0 < limit and c[0] < 2:
    rclpy.spin_once(n, timeout_sec=0.3)
n.destroy_node(); rclpy.shutdown()
sys.exit(0 if c[0] >= 2 else 1)
PYEOF
}

log "═══ robot_watchdog v4 上线 (pid $$) ═══"
odom_fail=0; web_fail=0; chassis_rescued=0; imu_fail=0; imu_round=0; bat_fail=0
while true; do
    sleep $ROUND

    # ---- web health ----
    if in_grace last_web_ts $GRACE_WEB; then
        :
    elif curl -sf --max-time 3 http://127.0.0.1:8090/health 9>&- >/dev/null 2>&1; then
        web_fail=0
    else
        web_fail=$((web_fail+1))
        if [ "$web_fail" -ge 2 ]; then
            log "web 连续${web_fail}次探活失败 → 两段式重启"
            for p in $(pgrep -f '[s]erver\.py'); do kill -TERM "$p" 2>/dev/null; done
            sleep 3
            for p in $(pgrep -f '[s]erver\.py'); do sudo kill -9 "$p" 2>/dev/null; done
            ( cd /home/ubuntu/web_control && \
              setsid nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
              exec python3 server.py" 9>&- > /tmp/web.log 2>&1 & )
            mark_ts web; web_fail=0
            log "web 已重启, 宽限 ${GRACE_WEB}s"
        fi
    fi

    # ---- odom 流 ----
    if ! pgrep -f 'controller\.launch\.py' >/dev/null 2>&1; then
        odom_fail=0   # 底盘没在跑(被人为停掉), 不误报
    elif in_grace last_chassis_ts $GRACE_CHASSIS || in_grace last_full_ts $GRACE_FULL; then
        odom_fail=0   # 刚动过底盘/全量: 初始化+配对窗口内只等不判
    elif probe_topic /odom odom 6; then
        odom_fail=0; chassis_rescued=0
    else
        odom_fail=$((odom_fail+1))
        log "odom 探针失败(第${odom_fail}次)"
        if busy_protect; then
            log "  建图/导航进行中 → 只记录不动手"
            continue
        fi
        if [ "$odom_fail" -ge 2 ]; then
            if [ "$chassis_rescued" -ge 1 ]; then
                log "  底盘重启已救过一轮仍断 → 全量重启(stop+start, 清SHM治根)"
                bash "$START_SH" stop 9>&- >> "$LOG" 2>&1
                bash "$START_SH" 9>&- >> "$LOG" 2>&1
                mark_ts full; odom_fail=0; chassis_rescued=0
                log "  全量重启完成, 宽限 ${GRACE_FULL}s"
            else
                log "  连续2次失败 → 重启底盘"
                bash "$START_SH" chassis 9>&- >> "$LOG" 2>&1
                mark_ts chassis; odom_fail=0; chassis_rescued=1
                log "  底盘重启完成, 宽限 ${GRACE_CHASSIS}s"
            fi
        fi
    fi

    # ---- battery 探针 (11-23 加: 外→底盘写入方向死的间接信号 — odom/IMU 探不到
    #      写方向, 11-23 "键盘失效车停不下"实锤: 双向断流时 odom 还活着, 看护全程无感) ----
    if ! pgrep -f 'controller\.launch\.py' >/dev/null 2>&1; then
        bat_fail=0                                    # 底盘没跑, 不误报
    elif in_grace last_chassis_ts $GRACE_CHASSIS || in_grace last_full_ts $GRACE_FULL; then
        bat_fail=0                                    # 宽限期
    elif probe_topic /ros_robot_controller/battery battery 6; then
        bat_fail=0
    else
        bat_fail=$((bat_fail+1))
        log "battery 探针失败(第${bat_fail}次)"
        # 双向断流(battery+odom 都失败) = DDS 数据面死: 写入被底盘丢弃 →
        # 键盘/急停全部失效, 车保持最后速度狂走 (11-23 实锤). 安全序列强制恢复,
        # 无视 busy_protect — 车失控风险 > 建图/导航进程价值.
        if [ "$bat_fail" -ge 2 ] && [ "$odom_fail" -ge 1 ]; then
            log "  双向断流=DDS数据面死 → 安全恢复: 停导航 → 底盘重启(串口重连=强制停车) → 全量重建"
            bash "$START_SH" nav-stop 9>&- >> "$LOG" 2>&1
            bash "$START_SH" chassis 9>&- >> "$LOG" 2>&1
            bash "$START_SH" stop 9>&- >> "$LOG" 2>&1
            bash "$START_SH" 9>&- >> "$LOG" 2>&1
            mark_ts full; bat_fail=0; odom_fail=0; chassis_rescued=0
            log "  安全恢复完成, 宽限 ${GRACE_FULL}s"
        fi
    fi

    # ---- IMU 深探测 (v4.1 补盲区: odom 是 cmd_vel 开环积分的"假活",
    #      USB 重枚举后接收线程死时 odom 照发、电量/IMU 全静默 — 11-16 晚实锤,
    #      电池页面显示 0 而看护全程无感. IMU 才是接收链路的真信号, 踩坑§4金标准) ----
    imu_round=$((imu_round+1))
    if [ $((imu_round % 10)) -eq 0 ] && pgrep -f 'controller\.launch\.py' >/dev/null 2>&1; then
        if in_grace last_chassis_ts $GRACE_CHASSIS || in_grace last_full_ts $GRACE_FULL; then
            :
        elif probe_topic /ros_robot_controller/imu_raw imu 8; then
            imu_fail=0
        else
            imu_fail=$((imu_fail+1))
            log "IMU 探针失败(第${imu_fail}次) — odom 可能在假活"
            if busy_protect; then
                log "  建图/导航进行中 → 只记录"
            elif [ "$imu_fail" -ge 2 ]; then
                log "  连续2次IMU失败(接收线程死特征) → 重启底盘"
                bash "$START_SH" chassis 9>&- >> "$LOG" 2>&1
                mark_ts chassis; imu_fail=0; chassis_rescued=1
                log "  底盘重启完成, 宽限 ${GRACE_CHASSIS}s"
            fi
        fi
    fi
done
