#!/bin/bash
# JetAuto single-owner health supervisor.
# It checks message flow, not merely process existence, and recovers one module
# at a time with locks/cooldowns so camera and lidar cannot restart each other.
set -u
START=/home/ubuntu/start_robot.sh
LOG=/tmp/robot_supervisor.log
LOCK=/tmp/robot_supervisor.v2.lock
INTERVAL=${SUPERVISOR_INTERVAL:-30}
COOLDOWN=${SUPERVISOR_COOLDOWN:-120}
exec 9>>"$LOCK"
flock -n 9 || exit 0
stamp() { date '+%F %T'; }
log() { printf '%s %s\n' "$(stamp)" "$*" >> "$LOG"; }
last_file() { echo "/tmp/robot_supervisor_last_$1"; }
can_recover() {
    local name="$1" f now last=0
    f=$(last_file "$name")
    [ -f "$f" ] && read -r last < "$f" || true
    now=$(date +%s)
    [ $((now-last)) -ge "$COOLDOWN" ] || return 1
    printf '%s\n' "$now" > "$f"
}
ros_probe() {
    local topic="$1" type="$2" seconds="${3:-6}"
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp timeout "$((seconds+8))" bash -c \
      "source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; python3 /tmp/.robot_check.py '$topic' '$type' '$seconds'" >/dev/null 2>&1
}
process_alive() { pgrep -f "$1" >/dev/null 2>&1; }
recover_chassis() { can_recover chassis || return; log 'recover chassis: odom/imu failed'; bash "$START" chassis >>"$LOG" 2>&1 || log 'recover chassis FAILED'; }
recover_lidar() { can_recover lidar || return; log 'recover lidar: scan failed'; bash "$START" lidar >>"$LOG" 2>&1 || log 'recover lidar FAILED'; }
recover_camera() { can_recover camera || return; log 'recover camera: image streams failed'; bash "$START" camera-heal >>"$LOG" 2>&1 || log 'recover camera FAILED'; }
while :; do
    sleep "$INTERVAL"
    chassis_bad=0
    if process_alive 'controller.launch.py'; then
        ros_probe odom odom 5 || chassis_bad=1
        ros_probe imu imu 5 || chassis_bad=1
        [ "$chassis_bad" -eq 0 ] || recover_chassis
    else
        recover_chassis
    fi
    if process_alive 'lidar.launch.py|sllidar_node'; then ros_probe scan scan 7 || recover_lidar; else recover_lidar; fi
    if [ -f /tmp/robot_camera_required ] || process_alive 'camera_container'; then
        if process_alive 'camera_container'; then
            RMW_IMPLEMENTATION=rmw_cyclonedds_cpp timeout 20 bash -c \
              "source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash; python3 /home/ubuntu/diag_tools/camera_health_probe.py" \
              >/dev/null 2>&1 || recover_camera
        else
            recover_camera
        fi
    fi
    if ! curl -fsS --max-time 3 http://127.0.0.1:8090/health >/dev/null 2>&1 && can_recover web; then
        log 'recover web: health failed'; bash "$START" web >>"$LOG" 2>&1 || log 'recover web FAILED'
    fi
done
