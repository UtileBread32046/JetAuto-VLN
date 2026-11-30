#!/bin/bash
# =============================================================
# JetAuto ROS2 全链一键启动(容器内)
# 用法:
#   ./bringup.sh start    # 启动:4 驱动链 + rosboard(8888) + web_video_server(8080)
#   ./bringup.sh stop     # 全部停止
#   ./bringup.sh restart  # 重启
#   ./bringup.sh status   # 查看各组件与关键话题状态
#
# 浏览器(车 IP 见 docs/ENVIRONMENT.md §3,当前 10.16.157.93):
#   ★ 可视化主入口 http://<车IP>:8888 (rosboard,拖话题进面板)
#       - 相机画面: 订阅 /depth_cam/rgb/image_raw/compressed(直接透传)或 raw(simplejpeg 已装)
#       - 雷达/里程计/TF: /scan /odom_raw /tf 数值曲线
#   相机 MJPEG 流 http://<车IP>:8080/stream?topic=/depth_cam/rgb/image_raw&type=ros_compressed
#       (2026-11-10 已修 wvs 源码 4 处"多类型话题 break"bug 并重编译,实测 48 帧/6s;
#        depth 流不走此路:compressedDepth 非标准 jpeg/png,wvs 不支持,用 rosboard 或 PC rviz2 看)
#   rviz 3D 可视化按红线 2 走 PC 端 rviz2(DDS 直连,不占车上资源)
#
# 环境事实与验收数据: docs/ENVIRONMENT.md §5-3
# 已知事项:宿主机 start_app_node.service 必须已 stop(否则相机 RGB/底盘串口被 ROS1 占用)
# =============================================================
set -u
PLAN_DIR="$(cd "$(dirname "$0")" && pwd)"
LOG_DIR="$PLAN_DIR/logs"
mkdir -p "$LOG_DIR"

# ---- ROS 环境固化(含 .typerc 类型真值;ROS setup 脚本不兼容 set -u,source 期间放开) ----
set +u
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
source /home/ubuntu/third_party_ros2/third_party_ws/install/setup.bash   # sllidar / web_video_server
source /home/ubuntu/third_party_ros2/orbbec_ws/install/setup.bash        # orbbec 相机
export need_compile=True LIDAR_TYPE=A1 DEPTH_CAMERA_TYPE=AstraProPlus MACHINE_TYPE=JetAuto
export ROS_LOG_DIR="$LOG_DIR/.ros"   # 避免 ~/.ros 日志膨胀
set -u

# 组件名 -> 用于 pgrep/pkill 的命令行特征
declare -A PATTERNS=(
  [lidar]="launch peripherals lidar.launch.py"
  [camera]="launch peripherals depth_camera.launch.py"
  [chassis]="install/ros_robot_controller/lib"   # 直接匹配节点进程(launch 父进程可能先退,节点健在)
  [motion]="launch controller controller.launch.py"
  [rosboard]="rosboard_node"
  [webvideo]="run web_video_server"
)

running() { pgrep -f "$1" > /dev/null 2>&1; }

do_start() {
  # 1) 雷达(sllidar A1,/dev/lidar)
  if running "${PATTERNS[lidar]}"; then echo "[skip] lidar 已运行"; else
    nohup ros2 launch peripherals lidar.launch.py > "$LOG_DIR/lidar.log" 2>&1 &
    echo "[start] lidar pid=$!"; fi
  # 2) 相机(orbbec AstraProPlus)
  if running "${PATTERNS[camera]}"; then echo "[skip] camera 已运行"; else
    nohup ros2 launch peripherals depth_camera.launch.py > "$LOG_DIR/camera.log" 2>&1 &
    echo "[start] camera pid=$!"; fi
  # 3) 底盘控制板(/dev/rrc)
  if running "${PATTERNS[chassis]}"; then echo "[skip] chassis 已运行"; else
    nohup ros2 launch ros_robot_controller ros_robot_controller.launch.py > "$LOG_DIR/chassis.log" 2>&1 &
    echo "[start] chassis pid=$!"; fi
  # 4) 运动链(cmd_vel→电机 + odom + ekf + tf;xacro 依赖类型环境变量)
  if running "${PATTERNS[motion]}"; then echo "[skip] motion 已运行"; else
    nohup ros2 launch controller controller.launch.py > "$LOG_DIR/motion.log" 2>&1 &
    echo "[start] motion pid=$!"; fi
  # 5) rosboard 网页面板(8888)
  if running "${PATTERNS[rosboard]}"; then echo "[skip] rosboard 已运行"; else
    nohup /home/ubuntu/.local/bin/rosboard_node > "$LOG_DIR/rosboard.log" 2>&1 &
    echo "[start] rosboard pid=$! (http://$(hostname -I | awk '{print $1}'):8888)"; fi
  # 6) web_video_server 相机 MJPEG 流(8080)
  if running "${PATTERNS[webvideo]}"; then echo "[skip] webvideo 已运行"; else
    nohup ros2 run web_video_server web_video_server > "$LOG_DIR/webvideo.log" 2>&1 &
    echo "[start] webvideo pid=$! (http://$(hostname -I | awk '{print $1}'):8080)"; fi
  echo "日志: $LOG_DIR/*.log"
}

do_stop() {
  # 先杀 launch(会带走子节点),再兜底杀组件本体
  for name in lidar camera chassis motion; do
    pkill -f "${PATTERNS[$name]}" 2>/dev/null && echo "[stop] $name" || echo "[skip] $name 未运行"
  done
  sleep 1
  # 兜底:launch 已死但残留的节点进程
  pkill -f "sllidar_node" 2>/dev/null
  pkill -f "scan_to_scan_filter_chain" 2>/dev/null
  pkill -f "component_container" 2>/dev/null
  pkill -f "ros_robot_controller/ros_robot_controller" 2>/dev/null
  pkill -f "odom_publisher" 2>/dev/null
  pkill -f "ekf_node" 2>/dev/null
  pkill -f "controller/controller_node" 2>/dev/null
  # 可视化
  pkill -f "rosboard_node" 2>/dev/null && echo "[stop] rosboard"
  pkill -f "web_video_server" 2>/dev/null && echo "[stop] webvideo"
  return 0
}

do_status() {
  echo "== 组件 =="
  for name in lidar camera chassis motion rosboard webvideo; do
    if running "${PATTERNS[$name]}"; then
      pid=$(pgrep -f "${PATTERNS[$name]}" | head -1)
      echo "  [$name] ✅ 运行中 (pid $pid)"
    else
      echo "  [$name] ❌ 未运行"
    fi
  done
  echo "== 关键话题 =="
  for t in /scan /depth_cam/rgb/image_raw/compressed /ros_robot_controller/imu_raw /cmd_vel /odom_raw; do
    n=$(timeout 5 ros2 topic list 2>/dev/null | grep -cx "$t")
    [ "$n" -ge 1 ] && echo "  $t ✅" || echo "  $t ❌"
  done
  echo "== 网页端口 =="
  for port in 8888 8080; do
    (exec 3<>/dev/tcp/127.0.0.1/$port) 2>/dev/null && { echo "  :$port ✅ 开放"; exec 3>&-; } || echo "  :$port ❌ 关闭"
  done
}

case "${1:-}" in
  start)   do_start ;;
  stop)    do_stop ;;
  restart) do_stop; sleep 2; do_start ;;
  status)  do_status ;;
  *) echo "用法: $0 {start|stop|restart|status}"; exit 1 ;;
esac
