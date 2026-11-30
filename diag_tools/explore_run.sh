#!/bin/bash
# explore_run.sh — 全屋自主探索全流程编排 (SLAM 建图 + nav2 导航 + frontier 探索)
# 用法: bash explore_run.sh    (电量须 ≥11.0V; 可手动跑, 或由 charge_watch.sh 自动触发)
# 流程: 停定位导航栈 → 起 SLAM+导航共存栈(slam_nav.launch.py) → explorer2.py
#       frontier 探索+回原点 → 存图+提交 main_map → 按结束状态恢复定位导航模式
set -u
DDS_ENV='RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
ROS_SETUP='source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash'
LOGDIR=/tmp
DIAG=/home/ubuntu/diag_tools

# pgrep/pkill 自匹配陷阱: 排除自身 shell (同 start_robot.sh 教训)
stop_pattern() {
    for pid in $(pgrep -f "$1" 2>/dev/null); do
        [ "$pid" = "$$" ] && continue
        [ "$pid" = "$PPID" ] && continue
        kill "$pid" 2>/dev/null
    done
    sleep 1
    for pid in $(pgrep -f "$1" 2>/dev/null); do
        [ "$pid" = "$$" ] && continue
        [ "$pid" = "$PPID" ] && continue
        kill -9 "$pid" 2>/dev/null
    done
}

volt() {
    env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; exec python3 $DIAG/volt_probe.py" \
        2>/dev/null | tail -1
}

echo "=== [$(date '+%F %T')] 全屋自主探索开始 ==="

# ---- 1. 前置: 电量检查 (手动触发护栏; 自动触发由 charge_watch 保证 ≥11V) ----
V=$(volt)
case "${V:-0}" in *[!0-9]*|'') V=0;; esac
echo "[$(date '+%T')] 电量 ${V}mV"
if false; then   # 用户指示: 电量前置检查彻底禁用 (CRIT 急停 9700 仍在探索器内)
    echo "✗ 电量 ${V}mV (前置检查已按用户指示禁用)"
    exit 1
fi

# ---- 2. 清定位导航栈 (ekf_loc 抢 map->odom TF, map_server 抢 /map 发布) ----
echo "[$(date '+%T')] 停定位导航栈 (nav-stop)..."
bash /home/ubuntu/start_robot.sh nav-stop || true
# nav-stop 不清 slam — 重跑场景旧 slam_toolbox 会同名冲突, 补刀 (11-29 实锤)
stop_pattern 'slam_(base|async)[.]launch[.]py'
stop_pattern 'map_stabiliz[e]r'
stop_pattern 'async_slam_toolbox'
# 补刀 map_server (探索期间 /map 必须归 slam_toolbox 独占)
stop_pattern 'nav2_map_server'
sleep 2

# ---- 3. 起 SLAM (调优 async 版, 网页 2D 建图同款) → 等 /map 有帧 ----
echo "[$(date '+%T')] 启动 slam_toolbox async + 地图稳定器..."
# 稳定器必须先于 nav2 起 (nav2 的 costmap 订 /map_stable 固定图, 根治 resize 崩溃)
nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
    exec python3 $DIAG/map_stabilizer.py" > $LOGDIR/stabilizer.log 2>&1 &
nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
    need_compile=False ros2 launch /home/ubuntu/diag_tools/slam_async.launch.py" \
    > $LOGDIR/slam_nav.log 2>&1 &
# 等 /map latched 帧 (save_map 探针自然退出, 90s 内)
t0=$SECONDS
until env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; python3 - <<'PYEOF'
import rclpy, time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
rclpy.init(); n = rclpy.create_node('map_wait')
got = {}
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                 reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, '/map', lambda m: got.__setitem__('k', 1), qos)
t0 = time.time()
while time.time() - t0 < 5 and 'k' not in got:
    rclpy.spin_once(n, timeout_sec=0.3)
print('MAP_OK' if got else 'MAP_NO')
PYEOF" 2>/dev/null | grep -q MAP_OK; do
    if [ $((SECONDS - t0)) -gt 90 ]; then
        echo "✗ 90s 未收到 /map — slam_toolbox 启动失败, 恢复导航模式"
        bash /home/ubuntu/start_robot.sh nav && echo "[$(date '+%T')] 已恢复定位导航"
        exit 2
    fi
    sleep 3
done
echo "[$(date '+%T')] ✓ /map 就绪 ($((SECONDS - t0))s)"

# ---- 4. 起导航组 (slam_nav.launch.py — 无 map_server 版) ----
echo "[$(date '+%T')] 启动 nav2 导航组..."
nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
    ros2 launch /home/ubuntu/diag_tools/slam_nav.launch.py" \
    >> $LOGDIR/slam_nav.log 2>&1 &
t0=$SECONDS
until grep -q 'Managed nodes are active' $LOGDIR/slam_nav.log 2>/dev/null; do
    if [ $((SECONDS - t0)) -gt 90 ]; then
        echo "✗ nav2 组 90s 未激活, 恢复定位导航"
        stop_pattern 'slam_(base|async)[.]launch[.]py'; stop_pattern 'async_slam_toolbox'
        stop_pattern 'map_stabiliz[e]r'
        bash /home/ubuntu/start_robot.sh nav && echo "[$(date '+%T')] 已恢复定位导航"
        exit 2
    fi
    sleep 3
done
sleep 3
echo "[$(date '+%T')] ✓ nav2 已激活 ($((SECONDS - t0))s)"

# ---- 5. 探索 (frontier + 回原点, explorer2.py; nav2 崩溃自动重启续跑 ≤3 轮) ----
echo "[$(date '+%T')] === 探索开始 (日志: $LOGDIR/explore2.log, 网页状态: /tmp/explorer_state.json) ==="
rm -f /tmp/explorer_state.json /tmp/explorer_home.json
for ROUND in 1 2 3 4 5 6 7 8; do
    env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; exec python3 $DIAG/explorer2.py" \
        2>&1 | tee $LOGDIR/explore2.log | grep --line-buffered -E 'GOTO|WRAPUP|GOING_HOME|HOME_OK|HOME_FAIL|CRIT_STOP|EXITED|FAIL|RETRY|自愈'
    RC=${PIPESTATUS[0]}
    END=$(grep -o '结束原因=[a-z_]*' $LOGDIR/explore2.log | tail -1 | cut -d= -f2)
    echo "[$(date '+%T')] explorer2 退出 (rc=$RC, 结束原因=$END)"
    [ "$END" != 'nav_fail' ] && break
    # nav2 组崩溃 (controller_server SIGSEGV 之类): SLAM 不动 (pose graph 图不丢),
    # 只重启导航组, 足迹/起点持久 → 续跑不重复已探索区
    echo "[$(date '+%T')] nav2 组崩溃 — 仅重启导航组 (SLAM 保留), 重试 $ROUND/8"
    stop_pattern 'nav2_(controller|planner|behavior|bt_navigator|velocity|lifecycle|map_server)'
    sleep 2
    nohup env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1 && \
        ros2 launch /home/ubuntu/diag_tools/slam_nav.launch.py" \
        > $LOGDIR/slam_nav.log 2>&1 &
    t0=$SECONDS
    until grep -q 'Managed nodes are active' $LOGDIR/slam_nav.log 2>/dev/null; do
        if [ $((SECONDS - t0)) -gt 90 ]; then
            echo "✗ nav2 重启 90s 未激活 — 放弃续跑"; break
        fi
        sleep 3
    done
    grep -q 'Managed nodes are active' $LOGDIR/slam_nav.log 2>/dev/null || { END=nav_restart_fail; break; }
    sleep 3
done
PHASE=$(python3 -c "
import json
try:
    print(json.load(open('/tmp/explorer_state.json')).get('phase','?'))
except Exception:
    print('NOSTATE')" 2>/dev/null)

# ---- 6. 存图 + 提交 main_map (无论如何都保数据) ----
MAPPATH="/home/ubuntu/maps/explore_$(date +%m%d_%H%M%S)"
if env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; python3 /home/ubuntu/web_control/save_map.py $MAPPATH" 2>&1 | grep -q '^OK'; then
    cp "$MAPPATH.pgm" /home/ubuntu/maps/main_map.pgm
    sed 's/^image: .*/image: main_map.pgm/' "$MAPPATH.yaml" > /home/ubuntu/maps/main_map.yaml
    echo "[$(date '+%T')] ✓ 新图已存 $MAPPATH + 已提交 main_map (下次导航生效)"
else
    echo "✗ 存图失败! slam_toolbox 仍在跑可手动重存"
fi

# ---- 7. 收尾: 恢复或让路 ----
case "$PHASE" in
    HOME_OK|EXITED)
        # 探索完成且回到家: 停 SLAM 栈, 恢复定位导航 (MCL 对新图自动初定位)
        echo "[$(date '+%T')] 收尾: 停 SLAM 栈, 恢复定位导航模式..."
        stop_pattern 'slam_(base|async)[.]launch[.]py'
        stop_pattern 'async_slam_toolbox'
stop_pattern 'map_stabiliz[e]r'
        stop_pattern 'nav2_(controller|planner|behavior|bt_navigator|velocity|lifecycle|map_server)'
        sleep 2
        bash /home/ubuntu/start_robot.sh nav || echo "△ 定位导航恢复未完全成功 (可手动: start_robot.sh nav)"
        ;;
    *)
        # HOME_FAIL / CRIT_STOP / NOSTATE: 保留现场别乱动, 只打印
        echo "[$(date '+%T')] 结束状态=$PHASE — 保留 SLAM 现场 (地图已存), 便于人工处置"
        ;;
esac

V2=$(volt)
echo "=== [$(date '+%F %T')] 全屋探索流程结束: 状态=$PHASE 电量=${V2:-?}mV ==="
