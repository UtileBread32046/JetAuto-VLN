#!/bin/bash
# charge_watch.sh — 充电值守: 电压回升(充电器接入)自动开跑全屋探索
# 用法: nohup bash charge_watch.sh >/tmp/charge_watch.log 2>&1 &
# 判定: 连续 2 次采样 >11000mV (间隔 45s) → bash explore_run.sh (前台接力)
#       3S LiPo 充电恒流段端电压 ≥11.5V, 11000 阈值判定"充电器已接入"
# 探针自然退出 (volt_probe.py 3s 窗口), 无 timeout+CLI
DDS_ENV='RMW_IMPLEMENTATION=rmw_cyclonedds_cpp'
ROS_SETUP='source /opt/ros/humble/setup.bash; source /home/ubuntu/ros2_ws/install/setup.bash'
DIAG=/home/ubuntu/diag_tools

volt() {
    env $DDS_ENV bash -c "$ROS_SETUP >/dev/null 2>&1; exec python3 $DIAG/volt_probe.py" \
        2>/dev/null | tail -1
}

echo "$(date '+%F %T') 值守开始 — 插上充电器 (电压 >11000mV × 2 次) 即自动开跑全屋探索"
ok=0
i=0
while true; do
    V=$(volt)
    i=$((i + 1))
    case "${V:-0}" in *[!0-9]*|'') V=0;; esac
    if [ "$V" -gt 11000 ]; then
        ok=$((ok + 1))
        echo "$(date '+%T') v=${V}mV 充电判定 $ok/2"
        [ "$ok" -ge 2 ] && break
    else
        [ $((i % 40)) -eq 1 ] && echo "$(date '+%T') v=${V:-?}mV 等待充电中 (心跳#$i, 每45s采样)"
        ok=0
    fi
    sleep 45
done

echo "$(date '+%T') ✓ 检测到充电 (${V}mV) — 自动开跑 explore_run.sh"
bash "$DIAG/explore_run.sh"
