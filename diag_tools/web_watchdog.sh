#!/bin/bash
# web_watchdog.sh — 网页服务看门狗 v2 (11-14)
# 背景: server.py 的 tornado IOLoop 偶发挂死(进程在/CPU正常/HTTP不回话=线程死锁类).
# v1 的两个 bug(13:02 实战翻车): ①pgrep 模式含 web_control/ 路径但实际进程叫
#   'python3 server.py' → 没杀到目标, 旧进程一直占着端口; ②kill -9 后没等端口
#   释放就重启 → 新进程 bind 失败(Errno98)变僵尸, 服务反而彻底没了.
# v2: 宽模式杀干净 → TERM→KILL 两段 → 等端口释放(查 /proc/net/tcp :1F9A) →
#     重启 → 60秒内验证 health, 失败让 fail 累计进入下一轮自愈.
DDS_ENV='FASTRTPS_DEFAULT_PROFILES_FILE=/home/ubuntu/diag_tools/udp_only.xml ROS_DISCOVERY_SERVER=127.0.0.1:11811'
LOG=/tmp/web_watchdog.log
fail=0
echo "$(date '+%m-%d %H:%M:%S') 看门狗v2上线" >> $LOG
port_free() {
    # 8090 = 0x1F9A; st==0A 是 LISTEN, 有人听=端口被占
    ! awk '$2 ~ /:1F9A$/ && $4 == "0A"' /proc/net/tcp 2>/dev/null | grep -q .
}
while true; do
    sleep 30
    if timeout 5 curl -sf http://127.0.0.1:8090/health >/dev/null 2>&1; then
        fail=0
        continue
    fi
    fail=$((fail+1))
    echo "$(date '+%m-%d %H:%M:%S') health 探活失败(第${fail}次)" >> $LOG
    if [ "$fail" -ge 2 ]; then
        fail=0
        echo "$(date '+%m-%d %H:%M:%S') → 判定挂死, 两段式清理" >> $LOG
        for p in $(pgrep -f '[s]erver\.py'); do kill -TERM "$p" 2>/dev/null; done
        sleep 3
        for p in $(pgrep -f '[s]erver\.py'); do kill -9 "$p" 2>/dev/null; done
        for i in $(seq 1 10); do port_free && break; sleep 1; done
        port_free || echo "$(date '+%m-%d %H:%M:%S') 警告: 8090 仍被占, 重启可能失败" >> $LOG
        cd /home/ubuntu/web_control || continue
        setsid nohup env $DDS_ENV python3 server.py >> /tmp/web.log 2>&1 &
        ok=0
        for i in $(seq 1 12); do
            sleep 5
            if timeout 3 curl -sf http://127.0.0.1:8090/health >/dev/null 2>&1; then
                ok=1; break
            fi
        done
        [ $ok -eq 1 ] && echo "$(date '+%m-%d %H:%M:%S') → 重启成功" >> $LOG \
                    || echo "$(date '+%m-%d %H:%M:%S') → 重启后仍未就绪, 进入下一轮" >> $LOG
    fi
done
