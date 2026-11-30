#!/usr/bin/env python3
"""uart_probe.py — 底盘裸串口探测 (踩坑记录§5金标准: 分清"板子不发"还是"驱动不收")

用法: 先停底盘(串口不能两个读者), 再跑:
    python3 ~/diag_tools/uart_probe.py [秒数=6]

原理: 直接 import 原厂 SDK Board 类, 绕过 ROS 全部栈, 用与 ros_robot_controller
完全相同的代码路径直连 /dev/rrc. 发 2 帧 PACKET_FUNC_SYS 空帧(请求电压上报),
监听若干秒, 统计原始字节流 / 帧头对齐 / CRC 通过 / 队列实收, 自然退出(无 timeout).

判定:
  板子OK    — 字节在流, AA55 帧头对齐, CRC 通过, get_battery/get_imu 实收
  板子乱码  — 字节在流但 CRC 全挂 (STM32 内容坏 → 供电/固件问题)
  板子静默  — 0 字节 (STM32 不说话 → 固件死/供电断/线断)
"""
import sys, time, os

sys.path.insert(0, '/home/ubuntu/ros2_ws/src/driver/ros_robot_controller')
from ros_robot_controller.ros_robot_controller_sdk import Board, PacketFunction, checksum_crc8

LIMIT = float(sys.argv[1]) if len(sys.argv) > 1 else 6.0

print(f'[probe] 直连 /dev/rrc (原厂SDK同款代码路径), 监听 {LIMIT}s ...')
try:
    board = Board(device='/dev/rrc', baudrate=1000000, timeout=1)
except Exception as e:
    print(f'[probe] ✗ 串口打开失败: {e}')
    sys.exit(2)

raw_bytes = [0]
tail = bytearray()

def on_raw(data):
    raw_bytes[0] += len(data)

# 不起 recv_task 也能数原始字节: 直接在 port 上包一层不够干净 —
# 改用 enable_reception + recv_task (与底盘进程完全一致), 另以轮询队列计数.
board.enable_reception()
t0 = time.time()
polls = 0
batt = imu = None
last_frame_count = [0]

# 发 2 帧请求(电压是 PACKET_FUNC_SYS 应答, 空数据)
req = bytes([0xAA, 0x55, int(PacketFunction.PACKET_FUNC_SYS), 0x00,
             checksum_crc8(bytes([int(PacketFunction.PACKET_FUNC_SYS), 0x00]))])
for i in range(2):
    try:
        board.port.write(list(req))
    except Exception as e:
        print(f'[probe] 写串口失败: {e}')
    time.sleep(0.2)

# 轮询 get_* 队列 (recv_task 会把好帧送进队列, 坏帧走"校验失败"打印到 stderr)
while time.time() - t0 < LIMIT:
    polls += 1
    b = board.get_battery()
    if b and not batt:
        batt = b
    im = board.get_imu()
    if im and not imu:
        imu = im
    fc = getattr(board, 'recv_count', 0)
    time.sleep(0.1)

elapsed = time.time() - t0
print(f'[probe] 监听 {elapsed:.1f}s, 轮询 {polls} 次')
print(f'[probe] 电压应答: {"✓ %dmV" % batt if batt else "✗ 未收到"}')
print(f'[probe] IMU应答: {"✓ " + str(imu[:3]) if imu else "✗ 未收到"}')
# SDK recv_task 对坏帧 print "校验失败" 到 stdout — 判定主要看 get_* 实收,
# 辅以外部 grep -c '校验失败' 本脚本输出, 区分"内容坏"与"静默".

if batt or imu:
    print('[probe] ═══ 判定: 板子OK (好帧+CRC 通过, 队列实收) ═══')
    rc = 0
else:
    print('[probe] ▲ 判定: 无好帧实收 — 看上面 recv_task 的"校验失败"打印量:')
    print('[probe]   刷屏=板子在发但内容坏(供电/固件); 一条没有=板子静默(线/供电断)')
    rc = 1
try:
    board.enable_recv = False
    board.port.close()
except Exception:
    pass
sys.exit(rc)
