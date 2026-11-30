#!/usr/bin/env python3
"""确定性激活 nav2 生命周期节点: 查态 → configure → activate
用法: lifecycle_activate.py <node_name>
退出码 0=active, 1=失败
"""
import sys
import rclpy
from rclpy.node import Node
from lifecycle_msgs.srv import GetState, ChangeState
from lifecycle_msgs.msg import Transition

STATES = {0: 'unknown', 1: 'unconfigured', 2: 'inactive', 3: 'active', 4: 'finalized'}


def get_state(node, gs):
    fut = gs.call_async(GetState.Request())
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    if fut.result() is None:
        return 'unknown'
    return STATES.get(fut.result().current_state.id, 'unknown')


def change(node, cli, tid, label):
    req = ChangeState.Request()
    req.transition.id = tid
    fut = cli.call_async(req)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
    if fut.result() is None or not fut.result().success:
        print(f'FAIL: {label} 失败')
        return False
    print(f'OK: {label}')
    return True


def main():
    name = sys.argv[1].lstrip('/') if len(sys.argv) > 1 else 'map_server'
    rclpy.init()
    node = Node('lifecycle_activator')
    cli = node.create_client(ChangeState, f'/{name}/change_state')
    gs = node.create_client(GetState, f'/{name}/get_state')
    if not cli.wait_for_service(timeout_sec=20.0):
        print(f'FAIL: /{name}/change_state 20s 未现身'); sys.exit(1)
    if not gs.wait_for_service(timeout_sec=5.0):
        print(f'FAIL: /{name}/get_state 未现身'); sys.exit(1)

    state = get_state(node, gs)
    print(f'当前状态: {state}')
    if state == 'unconfigured':
        if not change(node, cli, Transition.TRANSITION_CONFIGURE, 'configure'):
            sys.exit(1)
    if state in ('unconfigured', 'inactive'):
        if not change(node, cli, Transition.TRANSITION_ACTIVATE, 'activate'):
            sys.exit(1)
    final = get_state(node, gs)
    print(f'终态: {final}')
    sys.exit(0 if final == 'active' else 1)


if __name__ == '__main__':
    main()
