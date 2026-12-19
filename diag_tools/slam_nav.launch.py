# slam_nav.launch.py — SLAM 建图 + nav2 导航组共存 (全自主探索专用, 全独立进程)
#
# 与 nav_standalone.launch.py 的区别: 去掉 map_server + 定位 lifecycle.
# 抢 /map 发布 与 map->odom TF 的两个源头都不在本栈:
#   - /map 唯一发布者 = slam_toolbox (TRANSIENT_LOCAL)
#   - map->odom TF 唯一发布者 = slam_toolbox (odom->base_footprint 由底盘栈 ekf_node 发)
# global_costmap 的 static_layer 订阅 /map topic (nav2_params.yaml:161
# map_subscribe_transient_local: True) → slam 动态扩张的图直接做导航底图.
# 注意: 先起 slam_async.launch.py 等 /map 有帧, 再起本栈 (lifecycle activate
# 时 costmap 立即铺上 static 层, 避免 planner 冷启动空图).
import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

NAV_PATH = '/home/ubuntu/ros2_ws/src/navigation'


def generate_launch_description():
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    # 11-29 根治 controller_server SIGSEGV (三次实锤): slam 图动态扩张 →
    # global_costmap static_layer 反复 resize → 与 DWB 控制环并发 → 段错误.
    # nav2 一律订 map_stabilizer 的固定 500x500 图, costmap 永不 resize.
    # 定位模式 (nav_standalone.launch.py) 不做此 remap, 不受影响.
    map_remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static'),
                      ('/map', '/map_stable')]
    params_file = os.path.join(NAV_PATH, 'config/nav2_params.yaml')
    controller_param = os.path.join(NAV_PATH, 'config/nav2_controller_dwb.yaml')

    lifecycle_nav = ['controller_server', 'planner_server',
                     'behavior_server', 'bt_navigator',
                     'velocity_smoother']

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen',
             parameters=[controller_param],
             remappings=map_remappings + [('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen',
             parameters=[params_file], remappings=map_remappings),
        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen',
             parameters=[params_file], remappings=remappings),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen',
             parameters=[params_file,
                         {'default_nav_to_pose_bt_xml':
                          '/home/ubuntu/diag_tools/nav2_bt_explore.xml'}],
             remappings=remappings),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen',
             parameters=[params_file],
             remappings=remappings + [('cmd_vel', 'cmd_vel_nav'),
                                      ('cmd_vel_smoothed', 'cmd_vel_nav')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'use_sim_time': False, 'autostart': True,
                          'node_names': lifecycle_nav}]),
    ])
