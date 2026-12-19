# nav_standalone.launch.py — nav2 全栈【全独立进程】版 (无 component_container)
# 11-20 根治: nav_ekf.launch.py 两路 LoadComposableNodes 并发打向同一个刚启动的
# container (自己一路 + include 的 navigation_base 一路), Nano 上随缘卡死 —
# container 0% CPU 睡死、服务端点永不注册、launch 无限等, 成败纯看运气
# (11-20 实测 6 轮 3 成 3 败). 独立进程没有加载竞态, nav-stop 照旧按模式清.
# 节点/参数/重映射与原组件版一一对应 (navigation_base.launch.py 翻译), 行为不变.
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV_PATH = '/home/ubuntu/ros2_ws/src/navigation'


def generate_launch_description():
    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    params_file = os.path.join(NAV_PATH, 'config/nav2_params.yaml')
    # use_teb=false 同款 (与 start_nav 传参一致)
    controller_param = os.path.join(NAV_PATH, 'config/nav2_controller_dwb.yaml')

    lifecycle_nav = ['controller_server', 'planner_server',
                     'behavior_server', 'bt_navigator',
                     'velocity_smoother']

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        DeclareLaunchArgument('map', default_value='/home/ubuntu/maps/main_map.yaml'),
        DeclareLaunchArgument('params_file', default_value=params_file),

        # ---- 定位: 只要 map_server, map->odom 由外部 ekf_loc.py 发 ----
        # 11-26 关键: unknown_cost_value=205 — save_map.py 把真未知(-1)写成灰度205,
        # map_server 默认只认像素==-1 为未知, 缺省时 205 灰(建图未覆盖区, 占图的~80%)
        # 全被读成"已知自由" → explorer 眼里没有未知区 → frontier 永远为空 → 无法探索
        Node(package='nav2_map_server', executable='map_server',
             name='map_server', output='screen',
             parameters=[params_file, {'yaml_filename': LaunchConfiguration('map'),
                                       'unknown_cost_value': 205}],
             remappings=remappings),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['map_server']}]),

        # ---- 导航 (11-20 减负: Nano 上 load 9.7 把 10Hz 控制环挤成 miss,
        #      costmap/TF 断流 → DWB 419 条轨迹全判撞障碍. 砍 smoother_server
        #      (默认 BT 不含 SmoothPath) 与 waypoint_follower (网页无航点场景),
        #      controller_frequency 10→5Hz (dwb yaml)) ----
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen',
             parameters=[controller_param],
             remappings=remappings + [('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server',
             name='planner_server', output='screen',
             parameters=[params_file], remappings=remappings),
        Node(package='nav2_behaviors', executable='behavior_server',
             name='behavior_server', output='screen',
             parameters=[params_file], remappings=remappings),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             name='bt_navigator', output='screen',
             parameters=[params_file], remappings=remappings),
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
