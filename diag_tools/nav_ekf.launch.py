# nav_ekf.launch.py — nav2 全栈但不含 AMCL（ekf_loc.py 接管 map->odom）
# 等价 bringup.launch.py 摘掉 amcl: container + map_server + navigation_base
# 启动（注意 need_compile 环境变量）:
#   need_compile=False ros2 launch /home/ubuntu/diag_tools/nav_ekf.launch.py \
#     map:=/home/ubuntu/maps/main_map.yaml
import os
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            SetEnvironmentVariable, OpaqueFunction, GroupAction)
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node, LoadComposableNodes
from launch_ros.descriptions import ComposableNode

NAV_PATH = '/home/ubuntu/ros2_ws/src/navigation'


def launch_setup(context):
    map_yaml = LaunchConfiguration('map').perform(context)
    params_file = LaunchConfiguration('params_file').perform(context)

    remappings = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    group = GroupAction([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),

        Node(name='nav2_container',
             package='rclcpp_components',
             executable='component_container_isolated',
             parameters=[params_file, {'autostart': True}],
             arguments=['--ros-args', '--log-level', 'info'],
             remappings=remappings,
             output='screen'),

        # 定位容器成员: 只要 map_server（EKF 外部进程发 TF）
        LoadComposableNodes(
            target_container='/nav2_container',
            composable_node_descriptions=[
                ComposableNode(
                    package='nav2_map_server',
                    plugin='nav2_map_server::MapServer',
                    name='map_server',
                    parameters=[params_file, {'yaml_filename': map_yaml}],
                    remappings=remappings),
                ComposableNode(
                    package='nav2_lifecycle_manager',
                    plugin='nav2_lifecycle_manager::LifecycleManager',
                    name='lifecycle_manager_localization',
                    parameters=[{'autostart': True,
                                 'node_names': ['map_server']}]),
            ]),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(NAV_PATH, 'launch/include/navigation_base.launch.py')),
            launch_arguments={'namespace': '/',
                              'use_namespace': 'false',
                              'use_sim_time': 'false',
                              'autostart': 'true',
                              'params_file': params_file,
                              'use_teb': 'false'}.items()),
    ])

    return [group]


def generate_launch_description():
    # 声明必须放在 OpaqueFunction 之前（perform 才取得到）
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='/home/ubuntu/maps/main_map.yaml'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(NAV_PATH, 'config/nav2_params.yaml')),
        OpaqueFunction(function=launch_setup),
    ])
