# cartographer_slam.launch.py — JetAuto 2D 雷达 SLAM (cartographer 对比测试)
import launch
import launch_ros.actions


def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            arguments=[
                '-configuration_directory', '/home/ubuntu/diag_tools/carto_cfg',
                '-configuration_basename', 'jetauto_2d.lua'],
            remappings=[('echoes', '/scan'), ('odom', '/odom')]),
        launch_ros.actions.Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='cartographer_occupancy_grid_node',
            output='screen',
            parameters=[{'resolution': 0.05}]),
    ])
