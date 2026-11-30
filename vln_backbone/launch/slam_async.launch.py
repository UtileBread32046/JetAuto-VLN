# slam_async.launch.py — slam_toolbox 调优版 async 节点 (对比测试用)
import launch
import launch_ros.actions


def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=['/home/ubuntu/diag_tools/slam_async_tuned.yaml'],
            remappings=[('scan', 'scan')]),
    ])
