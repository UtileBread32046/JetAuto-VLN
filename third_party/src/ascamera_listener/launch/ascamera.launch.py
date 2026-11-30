from launch import LaunchDescription
import launch_ros.actions

def generate_launch_description():
    return LaunchDescription([
        launch_ros.actions.Node(
            namespace= "ascamera_listener",
            package='ascamera_listener',
            executable='ascamera_listener_node',
            respawn=True,
            output='both',
            parameters=[
                {"confiPath": "./ascamera_listener/configurationfiles"}
            ]
        ),
    ])
