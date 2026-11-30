# rtabmap_lidar.launch.py — rtabmap 纯2D雷达模式 (对比测试, Grid/FromDepth=false)
import launch
import launch_ros.actions


def generate_launch_description():
    return launch.LaunchDescription([
        launch_ros.actions.Node(
            package='rtabmap_slam', executable='rtabmap', name='rtabmap',
            output='screen',
            parameters=[{
                'subscribe_scan': True,
                'approx_sync': True,
                'frame_id': 'base_footprint',
                'map_frame': 'map',
                'odom_frame': 'odom',
                'database_path': '/tmp/rtabmap_lidar.db',
                # rtabmap 内核参数(带/)在ROS2下必须传字符串
                'Grid/FromDepth': 'false',   # 纯雷达建图关键参数
                'Grid/RangeMax': '8.0',
                'Grid/Resolution': '0.05',
                'RGBD/Enabled': 'false',
                'Reg/Strategy': '1',         # ICP 配准
                'Rtabmap/DetectionRate': '2.0',
                'Rtabmap/TimeThr': '500',
                'Mem/IncrementalMemory': 'true',
                'Mem/InitWMWithAllNodes': 'true',
                'Optimizer/Strategy': '1',   # g2o
            }],
            remappings=[('scan', '/scan')]),
    ])
