from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            parameters=[{
                'target_frame': 'TP',
                'transform_tolerance': 0.1,
                'min_height': -0.1,
                'max_height': 0.2,
                'angle_min': -1.5,
                'angle_max': 1.5,
                'angle_increment': 0.0058,
                'scan_time': 0.167,
                'range_min': 0.1,
                'range_max': 200.0,
            }],
            remappings=[
                ('cloud_in', '/tanwaylidar_pointcloud'),
                # ('cloud_in', '/rslidar_points_corrected'),
                # ('scan', '/scan_b2'),
            ]
        )
    ])
