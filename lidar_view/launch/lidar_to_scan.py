from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            output='screen',
            remappings=[
                ('cloud_in', '/tanwaylidar_pointcloud'),
                ('scan', '/scan'),
            ],
            parameters=[{
                'target_frame': 'laser_link',
                'transform_tolerance': 0.5,
                'queue_size': 10,
                'min_height': -0.05,
                'max_height': 0.3,
                'angle_min': -1.9199,
                'angle_max': 1.9199,
                'angle_increment': 0.003,
                'range_min': 0.1,
                'range_max': 20.0,
            }],
        ),
    ])
