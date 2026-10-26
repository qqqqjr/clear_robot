from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('intensity_threshold', default_value='200.0'),
        DeclareLaunchArgument('cluster_tolerance', default_value='0.15'),
        Node(
            package='reflector_nav',
            executable='reflector_detector',
            name='reflector_detector',
            parameters=[{
                'intensity_threshold': LaunchConfiguration('intensity_threshold'),
                'cluster_tolerance': LaunchConfiguration('cluster_tolerance'),
            }],
            output='screen',
        ),
    ])
