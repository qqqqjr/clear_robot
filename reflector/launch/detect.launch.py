"""反光板检测启动文件。"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('reflector'), 'config')
    params_file = os.path.join(config_dir, 'params.yaml')

    return LaunchDescription([
        Node(
            package='reflector',
            executable='detector',
            name='reflector_detector',
            output='screen',
            parameters=[params_file],
        ),
    ])
