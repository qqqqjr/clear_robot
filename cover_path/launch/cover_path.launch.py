"""覆盖路径规划启动文件。

启动 cover_path_node 并自动加载 cover_params.yaml。
用法:
    ros2 launch cover_path cover_path.launch.py
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('cover_path'), 'config')
    params_file = os.path.join(config_dir, 'cover_params.yaml')

    return LaunchDescription([
        Node(
            package='cover_path',
            executable='cover_path_node',
            name='cover_path_node',
            output='screen',
            parameters=[params_file],
        ),
    ])
