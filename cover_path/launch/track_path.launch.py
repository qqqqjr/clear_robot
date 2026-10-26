"""完整清扫链路启动文件：规划 + 跟踪 + 桥接。

启动:
  1. cover_path_node   — 弓形覆盖规划节点（/compute_cover_path service + /cover_path 发布）
  2. path_tracker      — /track_path Action Server（Pure Pursuit 跟踪）
  3. cover_path_bridge — 监听 /cover_path，有路径就自动调 action（可选）

用法:
    ros2 launch cover_path track_path.launch.py
    ros2 launch cover_path track_path.launch.py bridge:=false      # 不启动桥接
    ros2 launch cover_path track_path.launch.py planner:=false     # 不启动规划节点
    ros2 launch cover_path track_path.launch.py navigate_to_start:=false
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import Node


def generate_launch_description():
    config_dir = os.path.join(
        get_package_share_directory('cover_path'), 'config')
    tracker_params = os.path.join(config_dir, 'path_tracker_params.yaml')
    planner_params = os.path.join(config_dir, 'cover_params.yaml')

    bridge = LaunchConfiguration('bridge')
    planner = LaunchConfiguration('planner')
    nav_start = LaunchConfiguration('navigate_to_start')

    return LaunchDescription([
        DeclareLaunchArgument('bridge', default_value='true'),
        DeclareLaunchArgument('planner', default_value='true'),
        DeclareLaunchArgument('navigate_to_start', default_value='true'),

        Node(
            package='cover_path',
            executable='cover_path_node',
            name='cover_path_node',
            output='screen',
            parameters=[planner_params],
            condition=IfCondition(planner),
        ),
        Node(
            package='cover_path',
            executable='path_tracker',
            name='path_tracker',
            output='screen',
            parameters=[tracker_params],
        ),
        Node(
            package='cover_path',
            executable='cover_path_bridge',
            name='cover_path_bridge',
            output='screen',
            parameters=[{
                'navigate_to_start': nav_start,
                'use_transient_local': False,
            }],
            condition=IfCondition(bridge),
        ),
    ])
