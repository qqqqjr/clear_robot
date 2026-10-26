#!/usr/bin/env python3
"""启动 velocity_smoother 速度平滑器节点 + 生命周期管理器。

作用: 订阅原始 /cmd_vel, 对线/角速度做限加速度+平滑后, 输出到 /cmd_vel_smoothed。
velocity_smoother 是 lifecycle 节点, 必须由 lifecycle_manager 发 activate
才会真正开始工作。

接线(方案B, 只改底盘驱动一处):
   所有发速度的节点(导航/清洁/反光板) → /cmd_vel        (原始, 不用改)
   velocity_smoother 订阅 /cmd_vel
   velocity_smoother 平滑后发布       → /cmd_vel_smoothed
   底盘驱动改订阅 /cmd_vel_smoothed                     (只需改这一处)

用法:
  ros2 launch nav2_bringup velocity_smoother_launch.py
  或加入你现有的 nav_launch.py
"""
import os

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    # 参数文件路径(可传参覆盖)
    default_params = os.path.join(
        '/home/ztl/Share/clean_robot/src/nav2_bringup/config',
        'velocity_smoother_params.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='velocity_smoother 参数文件路径')

    params_file = LaunchConfiguration('params_file')

    velocity_smoother_node = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        name='velocity_smoother',
        output='screen',
        parameters=[params_file],
    )

    # 生命周期管理器: 负责激活 velocity_smoother (发 configure + activate)
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_velocity_smoother',
        output='screen',
        parameters=[{
            'use_sim_time': False,
            'autostart': True,
            'node_names': ['velocity_smoother']
        }],
    )

    return LaunchDescription([
        params_file_arg,
        velocity_smoother_node,
        lifecycle_manager,
    ])
