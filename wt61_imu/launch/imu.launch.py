"""
WT61 IMU 节点启动文件。

用法:
  ros2 launch wt61_imu imu.launch.py
  ros2 launch wt61_imu imu.launch.py port:=/dev/ttyUSB0 baud:=115200
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'port', default_value='/dev/ttyS3',
            description='IMU 串口设备路径'),
        DeclareLaunchArgument(
            'baud', default_value='115200',
            description='串口波特率'),
        DeclareLaunchArgument(
            'frame_id', default_value='imu_link',
            description='IMU 坐标系 ID'),

        Node(
            package='wt61_imu',
            executable='imu_node',
            name='wt61_imu_node',
            output='screen',
            parameters=[{
                'port': LaunchConfiguration('port'),
                'baud': LaunchConfiguration('baud'),
                'frame_id': LaunchConfiguration('frame_id'),
            }],
        ),
        Node(
            package='wt61_imu',
            executable='odom_ekf_node',
            name='odom_ekf_node',
            output='screen',
        ),
    ])
