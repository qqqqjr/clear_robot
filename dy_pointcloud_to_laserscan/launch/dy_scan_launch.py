from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='dy_pointcloud_to_laserscan',
            executable='dy_pointcloud_to_laserscan_node',
            name='dy_pointcloud_to_laserscan',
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
                # 新增: 强度过滤，低强度噪点直接丢弃
                'intensity_min': 35.0,
                'intensity_max': 255.0,
                # 新增: 近距离离群小点/小簇过滤
                # 剔除"近距离(<0.4m)且连续段过短(<=5个点)"的跳动噪点，真实障碍(连续长段)不受影响
                'noise_enable': True,
                'noise_range_max': 1.0,
                'noise_neighbor_gap': 0.3,
                'noise_min_segment': 10,
            }],
            remappings=[
                ('cloud_in', '/tanwaylidar_pointcloud'),
                ('scan', '/scan'),
            ]
        ),
    ])
