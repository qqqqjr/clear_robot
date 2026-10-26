from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='reflector_laser',
            executable='dual_scan_node',
            name='dual_scan_node',
            output='screen',
            parameters=[{
                # 输入
                'cloud_topic': '/rslidar_points',
                'target_frame': 'base_link',
                'transform_tolerance': 0.1,
                # 第一层: 普通层(与 pointcloud_to_laserscan 参数一致)
                'min_height': -0.1,
                'max_height': 0.2,
                'angle_min': -2.3,
                'angle_max': 2.3,
                'angle_increment': 0.0058,
                'scan_time': 0.167,
                'range_min': 0.1,
                'range_max': 200.0,
                'use_inf': True,
                # 第二层: 反光板层(近地高度 + 强度过滤)
                'reflector_min_height': -0.08,
                'reflector_max_height': 0.08,
                'intensity_min': 150.0,
                'intensity_max': 255.0,
                # 输出: 两层融合后的单条 scan
                'scan_topic': '/scan_reflector',
                # 调试: 单独发布纯反光板层到 /scantest, 测试完改为 false 关闭
                'publish_scantest': True,
                'scantest_topic': '/scantest',
            }],
        ),
    ])
