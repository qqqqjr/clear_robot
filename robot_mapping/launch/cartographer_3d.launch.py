from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    configuration_directory = LaunchConfiguration('configuration_directory')
    configuration_basename = LaunchConfiguration('configuration_basename')

    return LaunchDescription([
        DeclareLaunchArgument(
            'configuration_directory',
            default_value=PathJoinSubstitution([
                FindPackageShare('robot_mapping'), 'config'
            ]),
            description='Path to the directory containing the configuration files.'
        ),
        DeclareLaunchArgument(
            'configuration_basename',
            default_value='b2_3d.lua',
            description='Name of the Lua configuration file.'
        ),

        # 假 IMU 节点：Cartographer 3D 强制要求 IMU，没有真实 IMU 时用假数据
        Node(
            package='serial_control',
            executable='fake_imu_node',
            name='fake_imu_node',
            output='screen',
            parameters=[{
                'frame_id': 'base_footprint',
                'rate': 100.0,
            }],
        ),

        # Cartographer 3D 节点
        # 直接订阅原始点云 /tanwaylidar_pointcloud，不需要 pointcloud_to_laserscan
        Node(
            package='cartographer_ros',
            executable='cartographer_node',
            name='cartographer_node',
            output='screen',
            parameters=[{
                'use_sim_time': False,
            }],
            arguments=[
                '-configuration_directory', configuration_directory,
                '-configuration_basename', configuration_basename,
            ],
            remappings=[
                ('points2', '/tanwaylidar_pointcloud'),
            ],
        ),

        # 占据栅格节点：把 3D 子图投影为 2D 栅格地图，供导航使用
        Node(
            package='cartographer_ros',
            executable='cartographer_occupancy_grid_node',
            name='occupancy_grid_node',
            output='screen',
            parameters=[{
                'use_sim_time': False,
            }],
            arguments=[
                '-resolution', '0.05',
                '-publish_period_sec', '1.0',
            ],
        ),

        # 3D 点云累积节点：把每帧雷达叠加到 map 坐标系，rviz 里看完整 3D 地图
        Node(
            package='serial_control',
            executable='map_accumulator_node',
            name='map_accumulator_node',
            output='screen',
            parameters=[{
                'input_topic': '/tanwaylidar_pointcloud',
                'output_topic': '/accumulated_map',
                'target_frame': 'map',
                'voxel_size': 0.1,
                'publish_rate': 1.0,
            }],
        ),
    ])
