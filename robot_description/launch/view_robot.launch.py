import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_dir = get_package_share_directory('robot_description')
    urdf_file = os.path.join(pkg_dir, 'urdf', 'clean_robot.urdf')

    lidar_view_dir = get_package_share_directory('lidar_view')
    dy_scan_dir = get_package_share_directory('dy_pointcloud_to_laserscan')
    imu_dir = get_package_share_directory('wt61_imu')
    nav2_bringup_dir = get_package_share_directory('nav2_bringup')

    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use simulation clock'
        ),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }]
        ),

        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(lidar_view_dir, 'launch', 'lidar.py')
            )
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(dy_scan_dir, 'launch', 'dy_scan_launch.py')
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(imu_dir, 'launch', 'imu.launch.py')
            )
        ),
 #       IncludeLaunchDescription(
 #           PythonLaunchDescriptionSource(
 #               os.path.join(nav2_bringup_dir, 'launch', 'velocity_smoother_launch.py')
 #           )
 #       ),
        Node(
            package='serial_control',
            executable='motor_controller_node',
            name='motor_controller_node',
            output='screen',
        ),

        # ---- 速度平滑器: /cmd_vel → 平滑 → /cmd_vel_smoothed → motor_controller ----
        # motor_controller_node 订阅 /cmd_vel_smoothed(已在 chassis 代码里改好),
        # 平滑器订阅原始 /cmd_vel, 对线/角速度限加速度+限急动度后输出, 让速度变化平缓。
        # lifecycle_manager 负责激活 velocity_smoother(它是 lifecycle 节点)。
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[os.path.join(
                nav2_bringup_dir, 'config', 'velocity_smoother_params.yaml')],
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_velocity_smoother',
            output='screen',
            parameters=[{
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'autostart': True,
                'node_names': ['velocity_smoother'],
            }],
        ),

        Node(
            package='serial_control',
            executable='odom_node',
            name='odom_node',
            output='screen',
        ),

        Node(
            package='serial_control',
            executable='ultrasonic_node',
            name='ultrasonic_node',
            output='screen',
        ),
        # Node(
        #     package='rviz2',
        #     executable='rviz2',
        #     name='rviz2',
        #     output='screen',
        #     arguments=['-d', os.path.join(pkg_dir, 'rviz', 'view_robot.rviz')],
        # ),
    ])
