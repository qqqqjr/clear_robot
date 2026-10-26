from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='serial_control',
            executable='ultrasonic_node',
            name='ultrasonic_node',
            output='screen',
            parameters=[{
                'port': '/dev/ttyACM0',
                'baud': 115200,
                'slave_id': 1,
                'num_channels': 3,
                'frame_ids': ['front_ultrasonic', 'left_ultrasonic', 'right_ultrasonic'],
                'topics': ['/ultrasonic/front', '/ultrasonic/left', '/ultrasonic/right'],
                'poll_period': 0.5,
                'min_range': 0.25,
                'max_range': 5.0,
                'field_of_view': 0.5,
            }],
        ),
    ])
