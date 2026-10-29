from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='rs00_motor_control',
            executable='rs00_node',
            name='rs00_node',
            output='screen',
            parameters=[{
                'ifname': 'canrs00',
                'motor_can_id': 0x7F,
                'control_rate_hz': 50.0,
                'limit_speed': 1.0,      # [rad/s]
                'limit_current': 3.0,    # [A]
                'position_min': -3.14,   # [rad]
                'position_max': 3.14,    # [rad]
            }],
        )
    ])
