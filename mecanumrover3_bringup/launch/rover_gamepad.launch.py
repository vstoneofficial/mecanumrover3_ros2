from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'deadzone': 0.05,
                'autorepeat_rate': 20.0,
                'coalesce_interval_ms': 1,
            }],
        ),
        Node(
            package='mecanumrover3_bringup',
            executable='rover_gamepad',
            name='rover_gamepad',
            output='screen',
        ),
    ])
