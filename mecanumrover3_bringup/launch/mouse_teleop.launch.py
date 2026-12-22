from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    mouse_teleop_node = Node(
        package='mouse_teleop',
        executable='mouse_teleop',
        name='mouse_teleop',
    )
    # mouse_teleop publishes TwistStamped on Jazzy; the firmware expects Twist.
    twist_unstamper_node = Node(
        package='mecanumrover3_bringup',
        executable='twist_unstamper',
        name='twist_unstamper',
    )

    return LaunchDescription([
        mouse_teleop_node,
        twist_unstamper_node,
    ])
