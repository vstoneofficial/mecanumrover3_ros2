import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    """Robot model, firmware odometry, TG30 LiDAR and SLAM Toolbox in one launch."""
    bringup = get_package_share_directory('mecanumrover3_bringup')
    navigation = get_package_share_directory('mecanumrover3_navigation')
    return LaunchDescription([
        DeclareLaunchArgument(
            'rover', default_value='mecanum3', choices=['mecanum3', 'g120a'],
            description='Rover model with Jazzy firmware: mecanum3 or g120a',
        ),
        DeclareLaunchArgument(
            'rvizconfig', default_value=os.path.join(bringup, 'rviz', 'slam.rviz'),
        ),
        DeclareLaunchArgument(
            'lidar_port', default_value='',
            description='Override the TG30 serial port; empty uses TG30.yaml.',
        ),
        DeclareLaunchArgument(
            'slam_params_file',
            default_value=os.path.join(navigation, 'config', 'mapper_params_online_async.yaml'),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(bringup, 'launch', 'nav_robot.launch.py')),
            launch_arguments={
                'rover': LaunchConfiguration('rover'),
                'rvizconfig': LaunchConfiguration('rvizconfig'),
                'lidar_port': LaunchConfiguration('lidar_port'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(navigation, 'launch', 'slam.launch.py')),
            launch_arguments={
                'rover': LaunchConfiguration('rover'),
                'use_rviz': 'false',
                'slam_params_file': LaunchConfiguration('slam_params_file'),
            }.items(),
        ),
    ])
