import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory('path_to_cmdvel'),
        'config', 'path_to_cmdvel.yaml')
    # Humanoid profile is owned by the SCAN adaptation package.
    profile_config = os.path.join(
        get_package_share_directory('scan_humanoid_adaptation'),
        'config', 'humanoid_profile.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'config_file', default_value=default_config,
            description='Path to path_to_cmdvel node parameter YAML'),
        Node(
            package='path_to_cmdvel',
            executable='path_to_cmdvel_node',
            name='path_to_cmdvel_node',
            output='screen',
            parameters=[profile_config, LaunchConfiguration('config_file')],
        ),
    ])
