import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('my_action_pkg')
    server_params = os.path.join(pkg_share, 'config', 'count_server.yaml')
    client_params = os.path.join(pkg_share, 'config', 'count_client.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('target', default_value='10'),
        DeclareLaunchArgument('cancel_after', default_value='0'),
        Node(
            package='my_action_pkg',
            executable='count_server',
            name='count_server',
            output='screen',
            parameters=[server_params],
        ),
        Node(
            package='my_action_pkg',
            executable='count_client',
            name='count_client',
            output='screen',
            parameters=[client_params],
            arguments=[
                LaunchConfiguration('target'),
                LaunchConfiguration('cancel_after'),
            ],
        ),
    ])
