from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('a', default_value='3'),
        DeclareLaunchArgument('b', default_value='5'),
        Node(
            package='my_service_pkg',
            executable='add_two_ints_server',
            name='add_two_ints_server',
            output='screen',
        ),
        Node(
            package='my_service_pkg',
            executable='add_two_ints_client',
            name='add_two_ints_client',
            output='screen',
            arguments=[LaunchConfiguration('a'), LaunchConfiguration('b')],
        ),
    ])
