from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('separate_groups', default_value='true'),
        DeclareLaunchArgument('busy_ms', default_value='700'),
        Node(
            package='my_timer_pkg',
            executable='timer_demo',
            name='timer_demo',
            output='screen',
            parameters=[{
                'separate_groups': ParameterValue(
                    LaunchConfiguration('separate_groups'), value_type=bool),
                'busy_ms': ParameterValue(
                    LaunchConfiguration('busy_ms'), value_type=int),
            }],
        ),
    ])
