from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('up_target', default_value='8'),
        DeclareLaunchArgument('down_start', default_value='8'),
        DeclareLaunchArgument('up_delay_ms', default_value='200'),
        DeclareLaunchArgument('down_delay_ms', default_value='700'),
        DeclareLaunchArgument('max_target', default_value='50'),
        DeclareLaunchArgument('server_timeout_s', default_value='10.0'),

        Node(
            package='my_dual_action_pkg',
            executable='dual_action_server',
            name='dual_action_server',
            output='screen',
            parameters=[{
                'up_delay_ms': ParameterValue(
                    LaunchConfiguration('up_delay_ms'), value_type=int),
                'down_delay_ms': ParameterValue(
                    LaunchConfiguration('down_delay_ms'), value_type=int),
                'max_target': ParameterValue(
                    LaunchConfiguration('max_target'), value_type=int),
            }],
        ),

        Node(
            package='my_dual_action_pkg',
            executable='dual_action_client',
            name='dual_action_client',
            output='screen',
            arguments=[
                LaunchConfiguration('up_target'),
                LaunchConfiguration('down_start'),
            ],
            parameters=[{
                'server_timeout_s': ParameterValue(
                    LaunchConfiguration('server_timeout_s'), value_type=float),
            }],
        ),
    ])
