from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='robot_1'),
        DeclareLaunchArgument('rate_hz', default_value='1.0'),
        DeclareLaunchArgument('publisher_reliability', default_value='reliable'),
        DeclareLaunchArgument('publisher_durability', default_value='volatile'),
        DeclareLaunchArgument('publisher_history', default_value='keep_last'),
        DeclareLaunchArgument('publisher_depth', default_value='10'),
        DeclareLaunchArgument('subscriber_reliability', default_value='reliable'),
        DeclareLaunchArgument('subscriber_durability', default_value='volatile'),
        DeclareLaunchArgument('subscriber_history', default_value='keep_last'),
        DeclareLaunchArgument('subscriber_depth', default_value='10'),
        DeclareLaunchArgument('subscriber_delay_s', default_value='2.0'),

        Node(
            package='my_topic_pkg',
            executable='status_publisher',
            name='status_publisher',
            output='screen',
            parameters=[{
                'robot_name': LaunchConfiguration('robot_name'),
                'rate_hz': ParameterValue(
                    LaunchConfiguration('rate_hz'), value_type=float),
                'reliability': LaunchConfiguration('publisher_reliability'),
                'durability': LaunchConfiguration('publisher_durability'),
                'history': LaunchConfiguration('publisher_history'),
                'depth': ParameterValue(
                    LaunchConfiguration('publisher_depth'), value_type=int),
            }],
        ),

        TimerAction(
            period=LaunchConfiguration('subscriber_delay_s'),
            actions=[
                Node(
                    package='my_topic_pkg',
                    executable='status_subscriber',
                    name='status_subscriber',
                    output='screen',
                    parameters=[{
                        'reliability': LaunchConfiguration(
                            'subscriber_reliability'),
                        'durability': LaunchConfiguration(
                            'subscriber_durability'),
                        'history': LaunchConfiguration('subscriber_history'),
                        'depth': ParameterValue(
                            LaunchConfiguration('subscriber_depth'),
                            value_type=int),
                    }],
                ),
            ],
        ),
    ])
