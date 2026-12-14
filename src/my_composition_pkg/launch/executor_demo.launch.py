from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode


def generate_launch_description():
    # component_container     -> SingleThreadedExecutor
    # component_container_mt  -> MultiThreadedExecutor
    container_executable = LaunchConfiguration('container_executable')

    return LaunchDescription([
        DeclareLaunchArgument(
            'container_executable',
            default_value='component_container',
            description=(
                'component_container (single-threaded) atau '
                'component_container_mt (multi-threaded)'),
        ),

        ComposableNodeContainer(
            name='executor_demo_container',
            namespace='',
            package='rclcpp_components',
            executable=container_executable,
            composable_node_descriptions=[
                ComposableNode(
                    package='my_composition_pkg',
                    plugin='my_composition_pkg::Blocker',
                    name='blocker',
                    parameters=[{'work_ms': 2500, 'period_ms': 2000}],
                ),
                ComposableNode(
                    package='my_composition_pkg',
                    plugin='my_composition_pkg::Heartbeat',
                    name='heartbeat',
                    parameters=[{'rate_hz': 2.0}],
                ),
            ],
            output='screen',
        ),
    ])
