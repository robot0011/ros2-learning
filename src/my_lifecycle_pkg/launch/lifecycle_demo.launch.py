from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


def generate_launch_description():
    # Demo MANUAL: node sengaja dibiarkan di state "unconfigured".
    # Kamu yang menggerakkan state lewat `ros2 lifecycle set`.
    publish_rate = LaunchConfiguration('publish_rate')

    return LaunchDescription([
        DeclareLaunchArgument(
            'publish_rate', default_value='2.0',
            description='Frekuensi publish /count saat active (Hz)'),

        LifecycleNode(
            package='my_lifecycle_pkg',
            executable='lifecycle_counter',
            name='lifecycle_counter',
            namespace='',
            output='screen',
            parameters=[{'publish_rate': publish_rate}],
        ),

        Node(
            package='my_lifecycle_pkg',
            executable='state_monitor',
            name='state_monitor',
            output='screen',
            parameters=[{'lifecycle_node': 'lifecycle_counter'}],
        ),
    ])
