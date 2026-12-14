from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='my_cpp_pkg',
            executable='talker',
            name='node_pengirim',
            output='screen',
            parameters=[{
                'drain_per_tick': 5,
                'interval_ms': 2000  # Kirim setiap 2 detik
            }]
        ),
        Node(
            package='my_cpp_pkg',
            executable='listener',
            name='node_penerima',
            output='screen'
        )
    ])