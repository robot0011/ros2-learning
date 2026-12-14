import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import FileContent, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_share = FindPackageShare('my_tf_pkg').find('my_tf_pkg')

    urdf_file = os.path.join(pkg_share, 'urdf', 'simple_robot.urdf')
    rviz_config = os.path.join(pkg_share, 'rviz', 'tf_demo.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    radius = LaunchConfiguration('radius')
    angular_speed = LaunchConfiguration('angular_speed')
    publish_rate = LaunchConfiguration('publish_rate')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Buka RViz otomatis'),
        DeclareLaunchArgument(
            'radius', default_value='1.0',
            description='Radius lintasan melingkar robot (meter)'),
        DeclareLaunchArgument(
            'angular_speed', default_value='0.5',
            description='Kecepatan sudut robot (rad/s)'),
        DeclareLaunchArgument(
            'publish_rate', default_value='30.0',
            description='Frekuensi publish TF odom -> base_link (Hz)'),

        # Transform statis world -> odom. Namanya "statis" karena tidak berubah,
        # jadi cukup dikirim sekali (QoS transient_local).
        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='world_to_odom_tf',
            output='screen',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'world',
                '--child-frame-id', 'odom',
            ],
        ),

        # URDF -> TF: robot_state_publisher mempublish base_link -> laser_frame,
        # base_link -> camera_frame (joint fixed), dan topic /robot_description.
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': ParameterValue(
                    FileContent(urdf_file), value_type=str),
            }],
        ),

        # TF dinamis odom -> base_link.
        Node(
            package='my_tf_pkg',
            executable='odom_broadcaster',
            name='odom_broadcaster',
            output='screen',
            parameters=[{
                'radius': radius,
                'angular_speed': angular_speed,
                'publish_rate': publish_rate,
            }],
        ),

        # Pembaca TF: menampilkan posisi laser_frame di frame world.
        Node(
            package='my_tf_pkg',
            executable='tf_listener',
            name='tf_listener',
            output='screen',
            parameters=[{
                'target_frame': 'world',
                'source_frame': 'laser_frame',
                'lookup_rate': 1.0,
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            # Di WSLg, Qt bisa memilih backend Wayland, sedangkan OGRE/RViz
            # butuh X11 (GLX). Paksa xcb supaya RViz tidak crash saat
            # membuat render window.
            additional_env={'QT_QPA_PLATFORM': 'xcb'},
            condition=IfCondition(use_rviz),
        ),
    ])
