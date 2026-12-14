import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    lidar_share = FindPackageShare('my_lidar_pkg').find('my_lidar_pkg')
    tf_share = FindPackageShare('my_tf_pkg').find('my_tf_pkg')
    rviz_config = os.path.join(lidar_share, 'rviz', 'lidar_demo.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    moving = LaunchConfiguration('moving_obstacle')
    walls = LaunchConfiguration('include_walls')
    robot_speed = LaunchConfiguration('robot_angular_speed')
    v_samples = LaunchConfiguration('v_samples')

    # TF tree world -> odom -> base_link -> laser_frame.
    # RViz-nya dimatikan karena kita pakai RViz milik my_lidar_pkg.
    #
    # PENTING: launch_arguments pada IncludeLaunchDescription bersifat GLOBAL,
    # bukan scoped. Tanpa GroupAction(scoped=True), 'use_rviz:=false' di bawah
    # akan menimpa use_rviz milik launch ini sehingga RViz tidak pernah start.
    tf_demo = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(tf_share, 'launch', 'tf_demo.launch.py')),
                launch_arguments={
                    'use_rviz': 'false',
                    'angular_speed': robot_speed,
                }.items(),
            ),
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz', default_value='true',
            description='Buka RViz otomatis'),
        DeclareLaunchArgument(
            'moving_obstacle', default_value='false',
            description='Obstacle ketiga bergerak melingkar'),
        DeclareLaunchArgument(
            'include_walls', default_value='false',
            description='Ikutkan 4 dinding ruangan (dinding juga jadi obstacle)'),
        DeclareLaunchArgument(
            'robot_angular_speed', default_value='0.5',
            description='Kecepatan sudut robot (set 0 supaya robot diam)'),
        DeclareLaunchArgument(
            'v_samples', default_value='16',
            description='Jumlah layer vertikal (1 = LIDAR 2D satu bidang)'),

        tf_demo,

        Node(
            package='my_lidar_pkg',
            executable='pointcloud_publisher',
            name='pointcloud_publisher',
            namespace='robot1',
            output='screen',
            parameters=[{
                'rate_hz': 10.0,
                'world_frame': 'world',        # scene + raycast di world
                'frame_id': 'laser_frame',     # hasil dipublish di frame sensor
                'moving_obstacle': moving,
                'include_walls': walls,         # dinding bikin cluster tambahan
                'show_scene': True,             # tampilkan benda solid (ground truth)
                'h_samples': 360,              # resolusi horizontal (1 derajat)
                'v_samples': v_samples,        # 1 = LIDAR 2D, 16 = LIDAR 3D
                'min_range': 0.15,
                'max_range': 8.0,
                'min_pitch_deg': -15.0,
                'max_pitch_deg': 15.0,
            }],
        ),

        Node(
            package='my_lidar_pkg',
            executable='pointcloud_filter',
            name='pointcloud_filter',
            namespace='robot1',
            output='screen',
            parameters=[{
                'target_frame': 'base_link',   # diolah di frame robot
                'voxel_size': 0.05,
                'z_min': -0.20,          # biarkan lantai lewat, RANSAC yang buang
                'z_max': 2.0,
                'ground_threshold': 0.02,
                'cluster_tolerance': 0.15,
                'cluster_min_size': 8,
                'cluster_max_size': 2500,
                'show_boxes': True,            # gambar kotak pembatas + label id
                'track_max_dist': 0.6,         # jarak maksimum id dianggap objek sama
                'track_frame': 'world',        # cocokkan id di frame tetap
                'max_missed_frames': 50,       # toleransi objek terhalang sesaat
            }],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            additional_env={'QT_QPA_PLATFORM': 'xcb'},
            condition=IfCondition(use_rviz),
        ),
    ])
