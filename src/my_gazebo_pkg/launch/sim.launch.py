import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _require(package, install_hint):
    try:
        return get_package_share_directory(package)
    except PackageNotFoundError:
        raise RuntimeError(
            f"Package '{package}' is not installed.\n"
            f"Install it with:\n  {install_hint}"
        )


def generate_launch_description():
    pkg = get_package_share_directory('my_gazebo_pkg')
    ros_gz_sim_pkg = _require(
        'ros_gz_sim',
        'sudo apt update && sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro',
    )

    world = os.path.join(pkg, 'worlds', 'playground.sdf')
    xacro_file = os.path.join(pkg, 'urdf', 'diff_drive.urdf.xacro')
    bridge_config = os.path.join(pkg, 'config', 'ros_gz_bridge.yaml')
    rviz_config = os.path.join(pkg, 'rviz', 'sim.rviz')

    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    # WSLg: software rendering is often more reliable for RViz/Gazebo
    set_qt = SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_pkg, 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': ['-r ', world]}.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': use_sim_time}],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'diffbot', '-topic', 'robot_description', '-x', '0', '-y', '0', '-z', '0.02'],
        output='screen',
    )

    # Topics and services (including the Gazebo remove/create services used by
    # reset_on_key.py) are all declared in config/ros_gz_bridge.yaml.
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{'config_file': bridge_config, 'use_sim_time': use_sim_time}],
        output='screen',
    )

    reset_on_key = Node(
        package='my_gazebo_pkg',
        executable='reset_on_key.py',
        output='screen',
    )

    # Safety gate: teleop -> /cmd_vel_raw -> cmd_vel_guard -> /cmd_vel -> Gazebo.
    # It stops forward motion just before an obstacle so the wheels do not spin
    # against a wall (which would make wheel odometry and therefore SLAM drift).
    cmd_vel_guard = Node(
        package='my_gazebo_pkg',
        executable='cmd_vel_guard',
        parameters=[{'use_sim_time': use_sim_time}],
        output='screen',
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(use_rviz),
        output='screen',
    )

    # Give gz server / robot_state_publisher a moment before spawning.
    spawn_delayed = TimerAction(period=2.0, actions=[spawn])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        set_qt,
        gz_sim,
        robot_state_publisher,
        spawn_delayed,
        bridge,
        reset_on_key,
        cmd_vel_guard,
        rviz,
    ])
