from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.events.lifecycle.lifecycle_node_matchers import matches_node_name
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    # Demo AUTO-START: launch file yang menggerakkan state.
    #   proses start -> configure -> (inactive) -> activate -> active
    publish_rate = LaunchConfiguration('publish_rate')

    lc_node = LifecycleNode(
        package='my_lifecycle_pkg',
        executable='lifecycle_counter',
        name='lifecycle_counter',
        namespace='',
        output='screen',
        parameters=[{'publish_rate': publish_rate}],
    )

    monitor = Node(
        package='my_lifecycle_pkg',
        executable='state_monitor',
        name='state_monitor',
        output='screen',
        parameters=[{'lifecycle_node': 'lifecycle_counter'}],
    )

    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_node_name('/lifecycle_counter'),
        transition_id=Transition.TRANSITION_CONFIGURE,
    ))

    activate = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_node_name('/lifecycle_counter'),
        transition_id=Transition.TRANSITION_ACTIVATE,
    ))

    return LaunchDescription([
        DeclareLaunchArgument(
            'publish_rate', default_value='2.0',
            description='Frekuensi publish /count saat active (Hz)'),

        lc_node,
        monitor,

        # Saat proses lifecycle node mulai -> minta configure.
        RegisterEventHandler(OnProcessStart(
            target_action=lc_node,
            on_start=[configure],
        )),

        # Saat configure selesai (inactive) -> minta activate.
        RegisterEventHandler(OnStateTransition(
            target_lifecycle_node=lc_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[activate],
        )),
    ])
