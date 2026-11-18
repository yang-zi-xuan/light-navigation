"""Native jiarun queue/planner/tracker with the original Codex interface.

The actuator bridge (SDK outlet and direct moves) is not part of this tree:
fusion_control.sh runs it as a separately supervised companion, so it keeps
working while this tree restarts after a localization fault.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent, ExecuteProcess, OpaqueFunction
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def _pocket_nodes(context):
    nodes = []
    for camera in ('pocket3', 'pocket4'):
        config = LaunchConfiguration(camera + '_config').perform(context)
        if config:
            nodes.append(Node(package='sensor_hub', executable=camera + '_node',
                              name=camera + '_node', arguments=['--config', config],
                              output='screen', respawn=True, respawn_delay=3.0))
    return nodes


def generate_launch_description():
    share = get_package_share_directory('g1_navigation_bringup')
    manager = Node(package='lidar_fusion', executable='navigation_manager', output='screen')
    # The Python process only observes. The native C++ queue owns all goals.
    return LaunchDescription([
        # Accepted for the operator entry's command line; the bridge itself is the companion tree.
        DeclareLaunchArgument('actuate', default_value='false', description='Recorded only; see fusion_control.sh'),
        DeclareLaunchArgument('localization', default_value='true', description='Start this workspace LIO'),
        DeclareLaunchArgument('console', default_value='false', description='Start jiarun console through the managed shell entry'),
        DeclareLaunchArgument('pocket3_config', default_value='', description='Pocket 3 sensor_hub YAML'),
        DeclareLaunchArgument('pocket4_config', default_value='', description='Pocket 4 sensor_hub YAML'),
        OpaqueFunction(function=_pocket_nodes),
        ExecuteProcess(cmd=['bash', EnvironmentVariable('G1_CONSOLE_LAUNCHER', default_value='')],
                       name='jiarun_console', output='screen',
                       condition=IfCondition(LaunchConfiguration('console')),
                       on_exit=[EmitEvent(event=Shutdown(reason='jiarun console exited'))]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('localization'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
                                 launch_arguments={'codex_adapter': 'true', 'navigation_backend': 'classic'}.items()),
        manager,
        RegisterEventHandler(OnProcessExit(target_action=manager, on_exit=[EmitEvent(event=Shutdown(
            reason='Codex observation adapter exited'))])),
    ])
