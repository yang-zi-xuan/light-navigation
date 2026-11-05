"""Native jiarun queue/planner/tracker with the original Codex interface."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent, ExecuteProcess
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('g1_navigation_bringup')
    bridge = get_package_share_directory('navigation_bridge')
    manager = Node(package='lidar_fusion', executable='navigation_manager', output='screen')
    # The Python process only observes. The native C++ queue owns all goals.
    renderer = Node(package='fusion_map_renderer', executable='fusion_map_renderer', output='screen',
                    remappings=[('/g1/navigation/active_path', '/g1/controller/reference_path')])
    return LaunchDescription([
        DeclareLaunchArgument('actuate', default_value='false', description='Explicitly enable SDK motor-command bridge'),
        DeclareLaunchArgument('localization', default_value='true', description='Start this workspace LIO'),
        DeclareLaunchArgument('console', default_value='false', description='Start jiarun console through the managed shell entry'),
        ExecuteProcess(cmd=['bash', EnvironmentVariable('G1_CONSOLE_LAUNCHER', default_value='')],
                       name='jiarun_console', output='screen',
                       condition=IfCondition(LaunchConfiguration('console')),
                       on_exit=[EmitEvent(event=Shutdown(reason='jiarun console exited'))]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('localization'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
                                 launch_arguments={'codex_adapter': 'true', 'navigation_backend': 'classic'}.items()),
        renderer,
        manager,
        RegisterEventHandler(OnProcessExit(target_action=manager, on_exit=[EmitEvent(event=Shutdown(
            reason='Codex observation adapter exited'))])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bridge, 'launch', 'navigation_bridge.launch.py')),
                                 # The SDK flag retains handheld priority; it does not select the planner.
                                 launch_arguments={'fusion_mode': 'true'}.items(),
                                 condition=IfCondition(LaunchConfiguration('actuate'))),
    ])
