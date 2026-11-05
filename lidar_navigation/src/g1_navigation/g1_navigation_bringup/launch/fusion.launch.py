"""Explicit fusion entry; SDK output is disabled unless actuate:=true."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('g1_navigation_bringup')
    bridge = get_package_share_directory('navigation_bridge')
    manager = Node(package='lidar_fusion', executable='navigation_manager', output='screen')
    # C++ renderer for the 2D map views and the thinned travelled path; the Python manager
    # only embeds its output so image work never blocks goal and queue handling.
    renderer = Node(package='fusion_map_renderer', executable='fusion_map_renderer', output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('actuate', default_value='false', description='Explicitly enable SDK motor-command bridge'),
        DeclareLaunchArgument('localization', default_value='true', description='Start this workspace LIO'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'localization.launch.py')),
                                 condition=IfCondition(LaunchConfiguration('localization'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'navigation.launch.py')),
                                 launch_arguments={'fusion_mode': 'true', 'navigation_backend': 'classic'}.items()),
        renderer,
        manager,
        RegisterEventHandler(OnProcessExit(target_action=manager, on_exit=[EmitEvent(event=Shutdown(
            reason='Fusion goal manager exited'))])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bridge, 'launch', 'navigation_bridge.launch.py')),
                                 launch_arguments={'fusion_mode': 'true'}.items(),
                                 condition=IfCondition(LaunchConfiguration('actuate'))),
    ])
