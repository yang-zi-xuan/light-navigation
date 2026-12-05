"""Start retained localization and the optional custom LightNav tracker."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _pocket_nodes(context):
    nodes = []
    for camera in ("pocket3", "pocket4"):
        config = LaunchConfiguration(camera + "_config").perform(context)
        if config:
            nodes.append(Node(package="sensor_hub", executable=camera + "_node",
                              name=camera + "_node", arguments=["--config", config],
                              output="screen", respawn=True, respawn_delay=3.0))
    return nodes


def _tracker_nodes(context):
    if LaunchConfiguration("actuate").perform(context) != "true":
        return []
    if (os.environ.get("G1_CONTROLLER") or "custom") != "custom":
        raise ValueError("LightNav requires the custom motion controller")
    tracker_share = get_package_share_directory("mpc_tracking")
    bridge_share = get_package_share_directory("navigation_bridge")
    tracker = Node(
        package="mpc_tracking", executable="forward_path_tracking", name="forward_path_tracking",
        parameters=[
            os.path.join(bridge_share, "config", "navigation_bridge.yaml"),
            os.path.join(tracker_share, "config", "forward_tracking.yaml"),
        ],
        output="both",
    )
    shutdown = EmitEvent(event=Shutdown(reason="LightNav tracker exited"))
    return [RegisterEventHandler(OnProcessExit(target_action=tracker, on_exit=[shutdown])), tracker]


def generate_launch_description():
    share = get_package_share_directory("g1_navigation_bringup")
    lio_share = get_package_share_directory("point_lio_enhance")
    return LaunchDescription([
        DeclareLaunchArgument("actuate", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("localization", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("lio_config", default_value=os.path.join(lio_share, "config", "g1_lio.yaml")),
        DeclareLaunchArgument("pocket3_config", default_value=""),
        DeclareLaunchArgument("pocket4_config", default_value=""),
        OpaqueFunction(function=_pocket_nodes),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", "localization.launch.py")),
            launch_arguments={"lio_config": LaunchConfiguration("lio_config")}.items(),
            condition=IfCondition(LaunchConfiguration("localization")),
        ),
        OpaqueFunction(function=_tracker_nodes),
    ])
