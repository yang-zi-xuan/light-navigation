"""Start the optional camera nodes and the closed-loop LightNav tracker."""
import os
import shlex
from astra_locomotion.policy_config import navigation_speed_limits

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _cpu_prefix(role):
    scheduler = os.getenv('G1_FUSION_CPU_SCHEDULER')
    if os.path.lexists('/etc/astra-cpu-scheduler.json'):
        scheduler = '/usr/local/lib/astra-cpu-scheduler/scheduler.py'
    if not scheduler:
        return None
    # The scheduler execs the node in place, preserving its launch PID and owner token.
    return shlex.join(['/usr/bin/python3', scheduler, 'run', role, '--'])


def _pocket_nodes(context):
    nodes = []
    for camera in ("pocket3", "pocket4"):
        config = LaunchConfiguration(camera + "_config").perform(context)
        if config:
            nodes.append(Node(package="sensor_hub", executable=camera + "_node",
                              name=camera + "_node", arguments=["--config", config],
                              output="screen", respawn=True, respawn_delay=3.0,
                              prefix=_cpu_prefix('realtime-video')))
    return nodes


def _tracker_nodes(context):
    if LaunchConfiguration("actuate").perform(context) != "true":
        return []
    if (os.environ.get("G1_CONTROLLER") or "custom") != "custom":
        raise ValueError("LightNav requires the custom motion controller")
    share = get_package_share_directory("g1_navigation_bringup")
    _, speed_limits = navigation_speed_limits()
    tracker = Node(package="mpc_tracking", executable="forward_path_tracking",
                   name="forward_path_tracking", output="both",
                   parameters=[{"odometry_source": LaunchConfiguration("odometry_source").perform(context),
                                **speed_limits}])
    diagnostics = Node(package="g1_navigation_bringup", executable="navigation_diagnostics.py",
                       name="navigation_diagnostics", parameters=[os.path.join(
                           share, "config", "diagnostic_logging.yaml")], output="both",
                       prefix=_cpu_prefix('background'))
    shutdown = EmitEvent(event=Shutdown(reason="LightNav tracker exited"))
    return [RegisterEventHandler(OnProcessExit(target_action=tracker, on_exit=[shutdown])),
            tracker, diagnostics]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("actuate", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("odometry_source", default_value="lidar", choices=["lidar", "body"]),
        DeclareLaunchArgument("pocket3_config", default_value=""),
        DeclareLaunchArgument("pocket4_config", default_value=""),
        OpaqueFunction(function=_pocket_nodes),
        OpaqueFunction(function=_tracker_nodes),
    ])
