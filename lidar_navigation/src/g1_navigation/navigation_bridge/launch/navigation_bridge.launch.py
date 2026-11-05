"""Start the ROS-domain adapter and the isolated Unitree SDK2 process."""

import os
import fcntl
import stat
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _sdk_exited(event, context):
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason="navigation_bridge_sdk exited with code " + str(event.returncode)))]


def _socket_has_live_owner(path):
    # A bound AF_UNIX socket is listed in /proc/net/unix with its path. The file left
    # behind by a killed SDK has no kernel socket and is not listed.
    with open('/proc/net/unix', encoding='utf-8', errors='replace') as table:
        next(table, None)
        for line in table:
            fields = line.rstrip('\n').split(maxsplit=7)
            if len(fields) >= 8 and fields[7] == str(path):
                return True
    return False


def _claim_bridge_socket(path):
    # Claim the ROS+SDK pair before creating either process. Preserve live sockets;
    # a dead process's socket file can be removed while holding the launch lock.
    lease = open(str(path) + '.launch.lock', 'a')
    try:
        fcntl.flock(lease.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        if os.path.lexists(path):
            if not stat.S_ISSOCK(os.lstat(path).st_mode):
                raise RuntimeError('SDK bridge path exists and is not a socket: ' + str(path))
            if _socket_has_live_owner(path):
                raise RuntimeError('SDK bridge socket already exists; existing owner is unchanged: ' + str(path))
            # The launch lock is held and no live socket is bound here, so this is a leftover
            # from an SDK that was killed before it could unlink. Remove it so the pair can start.
            os.unlink(path)
    except Exception:
        lease.close()
        raise
    return lease


def _start_processes(context):
    parameters = Path(LaunchConfiguration("parameters").perform(context)).resolve()
    with parameters.open(encoding="utf-8") as stream:
        values = yaml.safe_load(stream)["/**"]["ros__parameters"]
    dds = values["dds"]
    ipc = values["ipc"]
    fusion = LaunchConfiguration("fusion_mode").perform(context).lower() == "true"
    lease = _claim_bridge_socket(ipc["socket_path"])
    sdk_executable = os.path.join(
        get_package_prefix("navigation_bridge"), "lib", "navigation_bridge", "navigation_bridge_sdk_node")
    sdk = ExecuteProcess(
        cmd=[
            sdk_executable,
            "--socket", str(ipc["socket_path"]),
            "--domain", str(dds["domain_id"]),
            "--interface", str(dds["network_interface"]),
            "--topic", str(values["dds_output_topic"]),
            "--timeout", str(values["input_timeout_s"]),
            "--fusion", str(fusion).lower(),
            "--remote-topic", "rt/wirelesscontroller",
        ],
        output="screen",
    )
    ros = Node(
        package="navigation_bridge",
        executable="navigation_bridge_node",
        name="navigation_bridge_ros",
        output="screen",
        parameters=[str(parameters), {"fusion_mode": fusion}],
    )
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=lambda event, context: lease.close())),
        sdk,
        ros,
        RegisterEventHandler(OnProcessExit(target_action=sdk, on_exit=_sdk_exited)),
    ]


def generate_launch_description():
    share = get_package_share_directory("navigation_bridge")
    return LaunchDescription([
        DeclareLaunchArgument(
            "fusion_mode", default_value="false", description="Give handheld input priority and release automatically at neutral"),
        DeclareLaunchArgument(
            "parameters",
            default_value=os.path.join(share, "config", "navigation_bridge.yaml"),
            description="Remote-authoritative bridge parameter file"),
        OpaqueFunction(function=_start_processes),
    ])
