"""Start the ROS-domain adapter and the isolated Unitree SDK2 process."""

import os
import fcntl
import stat
from pathlib import Path

import yaml
from astra_locomotion.policy_config import navigation_speed_limits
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


def selected_controller(environment=None):
    """Locomotion controller chosen by the operator's start entry; custom when unset."""
    controller = (os.environ if environment is None else environment).get("G1_CONTROLLER", "") or "custom"
    if controller != "custom":
        raise RuntimeError("G1_CONTROLLER must be custom: " + controller)
    return controller


def sdk_command(executable, values, fusion):
    """Command line of the SDK outlet process for one parameter file."""
    dds = values["dds"]
    if values.get("sink", "stick") != "stick":
        raise ValueError("LightNav custom control requires the stick output")
    command = [
        executable,
        "--socket", str(values["ipc"]["socket_path"]),
        "--domain", str(dds["domain_id"]),
        "--interface", os.environ.get("G1_SDK_INTERFACE") or str(dds["network_interface"]),
        "--topic", str(values["dds_output_topic"]),
        "--timeout", str(values["input_timeout_s"]),
        "--fusion", str(fusion).lower(),
        "--remote-topic", "rt/wirelesscontroller",
    ]
    return command


def _start_processes(context):
    selected_controller()
    explicit = LaunchConfiguration("parameters").perform(context)
    parameters = Path(explicit or os.path.join(
        get_package_share_directory("navigation_bridge"), "config", "navigation_bridge.yaml")).resolve()
    with parameters.open(encoding="utf-8") as stream:
        values = yaml.safe_load(stream)["/**"]["ros__parameters"]
    encoder, _ = navigation_speed_limits()
    ipc = values["ipc"]
    fusion = LaunchConfiguration("fusion_mode").perform(context).lower() == "true"
    sdk_executable = os.path.join(
        get_package_prefix("navigation_bridge"), "lib", "navigation_bridge", "navigation_bridge_sdk_node")
    command = sdk_command(sdk_executable, values, fusion)
    lease = _claim_bridge_socket(ipc["socket_path"])
    sdk = ExecuteProcess(cmd=command, output="screen")
    ros = Node(
        package="navigation_bridge",
        executable="navigation_bridge_node",
        name="navigation_bridge_ros",
        output="screen",
        parameters=[str(parameters), {"fusion_mode": fusion, "encoder": encoder}],
    )
    def release_leases(event, context):
        lease.close()

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=release_leases)),
        sdk,
        ros,
        RegisterEventHandler(OnProcessExit(target_action=sdk, on_exit=_sdk_exited)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "fusion_mode", default_value="false", description="Cancel active navigation when the handheld takes over"),
        DeclareLaunchArgument(
            "parameters", default_value="",
            description="Bridge parameter file; empty selects navigation_bridge.yaml"),
        OpaqueFunction(function=_start_processes),
    ])
