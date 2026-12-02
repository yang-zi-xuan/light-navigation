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


def _motion_exited(event, context):
    if not context.is_shutdown and event.returncode:
        os.environ.setdefault("G1_SONIC_CHILD_EXIT_CODE", str(event.returncode))
    return _sdk_exited(event, context)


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


CONTROLLER_PARAMETERS = {"custom": "navigation_bridge.yaml", "official": "navigation_bridge_official.yaml",
                         "sonic": "navigation_bridge.yaml"}
CONTROLLER_SINKS = {"custom": "stick", "official": "loco"}


def selected_controller(environment=None):
    """Locomotion controller chosen by the operator's start entry; custom when unset."""
    controller = (os.environ if environment is None else environment).get("G1_CONTROLLER", "") or "custom"
    if controller not in CONTROLLER_PARAMETERS:
        raise RuntimeError("G1_CONTROLLER must be custom, official or sonic: " + controller)
    return controller


def sdk_command(executable, values, fusion, controller):
    """Command line of the SDK outlet process for one parameter file."""
    dds = values["dds"]
    sink = str(values.get("sink", "stick"))
    if sink != CONTROLLER_SINKS[controller]:
        # A joystick output with nobody reading it, or velocity sent to a
        # controller that was not selected, would both look like a working robot.
        raise RuntimeError("navigation_bridge parameters select sink " + sink + " but the controller is " + controller)
    command = [
        executable,
        "--socket", str(values["ipc"]["socket_path"]),
        "--domain", str(dds["domain_id"]),
        "--interface", str(dds["network_interface"]),
        "--topic", str(values["dds_output_topic"]),
        "--timeout", str(values["input_timeout_s"]),
        "--fusion", str(fusion).lower(),
        "--remote-topic", "rt/wirelesscontroller",
    ]
    # The joystick output is the SDK node's default and takes no extra options,
    # so the custom controller's command line is the same as before this option existed.
    if sink == "loco":
        encoder, loco = values["encoder"], values["loco"]
        command += ["--sink", sink]
        # The same scales the ROS adapter encodes with, so velocity survives the joystick hop unchanged.
        command += [
            "--loco-deadband", str(encoder["deadband"]),
            "--loco-forward", str(encoder["forward_speed_mps"]),
            "--loco-backward", str(encoder["backward_speed_mps"]),
            "--loco-lateral", str(encoder["lateral_speed_mps"]),
            "--loco-yaw", str(encoder["yaw_speed_rad_s"]),
            "--loco-send-rate", str(loco["send_rate_hz"]),
            "--loco-duration", str(loco["command_duration_s"]),
            "--loco-neutral-duration", str(loco["neutral_duration_s"]),
            "--loco-poll-period", str(loco["poll_period_s"]),
            "--rpc-timeout", str(loco["rpc_timeout_s"]),
            "--loco-walking-fsm", ",".join(str(int(item)) for item in loco["walking_fsm_ids"]),
        ]
        if loco.get("walking_fsm_modes"):
            command += ["--loco-walking-modes", ",".join(str(int(item)) for item in loco["walking_fsm_modes"])]
        if loco.get("arm_only_fsm_ids"):
            command += ["--loco-arm-only-fsm", ",".join(str(int(item)) for item in loco["arm_only_fsm_ids"])]
            command += ["--loco-arm-only-modes", ",".join(str(int(item)) for item in loco.get("arm_only_fsm_modes", [0]))]
        auto_arm_mode = loco.get("auto_arm_mode", False)
        if not isinstance(auto_arm_mode, bool):
            raise ValueError("loco.auto_arm_mode must be a boolean")
        command += ["--loco-auto-arm-mode", "true" if auto_arm_mode else "false"]
    return command


END_EFFECTORS = ("rubber_hand", "dex3", "inspire_dfq")
ARM_SOCKET = "/tmp/g1_arm_outlet.sock"
ARM_IK_SOCKET = "/tmp/g1_arm_ik.sock"
DFQ_URDF = "g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf"


def arm_command(executable, model, values, end_effector):
    """Command line of the arm outlet: the official controller's arms through rt/arm_sdk."""
    if end_effector not in END_EFFECTORS:
        raise RuntimeError("G1_END_EFFECTOR must be rubber_hand, dex3 or inspire_dfq: " + end_effector)
    admission_mode = values.get("arm_sdk", {}).get("admission_mode", "qualified")
    if admission_mode not in ("qualified", "integration"):
        raise RuntimeError("arm_sdk.admission_mode must be qualified or integration: " + str(admission_mode))
    dds = values["dds"]
    return [
        executable,
        "--socket", ARM_SOCKET,
        # The arm outlet learns from the navigation outlet whether the official
        # controller is walking and whether the operator paused or took over.
        "--status-socket", str(values["ipc"]["socket_path"]),
        "--model", model,
        "--end-effector", end_effector,
        "--admission-mode", admission_mode,
        "--domain", str(dds["domain_id"]),
        "--interface", str(dds["network_interface"]),
    ]


def _start_sonic(parameters, values, fusion, takeover=False):
    workspace = Path(os.environ["G1_WORKSPACE_ROOT"])
    binary = os.environ.get("G1_SONIC_BIN") or str(workspace / "sonic_g1/build/sonic_planner")
    config = os.environ.get("G1_SONIC_CONFIG") or str(workspace / "sonic_g1/config")
    socket_path = os.environ.get("G1_SONIC_SOCKET") or "/tmp/g1_sonic_outlet.sock"
    backend = os.environ.get("G1_SONIC_BACKEND") or "onnx"
    command = [binary, "--config-dir", config, "--backend", backend, "--control-socket", socket_path]
    if os.environ.get("G1_SONIC_ACTUATE") == "true":
        dds = values["dds"]
        command += ["--run", "--interface", str(dds["network_interface"]),
                    "--domain", str(dds["domain_id"]),
                    "--arm-geometry", os.environ["G1_SONIC_ARM_MODEL"],
                    "--end-effector", os.environ.get("G1_END_EFFECTOR") or "inspire_dfq"]
        if os.environ.get("G1_SONIC_NO_DRY_RUN") == "true":
            command.append("--no-dry-run")
        if takeover:
            command.append("--release-motion")
        qualification = os.environ.get("G1_SONIC_QUALIFICATION")
        if qualification:
            command += ["--standing-qualification", qualification]
    else:
        if takeover:
            raise ValueError("sonic_takeover requires a live SONIC controller")
        command += ["--shadow"]
    # The children should exit even if the foreground launch PID is killed.
    process_options = {"prefix": "/usr/bin/setpriv --pdeathsig TERM"} if takeover else {}
    sonic = ExecuteProcess(cmd=command, output="both" if takeover else "screen", **process_options)
    ros = Node(
        package="navigation_bridge", executable="navigation_bridge_node", name="navigation_bridge_ros",
        output="screen", parameters=[str(parameters), {"fusion_mode": fusion, "sonic.enabled": True,
                                                       "sonic.socket_path": socket_path}], **process_options,
    )
    on_exit = _motion_exited if takeover else _sdk_exited
    return [RegisterEventHandler(OnProcessExit(target_action=sonic, on_exit=on_exit)),
            RegisterEventHandler(OnProcessExit(target_action=ros, on_exit=on_exit)), sonic, ros]


def _start_processes(context):
    controller = selected_controller()
    explicit = LaunchConfiguration("parameters").perform(context)
    parameters = Path(explicit or os.path.join(
        get_package_share_directory("navigation_bridge"), "config", CONTROLLER_PARAMETERS[controller])).resolve()
    with parameters.open(encoding="utf-8") as stream:
        values = yaml.safe_load(stream)["/**"]["ros__parameters"]
    ipc = values["ipc"]
    fusion = LaunchConfiguration("fusion_mode").perform(context).lower() == "true"
    if controller == "sonic":
        takeover = LaunchConfiguration("sonic_takeover", default="false").perform(context).lower() == "true"
        return _start_sonic(parameters, values, fusion, takeover)
    sdk_executable = os.path.join(
        get_package_prefix("navigation_bridge"), "lib", "navigation_bridge", "navigation_bridge_sdk_node")
    command = sdk_command(sdk_executable, values, fusion, controller)
    arm = []
    ik = []
    if controller == "official" and (os.environ.get("G1_ARM_OUTLET", "") or "true").lower() != "false":
        share = get_package_share_directory("navigation_bridge")
        end_effector = os.environ.get("G1_END_EFFECTOR", "") or "rubber_hand"
        arm = [arm_command(
            os.path.join(get_package_prefix("navigation_bridge"), "lib", "navigation_bridge", "g1_arm_sdk_node"),
            os.path.join(share, "config", "g1_arm_model.json"), values,
            end_effector)]
        prefix = Path(get_package_prefix("navigation_bridge"))
        workspace = Path(os.environ.get("G1_WORKSPACE_ROOT") or prefix.parent.parent.parent)
        ik_root = workspace / ".runtime" / "unitree-arm-ik"
        ik_socket = os.environ.get("G1_ARM_IK_SOCKET") or ARM_IK_SOCKET
        if end_effector == "inspire_dfq":
            arm[0] += ["--gravity-urdf", str(ik_root / "models" / DFQ_URDF)]
        ik_python = ik_root / "env" / "bin" / "python"
        if ik_python.is_file():
            ik.append(ExecuteProcess(
                cmd=[str(ik_python), "-m", "agent_harness.official_arm_ik_worker", "--socket", ik_socket],
                additional_env={"PYTHONPATH": str(workspace / "vln_demo"), "OPENBLAS_NUM_THREADS": "1",
                                "OMP_NUM_THREADS": "1"},
                output="screen", respawn=True, respawn_delay=1.0))
    lease = _claim_bridge_socket(ipc["socket_path"])
    arm_lease = _claim_bridge_socket(ARM_SOCKET) if arm else None
    sdk = ExecuteProcess(cmd=command, output="screen")
    # The arm outlet restarts on its own: its exit must not stop walking, and a
    # restarted outlet first hands back arms a killed predecessor was holding.
    arm_processes = [ExecuteProcess(cmd=item, output="screen", respawn=True, respawn_delay=1.0) for item in arm]
    ros = Node(
        package="navigation_bridge",
        executable="navigation_bridge_node",
        name="navigation_bridge_ros",
        output="screen",
        parameters=[str(parameters), {"fusion_mode": fusion}],
    )
    def release_leases(event, context):
        lease.close()
        if arm_lease is not None:
            arm_lease.close()

    return [
        RegisterEventHandler(OnShutdown(on_shutdown=release_leases)),
        sdk,
        ros,
    ] + ik + arm_processes + [
        RegisterEventHandler(OnProcessExit(target_action=sdk, on_exit=_sdk_exited)),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "fusion_mode", default_value="false", description="Give handheld input priority and release automatically at neutral"),
        DeclareLaunchArgument(
            "sonic_takeover", default_value="false", choices=["true", "false"],
            description="Request motion service handoff on this operator-started SONIC launch"),
        DeclareLaunchArgument(
            "parameters", default_value="",
            description="Bridge parameter file; empty selects the file of the controller in G1_CONTROLLER"),
        OpaqueFunction(function=_start_processes),
    ])
