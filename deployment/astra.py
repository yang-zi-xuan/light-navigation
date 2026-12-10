#!/usr/bin/env python3
"""Astra deployment and lifecycle entry point for G1."""
import argparse
from contextlib import nullcontext
from dataclasses import asdict, replace
import json
import os
from pathlib import Path
import shlex
import subprocess
import sys
import time

from configuration import (BODY_ODOMETRY, BRIDGE, INSTA_CAPTURE, INSTA_OUTPUTS, LOCALIZATION, MARKER, MCP_NAMES,
                           ODOMETRY_SOURCES, POCKET,
                           PROFILES, ROOT, SENSORS, TOOLS, UNITS,
                           VOICE, config_home, generated_files, new_deployment,
                           parse_deployment, read_deployment, select_profile, state_path, write_atomic)
from workspace_takeover import prepare_takeover, takeover_lock


FUSION = ROOT / "lightnav_navigation/scripts/fusion_control.sh"


def run(args, *, env=None, cwd=None, check=True, quiet=False):
    return subprocess.run([str(arg) for arg in args], env=env, cwd=cwd, check=check,
                          stdout=subprocess.DEVNULL if quiet else None,
                          stderr=subprocess.DEVNULL if quiet else None)


def unit_ctl(*args, **kwargs):
    return run(["systemctl", "--user", *args], **kwargs)


def active(unit):
    return unit_ctl("is-active", "--quiet", unit, check=False, quiet=True).returncode == 0


def established_manifest(path, old_content):
    if path.suffix == ".json" and path.name == ".mcp.json":
        try:
            document = json.loads(old_content)
            servers = document["mcpServers"]
            known = {name: component for component, (name, _, _) in MCP_NAMES.items()}
            known["astra-task-archive"] = "archive"  # Allow existing generated manifests to be updated.
            if not isinstance(servers, dict) or "astra-navigation" not in servers or not set(servers) <= known.keys():
                return False
            for name, server in servers.items():
                args = server["args"]
                if (server.get("command") != "/bin/bash" or server.get("type") != "stdio" or
                        len(args) != 3 or Path(args[0]).name != "astra" or args[1:] != ["mcp", known[name]]):
                    return False
            return True
        except (ValueError, TypeError, KeyError):
            return False
    return old_content.startswith(MARKER + "\n") or path == state_path()


def unchanged_deployment(path, previous, setup):
    try:
        return parse_deployment(previous, path) == setup
    except (TypeError, ValueError):
        return False


def install(args):
    profile = select_profile(args.profile, verify=not args.render_only)
    if args.output_dir and not args.render_only:
        raise ValueError("--output-dir requires --render-only")
    source = args.odometry_source
    if source is None and not args.render_only and state_path().is_file():
        previous = json.loads(state_path().read_text(encoding="utf-8"))
        if previous.get("profile") == profile:
            source = previous.get("odometry_source")
    setup = new_deployment(
        profile, args.ros_domain, args.lightnav_env, args.mcp_python, ros_python=args.ros_python,
        robot_interfaces_setup=args.robot_interfaces_setup, sensor_setup=args.sensor_setup,
        navigation_setup=args.navigation_setup, dds_setup=args.dds_setup, dds_config=args.dds_config,
        voice_socket=args.voice_socket, voice=args.with_voice, pocket3=args.pocket3, pocket4=args.pocket4,
        doubao_api_key_file=args.doubao_api_key_file,
        odometry_source=source or "lidar",
    )
    output = (args.output_dir or ROOT / ".runtime/astra-render").resolve() if args.render_only else None
    files = generated_files(setup, output)
    voice_unit = (output / "config" if output else config_home()) / "systemd/user" / VOICE
    remove_voice = (not setup.voice_enabled and not voice_unit.is_symlink() and voice_unit.is_file()
                    and voice_unit.read_text(encoding="utf-8").startswith(MARKER + "\n"))
    if remove_voice and not output and active(VOICE):
        raise ValueError(f"Stop {VOICE} before removing voice from the profile")
    state_file = state_path() if output is None else None
    changes = {}
    for path, content in files.items():
        if path.is_symlink():
            raise ValueError(f"Refusing to replace a symlink: {path}")
        previous = path.read_text(encoding="utf-8") if path.exists() else None
        if previous == content:
            continue
        if path == state_file and previous is not None and unchanged_deployment(path, previous, setup):
            continue
        if not output and previous is not None and not established_manifest(path, previous):
            raise ValueError(f"Existing file is not managed by Astra: {path}")
        if not output:
            affected = UNITS if path == state_file else (path.name,) if path.name in UNITS else ()
            for unit in affected:
                if active(unit):
                    raise ValueError(f"Stop {unit} in its owning deployment before updating it")
        changes[path] = content
    for path, content in changes.items():
        write_atomic(path, content)
    if remove_voice:
        voice_unit.unlink()
    if not args.render_only:
        unit_ctl("daemon-reload")
    print(json.dumps({"profile": profile, "render_only": args.render_only,
                      "files": [str(path) for path in files]}, ensure_ascii=False, indent=2))


def build(args):
    persisted = read_deployment() if state_path().is_file() else None
    profile = select_profile(args.profile or (persisted.profile if persisted else None))
    env = (persisted or new_deployment(profile)).environment()
    run(["/bin/bash", ROOT / "zixuan.yang-dev/phone_camera/scripts/build_timestamp_client.sh"], env=env)
    interfaces = ROOT / "robot_interfaces_ws"
    run(["/bin/bash", "-c",
         'set -e; source /opt/ros/foxy/setup.bash; source "$1"; '
         'exec colcon build --base-paths src --symlink-install',
         "astra", env["G1_DDS_SETUP"]],
        cwd=interfaces, env=env)
    env["G1_ROBOT_INTERFACES_SETUP"] = str(interfaces / "install/local_setup.bash")
    run(["/bin/bash", "-c",
         'set -e; source "$1"; export SENSOR_HUB_SKIP_UNITREE_SETUP=1; exec /bin/bash "$2"',
         "astra", ROOT / "hiking_deploy_g1/setup_g1_foxy.sh",
         ROOT / "zixuan.yang-dev/sensor_hub/scripts/build_sensor_hub.sh"], env=env)
    run(["/bin/bash", ROOT / "lightnav_navigation/scripts/build_g1_workspace.sh"], env=env)
    if args.insta360:
        run(["/bin/bash", ROOT / "zixuan.yang-dev/sensor_hub/scripts/build_insta360.sh"], env=env)
    if args.voice:
        build_dir = Path(env.get("G1_VOICE_RUNTIME", ROOT / ".runtime/g1-voice")) / "build"
        sdk = env.get("UNITREE_SDK2_ROOT") or ROOT / ".runtime/third_party/unitree_sdk2"
        run(["cmake", "-S", TOOLS / "g1_voice", "-B", build_dir,
             "-DCMAKE_BUILD_TYPE=Release", f"-DUNITREE_SDK2_ROOT={sdk}"], env=env)
        run(["cmake", "--build", build_dir, "-j2"], env=env)


def check_runtime_environment(setup):
    for path in (setup.mcp_python, setup.ros_python, setup.robot_interfaces_setup, setup.sensor_setup,
                 setup.navigation_setup, setup.dds_setup, setup.dds_config):
        if not Path(path).is_file():
            raise ValueError(f"Astra runtime path missing: {path}; run astra build or check the installed paths")
    run(["/bin/bash", "-c", 'set -e; source "$1"; astra_cpu_enroll background',
         "astra", ROOT / "operations/cpu_scheduler/enroll.sh"], env=setup.environment())


def check_capture_environment(setup):
    check_runtime_environment(setup)
    check_legacy_units()


def check_legacy_units():
    for unit in ("astra-phone-sensors.service", "robot-navigation-bridge.service",
                 "astra-lightnav-old-g1-phone.service", "astra-lightnav-old-g1-bridge.service"):
        if active(unit):
            raise ValueError(f"{unit} is active; stop it through its owning launcher before starting Astra")


def start_units(action, *units):
    unit_ctl(action, *units)
    for unit in units:
        if not active(unit):
            raise ValueError(f"{unit} failed to stay active. Check ./astra logs.")


def start(setup, voice, *, takeover=False, dry_run=False):
    if dry_run and not takeover:
        raise ValueError("--dry-run requires --takeover")
    if takeover and setup.profile not in ("g1-11", "g1-15"):
        raise ValueError("工作区接管只在 G1 #11 或 #15 配置中提供")
    if dry_run:
        return 0 if prepare_takeover(ROOT, setup.profile, dry_run=True) else 1
    if voice and not setup.voice_enabled:
        raise ValueError("Astra voice is not installed; rerun install with --with-voice")
    if takeover:
        check_runtime_environment(setup)
        for path, content in generated_files(setup).items():
            if path.name in setup.units and (not path.is_file() or path.read_text(encoding="utf-8") != content):
                raise ValueError(f"接管前请确认本工作区服务已安装：{path.name}")
    else:
        check_capture_environment(setup)
    with takeover_lock() if takeover else nullcontext():
        if takeover:
            if not prepare_takeover(ROOT, setup.profile):
                return 1
            check_legacy_units()
        if setup.odometry_source == "body" and active(LOCALIZATION):
            unit_ctl("stop", LOCALIZATION)
        start_units("restart", SENSORS, *((POCKET,) if setup.pocket_camera else ()), BRIDGE)
        start_units("restart", BODY_ODOMETRY, *((LOCALIZATION,) if setup.odometry_source == "lidar" else ()))
        if voice:
            unit_ctl("restart", VOICE)
    return 0


def start_voice(setup):
    if not setup.voice_enabled:
        raise ValueError("Astra voice is not installed; rerun install with --with-voice")
    start_units("start", VOICE)


def camera_command(setup, component, operation, mode=None):
    if component == "pocket" and not setup.pocket_camera and operation == "start":
        raise ValueError("No Pocket camera is selected; install with --pocket3 or --pocket4")
    if component == "insta360":
        unit = INSTA_OUTPUTS[mode]
    else:
        unit = POCKET if component == "pocket" else SENSORS
    if operation == "status":
        units = (unit, INSTA_CAPTURE) if component == "insta360" else (unit,)
        return unit_ctl("show", *units, "-p", "Id", "-p", "ActiveState", "-p", "MainPID").returncode
    if operation == "stop":
        return unit_ctl("stop", unit).returncode
    if component == "insta360" and not os.access(ROOT / ".runtime/insta360/bin/insta360_capture", os.X_OK):
        raise ValueError("Insta360 SDK helper missing; run ./astra build --insta360")
    check_capture_environment(setup)
    start_units("restart", unit)
    start_units("start", BRIDGE)
    return 0


def native(setup, *args, check=True):
    return run(["/bin/bash", FUSION, *args], env=setup.environment(), check=check).returncode


def odometry_lock(exclusive):
    """Serialize source changes with new previews, executor startups and each other."""
    import fcntl
    directory = Path.home() / ".cache/g1-debug-locks"
    directory.mkdir(parents=True, exist_ok=True)
    lock = (directory / "odometry-source.lock").open("a")
    try:
        fcntl.flock(lock, (fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH) | fcntl.LOCK_NB)
        os.set_inheritable(lock.fileno(), True)  # private preview continues via exec()
    except BlockingIOError as exc:
        lock.close()
        raise ValueError("里程计来源正在使用或切换。请结束预览，并用 ./astra motion shutdown 退出导航执行器") from exc
    except BaseException:
        lock.close()
        raise
    return lock


def check_odometry_idle(setup, bridge_active):
    motion = subprocess.run(["/bin/bash", str(FUSION), "lifecycle-status"], env=setup.environment(),
                            check=True, capture_output=True, text=True, timeout=8)
    state = json.loads(motion.stdout)
    if state.get("phase") != "stopped" or state.get("owner_alive") or state.get("owned_pids"):
        raise ValueError("请先运行 ./astra motion shutdown，再切换里程计来源")
    if bridge_active:
        query = subprocess.run([str(ROOT / "astra"), "call", "--session", "odometry-source",
                                "navigation_status", "{}"], check=True, capture_output=True, text=True, timeout=15)
        reply = json.loads(query.stdout)
        if (reply.get("ok") is not True or reply.get("active_request_id") or reply.get("preview_active_request_id")
                or reply.get("inference_phase") != "idle"):
            raise ValueError("请先结束当前 LightNav 任务，再切换里程计来源")


def set_odometry(setup, source):
    if setup.odometry_source == source:
        print(json.dumps({"odometry_source": source}))
        return
    previous = state_path().read_text(encoding="utf-8")
    bridge = active(BRIDGE)
    check_odometry_idle(setup, bridge)
    body, lidar = active(BODY_ODOMETRY), active(LOCALIZATION)
    updated = replace(setup, odometry_source=source)
    try:
        if lidar and source == "body":
            unit_ctl("stop", LOCALIZATION)
        write_atomic(state_path(), json.dumps(asdict(updated), ensure_ascii=False, indent=2) + "\n")
        if body or lidar:
            start_units("start", BODY_ODOMETRY)
            if source == "lidar":
                start_units("start", LOCALIZATION)
        if bridge:
            start_units("restart", BRIDGE)
    except (OSError, ValueError, subprocess.SubprocessError):
        write_atomic(state_path(), previous)
        unit_ctl("start" if lidar else "stop", LOCALIZATION)
        unit_ctl("start" if body else "stop", BODY_ODOMETRY)
        if bridge:
            start_units("restart", BRIDGE)
        raise
    print(json.dumps({"odometry_source": source}))


def voice_runtime(env):
    return Path(env.get("G1_VOICE_RUNTIME") or ROOT / ".runtime/g1-voice")


def tools_env(setup):
    env = setup.environment()
    native_client = ROOT / ".runtime/lightnav-python"
    previous = os.pathsep.join(p for p in (str(native_client) if native_client.is_dir() else "", env.get("PYTHONPATH", "")) if p)
    env["PYTHONPATH"] = str(TOOLS) + (os.pathsep + previous if previous else "")
    env["G1_VOICE_SOCKET"] = setup.voice_socket
    return env


def lightnav_preview_env(setup):
    env = tools_env(setup)
    keys = ("LIGHTNAV_WS_URL", "LIGHTNAV_WS_TOKEN_FILE", "LIGHTNAV_WS_CA_FILE")
    try:
        lines = Path(setup.lightnav_env).read_text(encoding="utf-8").splitlines()
    except FileNotFoundError:
        return env  # The bridge also uses an optional systemd EnvironmentFile.
    settings = {}
    for line in lines:
        key, separator, value = line.strip().partition("=")
        if not separator or key not in keys:
            continue
        value = value.strip()
        if value.startswith(('"', "'")):
            fields = shlex.split(value)
            if len(fields) != 1:
                raise ValueError("invalid LightNav site setting: " + key)
            value = fields[0]
        if value and key.endswith("_FILE"):
            # systemd runs the bridge in the release root. Resolve relative
            # credential paths there even when the operator starts elsewhere.
            value = str(Path(setup.root) / os.path.expandvars(os.path.expanduser(value)))
        settings[key] = value
    if settings:
        # Keep the URL and its credentials together when choosing a site.
        for key in keys:
            env.pop(key, None)
        env.update(settings)
    return env


def exec_process(argv, env):
    os.execvpe(str(argv[0]), [str(arg) for arg in argv], env)


def exec_enrolled(role, argv, env):
    exec_process(["/bin/bash", "-c", 'set -e; source "$1"; astra_cpu_enroll "$2"; shift 2; exec "$@"',
                  "astra", ROOT / "operations/cpu_scheduler/enroll.sh", role, *argv], env)


def service(setup, component):
    env = tools_env(setup)
    if component == "sensors":
        board = setup.board
        env["SENSOR_HUB_REPLACE_EXISTING"] = "0"
        exec_process(["/bin/bash", ROOT / board["sensor_launcher"], "external_pockets:=true",
                      f"config:={setup.sensor_config}"], env)
    elif component == "pocket" or component.startswith("insta360-"):
        env["CYCLONEDDS_URI"] = "file://" + setup.dds_config
        if component == "pocket":
            if not setup.pocket_camera:
                raise ValueError("No Pocket camera is selected in this deployment")
            command = ["/usr/bin/python3", ROOT / "zixuan.yang-dev/sensor_hub/scripts/collection_process_guard.py",
                       "--domain", str(setup.ros_domain), "--run-pocket", setup.pocket_camera,
                       "--config", setup.sensor_config]
        elif component == "insta360-capture":
            command = [ROOT / ".runtime/insta360/bin/insta360_capture"]
        else:
            command = ["/usr/bin/python3", "-m", "sensor_hub.insta360_relay", component.split("-")[1]]
        exec_enrolled("realtime-video", ["/bin/bash", "-c",
                      'set -e; source "$1"; source "$2"; shift 2; exec "$@"',
                      "astra", ROOT / "hiking_deploy_g1/setup_g1_foxy.sh",
                      setup.sensor_setup, *command], env)
    elif component in ("localization", "body-odometry"):
        env["CYCLONEDDS_URI"] = "file://" + setup.dds_config
        launch = ("g1_navigation_bringup", "localization.launch.py") if component == "localization" else (
            "g1_body_odometry", "body_odometry.launch.py")
        exec_enrolled("localization", ["/bin/bash", "-c",
                      'set -e; source /opt/ros/foxy/setup.bash; source "$3"; source "$2"; source "$1"; shift 3; exec ros2 launch "$@"',
                      "astra", setup.dds_setup, setup.navigation_setup, setup.robot_interfaces_setup, *launch], env)
    elif component == "bridge":
        exec_process(["/bin/bash", ROOT / "deployment/run_bridge.sh"], env)
    else:
        runtime = voice_runtime(env)
        voice_python = runtime / "venv/bin/python"
        arguments = [
            env.get("G1_VOICE_PYTHON") or (voice_python if voice_python.is_file() else setup.mcp_python),
            "-m", "agent_harness.g1_voice_service",
            "--socket", setup.voice_socket,
            "--model-dir", env.get("G1_VOICE_MODEL_DIR") or runtime / "model",
            "--speaker-helper", env.get("G1_VOICE_SPEAKER") or runtime / "build/g1_voice_speaker",
            "--interface", env.get("G1_VOICE_INTERFACE") or setup.sdk_interface,
        ]
        if env.get("G1_VOICE_USB_DEVICE"):
            arguments.extend(["--usb-device", env["G1_VOICE_USB_DEVICE"]])
        exec_enrolled("realtime-audio", arguments, env)


def localization_status(setup):
    """Read one live health message using the same DDS overlay as the managed service."""
    env = tools_env(setup)
    env["CYCLONEDDS_URI"] = setup.dds_config
    command = ["/bin/bash", "-c",
               'set -e; source /opt/ros/foxy/setup.bash; source "$1"; shift; exec "$@"',
               "astra", setup.dds_setup, setup.ros_python, str(ROOT / "deployment/localization_status.py")]
    try:
        result = subprocess.run(command, env=env, text=True, capture_output=True, timeout=6)
        if result.returncode == 0:
            print(result.stdout.strip())
            return
    except (OSError, subprocess.TimeoutExpired):
        pass
    print(json.dumps({"odometry_source": setup.odometry_source, "localization": {"available": False},
                      "phone_timing": {"available": False}}))


def wait_bridge(setup):
    import zmq

    context = zmq.Context.instance()
    deadline = time.monotonic() + 20
    while time.monotonic() < deadline:
        with context.socket(zmq.REQ) as socket:
            socket.setsockopt(zmq.LINGER, 0)
            socket.setsockopt(zmq.IMMEDIATE, 1)
            socket.setsockopt(zmq.SNDTIMEO, 300)
            socket.setsockopt(zmq.RCVTIMEO, 300)
            socket.connect(setup.endpoint)
            try:
                socket.send_json({"op": "capabilities"})
                ready = socket.recv_json()
            except (ValueError, zmq.ZMQError):
                ready = None
        if isinstance(ready, dict) and ready.get("ok"):
            if ready.get("motion_backend") != "lightnav":
                raise ValueError("Astra endpoint answered with a different motion backend")
            return
        time.sleep(0.1)
    raise ValueError("Astra tool bridge did not answer capabilities within 20 seconds")


def launch_tool(setup, name, arguments=()):
    if name not in {"archive", "call", "lightnav"} and name not in setup.mcp_components:
        raise ValueError(f"Astra MCP {name} is not installed; rerun install with --with-{name}")
    env = tools_env(setup)
    console_packages = ROOT / ".runtime/lightnav-console-python"
    if name == "lightnav" and console_packages.is_dir():
        env["PYTHONPATH"] = os.pathsep.join((str(console_packages), env["PYTHONPATH"]))
    modules = {"navigation": "codex_mcp", "voice": "g1_voice_mcp",
               "archive": "memory_mcp", "call": "codex_cli", "lightnav": "lightnav_console"}
    args = ["--socket", setup.voice_socket] if name == "voice" else list(arguments)
    role = "background" if name in {"voice", "archive"} else "navigation"
    exec_enrolled(role, [setup.mcp_python, "-m", "agent_harness." + modules[name], *args], env)


def launch_realtime(setup, args):
    if not setup.voice_enabled or not active(VOICE):
        raise ValueError("Astra voice is inactive. Install with --with-voice and run ./astra voice start")
    env = tools_env(setup)
    packages = ROOT / ".runtime/realtime-python"
    if packages.is_dir():
        env["PYTHONPATH"] = os.pathsep.join((str(packages), env["PYTHONPATH"]))
    env["ASTRA_CPU_ENROLL"] = str(ROOT / "operations/cpu_scheduler/enroll.sh")
    arguments = [setup.mcp_python, "-m", "agent_harness.realtime"]
    if args.source is not None:
        arguments.extend(["--source", args.source])
    key_file = args.api_key_file or setup.doubao_api_key_file
    if key_file:
        arguments.extend(["--api-key-file", key_file])
    if args.voice:
        arguments.extend(["--voice", args.voice])
    if args.observe_only:
        arguments.append("--observe-only")
    if args.waypoints_only:
        arguments.append("--waypoints-only")
    exec_enrolled("realtime-audio", arguments, env)


def parser():
    top = argparse.ArgumentParser(description=__doc__)
    commands = top.add_subparsers(dest="command", required=True,
                                 metavar="{build,install,start,phone,pocket,insta360,voice,status,stop,logs,control,motion,odometry,amap,mcp,call,lightnav,realtime,cpu}")
    build_parser = commands.add_parser("build", help="build the Astra ROS packages")
    build_parser.add_argument("--profile", choices=PROFILES)
    build_parser.add_argument("--voice", action="store_true", help="also build the voice speaker helper")
    build_parser.add_argument("--insta360", action="store_true", help="also build the Insta360 Jetson CameraSDK helper")
    installer = commands.add_parser("install", help="generate the selected board configuration and units")
    installer.add_argument("--profile", required=True, choices=PROFILES)
    installer.add_argument("--ros-domain")
    installer.add_argument("--odometry-source", choices=ODOMETRY_SOURCES)
    installer.add_argument("--lightnav-env", type=Path)
    installer.add_argument("--mcp-python", type=Path)
    for option in ("--ros-python", "--robot-interfaces-setup", "--sensor-setup",
                   "--navigation-setup", "--dds-setup", "--dds-config"):
        installer.add_argument(option, type=Path)
    installer.add_argument("--voice-socket", type=Path)
    installer.add_argument("--with-voice", action="store_true")
    pocket = installer.add_mutually_exclusive_group()
    pocket.add_argument("--pocket3", action="store_true", help="use the old G1 profile with Pocket 3 capture")
    pocket.add_argument("--pocket4", action="store_true", help="use the board profile with Pocket 4 capture")
    installer.add_argument("--doubao-api-key-file", type=Path)
    installer.add_argument("--render-only", action="store_true")
    installer.add_argument("--output-dir", type=Path)
    start_parser = commands.add_parser("start", help="start or replace camera capture and the Astra tool bridge")
    start_parser.add_argument("--voice", action="store_true")
    start_parser.add_argument("--takeover", action="store_true", help="release G1 #15 legacy workspace resources before starting")
    start_parser.add_argument("--dry-run", action="store_true", help="list takeover actions and blockers without changing services")
    for component, description in (("phone", "chest phone capture"), ("pocket", "configured Pocket camera"),
                                   ("voice", "local voice service"), ("insta360", "Insta360 camera capture")):
        command = commands.add_parser(component, help=description)
        if component == "insta360":
            command.add_argument("mode", choices=INSTA_OUTPUTS, help="select independent image or video output")
        actions = command.add_subparsers(dest="operation", required=True)
        actions.add_parser("start", help=f"start {description}")
        if component != "voice":
            actions.add_parser("stop", help=f"stop {description}")
            actions.add_parser("status", help=f"show {description} state")
        if component == "insta360":
            clip = actions.add_parser("record", help="save the active panorama video as an MP4")
            clip.add_argument("--seconds", type=float, default=10)
            clip.add_argument("--output", type=Path, required=True)
    for name in ("status", "stop"):
        commands.add_parser(name)
    log_parser = commands.add_parser("logs")
    log_parser.add_argument("--follow", "-f", action="store_true")
    control = commands.add_parser("control", help="start or replace the foreground G1 low-level controller")
    control.add_argument("--actuate", action="store_true", required=True, help="enable motor output")
    motion = commands.add_parser("motion")
    actions = motion.add_subparsers(dest="operation", required=True)
    motion_start = actions.add_parser("start", help="start or replace the navigation motion executor")
    motion_start.add_argument("--actuate", action="store_true", required=True)
    motion_start.add_argument("--pocket3", action="store_true")
    motion_start.add_argument("--pocket4", action="store_true")
    for name in ("pause", "resume", "shutdown", "status"):
        actions.add_parser(name)
    odometry = commands.add_parser("odometry", help="show or select the navigation odometry source")
    odometry_actions = odometry.add_subparsers(dest="operation")
    odometry_actions.add_parser("status")
    odometry_actions.add_parser("set").add_argument("source", choices=ODOMETRY_SOURCES)
    amap = commands.add_parser("amap", help="enable or disable live phone walking directions in LightNav")
    amap_actions = amap.add_subparsers(dest="operation")
    for operation in ("on", "off", "status"):
        amap_actions.add_parser(operation)
    watch = amap_actions.add_parser("watch", help="watch the phone's live walking directions")
    watch.add_argument("--once", action="store_true", help="print one update and exit")
    watch.add_argument("--jsonl", action="store_true", help="write one JSON object per update")
    watch.add_argument("--map", action="store_true", help="stream the phone map PNG as JSONL")
    amap_actions.add_parser("destination", help="start phone walking directions to a named place").add_argument("place")
    mcp = commands.add_parser("mcp")
    mcp.add_argument("server", choices=(*MCP_NAMES, "archive"))
    commands.add_parser("call", help="run one JSON navigation tool call using a durable session")
    lightnav = commands.add_parser("lightnav", help="open a terminal session for direct LightNav navigation")
    lightnav.add_argument("--preview", action="store_true", help="infer and track on private motorless topics")
    lightnav.add_argument("--source", choices=("phone", "insta360", "insta360_video"),
                          help="navigation camera (default: phone); insta360 uses stitched panoramic video")
    lightnav.add_argument("--rounds", type=int, help="number of preview inferences")
    lightnav.add_argument("--instruction", help="non-interactive preview instruction")
    lightnav.add_argument("--output", type=Path, help="preview archive root")
    realtime = commands.add_parser("realtime", help="open a Doubao audio, video and navigation session")
    realtime.add_argument("--source", choices=("phone", "pocket3", "pocket4", "insta360"),
                          help="initial call camera (default: Insta360 panorama video)")
    realtime.add_argument("--api-key-file", type=Path)
    realtime.add_argument("--voice", help="Doubao voice ID")
    realtime_mode = realtime.add_mutually_exclusive_group()
    realtime_mode.add_argument("--observe-only", action="store_true", help="enable audio and video with no actuation tools")
    realtime_mode.add_argument("--waypoints-only", action="store_true", help="preview LightNav waypoints without motion")
    cpu = commands.add_parser("cpu", help="inspect CPU workload and scheduling")
    cpu_actions = cpu.add_subparsers(dest="operation", required=True)
    cpu_status = cpu_actions.add_parser("status", help="show CPU usage for each online core and scheduling roles")
    cpu_status.add_argument("--sample-seconds", type=float, default=1.0)
    for name in ("_service", "_wait-bridge", "_lidar-selected"):
        internal = commands.add_parser(name)
        internal.add_argument("--state-file", type=Path, required=True)
        if name == "_service":
            internal.add_argument("component", choices=("sensors", "bridge", "localization", "body-odometry", "voice", "pocket",
                                                       "insta360-capture", "insta360-image", "insta360-video"))
    return top


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    lock = None
    try:
        if argv[:1] == ["call"]:
            setup = read_deployment()
            select_profile(setup.profile)
            launch_tool(setup, "call", argv[1:])
            return 0
        args = parser().parse_args(argv)
        if args.command == "amap":
            if args.operation == "watch":
                setup = read_deployment()
                select_profile(setup.profile)
                command = [sys.executable, "-m", "agent_harness.amap_monitor"]
                if args.once:
                    command.append("--once")
                if args.jsonl:
                    command.append("--jsonl")
                if args.map:
                    command.append("--map")
                exec_enrolled("background", command, tools_env(setup))
                return 0
            if args.operation == "destination":
                command = ["-m", "agent_harness.amap_destination", args.place]
            else:
                command = ["-m", "agent_harness.amap_switch", args.operation or "status"]
            return run([sys.executable, *command], cwd=TOOLS, check=False).returncode
        if args.command == "install":
            install(args)
            return 0
        if args.command == "build":
            build(args)
            return 0
        if args.command == "cpu":
            exec_process(["/usr/bin/python3", ROOT / "operations/cpu_scheduler/scheduler.py",
                          "status", "--sample-seconds", str(args.sample_seconds)], os.environ)
            return 0
        change = args.command == "odometry" and args.operation == "set"
        private_preview = (args.command == "lightnav" and args.preview) or (
            args.command == "realtime" and args.waypoints_only)
        starting = args.command == "start" and not args.dry_run
        if change or private_preview or starting or (args.command == "motion" and args.operation == "start"):
            lock = odometry_lock(change or (starting and args.takeover))
        setup = read_deployment(getattr(args, "state_file", None))
        select_profile(setup.profile)
        if args.command == "start":
            return start(setup, args.voice, takeover=args.takeover, dry_run=args.dry_run)
        elif args.command in ("phone", "pocket", "insta360"):
            if args.operation == "record":
                if args.mode != "video":
                    raise ValueError("Use ./astra insta360 video record for an MP4")
                env = setup.environment()
                env["CYCLONEDDS_URI"] = "file://" + setup.dds_config
                exec_enrolled("realtime-video", ["/bin/bash", "-c",
                              'set -e; source "$1"; source "$2"; shift 2; exec "$@"', "astra",
                              ROOT / "hiking_deploy_g1/setup_g1_foxy.sh", setup.sensor_setup, "/usr/bin/python3",
                              "-m", "sensor_hub.insta360_record", "--seconds", str(args.seconds),
                              "--output", str(args.output.resolve())], env)
            return camera_command(setup, args.command, args.operation, getattr(args, "mode", None))
        elif args.command == "voice":
            start_voice(setup)
        elif args.command == "status":
            status = unit_ctl("show", *setup.units, "-p", "Id", "-p", "ActiveState", "-p", "MainPID").returncode
            localization_status(setup)
            return native(setup, "lifecycle-status", check=False) or status
        elif args.command == "logs":
            options = ["-f"] if args.follow else []
            return run(["journalctl", "--user", *(f"--unit={unit}" for unit in setup.units),
                        "-n", "80", *options], check=False).returncode
        elif args.command == "stop":
            native(setup, "shutdown")
            unit_ctl("stop", *setup.units)
        elif args.command == "control":
            exec_process(["/bin/bash", ROOT / "hiking_deploy_g1/run_d435_cpp.sh",
                          "--interface", setup.sdk_interface, "--nodryrun"], setup.environment())
        elif args.command == "motion":
            if args.operation == "start":
                options = [name for name in ("--pocket3", "--pocket4") if getattr(args, name[2:])]
                return native(setup, "start", "--actuate", *options, check=False)
            operation = "lifecycle-status" if args.operation == "status" else args.operation
            return native(setup, operation, check=False)
        elif args.command == "odometry":
            if args.operation == "set":
                set_odometry(setup, args.source)
            else:
                print(json.dumps({"odometry_source": setup.odometry_source,
                                  "body_active": active(BODY_ODOMETRY), "lidar_active": active(LOCALIZATION)}))
        elif args.command == "mcp":
            launch_tool(setup, args.server)
        elif args.command == "lightnav":
            source = "insta360" if args.source == "insta360_video" else args.source
            if args.preview:
                env = lightnav_preview_env(setup)
                env["CYCLONEDDS_URI"] = "file://" + setup.dds_config
                # The active site may point at an earlier release. Always load the local tracker overlay.
                overlay = ROOT / "lightnav_navigation/install/setup.bash"
                if not overlay.is_file():
                    raise ValueError("Build this release with ./astra build before preview")
                argsv = ["--odometry-source", setup.odometry_source]
                for flag, value in (("--rounds", args.rounds), ("--instruction", args.instruction),
                                    ("--output", args.output), ("--source", source)):
                    if value is not None:
                        argsv.extend([flag, str(value)])
                exec_enrolled("navigation", ["/bin/bash", "-c",
                              'set -e; source /opt/ros/foxy/setup.bash; source "$2"; source "$1"; shift 2; exec "$@"', "astra",
                              setup.dds_setup, overlay, setup.ros_python, "-m", "agent_harness.lightnav_preview", *argsv], env)
            elif any(value is not None for value in (args.rounds, args.instruction, args.output)):
                raise ValueError("--rounds, --instruction and --output require --preview")
            else:
                launch_tool(setup, "lightnav", ["--source", source] if source else [])
        elif args.command == "realtime":
            launch_realtime(setup, args)
        elif args.command == "_service":
            service(setup, args.component)
        elif args.command == "_wait-bridge":
            wait_bridge(setup)
        elif args.command == "_lidar-selected":
            return 0 if setup.odometry_source == "lidar" else 1
        return 0
    except subprocess.CalledProcessError as error:
        print("Astra command failed: " + shlex.join(error.cmd), file=sys.stderr)
        return error.returncode
    except (ImportError, OSError, TypeError, ValueError, subprocess.TimeoutExpired) as error:
        print(f"Astra: {error}", file=sys.stderr)
        return 1
    finally:
        if lock is not None:
            lock.close()


if __name__ == "__main__":
    sys.exit(main())
