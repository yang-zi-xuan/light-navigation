#!/usr/bin/env python3
"""Start configured drivers, sensor adapters and the buffer manager."""
from __future__ import annotations

import os
import shlex
from datetime import datetime

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from sensor_hub.config import active_streams, validate_config
from sensor_hub.recording import expand_topics


def _load_config(context):
    package_share = get_package_share_directory("sensor_hub")
    config_path = LaunchConfiguration("config").perform(context)
    if not config_path:
        config_path = os.path.join(package_share, "config", "sensors.yaml")
    with open(config_path, "r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream) or {}
    if not isinstance(config, dict):
        raise RuntimeError("sensor_hub config root must be a mapping")
    validate_config(config)
    external_pockets = LaunchConfiguration("external_pockets").perform(context).lower() == "true"
    actions = [LogInfo(msg="sensor_hub config: " + config_path)]

    driver_actions = {}
    for name, spec in (config.get("drivers", {}) or {}).items():
        if external_pockets and name in ("pocket3", "pocket4"):
            continue
        if not isinstance(spec, dict) or not spec.get("enabled", False):
            continue
        command = spec.get("command", [])
        if isinstance(command, str):
            command = shlex.split(command)
        if not command:
            actions.append(LogInfo(msg="Driver {} uses an externally managed process".format(name)))
            continue
        driver = ExecuteProcess(
            cmd=[str(part) for part in command],
            name="{}_driver".format(name),
            output="screen",
            cwd=spec.get("cwd") or None,
            additional_env={str(k): str(v) for k, v in (spec.get("env", {}) or {}).items()},
        )
        driver_actions[name] = (driver, bool(spec.get("required", False)))
        actions.append(driver)

    node_specs = [
        ("g1_node", "g1_node", "unitree", True),
        ("realsense_node", "realsense_node", "realsense", True),
        ("phone_camera_node", "phone_camera_node", "phone", False),
        ("phone_gps_node", "phone_gps_node", "phone", False),
        ("pocket3_node", "pocket3_node", "pocket3", False),
        ("pocket4_node", "pocket4_node", "pocket4", False),
        ("odometry_node", "odometry_node", "odometry", True),
        ("buffer_manager", "buffer_manager", None, True),
        ("lifecycle_node", "lifecycle_node", None, True),
        ("supervisor_node", "supervisor_node", None, True),
    ]
    node_actions = {}
    scheduler = os.environ.get("ASTRA_CPU_SCHEDULER")
    video_prefix = shlex.join(["/usr/bin/python3", scheduler, "run", "realtime-video", "--"]) if scheduler else None
    enabled_streams = active_streams(config)
    adapter_streams = {
        "g1_node": {"g1_imu", "g1_joint_states"},
        "realsense_node": {"depth_image", "realsense_color", "realsense_imu"},
        "phone_camera_node": {"phone_image", "phone_image_hd"},
        "phone_gps_node": {"phone_gps"},
        "pocket3_node": {"pocket3_image", "pocket3_image_hd", "pocket3_image_low", "pocket3_state"},
        "pocket4_node": {"pocket4_image_hd", "pocket4_image_low", "pocket4_state"},
        "odometry_node": {"odometry"},
    }
    for name, executable, driver_key, default_required in node_specs:
        if external_pockets and driver_key in ("pocket3", "pocket4"):
            continue
        driver_spec = (config.get("drivers", {}) or {}).get(driver_key, {}) if driver_key else {}
        if driver_key and isinstance(driver_spec, dict) and not driver_spec.get("enabled", True):
            actions.append(LogInfo(msg="Skipping disabled sensor group: " + driver_key))
            continue
        required = bool(driver_spec.get("required", default_required)) if isinstance(driver_spec, dict) else default_required
        if name in adapter_streams and "streams" in config:
            selected = adapter_streams[name].intersection(enabled_streams)
            if not selected:
                actions.append(LogInfo(msg="Skipping adapter with no enabled streams: " + name))
                continue
            # An optional GPS stream must not terminate image collection if
            # its process fails; let launch respawn it instead.
            required = required and any(enabled_streams[stream].get("required", False) for stream in selected)
        action = Node(
            package="sensor_hub",
            executable=executable,
            name=name,
            arguments=["--config", config_path],
            output="screen",
            prefix=video_prefix if name in ("pocket3_node", "pocket4_node") else None,
            respawn=not required,
            respawn_delay=3.0,
        )
        node_actions[name] = (action, required)
        actions.append(action)

    navigation = config.get("phone_navigation", {}) or {}
    phone_driver = (config.get("drivers", {}) or {}).get("phone", {})
    if navigation.get("enabled", True) and phone_driver.get("enabled", True):
        action = Node(
            package="sensor_hub", executable="phone_navigation_node", name="phone_navigation_node",
            arguments=["--config", config_path], output="screen", respawn=True, respawn_delay=3.0,
        )
        node_actions["phone_navigation_node"] = (action, False)
        actions.append(action)

    for driver_name, (driver, required) in driver_actions.items():
        if required:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=driver,
                on_exit=[Shutdown(reason="Required external driver exited: {}".format(driver_name))],
            )))
    for name, (node, required) in node_actions.items():
        if required:
            actions.append(RegisterEventHandler(OnProcessExit(
                target_action=node,
                on_exit=[Shutdown(reason="Required sensor_hub process exited: {}".format(name))],
            )))

    recording = config.get("recording", {}) or {}
    if recording.get("enabled", False):
        topics = recording.get("topics", [])
        expand_topics(topics)  # Validate; the recorder adds auxiliary topics.
        output_dir = os.path.expanduser(str(recording.get("output_dir", "./data")))
        os.makedirs(output_dir, exist_ok=True)
        output = os.path.join(output_dir, "sensor_hub_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
        command = ["ros2", "run", "sensor_hub", "record_data", "--topics", *topics,
                   "-o", output, "--max-bag-size-mb", str(int(recording.get("split_size_mb", 1024))),
                   "--min-free-mb", str(float(recording.get("min_free_mb", 1024)))]
        qos_path = recording.get("qos_overrides_path")
        if qos_path:
            command += ["--qos-profile-overrides-path", str(qos_path)]
        bag = ExecuteProcess(cmd=command, name="sensor_hub_rosbag2", output="screen",
                             sigterm_timeout="20.0", sigkill_timeout="10.0")
        actions.append(bag)
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=bag,
            on_exit=[LogInfo(msg="Recorder exited; inspect " + os.path.join(output, "recording_report.json")
                             + " for actual message counts and errors; collection nodes are unchanged")],
        )))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("config", default_value="", description="Path to sensors.yaml"),
        DeclareLaunchArgument("external_pockets", default_value="false", choices=["true", "false"],
                              description="A separate service owns Pocket capture"),
        OpaqueFunction(function=_load_config),
    ])
