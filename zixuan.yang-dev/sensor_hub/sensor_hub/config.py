"""Shared YAML and ROS parameter helpers.

The package deliberately keeps device configuration in YAML rather than in
Python constants.  This makes the same nodes usable with the current robot,
recorded/simulated topics, and a future hardware setup.
"""
from __future__ import annotations

import os
import math
from pathlib import Path
from typing import Any, Dict, Optional, Union

import yaml


def load_yaml(path: Union[str, Path]) -> Dict[str, Any]:
    source = Path(path).expanduser()
    if not source.is_file():
        raise FileNotFoundError("sensor_hub 配置文件不存在: {}".format(source))
    with source.open("r", encoding="utf-8") as stream:
        value = yaml.safe_load(stream) or {}
    if not isinstance(value, dict):
        raise ValueError("sensor_hub 配置根节点必须是 mapping: {}".format(source))
    qos_path = source.with_name("qos.yaml")
    if "qos" not in value and qos_path.is_file():
        with qos_path.open("r", encoding="utf-8") as stream:
            qos = yaml.safe_load(stream) or {}
        if isinstance(qos, dict):
            value["qos"] = qos
    validate_config(value)
    return value


def validate_config(config: Dict[str, Any]) -> None:
    """Reject unsafe stream settings before a ROS node starts subscribing."""
    streams = config.get("streams", {})
    if streams is None:
        streams = {}
    if not isinstance(streams, dict):
        raise ValueError("streams must be a mapping")
    for name, spec in streams.items():
        if not isinstance(spec, dict):
            raise ValueError("stream %s must be a mapping" % name)
        if "enabled" in spec and not isinstance(spec["enabled"], bool):
            raise ValueError("stream %s enabled must be boolean" % name)
        if not str(spec.get("input_topic", "")).strip():
            raise ValueError("stream %s requires input_topic" % name)
        if not str(spec.get("message_type", "")).strip():
            raise ValueError("stream %s requires message_type" % name)
        timestamp_source = str(spec.get("timestamp_source", "auto"))
        if timestamp_source not in {"auto", "header", "receive"}:
            raise ValueError("stream %s timestamp_source must be auto, header or receive" % name)
        if "stale_after_sec" in spec:
            timeout = float(spec["stale_after_sec"])
            if not math.isfinite(timeout) or timeout <= 0:
                raise ValueError("stream %s stale_after_sec must be finite and positive" % name)
        buffer = spec.get("buffer", {})
        if not isinstance(buffer, dict):
            raise ValueError("stream %s buffer must be a mapping" % name)
        if "enabled" in buffer and not isinstance(buffer["enabled"], bool):
            raise ValueError("stream %s buffer.enabled must be boolean" % name)
        for key in ("sample_hz", "retention_seconds", "max_bytes"):
            if key in buffer:
                number = float(buffer[key])
                if not math.isfinite(number) or number < 0:
                    raise ValueError("stream %s %s must be finite and >= 0" % (name, key))
        capacity = buffer.get("capacity", buffer.get("max_items", 1))
        if int(capacity) < 1:
            raise ValueError("stream %s capacity must be >= 1" % name)
        if str(buffer.get("drop_policy", "drop_oldest")) != "drop_oldest":
            raise ValueError("stream %s only supports drop_oldest" % name)
    phone_gps = config.get("phone_gps", {})
    if isinstance(phone_gps, dict) and str(phone_gps.get("source", "auto")) not in {"gps", "network", "auto"}:
        raise ValueError("phone_gps.source must be gps, network or auto")
    navigation = config.get("phone_navigation", {})
    if not isinstance(navigation, dict):
        raise ValueError("phone_navigation must be a mapping")
    if "enabled" in navigation and not isinstance(navigation["enabled"], bool):
        raise ValueError("phone_navigation.enabled must be boolean")
    for field in ("poll_seconds", "max_snapshot_age_seconds", "max_location_age_seconds", "max_accuracy_m"):
        if field in navigation:
            value = navigation[field]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError("phone_navigation.%s must be finite and positive" % field)
    for field in ("width", "height", "hd_width", "hd_height", "capture_width", "capture_height", "fps", "read_fps"):
        value = get_section(config, "phone_camera").get(field)
        if value is not None and (isinstance(value, bool) or not isinstance(value, int) or value <= 0):
            raise ValueError("phone_camera.%s must be a positive integer" % field)
    camera = get_section(config, "phone_camera")
    if camera.get("read_fps") is not None and camera["read_fps"] > camera.get("fps", 30):
        raise ValueError("phone_camera.read_fps cannot exceed camera fps")
    if "phone_image_hd" in active_streams(config):
        hd_width, hd_height = camera.get("hd_width", 1280), camera.get("hd_height", 720)
        if (hd_width > camera.get("capture_width", camera.get("width", 640))
                or hd_height > camera.get("capture_height", camera.get("height", 360))):
            raise ValueError("HD dimensions cannot exceed capture dimensions; HD must not be upscaled")
        if hd_width < camera.get("width", 640) or hd_height < camera.get("height", 360):
            raise ValueError("HD dimensions must not be smaller than the ordinary image")
        if get_section(streams["phone_image_hd"], "buffer").get("enabled", True) is not False:
            raise ValueError("phone_image_hd is direct-only: buffer.enabled must be false")
    drivers = config.get("drivers", {})
    if not isinstance(drivers, dict):
        raise ValueError("drivers must be a mapping")
    for name, spec in drivers.items():
        if not isinstance(spec, dict):
            raise ValueError("driver %s must be a mapping" % name)
        if "enabled" in spec and not isinstance(spec["enabled"], bool):
            raise ValueError("driver %s enabled must be boolean" % name)
        if "fail_on_stream_timeout" in spec and not isinstance(spec["fail_on_stream_timeout"], bool):
            raise ValueError("driver %s fail_on_stream_timeout must be boolean" % name)
        timeout = float(spec.get("startup_timeout_sec", 0.0))
        if not math.isfinite(timeout) or timeout < 0:
            raise ValueError("driver %s startup_timeout_sec must be finite and >= 0" % name)
        command = spec.get("command", [])
        if not isinstance(command, (str, list)):
            raise ValueError("driver %s command must be a string or list" % name)
    timing_fields = {
        "pocket3": ("startup_timeout_sec", "frame_timeout_sec", "state_timeout_sec", "reconnect_seconds", "capture_fps", "publish_fps", "hd_publish_fps", "low_publish_fps", "status_poll_hz"),
        "pocket4": ("startup_timeout_sec", "frame_timeout_sec", "state_timeout_sec", "reconnect_seconds", "capture_fps", "hd_publish_fps", "low_publish_fps", "status_poll_hz", "hfov_deg", "zoom_raw_per_ratio", "digital_zoom_max"),
        "buffer_manager": ("stale_after_sec",),
        "phone_camera": ("startup_timeout_sec", "frame_timeout_sec"),
        "phone_gps": ("max_age_seconds", "retry_initial_seconds", "retry_max_seconds",
                      "stream_start_grace_seconds", "stream_stale_after_sec"),
        "realsense": ("shared_stale_after_sec", "shared_max_capture_age_sec"),
        "g1": ("stale_after_sec",),
        "livox": ("stale_after_sec",),
        "odometry": ("stale_after_sec",),
        "supervisor": ("stale_after_sec", "startup_timeout_sec", "recovery_timeout_sec"),
    }
    for section, fields in timing_fields.items():
        settings = get_section(config, section)
        for field in fields:
            if field in settings:
                timeout = float(settings[field])
                if not math.isfinite(timeout) or timeout <= 0:
                    raise ValueError("%s.%s must be finite and positive" % (section, field))
    tolerance = get_section(config, "realsense").get("shared_future_tolerance_sec", 0.25)
    if not math.isfinite(float(tolerance)) or float(tolerance) < 0:
        raise ValueError("realsense.shared_future_tolerance_sec must be finite and nonnegative")

    pocket = get_section(config, "pocket3")
    for field in ("capture_width", "capture_height", "width", "height", "hd_width", "hd_height", "low_width", "low_height"):
        number = pocket.get(field)
        if number is not None and (isinstance(number, bool) or not isinstance(number, int) or number <= 0):
            raise ValueError("pocket3.%s must be a positive integer" % field)
    for field in ("capture_fps", "publish_fps", "hd_publish_fps", "low_publish_fps", "status_poll_hz", "reconnect_seconds", "startup_timeout_sec", "frame_timeout_sec", "state_timeout_sec"):
        if field in pocket and isinstance(pocket[field], bool):
            raise ValueError("pocket3.%s must be a finite positive number" % field)
    if float(pocket.get("publish_fps", 30.0)) > float(pocket.get("capture_fps", 30.0)):
        raise ValueError("pocket3.publish_fps cannot exceed capture_fps")
    if pocket.get("width", 1280) > pocket.get("capture_width", 1280) or pocket.get("height", 720) > pocket.get("capture_height", 720):
        raise ValueError("Pocket 3 output dimensions cannot exceed capture dimensions")
    for prefix, default_width, default_height in (("hd", 1280, 720), ("low", 640, 360)):
        if float(pocket.get(prefix + "_publish_fps", 1.0)) > float(pocket.get("capture_fps", 30.0)):
            raise ValueError("pocket3.%s_publish_fps cannot exceed capture_fps" % prefix)
        if (pocket.get(prefix + "_width", default_width) > pocket.get("capture_width", 1280)
                or pocket.get(prefix + "_height", default_height) > pocket.get("capture_height", 720)):
            raise ValueError("Pocket 3 %s output dimensions cannot exceed capture dimensions" % prefix)
    if (pocket.get("low_width", 640) > pocket.get("hd_width", 1280)
            or pocket.get("low_height", 360) > pocket.get("hd_height", 720)):
        raise ValueError("Pocket 3 low output dimensions cannot exceed HD dimensions")
    if "fourcc" in pocket and pocket["fourcc"] != "MJPG":
        raise ValueError("pocket3.fourcc currently requires MJPG")
    for field in ("device", "frame_id", "state_frame_id", "roll_helper_path"):
        if field in pocket and (not isinstance(pocket[field], str) or not pocket[field].strip()):
            raise ValueError("pocket3.%s must be a nonempty string" % field)
    for name in ("pocket3_image", "pocket3_image_hd", "pocket3_image_low"):
        if name in active_streams(config) and get_section(streams[name], "buffer").get("enabled", True) is not False:
            raise ValueError("%s is direct-only: buffer.enabled must be false" % name)
    pocket4 = get_section(config, "pocket4")
    for field in ("capture_width", "capture_height", "hd_width", "hd_height", "low_width", "low_height"):
        number = pocket4.get(field)
        if number is not None and (isinstance(number, bool) or not isinstance(number, int) or number <= 0):
            raise ValueError("pocket4.%s must be a positive integer" % field)
    for field in ("pan_sign", "tilt_sign"):
        if field in pocket4 and pocket4[field] not in (1, -1):
            raise ValueError("pocket4.%s must be 1 or -1" % field)
    for name in ("pocket4_image_hd", "pocket4_image_low"):
        if name in active_streams(config) and get_section(streams[name], "buffer").get("enabled", True) is not False:
            raise ValueError("%s is direct-only: buffer.enabled must be false" % name)


    recording = config.get("recording", {})
    if recording is None:
        recording = {}
    if not isinstance(recording, dict):
        raise ValueError("recording must be a mapping")
    if recording:
        size = recording.get("split_size_mb", 1024)
        if isinstance(size, bool) or not isinstance(size, int) or size <= 0:
            raise ValueError("recording.split_size_mb must be a positive integer")
        reserve = float(recording.get("min_free_mb", 1024))
        if not math.isfinite(reserve) or reserve < 0:
            raise ValueError("recording.min_free_mb must be finite and nonnegative")
        if recording.get("enabled", False):
            from .recording import expand_topics
            expand_topics(recording.get("topics", []))


def repo_root() -> Path:
    """Resolve this checkout; never silently import another sensor project."""
    configured = os.environ.get("SENSOR_HUB_REPO_ROOT")
    if configured:
        candidates = [Path(configured).expanduser()]
    else:
        # Supports both symlink-install and a normal install under this root.
        candidates = list(Path(__file__).resolve().parents)
    for candidate in candidates:
        if (candidate / "phone_camera").is_dir() and (candidate / "phone_gps").is_dir():
            return candidate.resolve()
    raise FileNotFoundError(
        "Cannot locate this sensor checkout; set SENSOR_HUB_REPO_ROOT to the "
        "directory containing phone_camera and phone_gps"
    )


def get_section(config: Dict[str, Any], section: str) -> Dict[str, Any]:
    value = config.get(section, {})
    return value if isinstance(value, dict) else {}


def active_streams(config: Dict[str, Any]) -> Dict[str, Any]:
    """Share the same enable policy across buffers, lifecycle and recording."""
    drivers = get_section(config, "drivers")
    return {
        name: spec for name, spec in get_section(config, "streams").items()
        if isinstance(spec, dict) and spec.get("enabled", True) is not False
        and get_section(drivers, spec.get("driver", "")).get("enabled", True) is not False
    }


def buffered_streams(config: Dict[str, Any]) -> Dict[str, Any]:
    return {name: spec for name, spec in active_streams(config).items()
            if get_section(spec, "buffer").get("enabled", True) is not False}


def get_nested(config: Dict[str, Any], *keys: str, default: Any = None) -> Any:
    value: Any = config
    for key in keys:
        if not isinstance(value, dict) or key not in value:
            return default
        value = value[key]
    return value


def resolve_path(value: Optional[str], root: Optional[Path] = None) -> Optional[Path]:
    if not value:
        return None
    path = Path(value).expanduser()
    if not path.is_absolute():
        path = (root or repo_root()) / path
    return path.resolve()
