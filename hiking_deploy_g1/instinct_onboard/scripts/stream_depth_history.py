#!/usr/bin/env python3
# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Legged Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.
#
# This file contains code derived from Isaac Lab Project (BSD-3-Clause license)
# with modifications by Legged Lab Project (BSD-3-Clause license).

"""Publish one RealSense capture through native depth, history, and RGB ZMQ channels."""

from __future__ import annotations

import argparse
import csv
import errno
import importlib.metadata
import json
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
import uuid
from pathlib import Path

import numpy as np
import pyrealsense2 as rs
import zmq
from instinct_onboard.policy_config import load_policy_config
from instinct_onboard.ros_nodes.depth_history import DEPTH_PROTOCOL_VERSION


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path)
    parser.add_argument("--raw-bind", default="tcp://*:5555")
    parser.add_argument("--history-bind", default="tcp://*:5557")
    parser.add_argument("--color-bind", default="")
    parser.add_argument("--imu-bind", default="", help="Shared accel/gyro JSON PUB endpoint; default tcp://127.0.0.1:5560")
    parser.add_argument("--width", type=int, default=848)
    parser.add_argument("--height", type=int, default=480)
    parser.add_argument("--fps", type=int, default=60)
    parser.add_argument("--serial")
    parser.add_argument("--if-free", action="store_true",
                        help="Skip an occupied camera without stopping native video or resetting the device")
    parser.add_argument("--frame-id-start", type=int, default=0)
    args = parser.parse_args()
    if not 0 <= args.frame_id_start < 2**63 - 1:
        parser.error("--frame-id-start must be a nonnegative signed 64-bit integer")
    return args


class RecordingServer:
    def __init__(self, device, calibration, control_bind="tcp://127.0.0.1:5559"):
        self.device, self.calibration, self.control_bind = device, calibration, control_bind
        self.capture_id = str(uuid.uuid4())
        self.index_queue = queue.SimpleQueue()
        self.index_lock = threading.Lock()
        self.index_enabled = False
        self.stop_event = threading.Event()
        self.shutdown_event = threading.Event()
        self.thread = threading.Thread(target=self._loop)
        self.thread.start()

    def index_frame(self, frame, host_ns=None, mono_ns=None):
        if host_ns is None:
            host_ns, mono_ns = time.time_ns(), time.monotonic_ns()
        with self.index_lock:
            if self.index_enabled:
                timestamp = frame.get_timestamp()
                domain = frame.get_frame_timestamp_domain()
                self.index_queue.put([str(frame.get_profile().stream_type()), frame.get_frame_number(),
                                      timestamp, str(domain), host_ns, mono_ns,
                                      round(timestamp * 1e6) if domain == rs.timestamp_domain.global_time else ""])

    def close(self):
        self.stop_event.set()
        self.thread.join()

    def _loop(self):
        context = zmq.Context()
        control = context.socket(zmq.REP)
        recorder = None
        index_file = index_writer = None
        state = {"capture_id": self.capture_id, "calibration": self.calibration, "pid": os.getpid(),
                 "owners": {}, "record_owner": None,
                 "recording": False, "folder": None, "counts": {}, "error": None,
                 "index_boundaries": {}}

        def status():
            return {"ok": True, **state, "shutting_down": self.shutdown_event.is_set()}

        def drain_index():
            while index_writer is not None:
                try:
                    row = self.index_queue.get_nowait()
                except queue.Empty:
                    break
                index_writer.writerow(row)
                stream = row[0]
                state["counts"][stream] += 1
                boundaries = state["index_boundaries"]
                if row[4] <= boundaries["attach_finished_unix_ns"]:
                    boundaries["attach_rows"][stream] += 1
                if boundaries.get("detach_started_unix_ns") is not None and row[4] >= boundaries["detach_started_unix_ns"]:
                    boundaries["detach_rows"][stream] += 1

        def stop_recording():
            nonlocal recorder, index_file, index_writer
            if recorder is not None:
                state["index_boundaries"]["detach_started_unix_ns"] = time.time_ns()
                recorder = None
                state["index_boundaries"]["detach_finished_unix_ns"] = time.time_ns()
            with self.index_lock:
                self.index_enabled = False
            try:
                drain_index()
            except Exception as error:
                state["error"] = str(error)
            if index_file is not None:
                try:
                    index_file.close()
                except OSError as error:
                    state["error"] = str(error)
            index_file = index_writer = None
            state["recording"] = False
            state["record_owner"] = None

        def start_recording(folder, owner):
            nonlocal recorder, index_file, index_writer
            if owner not in state["owners"]:
                raise ValueError("Recording owner must acquire the shared camera first")
            if recorder is not None:
                raise RuntimeError("A camera recording is already active")
            path = Path(folder)
            if not path.is_absolute() or not path.is_dir():
                raise ValueError("Recording folder must be an existing absolute directory")
            if (path / "realsense.bag").exists() or (path / "camera_timestamps.csv").exists():
                raise FileExistsError("Camera recording files already exist in this folder")
            while not self.index_queue.empty():
                self.index_queue.get_nowait()
            state.update(folder=str(path), error=None, record_owner=owner,
                         counts={p["stream"]: 0 for p in self.calibration["profiles"]})
            state["index_boundaries"] = {
                "attach_started_unix_ns": None, "attach_finished_unix_ns": None,
                "detach_started_unix_ns": None, "detach_finished_unix_ns": None,
                "attach_rows": {p["stream"]: 0 for p in self.calibration["profiles"]},
                "detach_rows": {p["stream"]: 0 for p in self.calibration["profiles"]},
            }
            try:
                (path / "camera_calibration.json").write_text(json.dumps(self.calibration, indent=2))
                index_file = (path / "camera_timestamps.csv").open("w", newline="")
                index_writer = csv.writer(index_file)
                index_writer.writerow(["stream", "frame_number", "sensor_timestamp_ms", "timestamp_domain",
                                       "host_unix_ns", "host_monotonic_ns", "aligned_unix_ns"])
                state["index_boundaries"]["attach_started_unix_ns"] = time.time_ns()
                with self.index_lock:
                    self.index_enabled = True
                recorder = rs.recorder(str(path / "realsense.bag"), self.device, False)
                state["index_boundaries"]["attach_finished_unix_ns"] = time.time_ns()
                state["recording"] = True
                drain_index()
            except Exception as error:
                state["index_boundaries"]["attach_finished_unix_ns"] = time.time_ns()
                state["error"] = str(error)
                stop_recording()
                raise

        def release_owner(owner):
            if owner in state["owners"]:
                if state["record_owner"] == owner:
                    stop_recording()
                del state["owners"][owner]
                if not state["owners"]:
                    self.shutdown_event.set()

        try:
            control.bind(self.control_bind)
            unowned_since = time.monotonic()
            while not self.stop_event.is_set():
                for owner, pid in list(state["owners"].items()):
                    try:
                        os.kill(pid, 0)
                    except ProcessLookupError:
                        release_owner(owner)
                    except PermissionError:
                        pass
                if not state["owners"] and time.monotonic() - unowned_since >= 10:
                    self.shutdown_event.set()
                if state["error"] and recorder is not None:
                    stop_recording()
                try:
                    drain_index()
                    if index_file is not None:
                        index_file.flush()
                except (OSError, ValueError) as error:
                    state["error"] = str(error)
                    stop_recording()
                if not control.poll(100):
                    continue
                try:
                    request = control.recv_json()
                    operation = request.get("op")
                    if operation == "acquire":
                        if self.shutdown_event.is_set():
                            raise RuntimeError("Shared camera is shutting down")
                        owner, pid = request["owner"], int(request["pid"])
                        if not owner or pid <= 0:
                            raise ValueError("A nonempty owner and positive PID are required")
                        os.kill(pid, 0)
                        state["owners"][owner] = pid
                    elif operation == "release":
                        release_owner(request["owner"])
                    elif operation == "start":
                        start_recording(request["folder"], request["owner"])
                    elif operation == "stop":
                        if request.get("folder") != state["folder"]:
                            raise ValueError("Stop folder does not match this camera recording")
                        stop_recording()
                    elif operation not in ("status", "metadata"):
                        raise ValueError("Unknown recording operation")
                    reply = status()
                except Exception as error:
                    reply = {**status(), "ok": False, "error": str(error)}
                control.send_json(reply)
        except Exception as error:
            print(f"Camera recording control failed: {error}", flush=True)
            self.shutdown_event.set()
        finally:
            stop_recording()
            control.close(0)
            context.term()


def profile_description(profile):
    if profile.is_video_stream_profile():
        video = profile.as_video_stream_profile()
        return f"{video.width()}x{video.height()}@{profile.fps()}"
    return f"{profile.fps()} Hz"


def select_profiles(device, desired):
    """Validate exact stream requirements without opening or changing any sensor."""
    selected, groups = [], []
    available = {stream: set() for stream in desired}
    for sensor in device.query_sensors():
        profiles = []
        supported = sensor.get_stream_profiles()
        for stream, (fmt, fps, size) in desired.items():
            candidates = [
                profile for profile in supported if profile.stream_type() == stream and profile.format() == fmt
            ]
            available[stream].update(profile_description(profile) for profile in candidates)
            for profile in candidates:
                if profile.fps() != fps:
                    continue
                if size:
                    video = profile.as_video_stream_profile()
                    if (video.width(), video.height()) != size:
                        continue
                profiles.append(profile)
                selected.append(profile)
                break
        if profiles:
            groups.append((sensor, profiles))
    missing = set(desired) - {profile.stream_type() for profile in selected}
    if missing:
        usb = (
            device.get_info(rs.camera_info.usb_type_descriptor)
            if device.supports(rs.camera_info.usb_type_descriptor)
            else "unknown"
        )
        details = [
            f"Unsupported RealSense stream profiles for {device.get_info(rs.camera_info.name)} "
            f"(serial {device.get_info(rs.camera_info.serial_number)}, USB {usb}):"
        ]
        for stream, (fmt, fps, size) in desired.items():
            if stream not in missing:
                continue
            requested = f"{size[0]}x{size[1]}@{fps}" if size else f"{fps} Hz"
            choices = ", ".join(sorted(available[stream])) or "none"
            details.append(f"  {stream}: requested {fmt} {requested}; supported {fmt}: {choices}")
        if usb.startswith("2."):
            details.append(
                "USB 2.x connection detected. Check the camera cable, port and hub; " "reconnect via USB 3.x and retry."
            )
        details.append("Depth resolution and FPS are not reduced automatically because they must match the policy.")
        raise RuntimeError("\n".join(details))
    return selected, groups


def prepare_capture(args):
    """Check the configured profiles before interrupting the existing video service."""
    if args.config:
        camera = load_policy_config(args.config)["camera"]
        args.width, args.height = map(int, camera["raw_size"])
        args.fps = int(camera.get("stream_fps", args.fps))
        if not args.color_bind:
            args.color_bind = str(camera.get("color_zmq_addr") or "tcp://127.0.0.1:5558")
    if not args.color_bind:
        args.color_bind = "tcp://127.0.0.1:5558"
    if not args.imu_bind:
        args.imu_bind = (
            str(camera.get("imu_zmq_addr") or "tcp://127.0.0.1:5560") if args.config else "tcp://127.0.0.1:5560"
        )
    if args.fps < 30 or args.fps % 30:
        raise ValueError("--fps must be a multiple of 30 so the native raw stream remains exactly 30 Hz")
    rs_context = rs.context()
    devices = [
        device
        for device in rs_context.query_devices()
        if not args.serial or device.get_info(rs.camera_info.serial_number) == args.serial
    ]
    if not devices:
        raise RuntimeError("Requested RealSense device not found")
    device = devices[0]
    desired = {
        rs.stream.depth: (rs.format.z16, args.fps, (args.width, args.height)),
        rs.stream.color: (rs.format.rgb8, 30, (848, 480)),
        rs.stream.accel: (rs.format.motion_xyz32f, 200, None),
        rs.stream.gyro: (rs.format.motion_xyz32f, 400, None),
    }
    selected, groups = select_profiles(device, desired)
    return rs_context, device, selected, groups


def camera_video_nodes(serial, sys_root=Path("/sys/class/video4linux"), dev_root=Path("/dev"), physical_port=None):
    """Map only the selected USB camera's video interfaces; never guess by index."""

    def usb_device(path):
        path = Path(path).resolve()
        if not path.exists():
            return None
        return next(
            (parent for parent in (path, *path.parents)
             if (parent / "idVendor").is_file() and (parent / "idProduct").is_file()),
            None,
        )

    # The SDK's optical serial can differ from the USB descriptor serial.
    # Its physical port still identifies the exact USB device across interfaces.
    selected_usb = usb_device(physical_port) if physical_port else None
    nodes = []
    for entry in sorted(sys_root.glob("video*")):
        device_path = (entry / "device").resolve()
        if selected_usb is not None:
            if usb_device(device_path) == selected_usb:
                nodes.append(dev_root / entry.name)
            continue
        for ancestor in (device_path, *device_path.parents):
            try:
                found = (ancestor / "serial").read_text().strip()
            except (FileNotFoundError, PermissionError, ProcessLookupError):
                continue
            if found == serial:
                nodes.append(dev_root / entry.name)
            break
    return nodes


def camera_device_users(nodes, proc_root=Path("/proc")):
    """Read visible FD ownership only; inaccessible processes are explicitly counted."""
    targets = {str(node.resolve()) for node in nodes}
    owners, unreadable = [], 0
    if not targets:
        return owners, unreadable
    for process in proc_root.iterdir():
        if not process.name.isdigit() or int(process.name) == os.getpid():
            continue
        try:
            descriptors = list((process / "fd").iterdir())
            held = set()
            denied = False
            for descriptor in descriptors:
                try:
                    target = os.readlink(descriptor)
                except (FileNotFoundError, ProcessLookupError):
                    continue
                except PermissionError:
                    denied = True
                    continue
                if target in targets:
                    held.add(target)
            if denied:
                unreadable += 1
            if held:
                try:
                    name = (process / "comm").read_text().strip()[:64]
                except (FileNotFoundError, PermissionError, ProcessLookupError):
                    name = "unknown"
                owners.append((int(process.name), name, sorted(held)))
        except (FileNotFoundError, ProcessLookupError):
            continue
        except PermissionError:
            unreadable += 1
    return sorted(owners), unreadable


def camera_occupancy_details(nodes):
    if not nodes:
        return "Camera video nodes could not be mapped from its serial; FD ownership is unknown."
    owners, unreadable = camera_device_users(nodes)
    details = ["Camera nodes: " + ", ".join(map(str, nodes))]
    if owners:
        details.extend("PID %d (%s): %s" % (pid, name, ", ".join(held)) for pid, name, held in owners)
    else:
        details.append("No holder visible to this user; the SDK must still verify device availability")
    if unreadable:
        details.append("%d process FD tables inaccessible; other holders cannot be ruled out" % unreadable)
    return "; ".join(details)


class CameraBusyError(RuntimeError):
    """Persistent device contention that permits optional collection to skip this camera."""


def wait_for_camera_release(nodes, timeout=5):
    """Wait for visible holders to exit; the SDK handles inaccessible/kernel ownership."""
    deadline = time.monotonic() + timeout
    announced = False
    while True:
        owners, unreadable = camera_device_users(nodes)
        if not owners:
            if not nodes or unreadable:
                print(camera_occupancy_details(nodes), flush=True)
            return
        if not announced:
            print("Waiting for camera device release. " + camera_occupancy_details(nodes), flush=True)
            announced = True
        if time.monotonic() >= deadline:
            raise CameraBusyError("Camera remains in use after %s seconds. " % timeout + camera_occupancy_details(nodes))
        time.sleep(0.2)


def close_camera_sensors(started, opened):
    """Attempt every cleanup even if one disconnected sensor rejects stop/close."""
    errors = []
    for operation, sensors in (("stop", started), ("close", opened)):
        for sensor in reversed(sensors):
            try:
                getattr(sensor, operation)()
            except Exception as error:
                errors.append("sensor.%s: %s" % (operation, error))
    return errors


def open_camera_sensors(groups, nodes, cancelled, timeout=5):
    """Retry transient EBUSY only, releasing partially opened groups between attempts."""
    deadline = time.monotonic() + timeout
    while True:
        opened = []
        try:
            for sensor, profiles in groups:
                if cancelled():
                    raise InterruptedError("Camera startup cancelled")
                sensor.open(profiles)
                opened.append(sensor)
            if cancelled():
                raise InterruptedError("Camera startup cancelled")
            return opened
        except BaseException as error:
            cleanup_errors = close_camera_sensors([], opened)
            if cleanup_errors:
                raise RuntimeError("Camera open failed (%s); cleanup failed: %s" % (error, "; ".join(cleanup_errors))) from error
            if cancelled():
                raise InterruptedError("Camera startup cancelled") from error
            # pyrealsense2 wraps ioctl failures in RuntimeError and includes errno in its text.
            sdk_errno = re.search(r"\berrno=(\d+)\b", str(error))
            code = getattr(error, "errno", None)
            if code is None and sdk_errno:
                code = int(sdk_errno.group(1))
            busy = (code == errno.EBUSY if code is not None else "Device or resource busy" in str(error))
            if not busy:
                raise
            if time.monotonic() >= deadline:
                raise CameraBusyError("Camera remained busy during %s seconds of open retries: %s. " % (timeout, error)
                                      + camera_occupancy_details(nodes)) from error
            print("Camera device busy; retrying after release. " + camera_occupancy_details(nodes), flush=True)
            time.sleep(0.2)


def capture(args, prepared):
    rs_context, device, selected, groups = prepared
    physical_port = (device.get_info(rs.camera_info.physical_port)
                     if device.supports(rs.camera_info.physical_port) else None)
    video_nodes = camera_video_nodes(device.get_info(rs.camera_info.serial_number), physical_port=physical_port)
    if args.if_free and video_hub_running(video_nodes=video_nodes):
        raise CameraBusyError("Native video_hub_pc4 is using the selected camera: " + ", ".join(map(str, video_nodes)))
    wait_for_camera_release(video_nodes)
    calibration = {"name": device.get_info(rs.camera_info.name),
                   "serial": device.get_info(rs.camera_info.serial_number),
                   "firmware": device.get_info(rs.camera_info.firmware_version),
                   "sdk": importlib.metadata.version("pyrealsense2"),
                   "profiles": [], "extrinsics": []}
    # For opportunistic capture, configure clocks only after acquiring every sensor.
    # An inaccessible holder may first become visible through an SDK EBUSY.
    deferred_clock_setup = []
    for sensor, profiles in groups:
        if sensor.supports(rs.option.global_time_enabled):
            if args.if_free:
                deferred_clock_setup.append(sensor)
            else:
                sensor.set_option(rs.option.global_time_enabled, 1)
        elif sensor.is_depth_sensor():
            raise RuntimeError("Capture-age validation requires RealSense global timestamps")
        if sensor.is_depth_sensor():
            calibration["depth_scale_m"] = float(sensor.as_depth_sensor().get_depth_scale())
        for profile in profiles:
            entry = {"stream": str(profile.stream_type()), "format": str(profile.format()), "fps": profile.fps()}
            if profile.is_video_stream_profile():
                info = profile.as_video_stream_profile().get_intrinsics()
                entry["intrinsics"] = {key: getattr(info, key) for key in ("width", "height", "fx", "fy", "ppx", "ppy", "coeffs")}
                entry["intrinsics"]["model"] = str(info.model)
                if profile.stream_type() == rs.stream.depth:
                    intrinsics = info
                elif profile.stream_type() == rs.stream.color:
                    color_intrinsics = info
            else:
                info = profile.as_motion_stream_profile().get_motion_intrinsics()
                entry["motion_intrinsics"] = {key: getattr(info, key) for key in ("data", "noise_variances", "bias_variances")}
            calibration["profiles"].append(entry)
    for source in selected:
        for target in selected:
            extrinsics = source.get_extrinsics_to(target)
            calibration["extrinsics"].append({"from": str(source.stream_type()), "to": str(target.stream_type()),
                                              "rotation": extrinsics.rotation, "translation_m": extrinsics.translation})
    depth_scale = calibration["depth_scale_m"]
    depth_queue = rs.frame_queue(1)
    color_queue = rs.frame_queue(1)
    # SDK callbacks never wait on ZMQ or ROS; retain at most 256 motion samples.
    motion_queue = queue.Queue(maxsize=256)
    recording_server = None
    frame_counts = {"depth": 0, "color": 0, "accel": 0, "gyro": 0}
    depth_domains = {}
    frame_counts_lock = threading.Lock()

    def callback(frame):
        host_ns, mono_ns = time.time_ns(), time.monotonic_ns()
        stream = frame.get_profile().stream_type()
        with frame_counts_lock:
            name = str(stream).rsplit(".", 1)[-1]
            if name in frame_counts:
                frame_counts[name] += 1
            if stream == rs.stream.depth:
                domain = str(frame.get_frame_timestamp_domain())
                depth_domains[domain] = depth_domains.get(domain, 0) + 1
        if stream == rs.stream.depth:
            depth_queue.enqueue(frame)
        elif stream == rs.stream.color:
            color_queue.enqueue(frame)
        elif stream in (rs.stream.accel, rs.stream.gyro):
            if frame.get_frame_timestamp_domain() == rs.timestamp_domain.global_time:
                motion = frame.as_motion_frame().get_motion_data()
                packet = {
                    "version": 1, "clock": "unix_time",
                    "stream": "accel" if stream == rs.stream.accel else "gyro",
                    "frame_id": int(frame.get_frame_number()),
                    "capture_time_ns": round(frame.get_timestamp() * 1e6),
                    "value": [float(motion.x), float(motion.y), float(motion.z)],
                    "unit": "m/s^2" if stream == rs.stream.accel else "rad/s",
                }
                try:
                    motion_queue.put_nowait(packet)
                except queue.Full:
                    try:
                        motion_queue.get_nowait()
                    except queue.Empty:
                        pass
                    try:
                        motion_queue.put_nowait(packet)
                    except queue.Full:
                        pass
        if recording_server is not None:
            recording_server.index_frame(frame, host_ns, mono_ns)

    context = zmq.Context()
    raw_socket = context.socket(zmq.PUB)
    raw_socket.setsockopt(zmq.SNDHWM, 4)
    raw_socket.bind(args.raw_bind)
    history_socket = context.socket(zmq.PUB)
    history_socket.setsockopt(zmq.SNDHWM, 120)
    history_socket.bind(args.history_bind)
    color_socket = context.socket(zmq.PUB)
    color_socket.setsockopt(zmq.SNDHWM, 2)
    color_socket.setsockopt(zmq.LINGER, 0)
    color_socket.bind(args.color_bind)
    running = True
    stop_requested = False
    startup_error = None
    color_error_reported = False

    def publish_color():
        nonlocal color_error_reported
        color_id = 0
        while running:
            available, color_frame = color_queue.try_wait_for_frame(timeout_ms=50)
            if not available or not running:
                continue
            try:
                color = np.ascontiguousarray(np.asanyarray(color_frame.get_data()))
                if color.dtype != np.uint8 or color.ndim != 3 or color.shape[2] != 3:
                    continue
                height, width = int(color.shape[0]), int(color.shape[1])
                domain_ok = color_frame.get_frame_timestamp_domain() == rs.timestamp_domain.global_time
                header = {
                    "version": 1,
                    "frame_id": color_id,
                    "capture_time_ns": round(color_frame.get_timestamp() * 1e6) if domain_ok else time.time_ns(),
                    "clock": "unix_time" if domain_ok else "host_time",
                    "device_timestamp_ms": float(color_frame.get_timestamp()),
                    "width": width,
                    "height": height,
                    "dtype": "uint8",
                    "channels": 3,
                    "encoding": "rgb8",
                    "fx": float(color_intrinsics.fx), "fy": float(color_intrinsics.fy),
                    "ppx": float(color_intrinsics.ppx), "ppy": float(color_intrinsics.ppy),
                }
                color_socket.send_multipart([
                    json.dumps(header, separators=(",", ":")).encode("utf-8"),
                    color.tobytes(order="C"),
                ])
                color_id += 1
            except Exception as error:
                if not color_error_reported:
                    color_error_reported = True
                    print(f"RGB publish skipped: {error}", flush=True)

    color_thread = threading.Thread(target=publish_color, name="realsense-rgb-pub", daemon=True)
    color_thread.start()

    def publish_motion():
        # This thread exclusively owns its PUB socket; no second SDK capture.
        socket = context.socket(zmq.PUB)
        socket.setsockopt(zmq.SNDHWM, 32)
        socket.setsockopt(zmq.LINGER, 0)
        try:
            socket.bind(args.imu_bind)
            while running:
                try:
                    packet = motion_queue.get(timeout=0.1)
                except queue.Empty:
                    continue
                socket.send_json(packet)
        except Exception as error:
            print(f"IMU publish stopped: {error}", flush=True)
        finally:
            socket.close(0)

    motion_thread = threading.Thread(target=publish_motion, name="realsense-imu-pub", daemon=True)
    motion_thread.start()

    def stop(_signum, _frame):
        nonlocal running, stop_requested
        stop_requested = True
        if startup_error is not None:
            startup_error.cancelled = True
        running = False

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    frame_id = args.frame_id_start
    opened, started = [], []
    try:
        opened = open_camera_sensors(groups, video_nodes, lambda: not running)
        for sensor in deferred_clock_setup:
            sensor.set_option(rs.option.global_time_enabled, 1)
        for sensor, _ in groups:
            if not running:
                return
            sensor.start(callback)
            started.append(sensor)
        started_at = time.monotonic()
        deadline = started_at + 10
        depth_ready = False
        while running and not depth_ready:
            available, first_depth = depth_queue.try_wait_for_frame(timeout_ms=100)
            if not running:
                return
            depth_ready = (available and first_depth.get_frame_timestamp_domain() == rs.timestamp_domain.global_time
                           and time.monotonic() - started_at >= 3)
            if not depth_ready and time.monotonic() >= deadline:
                with frame_counts_lock:
                    counts, domains = dict(frame_counts), dict(depth_domains)
                detail = "no depth frames received" if not counts["depth"] else "no usable global-time depth frame"
                startup_error = DepthStartupError(
                    "RealSense startup failed after 10 seconds: %s; frame_counts=%s; depth_domains=%s"
                    % (detail, counts, domains), no_depth_frames=not counts["depth"]
                )
                startup_error.cancelled = stop_requested
                raise startup_error
        first_depth = None
        if not running:
            return
        recording_server = RecordingServer(device, calibration)
        print(
            f"Streaming {args.width}x{args.height}@{args.fps} metadata on {args.history_bind} "
            f"and raw 30 Hz on {args.raw_bind}; "
            f"RGB rgb8 on {args.color_bind}; "
            f"scale={depth_scale}, fx={intrinsics.fx:.3f}, fy={intrinsics.fy:.3f}"
        )
        last_depth = time.monotonic()
        while running and not recording_server.shutdown_event.is_set():
            available, depth_frame = depth_queue.try_wait_for_frame(timeout_ms=100)
            if not available:
                if time.monotonic() - last_depth > 5:
                    raise RuntimeError("RealSense depth frames have stopped for more than 5 seconds")
                continue
            depth_frame = depth_frame.as_depth_frame()
            if depth_frame.get_frame_timestamp_domain() != rs.timestamp_domain.global_time:
                # The global-time mapping can take a few frames to initialize.
                continue
            last_depth = time.monotonic()
            depth = np.asanyarray(depth_frame.get_data())
            if depth.dtype != np.uint16 or depth.shape != (args.height, args.width):
                raise RuntimeError(f"Unexpected RealSense depth frame {depth.dtype} {depth.shape}")
            header = {
                "version": DEPTH_PROTOCOL_VERSION,
                "frame_id": frame_id,
                "capture_time_ns": round(depth_frame.get_timestamp() * 1e6),
                "clock": "unix_time",
                "device_timestamp_ms": float(depth_frame.get_timestamp()),
                "width": args.width,
                "height": args.height,
                "dtype": "uint16",
                "depth_scale": depth_scale,
                "fx": float(intrinsics.fx),
                "fy": float(intrinsics.fy),
                "ppx": float(intrinsics.ppx),
                "ppy": float(intrinsics.ppy),
            }
            payload = depth.tobytes(order="C")
            history_socket.send_multipart([json.dumps(header, separators=(",", ":")).encode("utf-8"), payload])
            if frame_id % (args.fps // 30) == 0:
                raw_socket.send(payload)
            frame_id += 1
    finally:
        primary_error = sys.exc_info()[1]
        running = False
        color_thread.join(timeout=1.0)
        motion_thread.join(timeout=1.0)
        cleanup_errors = []
        if recording_server is not None:
            try:
                recording_server.close()
            except Exception as error:
                cleanup_errors.append("recording control: %s" % error)
        cleanup_errors.extend(close_camera_sensors(started, opened))
        for socket in (raw_socket, history_socket, color_socket):
            try:
                socket.close(0)
            except Exception as error:
                cleanup_errors.append("ZMQ close: %s" % error)
        try:
            context.term()
        except Exception as error:
            cleanup_errors.append("ZMQ context: %s" % error)
        if cleanup_errors:
            if isinstance(primary_error, DepthStartupError):
                primary_error.cleanup_failed = True
            message = "Camera cleanup failed: " + "; ".join(cleanup_errors)
            if primary_error is None or isinstance(primary_error, CameraBusyError):
                raise RuntimeError(message) from primary_error
            print(message, flush=True)


class DepthStartupError(RuntimeError):
    """A startup failure after opening the sensors, before admitting any owner."""

    def __init__(self, message, *, no_depth_frames=False):
        super().__init__(message)
        self.no_depth_frames = no_depth_frames
        self.cleanup_failed = False
        self.cancelled = False


def reset_camera(device, args, timeout=15):
    """Reset this camera after cleanup and rebuild all SDK handles on its return."""
    serial = device.get_info(rs.camera_info.serial_number)
    print("Resetting selected RealSense camera %s after zero depth frames" % serial, flush=True)
    device.hardware_reset()
    deadline = time.monotonic() + timeout
    last_error = None
    while time.monotonic() < deadline:
        time.sleep(0.5)
        context = rs.context()
        try:
            present = any(candidate.get_info(rs.camera_info.serial_number) == serial
                          for candidate in context.query_devices())
        except RuntimeError as error:
            last_error = error
            continue  # USB interfaces can briefly be incomplete during enumeration.
        if present:
            previous_serial = args.serial
            args.serial = serial
            try:
                return prepare_capture(args)
            except RuntimeError as error:
                # Depth, RGB and HID interfaces need not all reappear together.
                last_error = error
            finally:
                args.serial = previous_serial
    raise RuntimeError("Selected RealSense camera %s was not ready within %s seconds after reset; last_error=%s"
                       % (serial, timeout, last_error)) from last_error


def capture_with_recovery(args, prepared):
    """Retry one startup with no depth, without resetting active shared capture."""
    startup_handlers = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        capture(args, prepared)
    except DepthStartupError as error:
        for sig, handler in startup_handlers.items():
            signal.signal(sig, handler)
        if error.cancelled:
            raise InterruptedError("Camera startup cancelled") from error
        if not error.no_depth_frames or error.cleanup_failed:
            raise
        print(str(error) + "; attempting one camera reset and retry", flush=True)
        recovered = reset_camera(prepared[1], args)
        capture(args, recovered)


def video_hub_running(proc_root=Path("/proc"), video_nodes=None):
    """Ignore exited video service children that their supervisor has not reaped."""
    for process in proc_root.iterdir():
        if not process.name.isdigit():
            continue
        try:
            stat = (process / "stat").read_text()
        except (FileNotFoundError, ProcessLookupError):
            # The process may exit between enumeration and the stat read.
            continue
        command, separator, fields = stat.rpartition(")")
        if command.partition("(")[2] != "videohub_pc4":
            continue
        fields = fields.split()
        if not separator or not fields:
            raise RuntimeError("Malformed video_hub_pc4 process state")
        if fields[0] in {"Z", "X", "x"}:
            continue
        if video_nodes is not None:
            # The service may drive another camera. Its device argument is visible
            # even when permissions prevent reading the root process's FD table.
            try:
                argv = (process / "cmdline").read_bytes().split(b"\0")
            except (FileNotFoundError, ProcessLookupError, PermissionError):
                continue
            if not any(Path(os.fsdecode(arg)) in video_nodes for arg in argv[1:] if arg.startswith(b"/dev/")):
                continue
        return True
    return False


def main():
    args = parse_args()
    restore_video = False
    service = ["/unitree/sbin/mscli"]

    def cancel_startup(signum, _frame):
        raise InterruptedError("Camera startup cancelled by signal %d" % signum)

    previous_handlers = {sig: signal.signal(sig, cancel_startup) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        prepared = prepare_capture(args)
        if args.if_free:
            # Optional capture never interrupts native video or resets a device
            # which another process could acquire between close and reset.
            capture(args, prepared)
            return
        query = subprocess.run(service + ["getservice", "video_hub_pc4"],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=5)
        state = query.stdout
        if (query.returncode not in (0, 1) or "get service state success." not in state
                or "name:video_hub_pc4," not in state or not any("status:%d," % code in state for code in (0, 1))):
            raise RuntimeError("Failed to query video_hub_pc4 (exit %d): %s" % (query.returncode, state.strip()))
        if "status:0," in state:
            restore_video = True
            result = subprocess.run(service + ["stopservice", "video_hub_pc4"], timeout=5)
            if result.returncode not in (0, 1):
                raise RuntimeError("Failed to stop video_hub_pc4")
            deadline = time.monotonic() + 5
            while video_hub_running():
                if time.monotonic() >= deadline:
                    raise RuntimeError("video_hub_pc4 did not release the camera within 5 seconds")
                time.sleep(0.1)
        capture_with_recovery(args, prepared)
    finally:
        primary_error = sys.exc_info()[1]
        # Finish restoring the service even if another Ctrl-C arrives during cleanup.
        for sig in previous_handlers:
            signal.signal(sig, signal.SIG_IGN)
        try:
            if restore_video:
                result = subprocess.run(service + ["startservice", "video_hub_pc4"], timeout=5)
                if result.returncode not in (0, 1):
                    raise RuntimeError("Failed to restore video_hub_pc4")
                deadline = time.monotonic() + 5
                while not video_hub_running():
                    if time.monotonic() >= deadline:
                        raise RuntimeError("video_hub_pc4 did not restart within 5 seconds")
                    time.sleep(0.1)
        except Exception as error:
            if primary_error is None or isinstance(primary_error, CameraBusyError):
                raise
            print("Camera video service restoration failed: %s" % error, flush=True)
        finally:
            for sig, handler in previous_handlers.items():
                signal.signal(sig, handler)


if __name__ == "__main__":
    try:
        main()
    except CameraBusyError as error:
        # The manager recognizes this status only after sensor and service cleanup.
        print(error, file=sys.stderr, flush=True)
        sys.exit(os.EX_TEMPFAIL)
