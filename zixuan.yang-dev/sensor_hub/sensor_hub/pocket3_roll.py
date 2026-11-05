"""Read the narrowly scoped Pocket 3 roll helper without opening USB directly.

The optional helper returns one new UVC Camera Terminal ROLL_ABSOLUTE sample
per open. Linux UVC roll uses signed degrees. These are device control
readbacks, not a calibrated robot or optical attitude measurement.
"""
from __future__ import annotations

import json
import math
import os
from pathlib import Path, PurePosixPath
import stat
import time


MAX_PACKET_BYTES = 1024
PACKET_FIELDS = {"version", "roll_raw", "minimum", "maximum", "resolution", "info",
                 "usb_bus", "usb_address", "host_time_ns"}


def _integer(value, low, high, field):
    if isinstance(value, bool) or not isinstance(value, int) or not low <= value <= high:
        raise ValueError("Pocket 3 roll helper %s is not a valid integer" % field)
    return value


def _unique_object(pairs):
    value = {}
    for key, item in pairs:
        if key in value:
            raise ValueError("Pocket 3 roll helper repeated a JSON field")
        value[key] = item
    return value


def parse_roll_packet(payload, expected_identity, now_ns=None, max_age_seconds=2.0,
                      future_tolerance_seconds=0.05):
    """Validate one bounded, current packet and retain native metadata.

    UVC defines roll in degrees in [-180, 180]. Unexpected units/ranges are
    rejected rather than converted into a plausible but false radian value.
    """
    if not isinstance(payload, bytes) or not 0 < len(payload) <= MAX_PACKET_BYTES:
        raise ValueError("Pocket 3 roll helper packet is empty or oversized")
    if not payload.endswith(b"\n") or payload.count(b"\n") != 1:
        raise ValueError("Pocket 3 roll helper must return one complete JSON line")
    try:
        packet = json.loads(payload.decode("utf-8"), object_pairs_hook=_unique_object)
    except (UnicodeDecodeError, json.JSONDecodeError) as error:
        raise ValueError("Pocket 3 roll helper returned invalid JSON") from error
    if not isinstance(packet, dict) or set(packet) != PACKET_FIELDS:
        raise ValueError("Pocket 3 roll helper returned an unexpected schema")
    if _integer(packet["version"], 1, 1, "version") != 1:
        raise ValueError("Unsupported Pocket 3 roll helper protocol version")
    for field in ("roll_raw", "minimum", "maximum"):
        _integer(packet[field], -180, 180, field)
    _integer(packet["resolution"], 1, 360, "resolution")
    _integer(packet["info"], 0, 255, "info")
    _integer(packet["usb_bus"], 1, 65535, "usb_bus")
    _integer(packet["usb_address"], 1, 127, "usb_address")
    _integer(packet["host_time_ns"], 1, 2 ** 64 - 1, "host_time_ns")
    if not packet["info"] & 1:
        raise ValueError("Pocket 3 roll helper reports no GET support")
    if not packet["minimum"] <= packet["roll_raw"] <= packet["maximum"]:
        raise ValueError("Pocket 3 roll readback is outside its reported range")
    if packet["minimum"] >= packet["maximum"]:
        raise ValueError("Pocket 3 roll helper reported an empty range")
    if packet["resolution"] > packet["maximum"] - packet["minimum"]:
        raise ValueError("Pocket 3 roll resolution exceeds its reported range")
    identity = (packet["usb_bus"], packet["usb_address"])
    if identity != tuple(expected_identity):
        raise ValueError("Pocket 3 roll helper read a different USB device")
    for value, name in ((max_age_seconds, "max age"), (future_tolerance_seconds, "future tolerance")):
        if isinstance(value, bool) or not math.isfinite(float(value)) or float(value) < 0:
            raise ValueError("Pocket 3 roll %s must be finite and nonnegative" % name)
    if max_age_seconds <= 0:
        raise ValueError("Pocket 3 roll max age must be positive")
    current = time.time_ns() if now_ns is None else int(now_ns)
    age_ns = current - packet["host_time_ns"]
    if age_ns > int(max_age_seconds * 1e9):
        raise ValueError("Pocket 3 roll helper packet is stale")
    if age_ns < -int(future_tolerance_seconds * 1e9):
        raise ValueError("Pocket 3 roll helper packet is from the future")
    return dict(packet, roll_rad=math.radians(packet["roll_raw"]))


def video_usb_identity(device_path, sysfs_root="/sys/class/video4linux"):
    """Resolve the USB parent of the selected video endpoint on every read."""
    video_name = Path(os.path.realpath(os.fspath(device_path))).name
    if not video_name.startswith("video") or not video_name[5:].isdigit():
        raise ValueError("Pocket 3 roll requires a resolved /dev/videoN endpoint")
    entry = Path(sysfs_root) / video_name / "device"
    if not entry.exists():
        raise OSError("Pocket 3 video sysfs endpoint is missing: %s" % entry)
    device = entry.resolve()
    for parent in (device,) + tuple(device.parents):
        if not all((parent / field).is_file() for field in ("idVendor", "idProduct", "busnum", "devnum")):
            continue
        try:
            vendor = int((parent / "idVendor").read_text().strip(), 16)
            product = int((parent / "idProduct").read_text().strip(), 16)
            identity = (int((parent / "busnum").read_text().strip()),
                        int((parent / "devnum").read_text().strip()))
        except (OSError, ValueError) as error:
            raise OSError("Cannot read the selected Pocket 3 USB identity") from error
        if (vendor, product) != (0x2CA3, 0x0023):
            raise ValueError("Roll helper is restricted to Pocket 3 USB 2ca3:0023")
        _integer(identity[0], 1, 65535, "expected usb_bus")
        _integer(identity[1], 1, 127, "expected usb_address")
        return identity
    raise OSError("No USB parent found for the selected Pocket 3 video endpoint")


class Pocket3RollReader:
    """Optional helper reader. A failed read never returns an old sample."""

    def __init__(self, device_path, helper_path="/dev/pocket3_roll", max_age_seconds=2.0,
                 sysfs_root="/sys/class/video4linux"):
        self.device_path = os.fspath(device_path)
        self.helper_path = os.fspath(helper_path)
        if not self.helper_path or not PurePosixPath(self.helper_path).is_absolute():
            raise ValueError("Pocket 3 roll_helper_path must be an absolute path")
        if isinstance(max_age_seconds, bool) or not math.isfinite(float(max_age_seconds)) or max_age_seconds <= 0:
            raise ValueError("Pocket 3 roll max age must be finite and positive")
        self.max_age_seconds = float(max_age_seconds)
        self.sysfs_root = sysfs_root
        self._last_time_ns = 0

    def _read_payload(self):
        flags = (os.O_RDONLY | getattr(os, "O_NONBLOCK", 0)
                 | getattr(os, "O_CLOEXEC", 0) | getattr(os, "O_NOFOLLOW", 0))
        descriptor = os.open(self.helper_path, flags)
        try:
            if not stat.S_ISCHR(os.fstat(descriptor).st_mode):
                raise ValueError("Pocket 3 roll helper must be a character device")
            # The kernel helper returns at most one complete JSON line per open.
            return os.read(descriptor, MAX_PACKET_BYTES + 1)
        finally:
            os.close(descriptor)

    def read(self):
        identity = video_usb_identity(self.device_path, self.sysfs_root)
        payload = self._read_payload()
        packet = parse_roll_packet(payload, identity, max_age_seconds=self.max_age_seconds)
        if video_usb_identity(self.device_path, self.sysfs_root) != identity:
            raise ValueError("Pocket 3 USB identity changed during the roll read")
        if packet["host_time_ns"] <= self._last_time_ns:
            raise ValueError("Pocket 3 roll helper repeated or regressed its sample time")
        self._last_time_ns = packet["host_time_ns"]
        return packet
