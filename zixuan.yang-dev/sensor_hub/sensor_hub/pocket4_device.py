"""V4L2 access to the DJI Osmo Pocket 4 in its USB webcam (UVC) mode.

Independent of the Pocket 3 backend. The Pocket 4 reuses DJI's webcam USB
identity (2ca3:0023), so it is recognised by its UVC card name, which contains
"OsmoPocket4". Only the camera's own pan, tilt and zoom controls are used:
pan/tilt in UVC arc seconds and zoom in device units. A SET returns the accepted
target; it does not claim the gimbal has arrived.
"""
from __future__ import annotations

import ctypes as C
import errno
import glob
import os
import re
import threading
from numbers import Integral
from typing import Any, Dict, List, Optional

try:
    import fcntl
except ImportError:  # Keep pure helpers importable off Linux.
    fcntl = None


class Capability(C.Structure):
    _fields_ = [("driver", C.c_char * 16), ("card", C.c_char * 32),
                ("bus_info", C.c_char * 32), ("version", C.c_uint32),
                ("capabilities", C.c_uint32), ("device_caps", C.c_uint32),
                ("reserved", C.c_uint32 * 3)]


class QueryControl(C.Structure):
    _fields_ = [("id", C.c_uint32), ("type", C.c_uint32),
                ("name", C.c_char * 32), ("minimum", C.c_int32),
                ("maximum", C.c_int32), ("step", C.c_int32),
                ("default_value", C.c_int32), ("flags", C.c_uint32),
                ("reserved", C.c_uint32 * 2)]


class Control(C.Structure):
    _fields_ = [("id", C.c_uint32), ("value", C.c_int32)]


def _ioc(direction, number, structure):
    # Linux asm-generic ioctl layout, used by the Jetson aarch64 target.
    return (direction << 30) | (C.sizeof(structure) << 16) | (ord("V") << 8) | number


VIDIOC_QUERYCAP = _ioc(2, 0, Capability)
VIDIOC_G_CTRL = _ioc(3, 27, Control)
VIDIOC_S_CTRL = _ioc(3, 28, Control)
VIDIOC_QUERYCTRL = _ioc(3, 36, QueryControl)

CONTROL_IDS = {"pan_absolute": 0x009A0908, "tilt_absolute": 0x009A0909,
               "zoom_absolute": 0x009A090D}
CAPTURE_CAPS = 0x00000001 | 0x00001000  # VIDEO_CAPTURE or VIDEO_CAPTURE_MPLANE
_UNREADABLE = 0x0001 | 0x0010 | 0x0040  # DISABLED, INACTIVE, WRITE_ONLY
_UNWRITABLE = 0x0001 | 0x0002 | 0x0004 | 0x0010  # DISABLED/GRABBED/READ_ONLY/INACTIVE
BY_ID_PATTERN = "/dev/v4l/by-id/*OsmoPocket4*-video-index0"


def _text(value) -> str:
    return bytes(value).split(b"\0", 1)[0].decode("utf-8", "replace")


def is_pocket4_card(driver: str, card: str) -> bool:
    """True for the uvcvideo card name the Pocket 4 reports in webcam mode."""
    return driver == "uvcvideo" and "pocket4" in re.sub(r"[^a-z0-9]", "", str(card).lower())


def _query_capability(fd) -> Dict[str, Any]:
    payload = bytearray(C.sizeof(Capability))
    fcntl.ioctl(fd, VIDIOC_QUERYCAP, payload, True)
    cap = Capability.from_buffer_copy(bytes(payload))
    caps = int(cap.device_caps if cap.capabilities & 0x80000000 else cap.capabilities)
    return {"driver": _text(cap.driver), "card": _text(cap.card),
            "bus_info": _text(cap.bus_info), "effective_caps": caps}


def describe_video_node(path: str) -> Optional[Dict[str, Any]]:
    """QUERYCAP one node without changing it; None when it cannot be opened."""
    if fcntl is None:
        return None
    try:
        fd = os.open(path, os.O_RDWR | getattr(os, "O_NONBLOCK", 0) | getattr(os, "O_CLOEXEC", 0))
    except OSError:
        return None
    try:
        return _query_capability(fd)
    except OSError:
        return None
    finally:
        os.close(fd)


def find_pocket4_device(by_id_pattern: str = BY_ID_PATTERN,
                        video_glob: str = "/dev/video*") -> Optional[str]:
    """Stable by-id path when udev provides one, otherwise the matching /dev/videoN."""
    candidates: List[str] = sorted(glob.glob(by_id_pattern))
    candidates += sorted(glob.glob(video_glob), key=lambda p: (len(p), p))
    for path in candidates:
        info = describe_video_node(path)
        if info and is_pocket4_card(info["driver"], info["card"]) and info["effective_caps"] & CAPTURE_CAPS:
            return path
    return None


def quantize(value: int, minimum: int, maximum: int, step: int) -> int:
    """Closest advertised step inside [minimum, maximum]; ties go to the larger value."""
    if minimum > maximum or step <= 0:
        raise ValueError("invalid native limits")
    if not minimum <= value <= maximum:
        raise ValueError("target {} is outside [{}, {}]".format(value, minimum, maximum))
    last = (maximum - minimum) // step
    index = min(last, (value - minimum + step // 2) // step)
    return minimum + index * step


class Pocket4Device:
    """Owns one control descriptor; video capture is opened separately by the node.

    Construction has no device side effects. Every public operation is serialized
    with close(), and limits are queried again for each operation.
    """

    def __init__(self, device_path: str) -> None:
        self.path = os.fspath(device_path)
        self.fd: Optional[int] = None
        self.capability: Dict[str, Any] = {}
        self._lock = threading.RLock()

    def _ioctl(self, request, structure, operation):
        if self.fd is None:
            raise RuntimeError("{}: control device is closed".format(self.path))
        payload = bytearray(C.string_at(C.addressof(structure), C.sizeof(structure)))
        try:
            fcntl.ioctl(self.fd, request, payload, True)
        except OSError as error:
            raise OSError(error.errno, "{}: {} failed: {}".format(
                self.path, operation, error.strerror or str(error))) from error
        C.memmove(C.addressof(structure), bytes(payload), C.sizeof(structure))
        return structure

    def open(self) -> "Pocket4Device":
        with self._lock:
            if self.fd is not None:
                return self
            if fcntl is None:
                raise RuntimeError("{}: V4L2 controls require Linux".format(self.path))
            try:
                self.fd = os.open(self.path, os.O_RDWR | getattr(os, "O_NONBLOCK", 0)
                                  | getattr(os, "O_CLOEXEC", 0))
            except OSError as error:
                raise OSError(error.errno, "{}: cannot open controls: {}".format(
                    self.path, error.strerror or str(error))) from error
            try:
                self.capability = _query_capability(self.fd)
                if not is_pocket4_card(self.capability["driver"], self.capability["card"]):
                    raise ValueError("{}: expected uvcvideo Osmo Pocket 4, found driver={!r}, card={!r}".format(
                        self.path, self.capability["driver"], self.capability["card"]))
                if not self.capability["effective_caps"] & CAPTURE_CAPS:
                    raise ValueError("{}: not a video capture endpoint".format(self.path))
            except Exception:
                self.close()
                raise
            return self

    def close(self) -> None:
        with self._lock:
            if self.fd is not None:
                fd, self.fd = self.fd, None
                self.capability = {}
                os.close(fd)

    def __enter__(self) -> "Pocket4Device":
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    def _query_control(self, name):
        if name not in CONTROL_IDS:
            raise ValueError("{}: unsupported control {!r}".format(self.path, name))
        q = self._ioctl(VIDIOC_QUERYCTRL, QueryControl(id=CONTROL_IDS[name]), "QUERYCTRL " + name)
        return {"id": int(q.id), "name": _text(q.name), "type": int(q.type),
                "minimum": int(q.minimum), "maximum": int(q.maximum), "step": int(q.step),
                "default": int(q.default_value), "flags": int(q.flags)}

    def describe_controls(self) -> Dict[str, Dict[str, Any]]:
        """Descriptors and current values; controls the camera does not expose are omitted."""
        with self._lock:
            result = {}
            for name in CONTROL_IDS:
                try:
                    spec = self._query_control(name)
                except OSError as error:
                    if error.errno == errno.EINVAL:
                        continue
                    raise
                spec["value"] = None
                if spec["type"] == 1 and not spec["flags"] & _UNREADABLE:
                    spec["value"] = int(self._ioctl(VIDIOC_G_CTRL, Control(id=spec["id"]), "G_CTRL " + name).value)
                spec["writable"] = bool(spec["type"] == 1 and not spec["flags"] & _UNWRITABLE
                                        and spec["step"] > 0 and spec["minimum"] <= spec["maximum"])
                result[name] = spec
            return result

    def set_control(self, name: str, raw_value: int) -> int:
        """Quantize to the advertised step and write; returns the accepted target."""
        if not isinstance(raw_value, Integral) or isinstance(raw_value, bool):
            raise ValueError("{}: {} target must be an integer".format(self.path, name))
        with self._lock:
            spec = self._query_control(name)
            if spec["type"] != 1 or spec["flags"] & _UNWRITABLE:
                raise ValueError("{}: {} is not writable".format(self.path, name))
            target = quantize(int(raw_value), spec["minimum"], spec["maximum"], spec["step"])
            return int(self._ioctl(VIDIOC_S_CTRL, Control(id=spec["id"], value=target), "S_CTRL " + name).value)
