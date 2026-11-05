"""Small, serialized V4L2 control backend for the verified Pocket 3 UVC path.

Only the camera's natively reported pan, tilt and zoom controls are used.
Values use V4L2 units: pan/tilt in arc seconds, zoom in device-specific units.
GET reads are device feedback, not calibrated robot-frame pose measurements.
SET returns the accepted control target, not a claim of motor arrival.
"""
from __future__ import annotations

import ctypes as C
import errno
from numbers import Integral
import os
import re
import threading
from typing import Any, Dict, Optional

try:
    import fcntl
except ImportError:  # Keep pure validation tests importable on Windows.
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
    # Linux asm-generic ioctl layout, used by the target Jetson aarch64.
    return (direction << 30) | (C.sizeof(structure) << 16) | (ord("V") << 8) | number


VIDIOC_QUERYCAP = _ioc(2, 0, Capability)
VIDIOC_G_CTRL = _ioc(3, 27, Control)
VIDIOC_S_CTRL = _ioc(3, 28, Control)
VIDIOC_QUERYCTRL = _ioc(3, 36, QueryControl)

CONTROL_IDS = {"pan_absolute": 0x009A0908, "tilt_absolute": 0x009A0909,
               "zoom_absolute": 0x009A090D}
_UNREADABLE = 0x0001 | 0x0010 | 0x0040  # DISABLED, INACTIVE, WRITE_ONLY
_UNWRITABLE = 0x0001 | 0x0002 | 0x0004 | 0x0010  # DISABLED/GRABBED/READ_ONLY/INACTIVE


def _text(value):
    return bytes(value).split(b"\0", 1)[0].decode("utf-8", "replace")


class Pocket3Device:
    """Own one control descriptor; capture is managed separately by the node.

    Constructing the object has no device side effects. Call open() explicitly
    or use it as a context manager. Every public operation is serialized with
    close(), including combined validation/SET operations. Metadata is queried
    again for each operation so mode changes cannot leave stale write limits.
    Missing controls are omitted from describe_controls()/read_controls().
    """

    def __init__(self, device_path: str) -> None:
        self.path = os.fspath(device_path)
        self.device_path = self.path
        self.fd: Optional[int] = None
        self.capability: Dict[str, Any] = {}
        self._lock = threading.RLock()

    @property
    def is_open(self) -> bool:
        with self._lock:
            return self.fd is not None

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

    def open(self) -> "Pocket3Device":
        with self._lock:
            if self.fd is not None:
                return self
            if fcntl is None:
                raise RuntimeError("{}: V4L2 controls require Linux fcntl".format(self.path))
            try:
                self.fd = os.open(self.path, os.O_RDWR | getattr(os, "O_NONBLOCK", 0)
                                  | getattr(os, "O_CLOEXEC", 0))
            except OSError as error:
                raise OSError(error.errno, "{}: cannot open controls: {}".format(
                    self.path, error.strerror or str(error))) from error
            try:
                cap = self._ioctl(VIDIOC_QUERYCAP, Capability(), "QUERYCAP")
                driver, card = _text(cap.driver), _text(cap.card)
                caps = int(cap.device_caps if cap.capabilities & 0x80000000 else cap.capabilities)
                self.capability = {"driver": driver, "card": card,
                                   "bus_info": _text(cap.bus_info), "effective_caps": caps}
                normalized_card = re.sub(r"[^a-z0-9]", "", card.lower())
                if driver != "uvcvideo" or "pocket3" not in normalized_card:
                    raise ValueError("{}: expected uvcvideo Pocket 3, found driver={!r}, card={!r}".format(
                        self.path, driver, card))
                if not caps & (0x00000001 | 0x00001000):
                    raise ValueError("{}: Pocket 3 path is not a video capture endpoint".format(self.path))
            except Exception:
                self.close()
                raise
            return self

    def close(self) -> None:
        with self._lock:
            if self.fd is not None:
                fd, self.fd = self.fd, None
                self.capability = {}
                try:
                    os.close(fd)
                except OSError as error:
                    raise OSError(error.errno, "{}: close failed: {}".format(
                        self.path, error.strerror or str(error))) from error

    def __enter__(self) -> "Pocket3Device":
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback) -> None:
        self.close()

    def _query_control(self, name):
        if not isinstance(name, str) or name not in CONTROL_IDS:
            raise ValueError("{}: unsupported control {!r}".format(self.path, name))
        q = self._ioctl(VIDIOC_QUERYCTRL, QueryControl(id=CONTROL_IDS[name]), "QUERYCTRL " + name)
        return {"id": int(q.id), "name": _text(q.name), "type": int(q.type),
                "minimum": int(q.minimum), "maximum": int(q.maximum), "step": int(q.step),
                "default": int(q.default_value), "flags": int(q.flags)}

    def _get_control(self, name, spec):
        if spec["type"] != 1 or spec["flags"] & _UNREADABLE:
            raise ValueError("{}: {} is not a readable integer control".format(self.path, name))
        return int(self._ioctl(VIDIOC_G_CTRL, Control(id=spec["id"]), "G_CTRL " + name).value)

    def describe_controls(self) -> Dict[str, Dict[str, Any]]:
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
                    spec["value"] = self._get_control(name, spec)
                result[name] = spec
            return result

    def read_controls(self) -> Dict[str, int]:
        with self._lock:
            # No value cache: every readable field issues its own G_CTRL.
            return {name: spec["value"] for name, spec in self.describe_controls().items()
                    if spec["value"] is not None}

    def get_control(self, name: str) -> int:
        with self._lock:
            return self._get_control(name, self._query_control(name))

    def _normalize(self, name, value, spec):
        if not isinstance(value, Integral) or isinstance(value, bool):
            raise ValueError("{}: {} target must be an integer".format(self.path, name))
        value = int(value)
        if not -(2 ** 31) <= value < 2 ** 31:
            raise ValueError("{}: {} target is outside signed 32-bit range".format(self.path, name))
        if spec["type"] != 1 or spec["flags"] & _UNWRITABLE:
            raise ValueError("{}: {} is not a writable integer control".format(self.path, name))
        low, high, step = spec["minimum"], spec["maximum"], spec["step"]
        if low > high or step <= 0:
            raise ValueError("{}: {} has invalid native limits".format(self.path, name))
        if not low <= value <= high:
            raise ValueError("{}: {} target {} is outside [{}, {}]".format(self.path, name, value, low, high))
        # Round to the closest advertised step, with ties toward the larger
        # value; do not manufacture a final step beyond the maximum.
        last_step = (high - low) // step
        index = min(last_step, (value - low + step // 2) // step)
        return low + index * step

    def normalize_control(self, name: str, raw_value: int) -> int:
        with self._lock:
            return self._normalize(name, raw_value, self._query_control(name))

    def set_control(self, name: str, raw_value: int) -> int:
        with self._lock:
            spec = self._query_control(name)
            target = self._normalize(name, raw_value, spec)
            command = self._ioctl(VIDIOC_S_CTRL, Control(id=spec["id"], value=target), "S_CTRL " + name)
            return int(command.value)
