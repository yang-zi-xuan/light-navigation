"""Bounded RS485 transactions for the Inspire RH56 family (Python 3.8+).

Wire format and register table: manufacturer's RH56 manual V1.09, sections
2.2 and 2.4 (2023-09, PRJ-02-TS-U-001):
https://www.inspire-robots.com/d/file/p/2023/11-17/因时机器人仿人五指灵巧手--RH56用户手册V1.09cn%20.pdf
Cross-check: https://github.com/unitreerobotics/dfx_inspire_service/blob/master/include/inspire.h

Requests start EB 90; both read and write responses start 90 EB. Angle and
speed values are device units, not degrees or radians. Force values are grams.
Creating these objects does not open a device or issue any command. Only the
three named setters can write registers; ID, enable, defaults, flash, error
clearing and calibration are deliberately absent. No transaction is retried.
"""
from __future__ import annotations

import copy
import errno
import fcntl
import math
import os
import select
import stat
import struct
import termios
import threading
import time


FINGER_ORDER = ("pinky", "ring", "middle", "index", "thumb_bend", "thumb_rotation")
REG_ANGLE_SET = 1486
REG_FORCE_SET = 1498
REG_SPEED_SET = 1522
REG_ANGLE_ACTUAL = 1546
REG_FORCE_ACTUAL = 1582
REG_ERROR = 1606
REG_STATUS = 1612
REG_TEMPERATURE = 1618

_READ_SIZES = {REG_ANGLE_SET: 12, REG_FORCE_SET: 12, REG_SPEED_SET: 12,
               REG_ANGLE_ACTUAL: 12, REG_FORCE_ACTUAL: 12, REG_ERROR: 6,
               REG_STATUS: 6, REG_TEMPERATURE: 6}
_WRITE_NAMES = {REG_ANGLE_SET: "angle_set", REG_FORCE_SET: "force_set",
                REG_SPEED_SET: "speed_set"}
_REQUEST_HEADER = b"\xeb\x90"
_RESPONSE_HEADER = b"\x90\xeb"


class InspireHandError(Exception):
    """A failure with an explicit distinction between unsent and unknown writes."""

    def __init__(self, code, message=None, *, dispatched=False, outcome_unknown=False):
        super().__init__(message or code)
        self.code = self.error = code
        self.dispatched = bool(dispatched)
        self.outcome_unknown = bool(outcome_unknown)

    def as_dict(self):
        return {"ok": False, "error": self.code, "dispatched": self.dispatched,
                "outcome_unknown": self.outcome_unknown}


def _six_values(values):
    if not isinstance(values, (list, tuple)) or len(values) != 6:
        raise InspireHandError("hand_values_invalid", "Expected six integer device values")
    if any(type(value) is not int or not 0 <= value <= 1000 for value in values):
        raise InspireHandError("hand_values_invalid", "Each device value must be an integer in 0..1000")
    return list(values)


def _frame(hand_id, operation, address, payload):
    body = bytes((hand_id, len(payload) + 3, operation)) + struct.pack("<H", address) + payload
    return _REQUEST_HEADER + body + bytes((sum(body) & 255,))


def _check_request(request, expected_op, expected_address, expected_payload_len):
    """Keep the transport's raw entry point from bypassing the write whitelist."""
    if not isinstance(request, bytes) or len(request) < 9 or request[:2] != _REQUEST_HEADER:
        raise InspireHandError("hand_request_invalid")
    if not 1 <= request[2] <= 254 or request[3] + 5 != len(request):
        raise InspireHandError("hand_request_invalid")
    if (sum(request[2:-1]) & 255) != request[-1]:
        raise InspireHandError("hand_request_invalid")
    address = struct.unpack("<H", request[5:7])[0]
    if request[4] != expected_op or address != expected_address:
        raise InspireHandError("hand_request_invalid")
    if expected_op == 0x11:
        if (address not in _READ_SIZES or len(request) != 9
                or request[7] != _READ_SIZES[address] or expected_payload_len != request[7]):
            raise InspireHandError("hand_request_invalid")
    elif expected_op == 0x12:
        if address not in _WRITE_NAMES or len(request) != 20 or expected_payload_len != 1:
            raise InspireHandError("hand_write_forbidden")
        _six_values(list(struct.unpack("<6H", request[7:-1])))
    else:
        raise InspireHandError("hand_write_forbidden")


class SerialTransport:
    """One exclusive, nonblocking serial session, with no retransmission.

    A lock file is keyed by the character device's major/minor number, so
    symlinks and alternate names cannot acquire separate locks. It is retained
    after close: unlinking a lock file would let another opener bypass a lease.
    TIOCEXCL additionally rejects non-cooperating serial openers. A failed
    transaction after sending poisons this session because the protocol has no
    sequence numbers; its late response could otherwise acknowledge a new write.
    """

    def __init__(self, path, baudrate=115200, timeout_s=0.5, lock_dir=None):
        self.path = os.fspath(path)
        if not isinstance(self.path, str) or not self.path:
            raise InspireHandError("serial_path_invalid")
        if type(baudrate) is not int or baudrate not in (9600, 19200, 38400, 57600, 115200):
            raise InspireHandError("serial_baudrate_invalid")
        if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)):
            raise InspireHandError("serial_timeout_invalid")
        if not math.isfinite(timeout_s) or not 0 < timeout_s <= 30:
            raise InspireHandError("serial_timeout_invalid")
        self.baudrate, self.timeout_s = baudrate, float(timeout_s)
        self.lock_dir = os.fspath(lock_dir) if lock_dir is not None else "/tmp"
        self.real_path = os.path.realpath(self.path)
        self._fd = self._lock_fd = None
        self._saved_attrs = None
        self._exclusive = False
        self._tainted = False
        self._mutex = threading.RLock()

    @property
    def tainted(self):
        return self._tainted

    def open(self):
        with self._mutex:
            if self._tainted:
                raise InspireHandError("serial_session_tainted")
            if self._fd is not None:
                return self
            try:
                self.real_path = os.path.realpath(self.path)
                device = os.stat(self.real_path)
                if not stat.S_ISCHR(device.st_mode):
                    raise InspireHandError("serial_not_character_device")
                lock_name = "g1_inspire_serial_{}_{}.lock".format(os.major(device.st_rdev), os.minor(device.st_rdev))
                flags = os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW
                self._lock_fd = os.open(os.path.join(self.lock_dir, lock_name), flags, 0o600)
                lock_info = os.fstat(self._lock_fd)
                if not stat.S_ISREG(lock_info.st_mode) or lock_info.st_nlink != 1:
                    raise InspireHandError("serial_lock_invalid")
                try:
                    fcntl.flock(self._lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    raise InspireHandError("serial_busy")
                self._fd = os.open(self.real_path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK
                                   | os.O_CLOEXEC | os.O_NOFOLLOW)
                if os.fstat(self._fd).st_rdev != device.st_rdev:
                    raise InspireHandError("serial_device_changed")
                fcntl.ioctl(self._fd, termios.TIOCEXCL)
                self._exclusive = True
                self._saved_attrs = termios.tcgetattr(self._fd)
                attrs = copy.deepcopy(self._saved_attrs)
                attrs[0] = attrs[1] = attrs[3] = 0
                attrs[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | getattr(termios, "CRTSCTS", 0))
                attrs[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
                attrs[4] = attrs[5] = getattr(termios, "B" + str(self.baudrate))
                attrs[6][termios.VMIN] = attrs[6][termios.VTIME] = 0
                termios.tcsetattr(self._fd, termios.TCSANOW, attrs)
                termios.tcflush(self._fd, termios.TCIFLUSH)
                return self
            except Exception as error:
                self._close_unlocked()
                if isinstance(error, InspireHandError):
                    raise
                if isinstance(error, OSError):
                    code = ("serial_permission_denied" if error.errno in (errno.EACCES, errno.EPERM)
                            else "serial_busy" if error.errno == errno.EBUSY else "serial_open_failed")
                    raise InspireHandError(code, str(error)) from error
                raise InspireHandError("serial_open_failed", str(error)) from error

    def _close_unlocked(self):
        # Restore before releasing the lease, even when a transaction failed.
        if self._fd is not None:
            try:
                if self._saved_attrs is not None:
                    termios.tcsetattr(self._fd, termios.TCSANOW, self._saved_attrs)
            except (OSError, termios.error):
                pass
            try:
                if self._exclusive:
                    fcntl.ioctl(self._fd, termios.TIOCNXCL)
            except (OSError, termios.error):
                pass
            try:
                os.close(self._fd)
            except OSError:
                pass
        self._fd, self._saved_attrs, self._exclusive = None, None, False
        if self._lock_fd is not None:
            try:
                os.close(self._lock_fd)
            except OSError:
                pass
            self._lock_fd = None

    def close(self):
        with self._mutex:
            self._close_unlocked()

    def __enter__(self):
        return self.open()

    def __exit__(self, exc_type, exc_value, traceback):
        self.close()

    def _wait(self, deadline, writable=False):
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise InspireHandError("serial_timeout")
            try:
                readable, writeable, _ = select.select([] if writable else [self._fd],
                                                      [self._fd] if writable else [], [], remaining)
                if (writeable if writable else readable):
                    return
            except InterruptedError:
                continue

    def exchange(self, request, *, expected_op, expected_address, expected_payload_len):
        """Send exactly one request and return its validated response payload.

        A successful write acknowledgement only confirms the device accepted the
        register write, never that fingers reached a target or stopped moving.
        """
        _check_request(request, expected_op, expected_address, expected_payload_len)
        with self._mutex:
            if self._tainted:
                raise InspireHandError("serial_session_tainted")
            if self._fd is None:
                raise InspireHandError("serial_not_open")
            dispatched = False
            try:
                if select.select([self._fd], [], [], 0)[0]:
                    self._tainted = True
                    raise InspireHandError("serial_unexpected_input")
                deadline = time.monotonic() + self.timeout_s
                offset = 0
                while offset < len(request):
                    self._wait(deadline, writable=True)
                    try:
                        # From this point any failure is conservatively unknown,
                        # including a partial write; never resend its prefix.
                        dispatched = True
                        count = os.write(self._fd, request[offset:])
                    except BlockingIOError:
                        continue
                    if count <= 0:
                        raise InspireHandError("serial_disconnected")
                    offset += count
                response = bytearray()
                wanted = expected_payload_len + 8
                while len(response) < wanted:
                    self._wait(deadline)
                    try:
                        chunk = os.read(self._fd, 512)
                    except BlockingIOError:
                        continue
                    if not chunk:
                        raise InspireHandError("serial_disconnected")
                    response.extend(chunk)
                    if len(response) >= 2 and response[:2] != _RESPONSE_HEADER:
                        raise InspireHandError("hand_reply_bad_header")
                    if len(response) >= 3 and response[2] != request[2]:
                        raise InspireHandError("hand_reply_wrong_id")
                    if len(response) >= 4 and response[3] != expected_payload_len + 3:
                        raise InspireHandError("hand_reply_bad_length")
                    if len(response) >= 5 and response[4] != expected_op:
                        raise InspireHandError("hand_reply_wrong_operation")
                    if len(response) >= 7 and struct.unpack("<H", response[5:7])[0] != expected_address:
                        raise InspireHandError("hand_reply_wrong_register")
                    if len(response) > wanted:
                        raise InspireHandError("hand_reply_trailing_data")
                if (sum(response[2:-1]) & 255) != response[-1]:
                    raise InspireHandError("hand_reply_bad_checksum")
                payload = bytes(response[7:-1])
                if expected_op == 0x12 and payload != b"\x01":
                    raise InspireHandError("hand_write_not_acknowledged")
                return payload
            except (InspireHandError, OSError) as error:
                if dispatched:
                    self._tainted = True
                if isinstance(error, InspireHandError):
                    raise InspireHandError(error.code, str(error), dispatched=dispatched,
                                           outcome_unknown=dispatched) from error
                raise InspireHandError("serial_io_failed", str(error), dispatched=dispatched,
                                       outcome_unknown=dispatched) from error


class InspireHandProtocol:
    """Explicit reads and three allowlisted writes; no implicit initialization."""

    def __init__(self, transport, hand_id=1):
        if type(hand_id) is not int or not 1 <= hand_id <= 254:
            raise InspireHandError("hand_id_invalid")
        self.transport, self.hand_id = transport, hand_id
        self._mutex = threading.RLock()

    def close(self):
        self.transport.close()

    def _read(self, address, signed=False):
        with self._mutex:
            size = _READ_SIZES[address]
            request = _frame(self.hand_id, 0x11, address, bytes((size,)))
            data = self.transport.exchange(request, expected_op=0x11,
                                           expected_address=address, expected_payload_len=size)
            if size == 6:
                return list(data)
            return list(struct.unpack("<6h" if signed else "<6H", data))

    def read_positions(self):
        return self._read(REG_ANGLE_ACTUAL)

    def read_angles(self):
        return self.read_positions()

    def read_angle_targets(self):
        # Firmware can retain -1 (leave channel unchanged) as a target value.
        return self._read(REG_ANGLE_SET, signed=True)

    def read_forces(self):
        return self._read(REG_FORCE_ACTUAL, signed=True)

    def read_force_limits(self):
        return self._read(REG_FORCE_SET)

    def read_speed_settings(self):
        return self._read(REG_SPEED_SET)

    def read_errors(self):
        return self._read(REG_ERROR)

    def read_statuses(self):
        return self._read(REG_STATUS)

    def read_temperatures(self):
        return self._read(REG_TEMPERATURE)

    def read_state(self):
        # These are sequential samples, not an atomic hardware snapshot.
        with self._mutex:
            return {"hand_id": self.hand_id, "positions": self.read_positions(),
                    "angle_targets": self.read_angle_targets(),
                    "force_limits": self.read_force_limits(),
                    "speed_settings": self.read_speed_settings(),
                    "force_actual_raw": self.read_forces(), "errors": self.read_errors(),
                    "statuses": self.read_statuses(), "temperatures_c": self.read_temperatures()}

    def _write(self, address, values):
        values = _six_values(values)
        with self._mutex:
            request = _frame(self.hand_id, 0x12, address, struct.pack("<6H", *values))
            self.transport.exchange(request, expected_op=0x12,
                                    expected_address=address, expected_payload_len=1)
        return {"acknowledged": True, "register": _WRITE_NAMES[address], "values": values}

    def write_angles(self, values):
        return self._write(REG_ANGLE_SET, values)

    def write_forces(self, values):
        return self._write(REG_FORCE_SET, values)

    def write_speeds(self, values):
        return self._write(REG_SPEED_SET, values)
