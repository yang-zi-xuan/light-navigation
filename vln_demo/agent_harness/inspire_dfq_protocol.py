"""Explicit Modbus RTU transactions for the connected Inspire RH56DFQ hand.

The DFQ interface uses FC03 and FC10, big-endian 16-bit register values and
the little-endian Modbus CRC16. It is separate from the EB90 RH56 protocol.
Six channels occupy six registers, including status/error/temperature fields.
Construction and opening never write settings. Writes are limited to the
angle, force and speed registers.
"""
from __future__ import annotations

import os
import select
import struct
import threading
import time

from .inspire_hand_protocol import InspireHandError, SerialTransport


REG_ANGLE_SET = 1486
REG_FORCE_SET = 1498
REG_SPEED_SET = 1522
REG_ANGLE_ACTUAL = 1546
REG_FORCE_ACTUAL = 1582
REG_CURRENT = 1594
REG_ERROR = 1606
REG_STATUS = 1612
REG_TEMPERATURE = 1618
_READ_REGISTERS = frozenset((REG_ANGLE_SET, REG_FORCE_SET, REG_SPEED_SET,
                            REG_ANGLE_ACTUAL, REG_FORCE_ACTUAL, REG_CURRENT,
                            REG_ERROR, REG_STATUS, REG_TEMPERATURE))
_WRITE_NAMES = {REG_ANGLE_SET: "angle_set", REG_FORCE_SET: "force_set",
                REG_SPEED_SET: "speed_set"}
_CHANNELS = 6
_SINGLE_WRITE_REGISTERS = frozenset(base + 2 * axis for base in (REG_ANGLE_SET, REG_FORCE_SET, REG_SPEED_SET)
                                    for axis in range(_CHANNELS))


def crc16_modbus(data):
    """Modbus CRC, returned as an integer; the low byte goes on the wire first."""
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return value


def _frame(data):
    return data + struct.pack("<H", crc16_modbus(data))


def _values(values):
    if not isinstance(values, (list, tuple)) or len(values) != _CHANNELS or any(
            type(value) is not int or not 0 <= value <= 1000 for value in values):
        raise InspireHandError("hand_values_invalid", "Expected six integers in 0..1000")
    return list(values)


def _check_request(request, expected_op, expected_address, expected_count):
    # Validate the raw entry point too: a caller cannot bypass the write list by
    # constructing another legal Modbus packet or using a smaller register count.
    if (not isinstance(request, bytes) or len(request) < 8 or
            not 1 <= request[0] <= 247 or request[1] != expected_op or
            type(expected_count) is not int or expected_count not in (1, _CHANNELS)):
        raise InspireHandError("hand_request_invalid")
    if crc16_modbus(request[:-2]) != struct.unpack("<H", request[-2:])[0]:
        raise InspireHandError("hand_request_invalid")
    address, count = struct.unpack(">HH", request[2:6])
    if address != expected_address or count != expected_count:
        raise InspireHandError("hand_request_invalid")
    if expected_op == 0x03:
        if address not in _READ_REGISTERS or count != _CHANNELS or len(request) != 8:
            raise InspireHandError("hand_request_invalid")
    elif expected_op == 0x10:
        allowed = _SINGLE_WRITE_REGISTERS if count == 1 else _WRITE_NAMES
        if address not in allowed:
            raise InspireHandError("hand_write_forbidden")
        if len(request) != 9 + 2 * count or request[6] != 2 * count:
            raise InspireHandError("hand_request_invalid")
        if any(value > 1000 for value in struct.unpack(f">{count}H", request[7:-2])):
            raise InspireHandError("hand_values_invalid")
    else:
        raise InspireHandError("hand_write_forbidden")


class DFQModbusTransport(SerialTransport):
    """Reuse the device lease/termios lifecycle, with a strict RTU exchange.

    FC03 responses carry no register address or transaction ID. All exchanges
    therefore share one lock; a partial, malformed or timed-out transaction
    poisons the session, even for reads. Close and create a new session before
    recovery; never retry a write whose outcome might already have occurred.
    """

    def __init__(self, path, baudrate=115200, timeout_s=0.5, lock_dir=None):
        super().__init__(path, baudrate=baudrate, timeout_s=timeout_s, lock_dir=lock_dir)
        self._last_exchange_end = 0.0

    def exchange(self, request, *, expected_op, expected_address, expected_count=6):
        _check_request(request, expected_op, expected_address, expected_count)
        with self._mutex:
            if self._tainted:
                raise InspireHandError("serial_session_tainted")
            if self._fd is None:
                raise InspireHandError("serial_not_open")
            dispatched, succeeded = False, False
            try:
                # RTU silence between frames, including at lower supported baud
                # rates. At >19200 baud use the fixed 1.75ms inter-frame interval.
                silence = max(0.00175, 3.5 * 11 / self.baudrate)
                remaining = self._last_exchange_end + silence - time.monotonic()
                if remaining > 0:
                    time.sleep(remaining)
                if select.select([self._fd], [], [], 0)[0]:
                    self._tainted = True
                    raise InspireHandError("serial_unexpected_input")
                deadline = time.monotonic() + self.timeout_s
                offset = 0
                while offset < len(request):
                    self._wait(deadline, writable=True)
                    try:
                        dispatched = True  # even a partial/uncertain write is never retried
                        count = os.write(self._fd, request[offset:])
                    except BlockingIOError:
                        continue
                    if count <= 0:
                        raise InspireHandError("serial_disconnected")
                    offset += count

                response = bytearray()
                wanted = None
                exceptional = False
                while wanted is None or len(response) < wanted:
                    self._wait(deadline)
                    try:
                        chunk = os.read(self._fd, 512)
                    except BlockingIOError:
                        continue
                    if not chunk:
                        raise InspireHandError("serial_disconnected")
                    response.extend(chunk)
                    if response[0] != request[0]:
                        raise InspireHandError("hand_reply_wrong_id")
                    if len(response) >= 2:
                        exceptional = response[1] == (expected_op | 0x80)
                        if exceptional:
                            wanted = 5
                        elif response[1] != expected_op:
                            raise InspireHandError("hand_reply_wrong_operation")
                        elif expected_op == 0x10:
                            wanted = 8
                        elif len(response) >= 3:
                            if response[2] != expected_count * 2:
                                raise InspireHandError("hand_reply_bad_length")
                            wanted = response[2] + 5
                    if wanted is not None and len(response) > wanted:
                        raise InspireHandError("hand_reply_trailing_data")
                if crc16_modbus(response[:-2]) != struct.unpack("<H", response[-2:])[0]:
                    raise InspireHandError("hand_reply_bad_checksum")
                if exceptional:
                    raise InspireHandError("hand_modbus_exception",
                                           "Modbus exception 0x{:02x}".format(response[2]))
                if expected_op == 0x10:
                    address, count = struct.unpack(">HH", response[2:6])
                    if address != expected_address:
                        raise InspireHandError("hand_reply_wrong_register")
                    if count != expected_count:
                        raise InspireHandError("hand_reply_wrong_count")
                    payload = b""
                else:
                    payload = bytes(response[3:-2])
                succeeded = True
                return payload
            except (InspireHandError, OSError) as error:
                if isinstance(error, InspireHandError):
                    raise InspireHandError(error.code, str(error), dispatched=dispatched,
                                           outcome_unknown=dispatched) from error
                raise InspireHandError("serial_io_failed", str(error), dispatched=dispatched,
                                       outcome_unknown=dispatched) from error
            finally:
                self._last_exchange_end = time.monotonic()
                if dispatched and not succeeded:
                    self._tainted = True


class InspireDFQProtocol:
    """The existing six-channel controller contract, over DFQ Modbus RTU."""

    def __init__(self, transport, hand_id=1):
        if type(hand_id) is not int or not 1 <= hand_id <= 247:
            raise InspireHandError("hand_id_invalid")
        self.transport, self.hand_id = transport, hand_id
        self._mutex = threading.RLock()

    def close(self):
        self.transport.close()

    def _read(self, address, signed=False):
        with self._mutex:
            request = _frame(struct.pack(">BBHH", self.hand_id, 0x03, address, _CHANNELS))
            payload = self.transport.exchange(request, expected_op=0x03,
                                              expected_address=address, expected_count=_CHANNELS)
            return list(struct.unpack(">6h" if signed else ">6H", payload))

    def read_positions(self):
        return self._read(REG_ANGLE_ACTUAL)

    def read_angles(self):
        return self.read_positions()

    def read_angle_targets(self):
        return self._read(REG_ANGLE_SET, signed=True)

    def read_force_limits(self):
        return self._read(REG_FORCE_SET)

    def read_speed_settings(self):
        return self._read(REG_SPEED_SET)

    def read_forces(self):
        return self._read(REG_FORCE_ACTUAL, signed=True)

    def read_currents(self):
        return self._read(REG_CURRENT)

    def read_errors(self):
        return self._read(REG_ERROR)

    def read_statuses(self):
        return self._read(REG_STATUS)

    def read_temperatures(self):
        return self._read(REG_TEMPERATURE)

    def read_move_state(self):
        """Current geometry, limits and device protection for a new target."""
        with self._mutex:
            return {"positions": self.read_positions(), "force_limits": self.read_force_limits(),
                    "speed_settings": self.read_speed_settings(), "errors": self.read_errors(),
                    "statuses": self.read_statuses(), "temperatures_c": self.read_temperatures()}

    def read_state(self):
        # Separate RTU transactions, not an atomic hardware snapshot.
        with self._mutex:
            return {"hand_id": self.hand_id, "positions": self.read_positions(),
                    "angle_targets": self.read_angle_targets(),
                    "force_limits": self.read_force_limits(),
                    "speed_settings": self.read_speed_settings(),
                    "force_actual_raw": self.read_forces(), "current_ma": self.read_currents(),
                    "errors": self.read_errors(), "statuses": self.read_statuses(),
                    "temperatures_c": self.read_temperatures()}

    def _write(self, address, values):
        values = _values(values)
        with self._mutex:
            request = _frame(struct.pack(">BBHHB6H", self.hand_id, 0x10, address,
                                         _CHANNELS, 12, *values))
            self.transport.exchange(request, expected_op=0x10,
                                    expected_address=address, expected_count=_CHANNELS)
        return {"acknowledged": True, "register": _WRITE_NAMES[address], "values": values}

    def write_angles(self, values):
        return self._write(REG_ANGLE_SET, values)

    def _write_axis(self, base, axis, value):
        if type(axis) is not int or not 0 <= axis < _CHANNELS:
            raise InspireHandError("hand_axis_invalid")
        if type(value) is not int or not 0 <= value <= 1000:
            raise InspireHandError("hand_values_invalid")
        # Single-word addressing follows the byte offsets in the RH56 table.
        address = base + 2 * axis
        request = _frame(struct.pack(">BBHHBH", self.hand_id, 0x10, address, 1, 2, value))
        with self._mutex:
            self.transport.exchange(request, expected_op=0x10, expected_address=address, expected_count=1)

    def write_axis_angle(self, axis, value):
        """Set one axis without changing or reissuing other angle targets."""
        self._write_axis(REG_ANGLE_SET, axis, value)

    def write_axis_force(self, axis, value):
        """Set the gripping force threshold of one axis."""
        self._write_axis(REG_FORCE_SET, axis, value)

    def write_axis_speed(self, axis, value):
        self._write_axis(REG_SPEED_SET, axis, value)

    def write_forces(self, values):
        return self._write(REG_FORCE_SET, values)

    def write_speeds(self, values):
        return self._write(REG_SPEED_SET, values)
