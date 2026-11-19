"""DFQ Modbus RTU wire tests on pseudo terminals; no physical serial device."""
import os
from pathlib import Path
import pty
from itertools import count as forever
import select
import struct
import tempfile
import termios
import threading
import time
import unittest
from unittest import mock

from agent_harness.inspire_dfq_protocol import (
    DFQModbusTransport, InspireDFQProtocol, crc16_modbus,
)
from agent_harness.inspire_hand_protocol import InspireHandError


def frame(data):
    # Independent table-driven CRC implementation for the emulated device.
    table = []
    for value in range(256):
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
        table.append(value)
    crc = 0xFFFF
    for value in data:
        crc = (crc >> 8) ^ table[(crc ^ value) & 255]
    return data + bytes((crc & 255, crc >> 8))


class VirtualDFQ:
    def __init__(self, timeout=.1):
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.original = termios.tcgetattr(self.slave)
        self.directory = tempfile.TemporaryDirectory(prefix='dfq_modbus_')
        self.transport = DFQModbusTransport(self.path, timeout_s=timeout, lock_dir=self.directory.name)
        self.protocol = InspireDFQProtocol(self.transport)
        self.requests, self.errors = [], []
        self.worker = None
        self.stop = threading.Event()

    def run(self, handler, count=1, *, external_client=False):
        if not external_client:
            self.transport.open()
        def receive():
            try:
                buffered = bytearray()
                for _ in (forever() if count is None else range(count)):
                    deadline = time.monotonic() + 2
                    while True:
                        if count is None and self.stop.is_set():
                            return
                        if len(buffered) >= 2:
                            size = 8 if buffered[1] == 3 else (9 + buffered[6] if len(buffered) >= 7 else None)
                            if size is not None and len(buffered) >= size:
                                break
                        if count is not None and time.monotonic() >= deadline:
                            raise AssertionError('emulated DFQ did not receive a complete request')
                        if select.select([self.master], [], [], .02)[0]:
                            buffered.extend(os.read(self.master, 1024))
                    request = bytes(buffered[:size]);del buffered[:size]
                    self.requests.append(request)
                    handler(request)
            except BaseException as error:
                self.errors.append(error)
        self.worker = threading.Thread(target=receive)
        self.worker.start()
        return self.protocol

    def answer(self, data):
        os.write(self.master, data)

    def close(self):
        self.stop.set()
        if self.worker:
            self.worker.join(timeout=3)
        self.transport.close()
        os.close(self.master);os.close(self.slave)
        self.directory.cleanup()
        if self.worker and self.worker.is_alive():
            raise AssertionError('emulated DFQ worker did not finish')
        if self.errors:
            raise self.errors[0]


class DFQProtocolTests(unittest.TestCase):
    def test_crc_and_construction_without_opening(self):
        # Published Modbus FC03 example: slave1, address0, ten registers.
        self.assertEqual(crc16_modbus(bytes.fromhex('01 03 00 00 00 0a')), 0xCDC5)
        with mock.patch('agent_harness.inspire_hand_protocol.os.open', side_effect=AssertionError('opened')):
            transport = DFQModbusTransport('/not-a-device')
            hand = InspireDFQProtocol(transport)
            hand.close();hand.close()
        with self.assertRaises(InspireHandError) as caught:
            hand.read_positions()
        self.assertEqual(caught.exception.code, 'serial_not_open')
        self.assertFalse(caught.exception.dispatched)

    def test_invalid_values_ids_and_raw_requests_never_reach_io(self):
        transport = DFQModbusTransport('/not-a-device')
        hand = InspireDFQProtocol(transport)
        for value in (0, 248, True, 1.0, '1'):
            with self.assertRaises(InspireHandError):
                InspireDFQProtocol(transport, value)
        for write in (hand.write_angles, hand.write_forces, hand.write_speeds):
            for values in ([1]*5, [1]*7, [True]*6, [1.0]*6, [-1]*6, [1001]*6):
                with self.assertRaises(InspireHandError) as caught:
                    write(values)
                self.assertFalse(caught.exception.dispatched)
        for operation, address, count, data in (
                (0x10, 1009, 6, struct.pack('>6H', *([0]*6))),
                (0x10, 1495, 1, b'\x00\x00'),
                (0x10, 1499, 1, b'\x00\x00'),
                (0x10, 1510, 1, b'\x00\x00'),
                (0x10, 1522, 1, b'\x00\x00'),
                (0x03, 1612, 3, b''),
                (0x03, 999, 6, b''),
                (0x06, 1486, 6, b'')):
            body = struct.pack('>BBHH', 1, operation, address, count)
            if operation == 0x10:
                body += bytes((len(data),)) + data
            with self.assertRaises(InspireHandError) as caught:
                transport.exchange(frame(body), expected_op=operation,
                                   expected_address=address, expected_count=count)
            self.assertFalse(caught.exception.dispatched)

    def test_six_register_read_and_fragmented_big_endian_response(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        values = [100, 200, 300, 400, 1000, 0]
        def respond(request):
            self.assertEqual(request, frame(bytes.fromhex('01 03 06 0a 00 06')))
            reply = frame(b'\x01\x03\x0c' + struct.pack('>6H', *values))
            for data in (reply[:1], reply[1:3], reply[3:9], reply[9:]):
                device.answer(data);time.sleep(.002)
        hand = device.run(respond)
        self.assertEqual(hand.read_positions(), values)
        self.assertFalse(device.transport.tainted)

    def test_all_state_fields_read_six_words_including_status(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        registers = {
            1546: (False, [1, 2, 3, 4, 5, 1000]),
            1486: (True, [1000, 1000, -1, 900, 800, 700]),
            1498: (False, [100]*6), 1522: (False, [50]*6),
            1582: (True, [-5, -1, 0, 1, 500, 1026]),
            1594: (False, [0, 1, 100, 200, 500, 1000]),
            1606: (False, [0]*6), 1612: (False, [255, 0, 1, 2, 3, 7]),
            1618: (False, [34, 35, 36, 37, 38, 39]),
        }
        def respond(request):
            address, count = struct.unpack('>HH', request[2:6])
            self.assertEqual(count, 6)
            signed, values = registers[address]
            device.answer(frame(b'\x01\x03\x0c' + struct.pack('>6h' if signed else '>6H', *values)))
        hand = device.run(respond, count=9)
        state = hand.read_state()
        for field, address in (('positions', 1546), ('angle_targets', 1486), ('force_limits', 1498),
                               ('speed_settings', 1522), ('force_actual_raw', 1582), ('current_ma', 1594),
                               ('errors', 1606), ('statuses', 1612), ('temperatures_c', 1618)):
            self.assertEqual(state[field], registers[address][1])
        self.assertEqual([int.from_bytes(q[2:4], 'big') for q in device.requests], list(registers))

    def test_move_preflight_reads_current_limits_geometry_and_faults_only(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        fields = {'positions': 1546, 'force_limits': 1498, 'speed_settings': 1522,
                  'errors': 1606, 'statuses': 1612, 'temperatures_c': 1618}

        def respond(request):
            address, count = struct.unpack('>HH', request[2:6])
            self.assertEqual(count, 6)
            device.answer(frame(b'\x01\x03\x0c' + struct.pack('>6H', *([address] * 6))))

        hand = device.run(respond, count=len(fields))
        self.assertEqual({name: [address] * 6 for name, address in fields.items()}, hand.read_move_state())
        self.assertCountEqual(fields.values(), [int.from_bytes(q[2:4], 'big') for q in device.requests])

    def test_only_three_six_word_writes_and_exact_echo_acknowledgements(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        values = [0, 100, 200, 300, 999, 1000]
        def respond(request):
            self.assertEqual(len(request), 21)
            self.assertEqual(request[0:2], b'\x01\x10')
            self.assertEqual(request[4:7], b'\x00\x06\x0c')
            self.assertEqual(struct.unpack('>6H', request[7:19]), tuple(values))
            self.assertEqual(request[-2:], frame(request[:-2])[-2:])
            device.answer(frame(request[:6]))
        hand = device.run(respond, count=3)
        for operation, name in ((hand.write_angles, 'angle_set'), (hand.write_forces, 'force_set'),
                                (hand.write_speeds, 'speed_set')):
            self.assertEqual(operation(values), {'acknowledged': True, 'register': name, 'values': values})
        self.assertEqual([int.from_bytes(q[2:4], 'big') for q in device.requests], [1486, 1498, 1522])

    def test_thumb_bend_writes_only_one_angle_register(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)

        def respond(request):
            self.assertEqual(request, frame(bytes.fromhex('01 10 05 d6 00 01 02 01 b7')))
            device.answer(frame(request[:6]))

        hand = device.run(respond)
        hand.write_axis_angle(4, 439)
        self.assertEqual(1, len(device.requests))

    def test_single_axis_force_writes_only_requested_register(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        hand = device.run(lambda request: device.answer(frame(request[:6])), count=6)
        values = [180, 0, 1000, 1, 999, 100]
        for axis, value in enumerate(values):
            hand.write_axis_force(axis, value)
        expected = [frame(struct.pack('>BBHHBH', 1, 0x10, address, 1, 2, value))
                    for address, value in zip((1498, 1500, 1502, 1504, 1506, 1508), values)]
        self.assertEqual(expected, device.requests)

    def test_invalid_single_axis_force_rejected_before_exchange(self):
        transport = mock.Mock()
        hand = InspireDFQProtocol(transport)
        for axis, value, code in ((-1, 100, 'hand_axis_invalid'), (6, 100, 'hand_axis_invalid'),
                                  (True, 100, 'hand_axis_invalid'), (0, 1001, 'hand_values_invalid'),
                                  (0, -1, 'hand_values_invalid'), (0, True, 'hand_values_invalid')):
            with self.subTest(axis=axis, value=value), self.assertRaises(InspireHandError) as caught:
                hand.write_axis_force(axis, value)
            self.assertEqual(code, caught.exception.code)
        transport.exchange.assert_not_called()

    def test_single_axis_speed_changes_only_the_selected_register(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        hand = device.run(lambda request: device.answer(frame(request[:6])))
        hand.write_axis_speed(5, 100)
        self.assertEqual([frame(struct.pack('>BBHHBH', 1, 0x10, 1532, 1, 2, 100))], device.requests)

    def test_bad_responses_taint_and_never_retry_a_write(self):
        good = frame(bytes.fromhex('01 10 05 ce 00 06'))
        cases = (
            (frame(bytes.fromhex('02 10 05 ce 00 06')), 'hand_reply_wrong_id'),
            (frame(bytes.fromhex('01 06 05 ce 00 06')), 'hand_reply_wrong_operation'),
            (frame(bytes.fromhex('01 10 05 da 00 06')), 'hand_reply_wrong_register'),
            (frame(bytes.fromhex('01 10 05 ce 00 05')), 'hand_reply_wrong_count'),
            (good[:-1] + bytes((good[-1] ^ 1,)), 'hand_reply_bad_checksum'),
            (good + b'\x00', 'hand_reply_trailing_data'),
            (frame(bytes.fromhex('01 90 02')), 'hand_modbus_exception'),
            (b'', 'serial_timeout'),
        )
        for reply, code in cases:
            with self.subTest(code=code):
                device = VirtualDFQ(timeout=.05)
                try:
                    hand = device.run(lambda request: device.answer(reply) if reply else None)
                    with self.assertRaises(InspireHandError) as caught:
                        hand.write_angles([500]*6)
                    self.assertEqual(caught.exception.code, code)
                    self.assertTrue(caught.exception.dispatched)
                    self.assertTrue(caught.exception.outcome_unknown)
                    self.assertTrue(device.transport.tainted)
                    with self.assertRaises(InspireHandError) as repeated:
                        hand.write_angles([500]*6)
                    self.assertEqual(repeated.exception.code, 'serial_session_tainted')
                    self.assertEqual(len(device.requests), 1)
                finally:
                    device.close()

    def test_bad_read_byte_count_and_exception_are_not_interpreted_as_words(self):
        for reply, code in ((frame(b'\x01\x03\x06' + bytes(6)), 'hand_reply_bad_length'),
                            (frame(bytes.fromhex('01 83 02')), 'hand_modbus_exception')):
            device = VirtualDFQ()
            try:
                hand = device.run(lambda request: device.answer(reply))
                with self.assertRaises(InspireHandError) as caught:
                    hand.read_statuses()
                self.assertEqual(caught.exception.code, code)
                self.assertTrue(caught.exception.outcome_unknown)
                self.assertTrue(device.transport.tainted)
            finally:
                device.close()

    def test_same_real_device_is_exclusive_and_termios_is_restored(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        alias = Path(device.directory.name) / 'alias'
        alias.symlink_to(device.path)
        second = DFQModbusTransport(str(alias), lock_dir=device.directory.name)
        device.transport.open()
        with self.assertRaises(InspireHandError) as caught:
            second.open()
        self.assertEqual(caught.exception.code, 'serial_busy')
        device.transport.close()
        self.assertEqual(termios.tcgetattr(device.slave), device.original)
        second.open();second.close()

    def test_partial_write_failure_is_unknown_and_no_prefix_is_resent(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        device.transport.open()
        real_write = os.write
        writes = []
        def partial(fd, data):
            writes.append(bytes(data))
            if len(writes) == 1:
                return real_write(fd, data[:3])
            raise OSError('injected write failure')
        with mock.patch('agent_harness.inspire_dfq_protocol.os.write', side_effect=partial):
            with self.assertRaises(InspireHandError) as caught:
                device.protocol.write_angles([100]*6)
        self.assertEqual(caught.exception.code, 'serial_io_failed')
        self.assertTrue(caught.exception.dispatched)
        self.assertTrue(caught.exception.outcome_unknown)
        self.assertTrue(device.transport.tainted)
        self.assertEqual(writes[1], writes[0][3:])
        self.assertEqual(os.read(device.master, 64), writes[0][:3])
        with self.assertRaises(InspireHandError) as repeated:
            device.protocol.write_angles([100]*6)
        self.assertEqual(repeated.exception.code, 'serial_session_tainted')
        self.assertEqual(len(writes), 2)

    def test_unsolicited_bytes_are_rejected_without_sending(self):
        device = VirtualDFQ()
        self.addCleanup(device.close)
        device.transport.open()
        device.answer(b'late response')
        self.assertTrue(select.select([device.transport._fd], [], [], .1)[0])
        with self.assertRaises(InspireHandError) as caught:
            device.protocol.read_positions()
        self.assertEqual(caught.exception.code, 'serial_unexpected_input')
        self.assertFalse(caught.exception.dispatched)
        self.assertFalse(caught.exception.outcome_unknown)
        self.assertTrue(device.transport.tainted)


if __name__ == '__main__':
    unittest.main()
