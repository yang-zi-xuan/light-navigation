"""RH56 wire transactions against a pseudo-terminal; no physical serial devices."""
import errno
import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import sys
import tempfile
import termios
import threading
import time
import unittest
from unittest import mock

from agent_harness.inspire_hand_protocol import (
    InspireHandError, InspireHandProtocol, SerialTransport,
)


def response(operation, address, payload, hand_id=1):
    # Emulator implementation intentionally independent of the request encoder.
    fields = bytes([hand_id, len(payload) + 3, operation, address & 255, address >> 8]) + payload
    return bytes.fromhex('90 eb') + fields + bytes([sum(fields) % 256])


class VirtualHand:
    def __init__(self, timeout=0.12):
        self.master, self.slave = pty.openpty()
        self.path = os.ttyname(self.slave)
        self.original_attrs = termios.tcgetattr(self.slave)
        self.directory = tempfile.TemporaryDirectory(prefix='inspire_protocol_')
        self.transport = SerialTransport(self.path, timeout_s=timeout, lock_dir=self.directory.name)
        self.protocol = InspireHandProtocol(self.transport)
        self.requests = []
        self.worker = None
        self.errors = []
        self.stop = threading.Event()

    def run(self, handler, count=1):
        self.transport.open()

        def worker():
            try:
                buffered = bytearray()
                for _ in range(count):
                    deadline = time.monotonic() + 2
                    while len(buffered) < 4 or len(buffered) < buffered[3] + 5:
                        if self.stop.is_set():
                            return
                        if time.monotonic() >= deadline:
                            raise AssertionError('no emulator request')
                        if select.select([self.master], [], [], 0.02)[0]:
                            buffered.extend(os.read(self.master, 1024))
                    size = buffered[3] + 5
                    request = bytes(buffered[:size])
                    del buffered[:size]
                    self.requests.append(request)
                    handler(request)
            except BaseException as error:
                self.errors.append(error)

        self.worker = threading.Thread(target=worker)
        self.worker.start()
        return self.protocol

    def answer(self, data):
        os.write(self.master, data)

    def close(self):
        self.stop.set()
        if self.worker:
            self.worker.join(timeout=3)
            if self.worker.is_alive():
                raise AssertionError('emulator thread did not finish')
        self.transport.close()
        os.close(self.master)
        os.close(self.slave)
        self.directory.cleanup()
        if self.errors:
            raise self.errors[0]


class ProtocolValidationTests(unittest.TestCase):
    def test_construction_has_no_device_side_effects(self):
        with mock.patch('agent_harness.inspire_hand_protocol.os.open', side_effect=AssertionError('opened')):
            transport = SerialTransport('/nonexistent/device')
            hand = InspireHandProtocol(transport)
            hand.close()
            hand.close()
        with self.assertRaises(InspireHandError) as caught:
            hand.read_positions()
        self.assertEqual(caught.exception.code, 'serial_not_open')
        self.assertFalse(caught.exception.dispatched)

    def test_only_six_integer_values_are_allowed_before_any_io(self):
        class Transport:
            def exchange(self, *args, **kwargs):
                raise AssertionError('invalid values reached the device')
        hand = InspireHandProtocol(Transport())
        for operation in (hand.write_angles, hand.write_forces, hand.write_speeds):
            for values in ([0] * 5, [0] * 7, [True] * 6, [0.0] * 6, [-1] * 6,
                           [1001] * 6, '000000', None):
                with self.subTest(operation=operation.__name__, values=values):
                    with self.assertRaises(InspireHandError) as caught:
                        operation(values)
                    self.assertFalse(caught.exception.outcome_unknown)
                    self.assertFalse(caught.exception.dispatched)

    def test_ids_and_timeout_are_bounded(self):
        for hand_id in (0, 255, -1, True, 1.0, '1'):
            with self.assertRaises(InspireHandError):
                InspireHandProtocol(None, hand_id)
        for timeout in (0, -1, float('nan'), float('inf'), True, 31, '1'):
            with self.assertRaises(InspireHandError):
                SerialTransport('/unused', timeout_s=timeout)

    def test_raw_transport_cannot_write_calibration_or_arbitrary_registers(self):
        transport = SerialTransport('/unused')
        # Validly encoded write to force calibration (1009), but forbidden here.
        raw = bytes.fromhex('eb 90 01 04 12 f1 03 01 0c')
        with self.assertRaises(InspireHandError) as caught:
            transport.exchange(raw, expected_op=0x12, expected_address=1009, expected_payload_len=1)
        self.assertEqual(caught.exception.code, 'hand_write_forbidden')
        self.assertFalse(caught.exception.dispatched)

    def test_error_metadata_is_explicit_and_serializable(self):
        error = InspireHandError('test', dispatched=True, outcome_unknown=True)
        self.assertEqual(error.error, error.code)
        self.assertEqual(error.as_dict(), {'ok': False, 'error': 'test', 'dispatched': True,
                                          'outcome_unknown': True})


class SerialProtocolTests(unittest.TestCase):
    def setUp(self):
        self.device = VirtualHand()

    def tearDown(self):
        self.device.close()

    def test_manual_literal_read_and_fragmented_response(self):
        expected = bytes.fromhex('eb 90 01 04 11 0a 06 0c 32')
        # RH56 manual section 2.2.1, angles 100,100,100,100,1000,0.
        reply = bytes.fromhex('90 eb 01 0f 11 0a 06 64 00 64 00 64 00 64 00 e8 03 00 00 ac')

        def handler(request):
            self.assertEqual(request, expected)
            for chunk in (reply[:1], reply[1:5], reply[5:13], reply[13:]):
                self.device.answer(chunk)
                time.sleep(0.002)
        hand = self.device.run(handler)
        self.assertEqual(hand.read_positions(), [100, 100, 100, 100, 1000, 0])

    def test_three_write_whitelists_and_positive_ack(self):
        expected = [
            bytes.fromhex('eb 90 01 0f 12 ce 05 64 00 64 00 64 00 64 00 e8 03 00 00 70'),
            bytes.fromhex('eb 90 01 0f 12 da 05 64 00 64 00 64 00 64 00 64 00 64 00 59'),
            bytes.fromhex('eb 90 01 0f 12 f2 05 00 00 00 00 00 00 00 00 00 00 00 00 19'),
        ]
        def handler(request):
            self.assertEqual(request, expected[len(self.device.requests) - 1])
            self.device.answer(response(0x12, int.from_bytes(request[5:7], 'little'), b'\x01'))
        hand = self.device.run(handler, count=3)
        self.assertTrue(hand.write_angles([100, 100, 100, 100, 1000, 0])['acknowledged'])
        self.assertEqual(hand.write_forces([100] * 6)['register'], 'force_set')
        self.assertEqual(hand.write_speeds([0] * 6)['values'], [0] * 6)

    def test_state_reads_real_feedback_and_separate_target_settings(self):
        values = {
            1546: struct.pack('<6H', 0, 100, 200, 300, 400, 1000),
            1486: struct.pack('<6h', -1, 101, 201, 301, 401, 999),
            1498: struct.pack('<6H', *([75] * 6)),
            1522: struct.pack('<6H', *([25] * 6)),
            1582: struct.pack('<6h', -3, 0, 10, 20, 30, 100),
            1606: bytes([0, 0, 0, 0, 0, 4]),
            1612: bytes([2, 2, 1, 3, 6, 7]),
            1618: bytes([24, 25, 26, 27, 28, 29]),
        }
        def handler(request):
            self.assertEqual(request[4], 0x11)
            address = int.from_bytes(request[5:7], 'little')
            self.assertEqual(request[7], len(values[address]))
            self.device.answer(response(0x11, address, values[address]))
        state = self.device.run(handler, count=8).read_state()
        self.assertEqual(state['positions'], [0, 100, 200, 300, 400, 1000])
        self.assertEqual(state['angle_targets'], [-1, 101, 201, 301, 401, 999])
        self.assertEqual(state['force_limits'], [75] * 6)
        self.assertEqual(state['speed_settings'], [25] * 6)
        self.assertEqual(state['force_actual_raw'], [-3, 0, 10, 20, 30, 100])
        self.assertEqual(state['errors'], [0, 0, 0, 0, 0, 4])
        self.assertEqual(state['statuses'], [2, 2, 1, 3, 6, 7])
        self.assertEqual(state['temperatures_c'], [24, 25, 26, 27, 28, 29])

    def test_wrong_id_operation_address_size_checksum_header_and_ack_are_unknown(self):
        good = response(0x12, 1486, b'\x01')
        corrupt_checksum = good[:-1] + bytes([good[-1] ^ 1])
        candidates = [
            (bytes.fromhex('eb 90') + good[2:], 'hand_reply_bad_header'),
            (response(0x12, 1486, b'\x01', hand_id=2), 'hand_reply_wrong_id'),
            (response(0x11, 1486, b'\x01'), 'hand_reply_wrong_operation'),
            (response(0x12, 1498, b'\x01'), 'hand_reply_wrong_register'),
            (response(0x12, 1486, b'\x01\x01'), 'hand_reply_bad_length'),
            (corrupt_checksum, 'hand_reply_bad_checksum'),
            (response(0x12, 1486, b'\x00'), 'hand_write_not_acknowledged'),
            (good + b'\x00', 'hand_reply_trailing_data'),
        ]
        for reply, code in candidates:
            with self.subTest(code=code):
                device = VirtualHand()
                try:
                    hand = device.run(lambda request: device.answer(reply))
                    with self.assertRaises(InspireHandError) as caught:
                        hand.write_angles([500] * 6)
                    self.assertEqual(caught.exception.code, code)
                    self.assertTrue(caught.exception.dispatched)
                    self.assertTrue(caught.exception.outcome_unknown)
                    self.assertTrue(device.transport.tainted)
                    with self.assertRaises(InspireHandError) as second:
                        hand.write_angles([500] * 6)
                    self.assertEqual(second.exception.code, 'serial_session_tainted')
                    self.assertEqual(len(device.requests), 1)
                finally:
                    device.close()

    def test_timeout_never_retransmits_and_late_ack_cannot_complete_next_write(self):
        def handler(request):
            time.sleep(0.18)
            self.device.answer(response(0x12, 1486, b'\x01'))
        hand = self.device.run(handler)
        started = time.monotonic()
        with self.assertRaises(InspireHandError) as caught:
            hand.write_angles([500] * 6)
        self.assertEqual(caught.exception.code, 'serial_timeout')
        self.assertTrue(caught.exception.outcome_unknown)
        self.assertLess(time.monotonic() - started, 0.8)
        self.device.worker.join(timeout=1)
        with self.assertRaises(InspireHandError):
            hand.write_angles([500] * 6)
        self.assertEqual(len(self.device.requests), 1)
        self.assertFalse(select.select([self.device.master], [], [], 0.01)[0])
        hand.close()
        with self.assertRaises(InspireHandError):
            self.device.transport.open()

    def test_input_present_before_transaction_is_refused_without_sending(self):
        self.device.transport.open()
        self.device.answer(response(0x12, 1486, b'\x01'))
        self.assertTrue(select.select([self.device.transport._fd], [], [], 0.5)[0])
        with self.assertRaises(InspireHandError) as caught:
            self.device.protocol.write_angles([100] * 6)
        self.assertEqual(caught.exception.code, 'serial_unexpected_input')
        self.assertFalse(caught.exception.dispatched)
        self.assertFalse(select.select([self.device.master], [], [], 0.01)[0])

    def test_partial_write_failure_is_unknown_and_not_retried(self):
        self.device.transport.open()
        real_write = os.write
        calls = []
        def partial(fd, data):
            calls.append(bytes(data))
            if len(calls) == 1:
                return real_write(fd, data[:4])
            raise OSError(errno.EIO, 'simulated failure')
        with mock.patch('agent_harness.inspire_hand_protocol.os.write', side_effect=partial):
            with self.assertRaises(InspireHandError) as caught:
                self.device.protocol.write_angles([100] * 6)
        self.assertEqual(caught.exception.code, 'serial_io_failed')
        self.assertTrue(caught.exception.outcome_unknown)
        self.assertEqual(len(calls), 2)
        self.assertEqual(calls[1], calls[0][4:])
        self.assertEqual(os.read(self.device.master, 1024), calls[0][:4])

    def test_open_permission_failure_is_definitely_unsent(self):
        real_open = os.open
        def denied(path, flags, *args):
            if path == self.device.path:
                raise PermissionError(errno.EACCES, 'test permission denial')
            return real_open(path, flags, *args)
        with mock.patch('agent_harness.inspire_hand_protocol.os.open', side_effect=denied):
            with self.assertRaises(InspireHandError) as caught:
                self.device.transport.open()
        self.assertEqual(caught.exception.code, 'serial_permission_denied')
        self.assertFalse(caught.exception.outcome_unknown)
        self.assertIsNone(self.device.transport._lock_fd)
        self.device.transport.open()

    def test_termios_restored_after_success_and_failed_transaction(self):
        hand = self.device.run(lambda request: None)
        changed = termios.tcgetattr(self.device.slave)
        self.assertEqual(changed[3], 0)
        with self.assertRaises(InspireHandError):
            hand.read_positions()
        hand.close()
        hand.close()
        self.assertEqual(termios.tcgetattr(self.device.slave), self.device.original_attrs)

    def test_alias_and_another_process_cannot_share_device_and_close_releases(self):
        alias = Path(self.device.directory.name) / 'hand-alias'
        alias.symlink_to(self.device.path)
        self.device.transport.open()
        contender = SerialTransport(str(alias), lock_dir=self.device.directory.name)
        with self.assertRaises(InspireHandError) as caught:
            contender.open()
        self.assertEqual(caught.exception.code, 'serial_busy')
        code = (
            'import sys\n'
            'from agent_harness.inspire_hand_protocol import SerialTransport, InspireHandError\n'
            'try:\n'
            ' SerialTransport(sys.argv[1], lock_dir=sys.argv[2]).open()\n'
            'except InspireHandError as error:\n'
            ' print(error.code)\n'
            ' sys.exit(0 if error.code == "serial_busy" else 2)\n'
            'sys.exit(3)\n'
        )
        result = subprocess.run([sys.executable, '-c', code, str(alias), self.device.directory.name],
                                env=dict(os.environ, PYTHONPATH=str(Path(__file__).resolve().parents[1])),
                                capture_output=True, text=True, timeout=5)
        self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
        self.device.transport.close()
        contender.open()
        contender.close()

    def test_noncooperating_open_is_blocked_by_tiocexcl(self):
        self.device.transport.open()
        with self.assertRaises(OSError) as caught:
            os.open(self.device.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        self.assertEqual(caught.exception.errno, errno.EBUSY)

    def test_threads_do_not_mix_inflight_transactions(self):
        def handler(request):
            address = int.from_bytes(request[5:7], 'little')
            self.assertFalse(select.select([self.device.master], [], [], 0.01)[0])
            self.device.answer(response(0x11, address, struct.pack('<6H', *([address % 1000] * 6))))
        hand = self.device.run(handler, count=2)
        outputs = []
        failures = []
        def call(method):
            try:
                outputs.append(method())
            except Exception as error:
                failures.append(error)
        first = threading.Thread(target=call, args=(hand.read_positions,))
        second = threading.Thread(target=call, args=(hand.read_force_limits,))
        first.start()
        second.start()
        first.join(timeout=2)
        second.join(timeout=2)
        self.assertFalse(failures)
        self.assertEqual(sorted(outputs), sorted([[546] * 6, [498] * 6]))


if __name__ == '__main__':
    unittest.main()
