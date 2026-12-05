"""Offline framing and exclusive device-lease checks for the position reader."""
from contextlib import contextmanager
import os
from pathlib import Path
import struct
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import dfq_serial


class ReadPositionsTests(unittest.TestCase):
    def exchange(self, chunks):
        events = []

        @contextmanager
        def lease(path):
            events.append(('open', path))
            try:
                yield 11
            finally:
                events.append('close')

        def send(fd, data):
            events.append((fd, bytes(data)))
            return len(data)

        with patch.object(dfq_serial, '_exclusive_port', lease), patch.object(dfq_serial, '_wait'), \
                patch.object(dfq_serial.select, 'select', return_value=([], [], [])), \
                patch.object(dfq_serial.os, 'write', side_effect=send), \
                patch.object(dfq_serial.os, 'read', side_effect=chunks):
            try:
                return dfq_serial.read_positions('/dev/test-hand')
            finally:
                self.assertEqual(events, [('open', '/dev/test-hand'),
                                          (11, bytes.fromhex('01 03 06 0a 00 06 e5 42')), 'close'])

    def test_fixed_request_and_fragmented_read(self):
        values = [1, 2, 3, 4, 5, 1000]
        packet = b'\x01\x03\x0c' + struct.pack('>6H', *values)
        self.assertEqual(self.exchange([packet[:1], packet[1:], dfq_serial._crc(packet)]), values)

    def test_invalid_responses_close_the_lease(self):
        data = b'\x01\x03\x0c' + bytes(12)
        failure = b'\x01\x83\x02'
        cases = [(b'\x02', 'hand_reply_wrong_id'), (b'\x01\x10', 'hand_reply_wrong_operation'),
                 (b'\x01\x03\x02', 'hand_reply_bad_length'), (data + b'\0\0', 'hand_reply_bad_checksum'),
                 (data + dfq_serial._crc(data) + b'\0', 'hand_reply_trailing_data'),
                 (failure + dfq_serial._crc(failure), 'hand_modbus_exception'), (b'', 'serial_disconnected')]
        for packet, error in cases:
            with self.subTest(error=error), self.assertRaisesRegex(dfq_serial.DFQReadError, error):
                self.exchange([packet])

    @unittest.skipUnless(sys.platform.startswith('linux'), 'requires Linux serial device leases')
    def test_device_alias_contends_and_original_line_settings_are_restored(self):
        import pty
        import termios

        master, slave = pty.openpty()
        try:
            path = os.ttyname(slave)
            before = termios.tcgetattr(slave)
            with tempfile.TemporaryDirectory() as directory:
                alias = Path(directory) / 'second-name'
                alias.symlink_to(path)
                with dfq_serial._exclusive_port(path):
                    self.assertNotEqual(termios.tcgetattr(slave), before)
                    with self.assertRaisesRegex(dfq_serial.DFQReadError, 'serial_busy'):
                        dfq_serial.read_positions(alias)
            self.assertEqual(termios.tcgetattr(slave), before)
        finally:
            os.close(slave)
            os.close(master)


if __name__ == '__main__':
    unittest.main()
