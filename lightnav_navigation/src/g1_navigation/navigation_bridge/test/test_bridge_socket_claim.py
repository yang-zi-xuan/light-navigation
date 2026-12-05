"""Regression test for the SDK bridge socket claim in navigation_bridge.launch.py.

A killed SDK leaves its socket file behind. The claim must remove such a leftover so the
stack can start, keep a socket that still has a live owner, and refuse non-socket files.
Only temporary paths are used; no node, SDK or robot interface is started.
Run in a sourced ROS 2 environment: python3 test_bridge_socket_claim.py
"""
import importlib.util
import os
import socket
import tempfile
import unittest
from pathlib import Path

LAUNCH_FILE = Path(__file__).resolve().parent.parent / "launch" / "navigation_bridge.launch.py"


def load_launch_module():
    spec = importlib.util.spec_from_file_location("navigation_bridge_launch", LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def bind_datagram(path):
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    sock.bind(str(path))
    return sock


class BridgeSocketClaim(unittest.TestCase):
    def setUp(self):
        self.module = load_launch_module()
        self.directory = tempfile.TemporaryDirectory()
        self.path = Path(self.directory.name) / "bridge.sock"

    def tearDown(self):
        self.directory.cleanup()

    def test_missing_path_is_claimed(self):
        self.module._claim_bridge_socket(self.path).close()
        self.assertFalse(self.path.exists())

    def test_leftover_socket_file_is_removed(self):
        bind_datagram(self.path).close()  # closing keeps the file, as after a SIGKILL
        self.assertTrue(os.path.lexists(self.path))
        self.module._claim_bridge_socket(self.path).close()
        self.assertFalse(os.path.lexists(self.path))

    def test_live_owner_is_kept_and_reported(self):
        owner = bind_datagram(self.path)
        try:
            with self.assertRaisesRegex(RuntimeError, "existing owner is unchanged"):
                self.module._claim_bridge_socket(self.path)
            self.assertTrue(os.path.lexists(self.path))
        finally:
            owner.close()

    def test_regular_file_is_refused_and_kept(self):
        self.path.write_text("not a socket")
        with self.assertRaisesRegex(RuntimeError, "not a socket"):
            self.module._claim_bridge_socket(self.path)
        self.assertTrue(self.path.exists())

    def test_live_socket_with_spaces_in_path_is_preserved(self):
        path = Path(self.directory.name) / "bridge with spaces.sock"
        with bind_datagram(path):
            with self.assertRaisesRegex(RuntimeError, "existing owner is unchanged"):
                self.module._claim_bridge_socket(path)
            self.assertTrue(path.exists())

    def test_second_launch_is_serialized_by_the_lock(self):
        first = self.module._claim_bridge_socket(self.path)
        try:
            with self.assertRaises(BlockingIOError):
                self.module._claim_bridge_socket(self.path)
        finally:
            first.close()


if __name__ == "__main__":
    unittest.main()
