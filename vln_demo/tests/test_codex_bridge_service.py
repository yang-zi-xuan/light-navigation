"""Service ownership and real RPC readiness without installing a live unit."""
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

import zmq

from agent_harness import codex_bridge_service as service


class ManagedBridgeTests(unittest.TestCase):
    def test_unit_runs_lightnav_bridge_and_reads_user_configuration(self):
        unit = service.render_unit("/tmp/test checkout", "/tmp/test python", service.DEFAULT_ENDPOINT, "0")
        invocation = service.quote_unit(Path("/tmp/test checkout").resolve() / "run_codex.sh", command=True)
        self.assertIn(invocation + " --backend lightnav --bridge-only", unit)
        self.assertIn("EnvironmentFile=-%h/.config/astra/lightnav.env", unit)
        self.assertIn("wait-ready --timeout 20", unit)
        self.assertIn("Restart=always", unit)
        self.assertIn("RestartPreventExitStatus=73", unit)
        self.assertIn("WantedBy=default.target", unit)
        self.assertNotIn("--actuate", unit)
        self.assertNotIn("--backend direct", unit)
        self.assertNotIn("run_harness", unit)

    def test_unit_values_cannot_inject_directives_or_expand_specifiers(self):
        self.assertEqual(service.quote_unit('/tmp/a%u/$x', command=True), '"/tmp/a%%u/$$x"')
        with self.assertRaises(ValueError):
            service.render_unit("/tmp/bad\nExecStart=evil", sys.executable, service.DEFAULT_ENDPOINT, "0")
        with self.assertRaises(ValueError):
            service.render_unit("/tmp/test", sys.executable, "tcp://*:5555", "0")
        with self.assertRaisesRegex(ValueError, "custom endpoint"):
            service.render_unit("/tmp/test", sys.executable, "ipc:///tmp/another.sock", "0")

    @unittest.skipUnless(os.name == "posix" and hasattr(socket, "AF_UNIX"), "requires Unix sockets")
    def test_stale_socket_is_not_ready(self):
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory) / "stale.sock")
            old = socket.socket(socket.AF_UNIX)
            old.bind(path)
            old.close()
            self.assertTrue(Path(path).exists())
            self.assertIsNone(service.probe("ipc://" + path, timeout_ms=30))

    @unittest.skipUnless(zmq.has("ipc"), "requires ZeroMQ IPC")
    def test_readiness_uses_real_rpc_and_rejects_wrong_backend(self):
        with tempfile.TemporaryDirectory() as directory:
            endpoint = "ipc://" + str(Path(directory) / "bridge.sock")
            ready = threading.Event()
            received = []

            def server():
                sock = zmq.Context.instance().socket(zmq.REP)
                sock.setsockopt(zmq.LINGER, 0)
                sock.setsockopt(zmq.RCVTIMEO, 3000)
                try:
                    sock.bind(endpoint)
                    ready.set()
                    for backend in ("lightnav", "lidar"):
                        received.append(sock.recv_json())
                        sock.send_json({"ok": True, "motion_backend": backend})
                finally:
                    sock.close(0)

            worker = threading.Thread(target=server)
            worker.start()
            try:
                self.assertTrue(ready.wait(2))
                self.assertEqual(service.wait_ready(endpoint, 1)["motion_backend"], "lightnav")
                with self.assertRaisesRegex(RuntimeError, "different backend"):
                    service.wait_ready(endpoint, 1)
            finally:
                worker.join(4)
            self.assertFalse(worker.is_alive())
            self.assertEqual(received, [{"op": "capabilities"}] * 2)

    def test_upgrade_restarts_only_the_matching_old_managed_unit(self):
        with tempfile.TemporaryDirectory() as directory:
            original = service.render_unit("/tmp/vln", sys.executable, service.DEFAULT_ENDPOINT, "0")
            old = original.replace("--backend lightnav", "--backend lidar").replace(
                "EnvironmentFile=-%h/.config/astra/lightnav.env\n", "")
            unit_path = Path(directory) / "systemd/user" / service.UNIT
            unit_path.parent.mkdir(parents=True)
            unit_path.write_text(old, encoding="utf-8")
            with (
                patch.object(service.subprocess, "run", return_value=subprocess.CompletedProcess([], 0)),
                patch.object(service, "systemctl") as control,
                patch.object(service, "wait_ready") as ready,
            ):
                service.install("/tmp/vln", sys.executable, service.DEFAULT_ENDPOINT, "0", directory)
            self.assertEqual(unit_path.read_text(encoding="utf-8"), original)
            self.assertEqual([call.args for call in control.call_args_list],
                             [("daemon-reload",), ("enable", service.UNIT), ("restart", service.UNIT)])
            ready.assert_called_once_with(service.DEFAULT_ENDPOINT, 20)

    def test_install_refuses_to_replace_an_existing_unmanaged_bridge(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(service.subprocess, "run", return_value=subprocess.CompletedProcess([], 3)), \
                    patch.object(service, "probe", return_value={"ok": True, "motion_backend": "lidar"}):
                with self.assertRaisesRegex(RuntimeError, "already has a bridge"):
                    service.install("/tmp/vln", sys.executable, service.DEFAULT_ENDPOINT, "0", directory)
            self.assertFalse((Path(directory) / "systemd").exists())

    def test_install_enables_service_and_waits_for_rpc_without_inline_popen(self):
        with tempfile.TemporaryDirectory() as directory:
            with patch.object(service.subprocess, "run", return_value=subprocess.CompletedProcess([], 3)), \
                    patch.object(service, "probe", return_value=None), \
                    patch.object(service, "systemctl") as control, \
                    patch.object(service, "wait_ready") as ready:
                path = service.install("/tmp/vln", sys.executable, service.DEFAULT_ENDPOINT, "0", directory)
                self.assertTrue(path.is_file())
                if os.name == "posix":
                    self.assertEqual(path.stat().st_mode & 0o777, 0o600)
                self.assertEqual(control.call_args_list[0].args, ("daemon-reload",))
                self.assertEqual(control.call_args_list[1].args, ("enable", "--now", service.UNIT))
                ready.assert_called_once_with(service.DEFAULT_ENDPOINT, 20)
            path.write_text("unrelated service\n")
            with self.assertRaisesRegex(RuntimeError, "existing unit differs"):
                service.install("/tmp/vln", sys.executable, service.DEFAULT_ENDPOINT, "0", directory)


if __name__ == "__main__":
    unittest.main()
