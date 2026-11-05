import json
import os
import subprocess
import sys
import tempfile
import time
import unittest
from agent_harness.vln_stick import StickGate, claim_stick_publisher, command_json, remote_blocks, sensors_block


class StickGateTests(unittest.TestCase):
    def test_command_topic_carries_duration_and_stick_samples_do_not(self):
        samples = []
        gate = StickGate(lambda lx, ly, rx: samples.append((lx, ly, rx)))
        body = command_json(1, 0.1, 0.35, -0.2, 1.5)
        payload = json.loads(body)
        self.assertEqual(set(payload), {"seq", "lx", "ly", "rx", "duration_s"})
        self.assertTrue(gate.handle_text(body, now=10.0))
        self.assertFalse(gate.handle_text(body, now=10.1))
        held = gate.status(now=11.4)
        self.assertEqual((held["lx"], held["ly"], held["rx"], held["active"]), (0.1, 0.35, -0.2, True))
        expired = gate.status(now=11.5)
        self.assertEqual((expired["lx"], expired["ly"], expired["rx"], expired["active"]), (0.0, 0.0, 0.0, False))
        self.assertTrue(gate.handle_text(command_json(2, 0.1, 0.35, -0.2, 1.5)))
        gate._emit()
        self.assertEqual(samples, [(0.1, 0.35, -0.2)])
        self.assertTrue(gate.handle_text(command_json(3, 9.0, 9.0, 9.0, 0.0)))
        gate._emit()
        self.assertEqual(samples[-1], (0.0, 0.0, 0.0))


class RemoteOverrideTests(unittest.TestCase):
    def test_quiet_remote_does_not_block_a_step(self):
        self.assertIsNone(remote_blocks(None))
        self.assertIsNone(remote_blocks({"axes": {"lx": 0.0, "ly": 0.0, "rx": 0.0}, "buttons_mask": 0, "age_ms": 5000}))

    def test_held_stick_and_estop_block(self):
        self.assertEqual(remote_blocks({"axes": {"lx": 0.0, "ly": 0.4, "rx": 0.0}, "buttons_mask": 0, "age_ms": 5000}), "remote_override")

    def test_step_allows_a_phone_frame_that_aged_while_the_model_decided(self):
        phone = {"age_ms": 3000.0}
        cloud = {"age_ms": 40.0}
        self.assertEqual(sensors_block(phone, cloud, 2500.0), "phone_stale")
        self.assertIsNone(sensors_block(phone, cloud, 12000.0))
        self.assertIsNone(sensors_block({"age_ms": 30000.0, "error": "No color frame received"}, cloud, 12000.0, color={"age_ms": 40.0}, color_limit_ms=12000.0))
        self.assertEqual(sensors_block({"age_ms": 30000.0}, cloud, 12000.0, color={"age_ms": 30000.0}, color_limit_ms=12000.0), "image_stale")
        self.assertEqual(remote_blocks({"axes": {"lx": 0.0, "ly": 0.0, "rx": 0.0}, "buttons_mask": 0x20, "age_ms": 10}), "estop")


class StickPublisherLockTests(unittest.TestCase):
    def test_new_bridge_refuses_without_stopping_previous_publisher(self):
        with tempfile.TemporaryDirectory() as directory:
            path = os.path.join(directory, "stick.lock")
            holder = subprocess.Popen(
                [sys.executable, "-c",
                 "import os,time; from agent_harness.vln_stick import claim_stick_publisher; "
                 "claim_stick_publisher(os.environ['LOCK'], list_bridges=lambda: []); time.sleep(30)"],
                env={**os.environ, "LOCK": path},
            )
            try:
                deadline = time.monotonic() + 5
                while time.monotonic() < deadline:
                    try:
                        with open(path) as handle:
                            if handle.read().strip() == str(holder.pid):
                                break
                    except OSError:
                        pass
                    time.sleep(0.05)
                else:
                    self.fail("holder did not claim the stick lock")
                with self.assertRaises(RuntimeError):
                    claim_stick_publisher(path, list_bridges=lambda: [])
                self.assertIsNone(holder.poll())
                with open(path) as handle:
                    self.assertEqual(handle.read().strip(), str(holder.pid))
            finally:
                if holder.poll() is None:
                    holder.kill()
                    holder.wait(timeout=3)

    def test_claim_refuses_without_stopping_an_unlocked_bridge(self):
        leftover = subprocess.Popen(["sleep", "30"])
        try:
            with tempfile.TemporaryDirectory() as directory:
                path = os.path.join(directory, "stick.lock")
                with self.assertRaises(RuntimeError):
                    claim_stick_publisher(path, list_bridges=lambda: [leftover.pid])
            self.assertIsNone(leftover.poll())
        finally:
            if leftover.poll() is None:
                leftover.kill()
                leftover.wait(timeout=3)


if __name__ == "__main__":
    unittest.main()
