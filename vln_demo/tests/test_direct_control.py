"""Exercise actual receipt, takeover and output paths without ROS or hardware."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from agent_harness.direct_control import DirectControl
from agent_harness import ros_subscribers
from agent_harness.vln_stick import StickGate, VlnLatch, remote_blocks


class DirectControlTests(unittest.TestCase):
    def setUp(self):
        self.now = 100.0
        self.latch = VlnLatch()
        self.published = []

        def execute(payload, **limits):
            self.published.append(dict(payload))
            self.assertEqual(limits, {"duration_min": 0.1, "duration_max": 3600.0})
            self.latch.adopt(self.latch.seq + 1, payload["lx"], payload["ly"],
                             payload["rx"], payload["duration_s"], self.now)
            return {"ok": True, "accepted": True,
                    "deadline_monotonic_s": self.now + payload["duration_s"]}

        self.control = DirectControl(execute, self.latch.stop,
                                     lambda: self.latch.status(self.now))

    def request(self, request_id="r1", owner_id="owner", **changes):
        return dict(owner_id=owner_id, request_id=request_id,
                    bridge_session_id=self.control.session_id,
                    control_epoch=self.control.epoch, lx=0., ly=.3, rx=0.,
                    duration_s=.5, **changes)

    def test_returns_before_deadline_and_deduplicates_until_after_expiry(self):
        payload = self.request()
        result = self.control.submit(payload)
        self.assertTrue(result["accepted"])
        self.assertTrue(self.control.state()["active"])
        self.assertEqual(result["deadline_monotonic_s"], 100.5)
        self.control.submit(payload)
        self.now = 101.
        result = self.control.submit(payload)
        self.assertTrue(result["replayed"])
        self.assertEqual(result["status"], "completed")
        self.assertEqual(result["completion_reason"], "command_deadline")
        self.assertEqual(len(self.published), 1)

    def test_conflicting_id_and_cross_owner_replacement_never_publish(self):
        payload = self.request()
        self.control.submit(payload)
        self.assertEqual(self.control.submit(dict(payload, ly=.4))["error"], "request_id_conflict")
        self.assertEqual(self.control.submit(self.request("r2", "other"))["error"], "owner_conflict")
        self.assertEqual(len(self.published), 1)
        self.assertTrue(self.control.submit(self.request("r2"))["accepted"])
        old = self.control.query(payload)
        self.assertEqual((old["status"], old["reason"]), ("cancelled", "superseded"))

    def test_manual_takeover_cancels_immediately_and_release_does_not_resume(self):
        old = self.request()
        self.control.submit(old)
        self.control.set_manual("remote_override")
        self.assertFalse(self.latch.status(self.now)["active"])
        self.assertEqual(self.control.query(old)["status"], "cancelled")
        self.control.set_manual(None)
        self.assertFalse(self.control.state()["active"])
        self.assertEqual(self.control.epoch, 2)
        self.assertEqual(self.control.submit(dict(old, request_id="r2"))["error"], "control_changed")
        self.assertTrue(self.control.submit(self.request("r2"))["accepted"])

    def test_cancel_is_owner_scoped_and_fences_delayed_submissions(self):
        payload = self.request()
        self.control.submit(payload)
        self.assertFalse(self.control.cancel({"owner_id": "other"})["stopped"])
        self.assertTrue(self.control.state()["active"])
        self.assertTrue(self.control.cancel({"owner_id": "owner"})["stopped"])
        self.assertEqual(self.control.submit(self.request("r2"))["error"], "owner_closed")
        late = self.request("late", "next")
        self.control.cancel(late)
        self.assertEqual(self.control.submit(late)["error"], "request_fenced")
        self.assertEqual(len(self.published), 1)

    def test_lost_reply_never_republishes_even_after_dispatch_exception(self):
        execute = self.control.execute
        def publish_then_fail(*args, **kwargs):
            execute(*args, **kwargs)
            raise OSError("receipt lost")
        self.control.execute = publish_then_fail
        payload = self.request()
        self.assertTrue(self.control.submit(payload)["command_outcome_unknown"])
        self.assertTrue(self.control.submit(payload)["command_outcome_unknown"])
        self.now = 200.
        result = self.control.query(payload)
        self.assertTrue(result["command_outcome_unknown"])
        self.assertEqual(result["status"], "unknown")
        self.assertTrue(self.control.submit(self.request("r2"))["command_outcome_unknown"])
        self.assertTrue(self.control.cancel(payload)["fenced"])
        self.assertEqual(len(self.published), 1)

    def test_failed_cancel_does_not_claim_stopped_or_allow_new_commands(self):
        self.control.submit(self.request())
        self.control.stop = Mock(side_effect=OSError("cannot stop"))
        self.assertFalse(self.control.cancel({"owner_id": "owner"})["ok"])
        self.assertTrue(self.control.state()["active"])
        self.assertEqual(self.control.submit(self.request("r2"))["error"], "owner_closed")

    def test_restart_binding_and_invalid_commands_are_rejected(self):
        payload = self.request()
        for change in ({"bridge_session_id": "old"}, {"control_epoch": True},
                       {"duration_s": 0.09}, {"duration_s": 4000.0},
                       {"ly": 1.1}, {"rx": float("nan")}, {"lx": True}):
            with self.subTest(change=change):
                self.assertFalse(self.control.submit(dict(payload, **change))["accepted"])
        self.assertEqual(self.published, [])
        self.assertFalse(self.control.query({"owner_id": "owner", "request_id": []})["ok"])

    def test_capacity_keeps_old_ids_and_legacy_active_output_is_not_overwritten(self):
        self.control.capacity = 1
        self.control.submit(self.request())
        self.now = 101.
        self.assertEqual(self.control.submit(self.request("r2"))["error"], "receipt_capacity")
        self.assertTrue(self.control.submit(self.request())["replayed"])
        self.assertEqual(len(self.published), 1)
        self.control.capacity = 3
        self.latch.adopt(3, 0, .2, 0, .5, now=self.now)
        self.assertEqual(self.control.submit(self.request("r2"))["error"], "legacy_command_active")

    def test_nonfinite_remote_sample_blocks(self):
        self.assertEqual(remote_blocks({"axes": {"ly": float("nan")}}), "remote_unavailable")
        self.assertEqual(remote_blocks({"axes": {"ry": .4}}), "remote_override")


class RosOutputTests(unittest.TestCase):
    def test_actual_publish_failure_remains_unknown_after_expiry_until_fenced(self):
        node = object.__new__(ros_subscribers.RosSensorNode)
        node._control_lock = threading.RLock()
        node._command_seq = 0
        node.command_topic, node.stick_topic = "/test/command", "/test/stick"
        node.phone_freshness_ms = 2500.
        node._command_pub, node._stick_pub = Mock(), Mock()
        node._command_pub.publish.side_effect = OSError("audit publisher failed")
        node._gate = StickGate(node._publish_stick)
        node.snapshot = lambda: {"sensors": {"phone_image": {"age_ms": 10.},
                                            "livox_cloud": {"age_ms": 10.}}}
        node._direct_control = DirectControl(node.apply_vln, node._stop_vln_output,
                                             node._gate.status, node._control_lock)
        control = node._direct_control
        payload = {"owner_id": "owner", "request_id": "r1",
                   "bridge_session_id": control.session_id, "control_epoch": 0,
                   "lx": 0., "ly": .3, "rx": 0., "duration_s": .5}
        with patch.object(ros_subscribers, "String", SimpleNamespace), \
                patch.object(ros_subscribers, "WirelessController", SimpleNamespace):
            result = control.submit(payload)
            self.assertTrue(result["command_outcome_unknown"])
            self.assertTrue(node._gate.status()["active"])
            node._gate._emit()
            self.assertEqual(node._stick_pub.publish.call_args[0][0].ly, .3)
            # Let the real latch's deadline expire deterministically.
            deadline = node._gate.status()["deadline_monotonic_s"]
            with patch("agent_harness.vln_stick.time.monotonic", return_value=deadline + .01):
                receipt = control.query(payload)
                self.assertEqual(receipt["status"], "unknown")
                self.assertTrue(receipt["output_inactive"])
                self.assertTrue(receipt["command_outcome_unknown"])
                self.assertTrue(control.submit(payload)["replayed"])
                self.assertEqual(node._command_pub.publish.call_count, 1)
                self.assertTrue(control.cancel(payload)["fenced"])
                fenced = control.query(payload)
                self.assertEqual(fenced["status"], "cancelled")
                self.assertFalse(fenced["command_outcome_unknown"])
                self.assertTrue(fenced["dispatch_outcome_unknown"])
                control.submit(payload)
                self.assertEqual(node._command_pub.publish.call_count, 1)

    def test_actual_manual_callback_invalidates_command_and_pending_echo(self):
        node = object.__new__(ros_subscribers.RosSensorNode)
        node._control_lock, node._lock = threading.RLock(), threading.Lock()
        node._sensors = {}
        node.joystick_topic = "/test/remote"
        node.command_topic, node.stick_topic = "/test/command", "/test/stick"
        node._command_pub, node._stick_pub = Mock(), Mock()
        node._command_seq = 0
        node._gate = StickGate(node._publish_stick)
        node._direct_control = DirectControl(node.apply_vln, node._stop_vln_output,
                                             node._gate.status, node._control_lock)
        with patch.object(ros_subscribers, "String", SimpleNamespace), \
                patch.object(ros_subscribers, "WirelessController", SimpleNamespace):
            original = node._publish_command(0., .4, 0., 1.)
            node._joy_cb(SimpleNamespace(keys=0, lx=0., ly=.4, rx=0., ry=0.))
            self.assertFalse(node._gate.status()["active"])
            node._command_cb(SimpleNamespace(data=original))
            self.assertFalse(node._gate.status()["active"])
            node._joy_cb(SimpleNamespace(keys=0, lx=0., ly=0., rx=0., ry=0.))
            node._command_cb(SimpleNamespace(data=original))
            self.assertFalse(node._gate.status()["active"])
        self.assertEqual(node.vln_status()["control_epoch"], 2)

    def test_fresh_pocket_can_supply_direct_visual_gate(self):
        node = object.__new__(ros_subscribers.RosSensorNode)
        node._gate = Mock()
        node._gate.status.return_value = {"deadline_monotonic_s": 101.}
        node.phone_freshness_ms = 2500.
        node.command_topic, node.stick_topic = "/test/command", "/test/stick"
        node._publish_command = Mock()
        sensor_data = {"pocket3_image": {"ok": True, "fresh": True, "age_ms": 10.},
                       "livox_cloud": {"age_ms": 10.}}
        node.snapshot = lambda: {"sensors": sensor_data}
        result = node.apply_vln({"lx": 0., "ly": .2, "rx": 0., "duration_s": .3},
                                duration_min=.1, duration_max=5.)
        self.assertTrue(result["accepted"])
        self.assertEqual(result["duration_s"], .3)
        sensor_data["pocket3_image"]["fresh"] = False
        self.assertFalse(node.apply_vln({"lx": 0., "ly": .2, "rx": 0., "duration_s": 1.})["accepted"])

    def test_stale_sample_cannot_escape_after_cancel(self):
        node = object.__new__(ros_subscribers.RosSensorNode)
        node._control_lock = threading.RLock()
        node._direct_control = SimpleNamespace(manual=False)
        node._gate = Mock()
        node._gate.status.return_value = {"lx": 0., "ly": 0., "rx": 0.}
        node._stick_pub = Mock()
        with patch.object(ros_subscribers, "WirelessController", SimpleNamespace):
            node._publish_stick(0., .5, 0.)
        message = node._stick_pub.publish.call_args[0][0]
        self.assertEqual((message.lx, message.ly, message.rx), (0., 0., 0.))


if __name__ == "__main__":
    unittest.main()
