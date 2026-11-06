"""Public bridge events are observational; no ROS nodes or hardware required."""
import copy
import json
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

from agent_harness import decision_journal
from agent_harness import ros_sensor_bridge as server
from agent_harness.lidar_ros import LidarRosBridge
from test_codex_bridge_resilience import bridge


class Journal:
    def __init__(self, broken=False):
        self.events = []
        self.broken = broken
        self.closed = False

    def emit(self, event, **fields):
        if self.broken:
            raise OSError("journal unavailable")
        self.events.append({"event": event, **copy.deepcopy(fields)})
        return True

    def status(self):
        if self.broken:
            raise OSError("journal unavailable")
        return {"path": "/test/events.jsonl", "stream_id": "bridge-stream", "dropped": 2,
                "write_errors": 1, "pending": 0}

    def close(self, timeout=2):
        self.closed = True
        if self.broken:
            raise OSError("journal unavailable")
        return True


def state_bridge(journal):
    value = LidarRosBridge.__new__(LidarRosBridge)
    value.node = SimpleNamespace(decision_journal=journal)
    value.lock = threading.Lock()
    value.state_cache = None
    value.snapshot_cache = None
    value.layers = {}
    value.layer_errors = {}
    value.session_floor_ns = 0
    value.received = {}
    return value


def state():
    return {"map_session_id": "map-one", "status": "tracking", "ready": True,
            "pose": {"x": 0, "y": 0}, "pose_stamp_ns": 10,
            "waypoint_queue": {"revision": 1, "active_id": "A", "intermediates": [
                {"id": "A", "goal_id": "wire-one", "status": "tracking", "progress": 0}]},
            "active_goal": {"goal_id": "wire-one", "status": "tracking", "progress": 0},
            "controller": {"mode": "tracking", "reason": "tracking", "command_vx_m_s": .2}}


class BridgeJournalTests(unittest.TestCase):
    def test_old_rpc_client_is_logged_with_identity_result_and_timings(self):
        journal = Journal()
        payload = {"op": "set_lidar_goal", "goal_id": "wire-one", "x": 2, "y": 1,
                   "archive_context": {"task_id": "walk", "request_id": "one"}}
        receipt = {"ok": True, "accepted": True, "radar_archive": {"record_path": "/task/one.json"}}
        lidar = SimpleNamespace(request=Mock(return_value=receipt))
        with bridge(node=SimpleNamespace(decision_journal=journal), lidar=lidar) as request:
            self.assertEqual(request(payload), receipt)
        lidar.request.assert_called_once_with(payload)
        self.assertEqual([e["event"] for e in journal.events], ["rpc.started", "rpc.completed"])
        start, end = journal.events
        self.assertEqual(start["call_id"], end["call_id"])
        self.assertEqual(start["arguments"], payload)
        self.assertEqual(end["result"], receipt)
        self.assertEqual(end["operation"], "set_lidar_goal")
        self.assertGreaterEqual(end["queue_wait_ms"], 0)
        self.assertGreaterEqual(end["handler_ms"], 0)
        self.assertGreaterEqual(end["elapsed_ms"], end["handler_ms"])

    def test_queue_and_handler_time_are_separate(self):
        journal = Journal()
        node = SimpleNamespace(decision_journal=journal, phone_frame=lambda: {"ok": True})
        with patch.object(server.time, "monotonic_ns", side_effect=[20_000_000, 22_000_000, 30_000_000]):
            server.encode_response("phone_image", node, None, None, None, received_ns=5_000_000)
        self.assertEqual(journal.events[1]["queue_wait_ms"], 15)
        self.assertEqual(journal.events[1]["handler_ms"], 8)
        self.assertEqual(journal.events[1]["elapsed_ms"], 25)

    def test_logging_failure_never_changes_receipt_or_repeats_motion(self):
        receipt = {"ok": True, "accepted": True, "status": "tracking"}
        for journal in (None, Journal(broken=True), SimpleNamespace(emit=lambda *a, **kw: False)):
            with self.subTest(journal=journal):
                lidar = SimpleNamespace(request=Mock(return_value=receipt))
                reply = json.loads(server.encode_response('{"op":"set_lidar_goal","goal_id":"one"}',
                    SimpleNamespace(decision_journal=journal), lidar, None, None))
                self.assertEqual(reply, receipt)
                lidar.request.assert_called_once()

    def test_dispatch_and_encoding_errors_are_logged_without_retries(self):
        for error in (RuntimeError("reply lost"), {"ok": True, "age": float("nan")}):
            journal = Journal()
            handle = Mock(side_effect=error) if isinstance(error, Exception) else Mock(return_value=error)
            reply = json.loads(server.encode_response('{"op":"cancel_lidar_goal","goal_id":"one"}',
                SimpleNamespace(decision_journal=journal), SimpleNamespace(request=handle), None, None))
            handle.assert_called_once()
            self.assertTrue(reply["command_outcome_unknown"])
            self.assertEqual(reply["error"], "bridge_request_failed")
            self.assertEqual(journal.events[-1]["result"], reply)

    def test_image_bytes_stay_out_of_log_and_original_receipt_remains_intact(self):
        journal = Journal()
        pixels = "raw-image-base64"
        receipt = {"ok": True, "image_base64": pixels, "snapshot_id": "snap-one"}
        reply = json.loads(server.encode_response('{"op":"observe_lidar"}',
            SimpleNamespace(decision_journal=journal),
            SimpleNamespace(request=lambda payload: receipt), None, None))
        self.assertEqual(reply, receipt)
        self.assertEqual(receipt["image_base64"], pixels)
        self.assertNotIn(pixels, str(journal.events))
        self.assertEqual(journal.events[-1]["result"]["snapshot_id"], "snap-one")
        self.assertTrue(journal.events[-1]["result"]["image_data_omitted"])
        payload = {"op": "archive_information", "observation_id": "image-one",
                   "images": [{"source": "map_fused", "data": pixels, "mime_type": "image/png"}]}
        archive = SimpleNamespace(enqueue=Mock(return_value={"status": "queued", "record_path": "/task/image.json"}))
        server.encode_response(json.dumps(payload), SimpleNamespace(decision_journal=journal,
                               information_archive=archive), None, None, None)
        archive.enqueue.assert_called_once_with(payload)
        self.assertNotIn(pixels, str(journal.events))
        self.assertEqual(journal.events[-1]["result"]["information_archive"]["record_path"], "/task/image.json")

    def test_capabilities_report_health_without_becoming_a_failure(self):
        for journal, available in ((Journal(), True), (Journal(broken=True), False), (None, False)):
            reply = server.dispatch_request('{"op":"capabilities"}',
                SimpleNamespace(decision_journal=journal), None, None, SimpleNamespace(motion_backend="direct"))
            self.assertTrue(reply["ok"])
            self.assertEqual(reply["decision_journal"]["available"], available)
            if available:
                self.assertEqual(reply["decision_journal"]["dropped"], 2)
                self.assertEqual(reply["decision_journal"]["write_errors"], 1)

    def test_bridge_lifecycle_and_failed_logger_initialization_do_not_affect_shutdown(self):
        for broken in (False, True):
            journal = Journal()
            constructor = Mock(side_effect=OSError("unavailable")) if broken else Mock(return_value=journal)
            node = MagicMock()
            cfg = MagicMock(motion_backend="direct", ros_domain_id="0")
            with patch.object(decision_journal, "DecisionJournal", constructor), \
                 patch("agent_harness.information_archive.InformationArchive", return_value=SimpleNamespace(close=Mock())), \
                 patch.object(server, "ROS_AVAILABLE", True), \
                 patch.object(server, "Settings", return_value=cfg), \
                 patch.object(server, "rclpy", MagicMock()), \
                 patch.object(server, "RosSensorNode", return_value=node), \
                 patch.object(server, "Pocket3Controller"), \
                 patch.object(server, "SingleThreadedExecutor"), \
                 patch.object(server.threading, "Thread"), \
                 patch.object(server.zmq.Context, "instance", return_value=MagicMock()), \
                 patch.object(server, "serve_requests", side_effect=KeyboardInterrupt):
                server.main()
            constructor.assert_called_once_with("ros_bridge")
            node.shutdown_gate.assert_called_once_with()
            node.destroy_node.assert_called_once_with()
            if broken:
                self.assertIsNone(node.decision_journal)
                self.assertEqual(node.decision_journal_error, "OSError")
            else:
                self.assertTrue(journal.closed)
                self.assertEqual([e["event"] for e in journal.events], ["bridge.started", "bridge.stopped"])


class StateJournalTests(unittest.TestCase):
    def update(self, value, data, now):
        with patch("agent_harness.lidar_ros.time.monotonic", return_value=now):
            value.update("state", SimpleNamespace(data=json.dumps(data)))

    def test_state_changes_are_immediate_but_progress_and_pose_sample_at_one_hz(self):
        journal = Journal()
        value, data = state_bridge(journal), state()
        self.update(value, data, 10)
        self.assertEqual(journal.events[0]["event"], "navigation.state_changed")
        data["pose"]["x"] = 1
        data["active_goal"]["progress"] = .3
        data["waypoint_queue"]["intermediates"][0]["progress"] = .3
        data["controller"]["command_vx_m_s"] = .4
        self.update(value, data, 10.1)
        self.assertEqual(len(journal.events), 1)
        self.assertEqual(value.state_cache["pose"]["x"], 1)
        self.update(value, data, 11)
        self.assertEqual(journal.events[-1]["event"], "navigation.state_sample")
        self.assertEqual(journal.events[-1]["state"]["active_goal"]["progress"], .3)
        self.assertEqual(journal.events[-1]["state"]["controller"]["command_vx_m_s"], .4)
        data["active_goal"]["status"] = "arrived"
        self.update(value, data, 11.01)
        self.assertEqual(journal.events[-1]["event"], "navigation.state_changed")
        self.assertEqual(len(journal.events), 3)

    def test_controller_reason_queue_identity_pause_and_session_are_transitions(self):
        journal = Journal()
        value, data = state_bridge(journal), state()
        changes = [("controller", "reason", "waiting_for_path"),
                   ("controller", "has_path", False),
                   (None, "sdk_paused", True),
                   (None, "map_session_id", "map-two")]
        self.update(value, data, 1)
        for index, (parent, key, item) in enumerate(changes, start=1):
            (data[parent] if parent else data)[key] = item
            self.update(value, data, 1 + index / 100)
            self.assertEqual(len(journal.events), index + 1)
            self.assertEqual(journal.events[-1]["event"], "navigation.state_changed")
        data["waypoint_queue"]["intermediates"][0]["id"] = "B"
        self.update(value, data, 1.05)
        self.assertEqual(len(journal.events), 6)
        self.assertEqual(journal.events[-1]["map_session_id"], "map-two")

    def test_log_failure_does_not_prevent_authoritative_cache_update(self):
        value, data = state_bridge(Journal(broken=True)), state()
        self.update(value, data, 10)
        self.assertEqual(value.state_cache, data)
        self.assertEqual(value.received["state"], 10)
        data["status"] = "paused"
        self.update(value, data, 10.1)
        self.assertEqual(value.state_cache["status"], "paused")

    def test_journal_is_called_after_navigation_lock_released(self):
        value = state_bridge(None)

        def emit(event, **fields):
            self.assertTrue(value.lock.acquire(blocking=False))
            value.lock.release()
            return True

        value.node.decision_journal = SimpleNamespace(emit=emit)
        self.update(value, state(), 10)

    def test_invalid_state_has_no_event_or_cache_side_effect(self):
        journal = Journal()
        value = state_bridge(journal)
        for payload in ("broken", "[]", "null"):
            value.update("state", SimpleNamespace(data=payload))
        self.assertEqual(journal.events, [])
        self.assertIsNone(value.state_cache)


if __name__ == "__main__":
    unittest.main()
