"""Public bridge events are observational; no ROS nodes or hardware required."""
import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

from agent_harness import decision_journal
from agent_harness import ros_sensor_bridge as server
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

class BridgeJournalTests(unittest.TestCase):
    def test_motion_rpc_logs_public_identity_result_and_timings(self):
        journal = Journal()
        arguments = {"op": "lightnav_navigate", "owner_id": "owner-one", "instruction": "向前走",
                     "observation_token": "view-one"}
        result = {"ok": True, "accepted": True, "request_id": "request-one"}
        payload = {**arguments, "authorization": "request-secret", "x": 2}
        receipt = {**result, "internal_detail": "reply-secret"}
        navigation = SimpleNamespace(request=Mock(return_value=receipt))
        with bridge(node=SimpleNamespace(decision_journal=journal), lidar=navigation) as request:
            self.assertEqual(request(payload), receipt)
        navigation.request.assert_called_once_with(payload)
        self.assertEqual([e["event"] for e in journal.events], ["rpc.started", "rpc.completed"])
        start, end = journal.events
        self.assertEqual(start["call_id"], end["call_id"])
        self.assertEqual(start["arguments"], arguments)
        self.assertEqual(end["result"], result)
        self.assertEqual(end["operation"], "lightnav_navigate")
        self.assertGreaterEqual(end["queue_wait_ms"], 0)
        self.assertGreaterEqual(end["handler_ms"], 0)
        self.assertGreaterEqual(end["elapsed_ms"], end["handler_ms"])

    def test_status_query_capabilities_and_unsupported_requests_do_not_log(self):
        journal = Journal()
        navigation = SimpleNamespace(request=Mock(return_value={"ok": True}))
        with bridge(node=SimpleNamespace(decision_journal=journal), lidar=navigation) as request:
            self.assertTrue(request({"op": "capabilities"})["ok"])
            self.assertTrue(request({"op": "lightnav_status"})["ok"])
            self.assertTrue(request({"op": "lightnav_query"})["ok"])
            self.assertEqual(request({"op": "retired_rpc", "password": "sensitive"}),
                             {"ok": False, "error": "unknown request"})
        self.assertEqual(navigation.request.call_count, 2)
        self.assertEqual(journal.events, [])

    def test_structured_camera_and_query_preserve_task_metadata_and_returned_image(self):
        with TemporaryDirectory() as root:
            journal = decision_journal.DecisionJournal("ros_bridge", root=root, archive_model="ros_bridge")
            trace = {"task_id": "chat1", "task_started_at_ns": time.time_ns(), "source": "astra_mcp", "call_id": "tool1"}
            jpeg = {"ok": True, "jpeg_base64": "YQ==", "stamp_ns": 20, "jpeg_width": 640}
            node = SimpleNamespace(decision_journal=journal, phone_frame=lambda: jpeg)
            navigation = SimpleNamespace(bind_frame=lambda _, frame: frame,
                                         request=lambda _: {"ok": True, "request_id": "r", "state": "tracking"})
            try:
                with bridge(node=node, lidar=navigation) as request:
                    self.assertEqual(request({"op": "phone_image", **trace})["jpeg_base64"], "YQ==")
                    self.assertEqual(request({"op": "lightnav_query", "request_id": "r", **trace})["state"], "tracking")
            finally:
                self.assertTrue(journal.close())
            task = decision_journal.task_directory(root, "ros_bridge", trace["task_id"], trace["task_started_at_ns"])
            records = [json.loads(line) for path in task.glob("*.jsonl") for line in path.read_text().splitlines()]
            camera, query = [row for row in records if row["event"] == "rpc.completed"]
            self.assertEqual((camera["call_id"], query["call_id"]), ("tool1", "tool1"))
            self.assertNotEqual(camera["rpc_id"], query["rpc_id"])
            self.assertEqual(camera["result"]["jpeg_width"], 640)
            self.assertEqual(camera["image_sources"], ["phone"])
            self.assertEqual((Path(task) / camera["image_paths"][0]).read_bytes(), b"a")
            self.assertEqual(query["request_id"], "r")
            self.assertNotIn("YQ==", str(records))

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
                reply = json.loads(server.encode_response('{"op":"lightnav_navigate","goal_id":"one"}',
                    SimpleNamespace(decision_journal=journal), lidar, None, None))
                self.assertEqual(reply, receipt)
                lidar.request.assert_called_once()

    def test_dispatch_and_encoding_errors_are_logged_without_retries(self):
        for error in (RuntimeError("reply lost"), {"ok": True, "age": float("nan")}):
            journal = Journal()
            handle = Mock(side_effect=error) if isinstance(error, Exception) else Mock(return_value=error)
            reply = json.loads(server.encode_response('{"op":"lightnav_stop","goal_id":"one"}',
                SimpleNamespace(decision_journal=journal), SimpleNamespace(request=handle), None, None))
            handle.assert_called_once()
            self.assertTrue(reply["command_outcome_unknown"])
            self.assertEqual(reply["error"], "bridge_request_failed")
            self.assertEqual(journal.events[-1]["result"], reply)

    def test_image_bytes_stay_out_of_log_and_original_receipt_remains_intact(self):
        journal = Journal()
        pixels = "raw-image-base64"
        receipt = {"ok": True, "jpeg_base64": pixels, "snapshot_id": "snap-one"}
        reply = json.loads(server.encode_response("phone_image",
            SimpleNamespace(decision_journal=journal, phone_frame=lambda: receipt), None, None, None))
        self.assertEqual(reply, receipt)
        self.assertEqual(receipt["jpeg_base64"], pixels)
        self.assertNotIn(pixels, str(journal.events))
        self.assertEqual(journal.events[-1]["result"]["snapshot_id"], "snap-one")
        self.assertTrue(journal.events[-1]["result"]["image_data_omitted"])
    def test_archive_decodes_once_and_journals_only_references(self):
        journal = Journal()
        image = {"source": "phone", "image_index": 0, "mime_type": "image/jpeg"}
        payload = {"op": "archive_information", "observation_id": "image-one", "task_id": "task-one",
                   "arguments": {"private_body": "request-secret"}, "result": {"image_count": 1},
                   "images": [{**image, "data": "pixels" * 10000, "path": "untrusted-path"}]}
        wire = json.dumps(payload)
        wire_bytes = wire.encode("utf-8")
        parsed = []
        decode = server.json.loads

        def count_archive_decodes(data, *args, **kwargs):
            if data == wire or data == wire_bytes:
                parsed.append(data)
            return decode(data, *args, **kwargs)

        archive = SimpleNamespace(enqueue=Mock(return_value={"status": "queued", "record_path": "/task/image.json"}))
        node = SimpleNamespace(decision_journal=journal, information_archive=archive)
        with patch.object(server.json, "loads", side_effect=count_archive_decodes), bridge(node=node) as request:
            self.assertTrue(request(wire)["ok"])
        archive.enqueue.assert_called_once_with(payload)
        self.assertEqual(len(parsed), 1)
        self.assertEqual(journal.events[0]["arguments"], {"op": "archive_information", "observation_id": "image-one",
                                                        "task_id": "task-one", "images": [image]})
        self.assertNotIn("pixels", str(journal.events))
        self.assertNotIn("request-secret", str(journal.events))
        self.assertNotIn("untrusted-path", str(journal.events))
        self.assertEqual(journal.events[-1]["result"]["information_archive"]["record_path"], "/task/image.json")

    def test_capabilities_report_health_without_becoming_a_failure(self):
        for journal, available in ((Journal(), True), (Journal(broken=True), False), (None, False)):
            reply = server.dispatch_request('{"op":"capabilities"}',
                SimpleNamespace(decision_journal=journal), None, None, SimpleNamespace(motion_backend="lightnav"))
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
            cfg = MagicMock(motion_backend="lightnav", ros_domain_id="0")
            with patch("agent_harness.lightnav_ros.LightNavRosBridge"), \
                 patch.object(decision_journal, "DecisionJournal", constructor), \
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
            constructor.assert_called_once_with("ros_bridge", archive_model="ros_bridge")
            node.destroy_node.assert_called_once_with()
            if broken:
                self.assertIsNone(node.decision_journal)
                self.assertEqual(node.decision_journal_error, "OSError")
            else:
                self.assertTrue(journal.closed)
                self.assertEqual([e["event"] for e in journal.events], ["bridge.started", "bridge.stopped"])
if __name__ == "__main__":
    unittest.main()
