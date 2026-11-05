"""Internal archival RPCs stay observational and off the serial motion lane."""
from concurrent.futures import ThreadPoolExecutor
import json
import sys
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

from agent_harness import ros_sensor_bridge as server
from test_codex_bridge_resilience import bridge


class InformationBridgeTests(unittest.TestCase):
    def test_receipt_routes_to_archive_without_any_sensor_or_motion_call(self):
        payload = {"op": "archive_information", "observation_id": "one", "images": []}
        archive = SimpleNamespace(enqueue=Mock(return_value={"status": "queued", "observation_id": "one"}))
        node = SimpleNamespace(information_archive=archive)
        lidar, pocket = Mock(), Mock()
        result = server.dispatch_request(json.dumps(payload), node, lidar, pocket,
                                         SimpleNamespace(motion_backend="lidar"))
        self.assertTrue(result["ok"])
        archive.enqueue.assert_called_once_with(payload)
        lidar.request.assert_not_called()
        pocket.set_control.assert_not_called()
        self.assertTrue(server.is_cache_read(json.dumps(payload)))
        self.assertNotIn("archive_information", server.MOTION_WRITES)

    def test_unavailable_failed_and_full_archives_are_explicit_read_errors(self):
        for node, expected in [
                (SimpleNamespace(), "information_archive_unavailable"),
                (SimpleNamespace(information_archive=None, information_archive_error="PermissionError"), "information_archive_unavailable"),
                (SimpleNamespace(information_archive=SimpleNamespace(enqueue=Mock(side_effect=OSError("disk")))), "information_archive_enqueue_failed"),
                (SimpleNamespace(information_archive=SimpleNamespace(enqueue=Mock(return_value={"status": "dropped", "error": "queue_full"}))), "queue_full")]:
            response = json.loads(server.encode_response('{"op":"archive_information"}', node, None, None,
                                                         SimpleNamespace(motion_backend="direct")))
            self.assertFalse(response["ok"])
            self.assertEqual(response["information_archive"]["error"], expected)
            self.assertNotIn("command_outcome_unknown", response)

    def test_excluded_overview_is_a_successful_skip(self):
        description = {"status": "skipped", "reason": "overview_not_archived", "observation_id": "one"}
        node = SimpleNamespace(information_archive=SimpleNamespace(enqueue=Mock(return_value=description)))
        response = server.dispatch_request('{"op":"archive_information"}', node, None, None,
                                           SimpleNamespace(motion_backend="lidar"))
        self.assertTrue(response["ok"])
        self.assertEqual(response["information_archive"], description)

    def test_capabilities_are_independent_of_motion_backend(self):
        for backend in ("direct", "lidar"):
            cfg = SimpleNamespace(motion_backend=backend)
            for archive in (None, object()):
                response = server.dispatch_request('{"op":"capabilities"}',
                    SimpleNamespace(information_archive=archive), None, None, cfg)
                self.assertEqual(response["information_archive"], archive is not None)
                self.assertEqual(response["motion_backend"], backend)

    def test_serial_motion_does_not_block_archive_enqueue_ack(self):
        started, release = threading.Event(), threading.Event()
        calls = []
        def handle(payload):
            calls.append(payload)
            started.set()
            if not release.wait(3):
                raise RuntimeError("test motion was not released")
            return {"ok": True, "accepted": True}
        archive = SimpleNamespace(enqueue=Mock(return_value={"status": "queued"}))
        with bridge(node=SimpleNamespace(information_archive=archive),
                    lidar=SimpleNamespace(request=handle)) as request:
            with ThreadPoolExecutor(max_workers=1) as clients:
                motion = clients.submit(request, {"op": "set_lidar_goal"}, 4000)
                try:
                    self.assertTrue(started.wait(1))
                    receipt = request({"op": "archive_information", "observation_id": "one"}, 800)
                    self.assertEqual(receipt["information_archive"]["status"], "queued")
                    self.assertFalse(motion.done())
                finally:
                    release.set()
                self.assertTrue(motion.result(timeout=2)["accepted"])
        self.assertEqual(len(calls), 1)

    def test_direct_bridge_initializes_and_closes_archive_even_on_interrupt(self):
        for initialization_error in (False, True):
            with self.subTest(initialization_error=initialization_error):
                archive = SimpleNamespace(close=Mock())
                constructor = Mock(side_effect=OSError("archive unavailable")) if initialization_error else Mock(return_value=archive)
                module = SimpleNamespace(InformationArchive=constructor)
                node = MagicMock()
                cfg = MagicMock(motion_backend="direct", ros_domain_id="0")
                with patch.dict(sys.modules, {"agent_harness.information_archive": module}), \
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
                constructor.assert_called_once_with()
                if initialization_error:
                    self.assertIsNone(node.information_archive)
                    self.assertEqual(node.information_archive_error, "OSError")
                    archive.close.assert_not_called()
                else:
                    self.assertIs(node.information_archive, archive)
                    archive.close.assert_called_once_with()
                node.shutdown_gate.assert_called_once_with()
                node.destroy_node.assert_called_once_with()


if __name__ == "__main__":
    unittest.main()
