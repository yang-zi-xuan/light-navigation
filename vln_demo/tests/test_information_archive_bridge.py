"""Internal archival RPCs stay observational and off the serial motion lane."""
from concurrent.futures import ThreadPoolExecutor
import base64
import copy
import json
from pathlib import Path
import sys
import tempfile
import time
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import MagicMock, Mock, patch

from agent_harness import ros_sensor_bridge as server
from agent_harness.information_archive import InformationArchive
from agent_harness.lidar_goal_archive import LidarGoalArchive
from test_codex_bridge_resilience import bridge
from test_lidar_goal_archive import cropped_snapshot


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


class FullSourceInformationBridgeTests(unittest.IsolatedAsyncioTestCase):
    async def observe_and_archive(self, *, evict=False, mismatched_session=False):
        with tempfile.TemporaryDirectory() as directory:
            information = InformationArchive(directory)
            cached = LidarGoalArchive(directory)
            self.addCleanup(information.close)
            self.addCleanup(cached.close)
            frozen = cropped_snapshot()
            cached.update_snapshot(frozen)
            node = SimpleNamespace(information_archive=information)
            lidar = SimpleNamespace(archive=cached)

            # Replay a historical bridge archive payload directly. The model
            # observation tool no longer offers radar images, but existing
            # same-frame crop/full archival contracts remain supported.
            observed = {"source": "map_fused", "ok": True, "fresh": True,
                        "snapshot_id": frozen["snapshot_id"],
                        "map_session_id": "other-session" if mismatched_session else frozen["map_session_id"],
                        "geometry": copy.deepcopy(frozen["views"]["fused"]), "image_indices": [0]}
            frames = [{"source": "map_fused", "image_index": 0, "mime_type": "image/png",
                       "data": frozen["images"]["fused"]}]
            stamp = time.time_ns()
            payload = {"op": "archive_information", "observation_id": "historical-crop",
                       "task_id": "read-only-crop", "owner_id": "historical-owner",
                       "tool": "robot_observe", "arguments": {"sources": ["map_fused"]},
                       "result": {"ok": True, "observations": [observed]},
                       "requested_ns": stamp, "returned_ns": stamp, "images": frames}
            if evict:
                # Reuse immutable source strings; only identity changes.
                for index in range(129):
                    cached.update_snapshot({**frozen, "snapshot_id": "later-" + str(index)})
            result = server.dispatch_request(json.dumps(payload), node, lidar, None,
                                             SimpleNamespace(motion_backend="lidar"))
            self.assertTrue(result["ok"], result)
            self.assertEqual(frames[0]["data"], frozen["images"]["fused"])
            self.assertEqual(len(frames), 1)
            information.close()
            saved = information.lookup(result["information_archive"]["observation_id"])
            self.assertEqual(Path(saved["images"][0]["path"]).read_bytes(), base64.b64decode(frames[0]["data"]))
            full = saved["full_source_images"][0]
            record = json.loads(Path(saved["record_path"]).read_text())
            self.assertNotIn("data", full)
            self.assertNotIn("geometry", full)
            self.assertNotIn("view_geometry", full)
            self.assertNotIn("view_geometry", json.dumps(result))
            self.assertNotIn("background_rgb", json.dumps(result))
            self.assertNotIn(frozen["images"]["fused_full"], json.dumps(result))
            if evict or mismatched_session:
                self.assertEqual(saved["status"], "partial")
                self.assertEqual(full["status"], "error")
                self.assertEqual(full["error"], "full_source_snapshot_unavailable" if evict else "full_source_map_session_mismatch")
                self.assertFalse(Path(full["path"]).exists())
            else:
                self.assertEqual(saved["status"], "saved")
                self.assertEqual(full["status"], "saved")
                self.assertEqual(Path(full["path"]).read_bytes(), base64.b64decode(frozen["images"]["fused_full"]))
                self.assertEqual(record["full_source_images"][0]["geometry"], frozen["views"]["fused_full"])
                self.assertEqual(record["full_source_images"][0]["view_geometry"], frozen["views"]["fused"])
                self.assertEqual(record["full_source_images"][0]["view_geometry"]["view_transform"]["background_rgb"],
                                 [45, 51, 59])
                self.assertEqual(record["full_source_images"][0]["source_snapshot_id"], frozen["snapshot_id"])
                self.assertEqual(record["full_source_images"][0]["map_session_id"], frozen["map_session_id"])
            self.assertNotIn('"data":', Path(saved["record_path"]).read_text())

    async def test_historical_archive_preserves_crop_and_full_without_returning_extra_image(self):
        await self.observe_and_archive()

    async def test_expired_full_snapshot_keeps_model_image_and_reports_partial(self):
        await self.observe_and_archive(evict=True)

    async def test_mismatched_session_never_attaches_full_source(self):
        await self.observe_and_archive(mismatched_session=True)


if __name__ == "__main__":
    unittest.main()
