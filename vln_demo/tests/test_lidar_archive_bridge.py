"""Archive hooks observe actual dispatches without changing motion outcomes."""
from concurrent.futures import Future
import base64
import io
import json
from pathlib import Path
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from PIL import Image

from agent_harness.lidar_ros import LidarRosBridge
from agent_harness.lidar_goal_archive import LidarGoalArchive
from agent_harness.codex_runtime import RobotRuntime
from test_codex_bridge_resilience import bridge as rpc_bridge
from test_lidar_grid import bridge_fixture, grid_message, cloud_message


class Request:
    def get_fields_and_field_types(self):
        return {name: "test" for name in (
            "x", "y", "goal_id", "owner_id", "request_id", "waypoint_id",
            "operation", "clear_intermediates", "reason")}


def bridge(receipt=None):
    value = bridge_fixture()
    value.state_cache["map_session_id"] = "actual-map"
    value.archive = Mock()
    value.archive.enqueue.return_value = {"status": "queued", "record_path": "/task/point.json"}
    future = Future()
    future.set_result(SimpleNamespace(result_json=json.dumps(
        receipt if receipt is not None else {"ok": True, "accepted": True, "map_session_id": ""})))
    client = Mock()
    client.wait_for_service.return_value = True
    client.call_async.return_value = future
    value.clients = {op: (client, SimpleNamespace(Request=Request)) for op in (
        "set_lidar_goal", "manage_lidar_queue_v2", "query_lidar_goal", "cancel_lidar_goal")}
    return value, client


class ArchiveBridgeTests(unittest.TestCase):
    def test_record_only_after_dispatch_and_keep_metadata_out_of_ros_request(self):
        value, client = bridge()
        payload = {"op": "set_lidar_goal", "goal_id": "wire-1", "x": 4., "y": 8.,
                   "archive_context": {"task_id": "library", "request_id": "door", "tool": "robot_goal"}}

        def enqueue(actual, result, **context):
            client.call_async.assert_called_once()
            self.assertEqual(actual, payload)
            self.assertTrue(result["accepted"])
            self.assertEqual(context["map_session_id"], "actual-map")
            self.assertGreater(context["submitted_ns"], 0)
            return {"status": "queued"}

        value.archive.enqueue.side_effect = enqueue
        result = value.request(payload)
        self.assertTrue(result["accepted"])
        self.assertEqual(result["radar_archive"]["status"], "queued")
        sent = client.call_async.call_args[0][0]
        self.assertEqual((sent.x, sent.y), (4., 8.))
        self.assertFalse(hasattr(sent, "archive_context"))
        self.assertEqual(result["map_session_id"], "", "archive must not rewrite the motion receipt")

    def test_waiting_waypoint_and_retained_final_are_both_recorded(self):
        for operation in (1, 2, 5):
            value, _ = bridge({"ok": True, "accepted": True, "status": "queued",
                               "waypoint_queue": {"intermediates": [{"id": "A"}]}})
            payload = {"op": "manage_lidar_queue_v2", "request_id": "wire", "operation": operation,
                       "waypoint_id": "A", "clear_intermediates": False, "x": 8., "y": 2.}
            result = value.request(payload)
            self.assertTrue(result["accepted"])
            value.archive.enqueue.assert_called_once()
            self.assertFalse(value.archive.enqueue.call_args[0][0]["clear_intermediates"])

    def test_rejected_or_unknown_dispatch_is_recorded_without_changing_outcome(self):
        for receipt in ({"ok": False, "accepted": False, "error": "manual_takeover"},
                        {"ok": False, "error": "navigation_service_timeout"}):
            value, client = bridge(receipt)
            result = value.request({"op": "set_lidar_goal", "goal_id": "wire", "x": 1., "y": 2.})
            self.assertEqual({k: v for k, v in result.items() if k != "radar_archive"}, receipt)
            value.archive.enqueue.assert_called_once()
            client.call_async.assert_called_once()

    def test_archive_exception_never_changes_accepted_result_or_resends(self):
        value, client = bridge()
        value.archive.enqueue.side_effect = OSError("disk full")
        result = value.request({"op": "set_lidar_goal", "goal_id": "wire", "x": 1., "y": 2.})
        self.assertTrue(result["accepted"])
        self.assertTrue(result["ok"])
        self.assertEqual(result["radar_archive"]["status"], "error")
        client.call_async.assert_called_once()

    def test_unsent_request_and_non_point_mutations_do_not_record(self):
        value, client = bridge()
        client.wait_for_service.return_value = False
        self.assertFalse(value.request({"op": "set_lidar_goal", "x": 1., "y": 2.})["dispatched"])
        value.archive.enqueue.assert_not_called()
        client.call_async.assert_not_called()
        client.wait_for_service.return_value = True
        value.request({"op": "manage_lidar_queue_v2", "operation": 3})
        value.request({"op": "cancel_lidar_goal"})
        value.archive.enqueue.assert_not_called()

    def test_query_reads_archive_status_without_enqueuing(self):
        value, client = bridge({"ok": True, "found": True, "status": "tracking"})
        value.archive.lookup.return_value = {"status": "saved", "image_path": "/task/point.png"}
        result = value.request({"op": "query_lidar_goal", "goal_id": "wire"})
        self.assertEqual(result["radar_archive"]["status"], "saved")
        value.archive.lookup.assert_called_once_with("wire")
        value.archive.enqueue.assert_not_called()
        client.call_async.assert_called_once()

    def test_bad_archive_callback_cannot_interrupt_live_fused_read(self):
        value = bridge_fixture()
        value.archive = Mock()
        value.archive.update_snapshot.side_effect = RuntimeError("recording problem")
        value.update_esdf(grid_message())
        value.update_obstacles(cloud_message())
        observed = value.observe(True, "fused")
        self.assertTrue(observed["ok"])
        self.assertEqual(observed["image_base64"], value.snapshot_cache["images"]["fused"])
        value.archive.update_snapshot.assert_called_once_with(value.snapshot_cache)


class ArchiveAcrossCallsTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_rpc_archive_survives_short_lived_runtime_without_resending(self):
        value, client = bridge()
        with tempfile.TemporaryDirectory() as directory:
            archive = LidarGoalArchive(directory)
            value.archive = archive
            try:
                with rpc_bridge(lidar=value) as request:
                    runtime = RobotRuntime(request=request, task_id="library")
                    value.received["state"] = time.monotonic()
                    value.state_cache["observation_stamp_ns"] = time.time_ns()
                    value.state_cache["pose"] = {"x": 0.0, "y": 0.0, "yaw": 0.0}
                    value.state_cache["pose_stamp_ns"] = time.time_ns()
                    value.update_esdf(grid_message(width=101, height=101, cells=[1] * 10201, x=-5.05, y=-5.05))
                    value.update_obstacles(cloud_message(points=((-5.0, 5.0),)))
                    # Build historical decision evidence inside the bridge;
                    # public model observations no longer expose radar images.
                    observed = value.observe(True, "fused")
                    runtime.bind(observed, view="fused")
                    frames = [{"data": observed["image_base64"]}]
                    self.assertTrue(observed["ok"])
                    source_snapshot_id = observed["snapshot_id"]
                    geometry = observed["views"]["fused"]
                    self.assertTrue(geometry["robot_marker"]["drawn"])
                    result, _ = await runtime.call("robot_add_waypoint", {
                        "request_id": "door", "waypoint_id": "door", "x": 2, "y": 3,
                        "reason": "offline test"})
                    self.assertTrue(result["accepted"])
                    self.assertEqual(result["radar_archive"]["status"], "queued")
                    saved = runtime.export()
                    await runtime.close(cancel=False)
                    value.update_esdf(grid_message(cells=[91] * 6))
                    value.update_obstacles(cloud_message())
                    value.observe(True, "fused")
                    archive.close()
                    completed = archive.lookup(result["command_id"])
                    self.assertEqual(completed["status"], "saved", completed)
                    self.assertTrue(Path(completed["image_path"]).is_file())
                    self.assertEqual(Path(completed["source_image_path"]).read_bytes(),
                                     base64.b64decode(frames[0]["data"]))
                    with Image.open(io.BytesIO(base64.b64decode(frames[0]["data"]))) as picture:
                        self.assertEqual(picture.getpixel((0, 0)), (230, 81, 0))
                        self.assertEqual(picture.getpixel((50, 50)), (68, 156, 255))
                    record = json.loads(Path(completed["record_path"]).read_text())
                    self.assertEqual(record["overlay"]["view"], "fused")
                    self.assertEqual(record["snapshot"]["source_stamps_ns"],
                                     observed["source_stamps_ns"])
                    self.assertEqual(record["source_snapshot_id"], source_snapshot_id)
                    self.assertEqual(record["decision_start"]["x"], 0.0)
                    self.assertEqual(record["snapshot"]["views"]["fused"]["robot_marker"], geometry["robot_marker"])
                    restored = RobotRuntime(request=request, saved=saved)
                    replay, _ = await restored.call("robot_add_waypoint", {
                        "request_id": "door", "waypoint_id": "door", "x": 2, "y": 3,
                        "reason": "offline test"})
                    self.assertTrue(replay["replayed"])
                    client.call_async.assert_called_once()
                    self.assertEqual(len(list(Path(directory).rglob("*.json"))), 1)
            finally:
                archive.close()


if __name__ == "__main__":
    unittest.main()
