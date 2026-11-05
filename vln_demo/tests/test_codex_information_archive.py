"""Tool reads keep their exact pictures and only enqueue observational archives."""
import asyncio
import base64
import copy
import io
import json
from pathlib import Path
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock

from PIL import Image

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.information_archive import InformationArchive
from agent_harness.ros_sensor_bridge import dispatch_request


def picture(source, data="aW1hZ2U=", mime="image/png"):
    return {"source": source, "data": data, "mime_type": mime}


class InformationRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def runtime(self, backend="lidar", response=None, task="task-one"):
        calls = []

        def request(payload, timeout_ms):
            calls.append((copy.deepcopy(payload), timeout_ms))
            if isinstance(payload, dict) and payload.get("op") == "archive_information":
                if isinstance(response, Exception):
                    raise response
                return copy.deepcopy(response) if response is not None else {
                    "ok": True, "information_archive": {"status": "queued",
                    "observation_id": payload["observation_id"], "record_path": "/test/record.json"}}
            return {"ok": True, "map_session_id": "map", "control_epoch": 1,
                    "bridge_session_id": "bridge"}
        return RobotRuntime(backend, request=request, task_id=task), calls

    async def test_mixed_sources_preserve_original_indices_and_metadata(self):
        runtime, calls = self.runtime()
        frames = [picture("map_local"), picture("depth", "ZGVwdGg="), picture("phone_hd", "aGQ=")]
        original = {"ok": True, "observations": [
            {"source": "map_local", "image_indices": [0]},
            {"source": "depth", "image_indices": [1]},
            {"source": "phone_hd", "image_indices": [2], "stamp_ns": 123, "width": 1280}]}
        runtime.observe = AsyncMock(return_value=(original, frames))
        args = {"sources": ["map_local", "depth", "phone_hd"]}
        before_args, before_data, before_frames = map(copy.deepcopy, (args, original, frames))
        result, images = await runtime.call("robot_observe", args)
        self.assertTrue(result["ok"])
        self.assertEqual(result["information_archive"]["status"], "queued")
        self.assertEqual(len(calls), 1)
        payload, timeout = calls[0]
        self.assertEqual(timeout, 800)
        self.assertEqual([f["source"] for f in payload["images"]], ["map_local", "phone_hd"])
        self.assertEqual([f["image_index"] for f in payload["images"]], [0, 2])
        self.assertEqual(payload["result"], before_data)
        self.assertEqual(payload["arguments"], before_args)
        self.assertEqual(payload["task_id"], "task-one")
        self.assertGreater(payload["requested_ns"], 0)
        self.assertGreaterEqual(payload["returned_ns"], payload["requested_ns"])
        self.assertEqual((args, original, frames, images), (before_args, before_data, before_frames, before_frames))
        runtime.observe.assert_awaited_once_with(**args)

    async def test_partial_read_failure_still_archives_returned_phone_picture(self):
        runtime, calls = self.runtime()
        runtime.observe = AsyncMock(return_value=({"ok": False, "observations": [
            {"source": "phone", "ok": True, "image_indices": [0]},
            {"source": "route_map", "ok": False, "error": "timeout", "image_indices": []}]},
            [picture("phone")]))
        result, frames = await runtime.call("robot_observe", {"sources": ["phone", "route_map"]})
        self.assertFalse(result["ok"])
        self.assertEqual(len(frames), 1)
        self.assertEqual(calls[0][0]["result"]["observations"][1]["error"], "timeout")
        self.assertEqual(result["information_archive"]["status"], "queued")

    async def test_no_images_or_unrelated_images_do_not_enqueue(self):
        for frames in ([], [picture("depth")], [picture("color")]):
            runtime, calls = self.runtime()
            runtime.observe = AsyncMock(return_value=({"ok": True}, frames))
            data, returned = await runtime.call("robot_observe", {"sources": ["depth"]})
            self.assertNotIn("information_archive", data)
            self.assertEqual(returned, frames)
            self.assertEqual(calls, [])

    async def test_overview_is_returned_without_archival_rpc(self):
        runtime, calls = self.runtime()
        frames = [picture("map_overview")]
        original = {"ok": True, "observations": [{"source": "map_overview", "image_indices": [0]}]}
        runtime.observe = AsyncMock(return_value=(original, frames))
        result, returned = await runtime.call("robot_observe", {"sources": ["map_overview"]})
        self.assertEqual(returned, frames)
        self.assertEqual(result["observations"], original["observations"])
        self.assertNotIn("information_archive", result)
        self.assertEqual(calls, [])

    async def test_errors_do_not_replace_the_original_read_or_its_image(self):
        cases = [
            ({"ok": False, "error": "unknown request"}, "error", "information_archive_unsupported"),
            ({"ok": False, "error": "bridge_unavailable"}, "error", "bridge_unavailable"),
            ({"ok": False, "information_archive": {"status": "dropped", "error": "queue_full"}}, "dropped", "queue_full"),
            (RuntimeError("broken archive link"), "error", "bridge_exception"),
        ]
        for response, status, error in cases:
            with self.subTest(error=error):
                runtime, calls = self.runtime(response=response)
                sources = ["phone", "map_local", "map_overview"]
                frames = [picture(source) for source in sources]
                runtime.observe = AsyncMock(return_value=({"ok": True, "marker": 7}, frames))
                data, images = await runtime.call("robot_observe", {"sources": sources})
                self.assertTrue(data["ok"])
                self.assertEqual(data["marker"], 7)
                self.assertEqual(images, frames)
                self.assertEqual(data["information_archive"]["status"], status)
                self.assertEqual(data["information_archive"]["error"], error)
                self.assertEqual(len(calls), 1)

    async def test_enqueue_ack_wait_is_bounded_without_retrying_observation(self):
        runtime, calls = self.runtime()
        runtime.observe = AsyncMock(return_value=({"ok": True}, [picture("phone")]))
        async def stalled_archive(*args):
            await asyncio.sleep(5)
        runtime.rpc = AsyncMock(side_effect=stalled_archive)
        loop = asyncio.get_running_loop()
        started = loop.time()
        data, images = await runtime.call("robot_observe", {"sources": ["phone"]})
        self.assertLess(loop.time() - started, 1.5)
        self.assertTrue(data["ok"])
        self.assertEqual(images, [picture("phone")])
        self.assertEqual(data["information_archive"]["exception"], "TimeoutError")
        self.assertTrue(data["information_archive"]["observation_id"])
        runtime.rpc.assert_awaited_once()
        runtime.observe.assert_awaited_once()

    async def test_each_call_gets_new_identity_but_task_survives_export(self):
        for backend in ("lidar", "direct"):
            runtime, calls = self.runtime(backend=backend)
            runtime.observe = AsyncMock(return_value=({"ok": True}, [picture("phone")]))
            for _ in range(2):
                await runtime.call("robot_observe", {"sources": ["phone"]})
            first, second = [call[0] for call in calls]
            self.assertNotEqual(first["observation_id"], second["observation_id"])
            self.assertEqual(first["images"], second["images"])
            restored = RobotRuntime(backend, request=runtime.request, saved=runtime.export(), task_id="ignored")
            restored.owner = "rotated-owner"
            restored.observe = AsyncMock(return_value=({"ok": True}, [picture("phone")]))
            await restored.call("robot_observe", {"sources": ["phone"]})
            self.assertEqual(calls[-1][0]["task_id"], "task-one")
            self.assertEqual(calls[-1][0]["owner_id"], "rotated-owner")

    async def test_map_adjustment_archives_exact_returned_screenshot_without_reread(self):
        runtime, calls = self.runtime()
        reader = SimpleNamespace(adjust=AsyncMock(return_value=(
            {"ok": True, "source": "route_screen", "map_viewport": {"request_id": "view-1"}},
            [picture("route_screen", "c2NyZWVu")])), read=AsyncMock())
        runtime.route_screen = reader
        args = {"request_id": "view-1", "source": "route_screen", "zoom": 2}
        result, images = await runtime.call("set_phone_navigation_view", args)
        self.assertTrue(result["ok"])
        self.assertEqual(images, [picture("route_screen", "c2NyZWVu")])
        reader.adjust.assert_awaited_once_with(args)
        reader.read.assert_not_awaited()
        self.assertEqual(calls[0][0]["tool"], "set_phone_navigation_view")
        self.assertEqual(calls[0][0]["arguments"], args)

    async def test_actual_phone_read_is_not_repeated_to_obtain_archive(self):
        calls = []
        def request(payload, timeout_ms):
            calls.append(copy.deepcopy(payload))
            if payload == "phone_image":
                return {"ok": True, "fresh": True, "jpeg_base64": "cGhvbmU=", "stamp_ns": 999}
            if isinstance(payload, dict) and payload.get("op") == "archive_information":
                return {"ok": True, "information_archive": {"status": "queued"}}
            return {"ok": True, "map_session_id": "map", "control_epoch": 0}
        runtime = RobotRuntime(request=request)
        data, frames = await runtime.call("robot_observe", {"sources": ["phone"]})
        self.assertEqual(calls.count("phone_image"), 1)
        self.assertEqual([p["op"] for p in calls if isinstance(p, dict)], ["lidar_state", "archive_information"])
        self.assertEqual(frames[0]["data"], "cGhvbmU=")
        self.assertEqual(data["observations"][0]["stamp_ns"], 999)

    async def test_radar_reads_save_only_local_images_beside_phone_images(self):
        encoded = {}
        for source, color in (("phone", "red"), ("local", "green"), ("overview", "blue")):
            raw = io.BytesIO()
            Image.new("RGB", (17, 11), color).save(raw, format="PNG")
            encoded[source] = base64.b64encode(raw.getvalue()).decode("ascii")
        geometry = {"width": 17, "height": 11, "plot_rect": [1, 1, 16, 10],
                    "xmin": -8, "xmax": 8, "ymin": -8, "ymax": 8}
        calls = []
        with tempfile.TemporaryDirectory() as directory:
            archive = InformationArchive(directory)
            try:
                def request(payload, timeout_ms):
                    calls.append(copy.deepcopy(payload))
                    if payload == "phone_image":
                        return {"ok": True, "fresh": True, "jpeg_base64": encoded["phone"], "mime_type": "image/png"}
                    if payload["op"] == "observe_lidar":
                        return {"ok": True, "fresh": True, "map_session_id": "map-one", "control_epoch": 2,
                                "snapshot_id": "snapshot-one", "observation_stamp_ns": 123,
                                "image_base64": encoded[payload["view"]], "views": {payload["view"]: geometry}}
                    return dispatch_request(json.dumps(payload), SimpleNamespace(information_archive=archive),
                                            None, None, SimpleNamespace(motion_backend="lidar"))

                runtime = RobotRuntime(request=request, task_id="same-task")
                results = []
                for sources in (["phone", "map_overview", "map_local"], ["map_local"]):
                    data, frames = await runtime.call("robot_observe", {"sources": sources})
                    self.assertTrue(data["ok"])
                    self.assertEqual([frame["source"] for frame in frames], sources)
                    self.assertEqual(data["information_archive"]["status"], "queued")
                    results.append((data, frames))
            finally:
                await asyncio.to_thread(archive.close)

            paths = []
            for data, frames in results:
                saved = archive.lookup(data["information_archive"]["observation_id"])
                self.assertEqual(saved["status"], "saved")
                record = json.loads(Path(saved["record_path"]).read_text())
                self.assertEqual(record["result"]["observations"], data["observations"])
                self.assertEqual(len(saved["images"]), sum(frame["source"] != "map_overview" for frame in frames))
                for image in saved["images"]:
                    index = image["image_index"]
                    frame = frames[index]
                    self.assertNotEqual(frame["source"], "map_overview")
                    path = Path(image["path"])
                    paths.append(path)
                    self.assertEqual(path.read_bytes(), base64.b64decode(frame["data"]))
                    self.assertEqual((image["source"], image["image_index"]), (frame["source"], index))
                    if frame["source"].startswith("map_"):
                        observation = record["result"]["observations"][index]
                        self.assertEqual(observation["geometry"], geometry)
                        self.assertEqual(observation["map_session_id"], "map-one")
                        self.assertTrue(observation["observation_token"])
            self.assertEqual(len(paths), 3)
            self.assertEqual(len(set(paths)), 3)
            self.assertFalse(list(Path(directory).rglob("*map_overview*")))
            self.assertEqual(len({path.parent for path in paths}), 1)
            self.assertEqual(paths[0].parent.name, "提取信息")
            self.assertEqual(calls.count("phone_image"), 1)
            self.assertCountEqual([p["view"] for p in calls if isinstance(p, dict) and p["op"] == "observe_lidar"],
                                  ["local", "overview", "local"])
            self.assertEqual(len(calls), 6)  # Four sensor reads and one enqueue per tool call.

    async def test_radar_without_returned_image_never_enqueues_archive(self):
        for source in ("map_local", "map_overview"):
            for reply in ({"ok": True}, {"ok": False, "image_base64": "aW1hZ2U="}):
                with self.subTest(source=source, reply=reply):
                    calls = []
                    def request(payload, timeout_ms):
                        calls.append(payload)
                        return copy.deepcopy(reply)
                    runtime = RobotRuntime(request=request)
                    data, frames = await runtime.call("robot_observe", {"sources": [source]})
                    self.assertEqual(frames, [])
                    self.assertNotIn("information_archive", data)
                    self.assertEqual([p["op"] for p in calls], ["observe_lidar"])

    async def test_transport_mutation_does_not_mutate_model_result(self):
        def request(payload, timeout_ms):
            payload["arguments"].clear()
            payload["images"][0]["data"] = "changed"
            payload["result"]["observations"].clear()
            return {"ok": True, "information_archive": {"status": "queued"}}
        runtime = RobotRuntime(request=request)
        frames = [picture("phone")]
        original = {"ok": True, "observations": [{"source": "phone", "image_indices": [0]}]}
        args = {"sources": ["phone"]}
        runtime.observe = AsyncMock(return_value=(original, frames))
        result, images = await runtime.call("robot_observe", args)
        self.assertEqual(images, [picture("phone")])
        self.assertEqual(args, {"sources": ["phone"]})
        self.assertEqual(result["observations"], original["observations"])
        self.assertEqual(len(original["observations"]), 1)

    async def test_invalid_tool_arguments_never_archive(self):
        runtime, calls = self.runtime()
        data, frames = await runtime.call("robot_observe", {"sources": ["invented"]})
        self.assertFalse(data["ok"])
        self.assertEqual(frames, [])
        self.assertEqual(calls, [])


if __name__ == "__main__":
    unittest.main()
