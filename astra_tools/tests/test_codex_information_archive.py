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
from unittest.mock import AsyncMock, patch

from PIL import Image

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue
from agent_harness.decision_journal import DecisionJournal, task_directory
from agent_harness.information_archive import InformationArchive
from agent_harness.ros_sensor_bridge import dispatch_request


def picture(source, data="aW1hZ2U=", mime="image/png"):
    return {"source": source, "data": data, "mime_type": mime}


class InformationRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        # Exercise Pocket 4 archives independently of environment overrides.
        self.tool_patch = patch('agent_harness.codex_tools.TOOLS', catalogue('pocket4')[1])
        self.tool_patch.start()
        self.addCleanup(self.tool_patch.stop)

    def runtime(self, backend="lightnav", response=None, task="task-one"):
        calls = []

        def request(payload, timeout_ms):
            calls.append((copy.deepcopy(payload), timeout_ms))
            if isinstance(payload, dict) and payload.get("op") == "archive_information":
                if isinstance(response, Exception):
                    raise response
                return copy.deepcopy(response) if response is not None else {
                    "ok": True, "information_archive": {"status": "queued",
                    "observation_id": payload["observation_id"], "record_path": "/test/record.json"}}
            return {"ok": True, "execution_mode": "lidar_closed_loop"}
        return RobotRuntime(backend, request=request, task_id=task), calls

    async def test_mixed_sources_preserve_original_indices_and_metadata(self):
        runtime, calls = self.runtime()
        frames = [picture("phone"), picture("depth", "ZGVwdGg="), picture("phone_hd", "aGQ=")]
        original = {"ok": True, "observations": [
            {"source": "phone", "image_indices": [0]},
            {"source": "depth", "image_indices": [1]},
            {"source": "phone_hd", "image_indices": [2], "stamp_ns": 123, "width": 1280}]}
        runtime.observe = AsyncMock(return_value=(original, frames))
        args = {"sources": ["phone", "depth", "phone_hd"]}
        before_args, before_data, before_frames = map(copy.deepcopy, (args, original, frames))
        result, images = await runtime.call("navigation_observe", args)
        self.assertTrue(result["ok"])
        self.assertEqual(result["information_archive"]["status"], "queued")
        self.assertEqual(len(calls), 1)
        payload, timeout = calls[0]
        self.assertEqual(payload["tool"], "navigation_observe")
        self.assertEqual(timeout, 800)
        self.assertEqual([f["source"] for f in payload["images"]], ["phone", "depth", "phone_hd"])
        self.assertEqual([f["image_index"] for f in payload["images"]], [0, 1, 2])
        self.assertEqual(payload["result"], before_data)
        self.assertEqual(payload["arguments"], before_args)
        self.assertEqual(payload["task_id"], "task-one")
        self.assertEqual(payload["task_started_at_ns"], runtime.task_started_at_ns)
        self.assertEqual(payload["archive_model"], "codex")
        self.assertTrue(payload["call_id"])
        self.assertGreater(payload["requested_ns"], 0)
        self.assertGreaterEqual(payload["returned_ns"], payload["requested_ns"])
        self.assertEqual((args, original, frames, images), (before_args, before_data, before_frames, before_frames))
        runtime.observe.assert_awaited_once_with(**args)

    async def test_partial_read_failure_still_archives_returned_phone_picture(self):
        runtime, calls = self.runtime()
        runtime.observe = AsyncMock(return_value=({"ok": False, "observations": [
            {"source": "phone", "ok": True, "image_indices": [0]},
            {"source": "color", "ok": False, "error": "timeout", "image_indices": []}]},
            [picture("phone")]))
        result, frames = await runtime.call("navigation_observe", {"sources": ["phone", "color"]})
        self.assertFalse(result["ok"])
        self.assertEqual(len(frames), 1)
        self.assertEqual(calls[0][0]["result"]["observations"][1]["error"], "timeout")
        self.assertEqual(result["information_archive"]["status"], "queued")

    async def test_no_images_or_unsupported_format_do_not_enqueue(self):
        for frames in ([], [picture("color", mime="image/gif")]):
            runtime, calls = self.runtime()
            runtime.observe = AsyncMock(return_value=({"ok": True}, frames))
            data, returned = await runtime.call("navigation_observe", {"sources": ["depth"]})
            self.assertNotIn("information_archive", data)
            self.assertEqual(returned, frames)
            self.assertEqual(calls, [])

    async def test_retired_map_sources_are_rejected_before_reading_or_archiving(self):
        for source in ("map_local", "map_overview", "map_grid", "gps", "pocket3", "pocket3_hd"):
            runtime, calls = self.runtime()
            runtime.observe = AsyncMock()
            result, frames = await runtime.call("navigation_observe", {"sources": [source]})
            self.assertFalse(result["ok"])
            self.assertEqual(frames, [])
            runtime.observe.assert_not_awaited()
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
                sources = ["phone", "phone_hd"]
                frames = [picture(source) for source in sources]
                runtime.observe = AsyncMock(return_value=({"ok": True, "marker": 7}, frames))
                data, images = await runtime.call("navigation_observe", {"sources": sources})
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
        data, images = await runtime.call("navigation_observe", {"sources": ["phone"]})
        self.assertLess(loop.time() - started, 1.5)
        self.assertTrue(data["ok"])
        self.assertEqual(images, [picture("phone")])
        self.assertEqual(data["information_archive"]["exception"], "TimeoutError")
        self.assertTrue(data["information_archive"]["observation_id"])
        runtime.rpc.assert_awaited_once()
        runtime.observe.assert_awaited_once()

    async def test_each_call_gets_new_identity_but_task_survives_export(self):
        for backend in ("lightnav",):
            runtime, calls = self.runtime(backend=backend)
            runtime.observe = AsyncMock(return_value=({"ok": True}, [picture("phone")]))
            for _ in range(2):
                await runtime.call("navigation_observe", {"sources": ["phone"]})
            first, second = [call[0] for call in calls]
            self.assertNotEqual(first["observation_id"], second["observation_id"])
            self.assertEqual(first["images"], second["images"])
            restored = RobotRuntime(backend, request=runtime.request, saved=runtime.export(), task_id="ignored")
            restored.owner = "rotated-owner"
            restored.observe = AsyncMock(return_value=({"ok": True}, [picture("phone")]))
            await restored.call("navigation_observe", {"sources": ["phone"]})
            self.assertEqual(calls[-1][0]["task_id"], "task-one")
            self.assertEqual(calls[-1][0]["task_started_at_ns"], first["task_started_at_ns"])
            self.assertEqual(calls[-1][0]["owner_id"], "rotated-owner")


    async def test_actual_phone_read_is_not_repeated_to_obtain_archive(self):
        calls = []
        def request(payload, timeout_ms):
            calls.append(copy.deepcopy(payload))
            if payload["op"] == "phone_image":
                return {"ok": True, "fresh": True, "jpeg_base64": "cGhvbmU=", "stamp_ns": 999}
            if isinstance(payload, dict) and payload.get("op") == "archive_information":
                return {"ok": True, "information_archive": {"status": "queued"}}
            return {"ok": True, "execution_mode": "lidar_closed_loop"}
        runtime = RobotRuntime(request=request)
        data, frames = await runtime.call("navigation_observe", {"sources": ["phone"]})
        self.assertEqual([p["op"] for p in calls], ["phone_image", "archive_information"])
        self.assertEqual(calls[0]["call_id"], calls[1]["call_id"])
        self.assertEqual(frames[0]["data"], "cGhvbmU=")
        self.assertEqual(data["observations"][0]["stamp_ns"], 999)

    async def test_old_bridge_camera_protocol_falls_back_after_unsupported_response(self):
        requests = []

        def request(payload, _timeout):
            requests.append(payload)
            if isinstance(payload, dict):
                return {"ok": False, "error": "unknown request"}
            self.assertEqual(payload, "phone_image")
            return {"ok": True, "jpeg_base64": "cGhvbmU="}

        runtime = RobotRuntime(request=request, archive_observations=False)
        result, images = await runtime.call("navigation_observe", {"sources": ["phone"]})
        self.assertTrue(result["ok"])
        self.assertEqual(images[0]["source"], "phone")
        self.assertEqual(len(requests), 2)
        self.assertEqual(requests[0]["op"], "phone_image")

    async def test_pocket_reads_save_exact_camera_images_beside_phone_images(self):
        encoded = {}
        for source, color in (("phone", "red"), ("pocket4", "green"), ("pocket4_hd", "blue")):
            raw = io.BytesIO()
            Image.new("RGB", (17, 11), color).save(raw, format="JPEG")
            encoded[source] = base64.b64encode(raw.getvalue()).decode("ascii")
        calls = []
        commands = {"phone_image": "phone", "pocket4_image": "pocket4", "pocket4_image_hd": "pocket4_hd"}
        with tempfile.TemporaryDirectory() as directory:
            archive = InformationArchive(directory)
            try:
                def request(payload, timeout_ms):
                    calls.append(copy.deepcopy(payload))
                    if payload["op"] in commands:
                        source = commands[payload["op"]]
                        return {"ok": True, "fresh": True, "stamp_ns": 123,
                                "jpeg_base64": encoded[source], "mime_type": "image/jpeg"}
                    return dispatch_request(json.dumps(payload), SimpleNamespace(information_archive=archive),
                                            None, None, SimpleNamespace(motion_backend="lightnav"))

                runtime = RobotRuntime(request=request, task_id="same-task")
                results = []
                for sources in (["phone", "pocket4"], ["pocket4_hd"]):
                    data, frames = await runtime.call("navigation_observe", {"sources": sources})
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
                record = json.loads(Path(saved["record_path"]).read_text(encoding="utf-8"))
                self.assertEqual(record["result"]["observations"], data["observations"])
                self.assertEqual(len(saved["images"]), len(frames))
                for image in saved["images"]:
                    index = image["image_index"]
                    frame = frames[index]
                    path = Path(image["path"])
                    paths.append(path)
                    self.assertEqual(path.read_bytes(), base64.b64decode(frame["data"]))
                    self.assertEqual((image["source"], index), (frame["source"], index))
                    self.assertEqual(record["result"]["observations"][index]["stamp_ns"], 123)
            self.assertEqual(len(paths), 3)
            self.assertEqual(len(set(paths)), 3)
            self.assertEqual(len({path.parent for path in paths}), 1)
            self.assertEqual(paths[0].parent.name, "提取信息")
            operations = [call["op"] for call in calls]
            self.assertEqual(operations.count("phone_image"), 1)
            self.assertEqual(operations.count("pocket4_image"), 1)
            self.assertEqual(operations.count("pocket4_image_hd"), 1)
            self.assertEqual(len(calls), 5)  # Three camera reads, two archive enqueues.

    async def test_pocket_without_returned_image_never_enqueues_archive(self):
        for source, command in (("pocket4", "pocket4_image"), ("pocket4_hd", "pocket4_image_hd")):
            for reply in ({"ok": True}, {"ok": False, "jpeg_base64": "aW1hZ2U="}):
                with self.subTest(source=source, reply=reply):
                    calls = []
                    def request(payload, timeout_ms):
                        calls.append(payload)
                        return copy.deepcopy(reply)
                    runtime = RobotRuntime(request=request)
                    data, frames = await runtime.observe([source])
                    self.assertEqual(frames, [])
                    archive = await runtime.archive_information(
                        {"sources": [source]}, data, frames, 1)
                    self.assertIsNone(archive)
                    self.assertEqual([call["op"] for call in calls], [command])

    async def test_depth_png_saved_exactly_in_shared_task_folder_with_full_receipt(self):
        raw = io.BytesIO()
        Image.new("L", (8, 5), 64).save(raw, format="PNG")
        frame = picture("depth", base64.b64encode(raw.getvalue()).decode("ascii"))
        observed = {"ok": True, "observations": [{"source": "depth", "image_indices": [0], "stamp_ns": 123}]}
        with tempfile.TemporaryDirectory() as directory:
            archive = InformationArchive(directory)
            journal = DecisionJournal("codex_tools", root=directory, archive_model="codex")
            runtime = RobotRuntime(request=lambda payload, _: {"ok": True,
                                   "information_archive": archive.enqueue(payload)}, journal=journal)
            runtime.observe = AsyncMock(return_value=(observed, [frame]))
            try:
                data, _ = await runtime.call("navigation_observe", {"sources": ["depth"]})
            finally:
                await runtime.close(cancel=False)
                await asyncio.to_thread(archive.close)
            task_path = task_directory(Path(directory), "codex", runtime.task_id, runtime.task_started_at_ns)
            receipt = data["information_archive"]
            saved = archive.lookup(receipt["observation_id"])
            image = Path(saved["images"][0]["path"])
            record = json.loads(Path(saved["record_path"]).read_text())
            self.assertEqual(image.parent.parent, task_path)
            self.assertEqual(image.suffix, ".png")
            self.assertEqual(image.read_bytes(), raw.getvalue())
            events = [json.loads(line) for logfile in task_path.glob("*.jsonl")
                      for line in logfile.read_text().splitlines()]
            returned = next(event for event in events if event["event"] == "tool.completed")
            self.assertEqual(returned["call_id"], record["call_id"])
            self.assertEqual(returned["result"], data)
            self.assertNotIn("image_paths", returned)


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
        result, images = await runtime.call("navigation_observe", args)
        self.assertEqual(images, [picture("phone")])
        self.assertEqual(args, {"sources": ["phone"]})
        self.assertEqual(result["observations"], original["observations"])
        self.assertEqual(len(original["observations"]), 1)

    async def test_invalid_tool_arguments_never_archive(self):
        runtime, calls = self.runtime()
        data, frames = await runtime.call("navigation_observe", {"sources": ["invented"]})
        self.assertFalse(data["ok"])
        self.assertEqual(frames, [])
        self.assertEqual(calls, [])


if __name__ == "__main__":
    unittest.main()
