import base64
import copy
import io
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

from agent_harness import trace_recorder as trace
from agent_harness.memory_store import MemoryStore


class GoalTraceIntegrationTests(unittest.TestCase):
    def test_goal_page_failure_keeps_coordinate_sidecar_and_other_pages(self):
        with tempfile.TemporaryDirectory() as directory:
            frame = trace.AutonomousFrame(index=1, when="offline", prompt="", batch_calls=[], images=[],
                batches_used=0, model_count=1, raw_record_ids=[], terminal={},
                goal_visual={"image": b"derived", "details": {"x": 4, "y": -1, "goal_id": "goal"}},
                image_requests=[{"model_request": 1, "images": []}])
            writer = trace.TraceRecorder(Path(directory))
            with patch.object(trace, "render_autonomous_frame", return_value=Image.new("RGB", (10, 10))), \
                 patch.object(trace, "render_goal_summary_frame", side_effect=RuntimeError("raster failed")), \
                 patch.object(trace, "render_image_request_frame", return_value=Image.new("RGB", (10, 10))):
                writer._write_autonomous(frame)
            writer.close()
            self.assertTrue((Path(directory)/"nav_0001_goal.json").exists())
            self.assertTrue((Path(directory)/"nav_0001_request_01.png").exists())
            self.assertFalse((Path(directory)/"nav_0001_goal.png").exists())

    def test_archive_projection_freezes_then_worker_writes_goal_without_changing_input(self):
        with tempfile.TemporaryDirectory() as temporary:
            directory = Path(temporary)
            store = MemoryStore(directory / "memory", "task_goal")
            output = io.BytesIO()
            Image.new("RGB", (960, 720), (48, 52, 58)).save(output, format="PNG")
            payload = output.getvalue()
            metadata = {"sensor": "lidar_map", "frame_id": "map", "map_session_id": "session",
                        "snapshot_id": "snapshot", "view": "overview", "observation_stamp_ns": 10**9,
                        "pose": {"x": 0, "y": 0}, "views": {"overview": {
                            "xmin": -10, "xmax": 10, "ymin": -5, "ymax": 5,
                            "plot_rect": [60, 65, 920, 605], "x_right": True, "y_up": True}}}
            record = store.add_record("tool_result", {"content": [
                {"type": "text", "text": json.dumps(metadata)},
                {"type": "image", "mimeType": "image/png", "data": base64.b64encode(payload).decode()}]},
                cycle=1, source="observe_lidar")
            image_id = store.get_record(record)["image_ids"][0]
            restored, raw = store.get_image(image_id)
            self.assertEqual(restored["views"], metadata["views"])
            self.assertEqual(restored["snapshot_id"], "snapshot")
            self.assertEqual(raw, payload)
            manifest = [{"model_request": 2, "images": [{"image_id": image_id, "origin": "new",
                "metadata": {"source_stream": "observe_lidar", "stamp_ns": 10**9},
                "annotation_after": {"version": 1, "label": "固定版本"}}]}]
            original = copy.deepcopy(manifest)
            ctx = SimpleNamespace(autonomous=True, cycle=1, store=store, image_requests=manifest,
                batch_calls=[], batches_used=1, prompt_record_ids=[], model_record_ids=[], initial_input=[],
                terminal_result={"kind": "goal", "arguments": {"x": 4, "y": -1},
                    "receipt": {"accepted": True, "goal_id": "goal", "map_session_id": "session",
                                "accepted_stamp_ns": 3*10**9}})
            with patch.object(trace, "render_prepared_goal_visual", side_effect=AssertionError("not in build")):
                frame = trace.build_autonomous_frame(ctx)
            self.assertTrue(frame.goal_visual["prepared"])
            self.assertEqual(frame.image_requests[0]["images"][0]["metadata"]["views"], metadata["views"])
            self.assertEqual(manifest, original)
            store.close()
            frame.index = 1
            (directory / "trace").mkdir()
            writer = trace.TraceRecorder(directory / "trace")
            try:
                writer._write_autonomous(frame)
            finally:
                writer.close()
            summary = json.loads((directory / "trace/nav_0001_goal.json").read_text())
            self.assertEqual(summary["details"]["observation_to_accept_s"], 2)
            self.assertEqual(summary["details"]["image_id"], image_id)
            self.assertTrue((directory / "trace/nav_0001_goal.png").is_file())
            self.assertTrue((directory / "trace/nav_0001_request_01.png").is_file())
            self.assertEqual(frame.image_requests[0]["images"][0]["image"], payload)
            self.assertEqual(frame.image_requests[0]["images"][0]["annotation_after"]["version"], 1)
            self.assertEqual(frame.goal_visual["details"]["requested"], {"x": 4, "y": -1})


if __name__ == "__main__":
    unittest.main()
