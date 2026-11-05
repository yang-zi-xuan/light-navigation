import base64
import io
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

from agent_harness.trace_recorder import (
    IMAGE_SLOTS, TraceRecorder, _image_call_status, _prefetch_caption,
    build_frame, image_content_box, image_slots, render_frame,
)


def image_url(color=(25, 160, 70)):
    buffer = io.BytesIO()
    Image.new("RGB", (64, 36), color).save(buffer, format="PNG")
    return "data:image/png;base64," + base64.b64encode(buffer.getvalue()).decode("ascii")


def prefetched_input(ok=True, cycle=1, url=None):
    metadata = {"source": "observe_phone_image", "acquisition": "program_prefetch",
                "cycle": cycle, "ok": ok, "fresh": ok, "stamp_ns": 123,
                "age_ms": 12, "prefetch_seconds": 0.125, "width": 640, "height": 360}
    if not ok:
        metadata["error"] = "phone image is stale"
    parts = [{"type": "input_text", "text": "用户任务：走到门口"},
             {"type": "input_text", "text": "[本轮预取手机普通图]\n"
              + json.dumps(metadata, ensure_ascii=False) + "\n[/本轮预取手机普通图]"}]
    if ok:
        parts.append({"type": "input_image", "image_url": url or image_url(), "detail": "auto"})
    return [{"role": "user", "content": parts}]


def call():
    return SimpleNamespace(type="tool_call_item", call_id="phone",
                           tool_name="observe_phone_image", raw_item={"arguments": "{}"})


def output(url=None):
    parts = [{"type": "text", "text": json.dumps({"ok": url is not None, "age_ms": 1})}]
    if url is not None:
        parts.append({"type": "image", "image_url": url})
    return SimpleNamespace(type="tool_call_output_item", call_id="phone", output=parts)


def frame(user_input=None, items=(), error=None):
    return build_frame(SimpleNamespace(name="VLN Navigator"),
                       prefetched_input() if user_input is None else user_input,
                       None if error is not None else SimpleNamespace(new_items=list(items), final_output="完成"),
                       error=error)


class PhonePrefetchTraceTests(unittest.TestCase):
    def test_prefetched_input_is_visible_without_a_model_tool_call(self):
        result = frame()
        snap = result.images["observe_phone_image"]
        self.assertTrue(snap.prefetched)
        self.assertEqual((snap.count, snap.call_count, snap.pending_count), (1, 0, 0))
        self.assertEqual(result.calls, [])
        self.assertEqual(result.sequence, ["程序预取手机普通图"])
        self.assertEqual(image_slots(result), IMAGE_SLOTS)
        self.assertEqual(_image_call_status(snap), "程序预取 · 返回图像")
        self.assertIn("0.125s", _prefetch_caption(result.phone_prefetch))
        self.assertIn("模型请求前", _prefetch_caption(result.phone_prefetch))
        self.assertNotIn("data:image", result.prompt)
        canvas = render_frame(result)
        x0, y0, x1, y1 = image_content_box(0, result)
        self.assertEqual(canvas.getpixel(((x0 + x1) // 2, (y0 + y1) // 2)), (25, 160, 70))

    def test_runner_failure_still_shows_the_input_image(self):
        result = frame(error=RuntimeError("model failed"))
        self.assertIsNotNone(result.images["observe_phone_image"].image)
        self.assertIn("model failed", result.error)
        self.assertEqual(result.images["observe_phone_image"].call_count, 0)

    def test_failed_prefetch_never_reuses_a_previous_round_image(self):
        user_input = prefetched_input(cycle=1) + prefetched_input(ok=False, cycle=2)
        result = frame(user_input)
        snap = result.images["observe_phone_image"]
        self.assertIsNone(snap.image)
        self.assertEqual(result.phone_prefetch["cycle"], 2)
        self.assertEqual(snap.call_count, 0)
        self.assertEqual(_image_call_status(snap), "程序预取 · 未获得图像")
        self.assertIn("无可用图像", _prefetch_caption(result.phone_prefetch))

    def test_an_older_marker_is_not_treated_as_this_round_prefetch(self):
        user_input = prefetched_input() + [{"role": "user", "content": "下一圈没有预取"}]
        result = frame(user_input)
        self.assertEqual(result.phone_prefetch, {})
        self.assertNotIn("observe_phone_image", result.images)

    def test_a_later_model_read_replaces_the_displayed_prefetch(self):
        later = image_url((15, 50, 210))
        result = frame(items=[call(), output(later)])
        snap = result.images["observe_phone_image"]
        self.assertFalse(snap.prefetched)
        self.assertEqual((snap.count, snap.call_count, snap.pending_count), (1, 1, 0))
        self.assertEqual(snap.image, base64.b64decode(later.split(",", 1)[1]))
        self.assertEqual(len(result.calls), 1)
        self.assertEqual(result.phone_prefetch["acquisition"], "program_prefetch")
        self.assertEqual(result.sequence, ["程序预取手机普通图", "手机普通图"])

    def test_a_failed_model_reread_does_not_mislabel_the_prefetch_as_its_output(self):
        result = frame(items=[call(), output()])
        snap = result.images["observe_phone_image"]
        self.assertIsNone(snap.image)
        self.assertFalse(snap.prefetched)
        self.assertEqual((snap.count, snap.call_count), (1, 1))
        self.assertTrue(result.phone_prefetch["ok"])
        self.assertEqual(_image_call_status(snap), "本轮已调用 · 未获得图像")

    def test_pending_model_reread_keeps_input_image_and_reports_real_pending_call(self):
        result = frame(items=[call()])
        snap = result.images["observe_phone_image"]
        self.assertTrue(snap.prefetched)
        self.assertIsNotNone(snap.image)
        self.assertEqual((snap.count, snap.call_count, snap.pending_count), (1, 1, 1))
        self.assertIn("模型重读未返回", _image_call_status(snap))

    def test_event_contains_prefetch_metadata_and_no_image_payload(self):
        with tempfile.TemporaryDirectory() as temporary:
            recorder = TraceRecorder(Path(temporary))
            recorder.start()
            try:
                with patch.object(recorder, "_enqueue"):
                    recorder.record_run(SimpleNamespace(name="VLN Navigator"), prefetched_input(),
                                        SimpleNamespace(new_items=[], final_output="完成"))
            finally:
                recorder.close()
            events = [json.loads(line) for line in
                      (Path(temporary) / "events.jsonl").read_text(encoding="utf-8").splitlines()]
        prefetch = [event for event in events if event["event"] == "phone_prefetch"]
        self.assertEqual(len(prefetch), 1)
        self.assertEqual(prefetch[0]["metadata"]["prefetch_seconds"], 0.125)
        self.assertEqual(prefetch[0]["metadata"]["source"], "observe_phone_image")
        self.assertNotIn("base64", json.dumps(events))
        self.assertNotIn("data:image", json.dumps(events))


if __name__ == "__main__":
    unittest.main()
