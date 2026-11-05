"""Actual model input, reused pictures and versioned per-image output in trace."""
import copy
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from PIL import Image

from agent_harness import trace_recorder as trace

try:
    from agent_harness import image_context
except ModuleNotFoundError as exc:
    if exc.name not in {"agents", "mcp"}:
        raise
    image_context = None


COLOR = (20, 180, 80)


def payload():
    output = io.BytesIO()
    Image.new("RGB", (64, 36), COLOR).save(output, format="PNG")
    return output.getvalue()


def annotation(version):
    return {"record_id": "annotation-" + str(version), "image_id": "img_one", "version": version,
            "label": "目标门版本" + str(version), "summary": "本次任务相关公开总结" + str(version)}


class Store:
    task_id = "image_trace_test"

    def __init__(self):
        self.reads = []
        self.closed = False

    def get_image(self, image_id):
        if self.closed:
            raise AssertionError("Renderer accessed a closed task store")
        self.reads.append(image_id)
        return {"image_id": image_id, "historical": True, "fresh": False,
                "source_tool": "observe_phone_image", "source_stream": "observe_phone_image",
                "stamp_ns": 111000, "cycle": 1, "width": 64, "height": 36}, payload()

    def get_record(self, record_id):
        raise KeyError(record_id)

    def latest_image_annotation(self, image_id):
        raise AssertionError("Old request pages must never replace their version with the latest annotation")


def picture(origin, before=None, after=None, image_id="img_one"):
    return {"image_id": image_id, "origin": origin,
            "metadata": {"historical": True, "fresh": False, "source_tool": "observe_phone_image",
                         "source_stream": "observe_phone_image", "stamp_ns": 111000, "cycle": 1,
                         "requested_position": {"pan_deg": 30, "tilt_deg": -10},
                         "reported_position": {"pan_deg": 29.3, "tilt_deg": -9.1}},
            "annotation_before": before, "annotation_after": after,
            "annotation_status": "ready" if after else "missing"}


def request(number, images, reuse=(), dropped=()):
    return {"model_request": number, "manifest_record_id": "manifest-" + str(number),
            "response_record_id": "response-" + str(number), "images": images,
            "annotation_record_ids": [image["annotation_after"]["record_id"] for image in images if image.get("annotation_after")],
            "reuse_image_ids": list(reuse), "dropped_image_ids": list(dropped), "issues": [],
            "sent_at_unix_ns": 999000 + number, "started_at": "2026-11-01T18:00:00.000", "status": "completed"}


def context(store=None, requests=None):
    if requests is None:
        requests = [request(1, [picture("new", after=annotation(1))], reuse=["img_one"]),
                    request(2, [picture("reused", annotation(1), annotation(2))], dropped=["img_one"]),
                    request(3, [])]
    return SimpleNamespace(autonomous=True, cycle=1, store=store or Store(), goal="寻找目标门",
        image_requests=requests, batch_calls=[], batches_used=0, batch_limit=5, model_requests=len(requests),
        prompt_record_ids=[], model_record_ids=[], final_record_id="final", initial_input=[],
        terminal_result={"kind": "answer", "receipt": {"answered": True, "answer": "任务回答"}}, trace_written=False)


class ImageContextTraceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.previous_face, cls.previous_fonts = trace._FONT_FACE, dict(trace._FONTS)
        font = Path("C:/Windows/Fonts/msyh.ttc")
        if font.is_file():
            trace._FONT_FACE = (str(font), 0)
            trace._FONTS.clear()

    @classmethod
    def tearDownClass(cls):
        trace._FONT_FACE = cls.previous_face
        trace._FONTS.clear()
        trace._FONTS.update(cls.previous_fonts)

    def test_snapshot_keeps_exact_request_versions_and_loads_reused_asset_only_once(self):
        ctx = context()
        frame = trace.build_autonomous_frame(ctx)
        self.assertEqual(ctx.store.reads, ["img_one"])
        first, second = frame.image_requests[:2]
        self.assertIs(first["images"][0]["image"], second["images"][0]["image"])
        ctx.image_requests[0]["images"][0]["annotation_after"]["label"] = "FUTURE_LABEL"
        ctx.image_requests[0]["images"][0]["metadata"]["stamp_ns"] = 999999
        self.assertEqual(first["images"][0]["annotation_after"]["label"], "目标门版本1")
        self.assertEqual(first["images"][0]["metadata"]["stamp_ns"], 111000)
        self.assertEqual(second["images"][0]["annotation_before"]["version"], 1)
        self.assertIn("manifest-1", frame.raw_record_ids)
        self.assertIn("annotation-2", frame.raw_record_ids)

    def test_reuse_only_request_displays_image_summary_and_next_selection_without_tool_calls(self):
        frame = trace.build_autonomous_frame(context())
        self.assertEqual(frame.batch_calls, [])
        second = frame.image_requests[1]
        sections = trace._image_request_sections(frame, second)
        text = "\n".join(body for _, body in sections)
        self.assertIn("显式复用旧图", text)
        self.assertIn("目标门版本1", text)
        self.assertIn("目标门版本2", text)
        self.assertIn("本次任务相关公开总结2", text)
        self.assertIn("annotation-2", text)
        self.assertIn("原图拍摄时间(ns)：111000", text)
        self.assertIn("原始来源：observe_phone_image", text)
        self.assertIn("原设备回读角：pan=29.3° tilt=-9.1°", text)
        self.assertIn("不继续携带", text)
        self.assertNotIn("继续携带（模型已点名选择）", text)
        with patch.object(trace, "_paste", wraps=trace._paste) as paste:
            canvas = trace.render_image_request_frame(frame, second)
        self.assertEqual(canvas.width, 1680)
        box = paste.call_args.args[1]
        self.assertEqual(canvas.getpixel(((box[0] + box[2]) // 2, (box[1] + box[3]) // 2)), COLOR)
        overview = "\n".join(body for _, body in trace._autonomous_sections(frame))
        self.assertIn("复用 1", overview)
        self.assertIn("nav_0001_request_02.png", overview)

    def test_sent_or_failed_response_does_not_fabricate_a_new_annotation(self):
        raw = request(2, [picture("reused", annotation(1), None)], dropped=["img_one"])
        raw["status"] = "failed"
        raw["images"][0]["annotation_status"] = "pending"
        raw["issues"] = [{"error": "response_unknown"}]
        frame = trace.build_autonomous_frame(context(requests=[raw]))
        text = "\n".join(body for _, body in trace._image_request_sections(frame, frame.image_requests[0]))
        self.assertIn("请求失败或结果未知", text)
        self.assertIn("本次公开总结：无有效版本", text)
        self.assertIn("目标门版本1", text)
        self.assertNotIn("目标门版本2", text)
        self.assertIn("response_unknown", text)

    def test_zero_image_request_is_explicit_and_still_has_its_own_page(self):
        frame = trace.build_autonomous_frame(context(requests=[request(1, [])]))
        real_text, drawn = trace.ImageDraw.ImageDraw.text, []

        def capture(draw, xy, text, *args, **kwargs):
            drawn.append(str(text))
            return real_text(draw, xy, text, *args, **kwargs)

        with patch.object(trace.ImageDraw.ImageDraw, "text", new=capture):
            canvas = trace.render_image_request_frame(frame, frame.image_requests[0])
        self.assertEqual(canvas.width, 1680)
        self.assertIn("本次没有提交图片", "\n".join(drawn))
        self.assertNotIn("任务参考图", "\n".join(drawn))

    def test_request_files_and_event_provenance_survive_store_close_without_image_payload_in_events(self):
        ctx = context()
        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            recorder.start()
            try:
                recorder.record_autonomous_run(ctx)
                ctx.store.closed = True
            finally:
                recorder.close()
            names = {path.name for path in Path(directory).glob("*.png")}
            self.assertEqual(names, {"nav_0001.png", "nav_0001_request_01.png", "nav_0001_request_02.png", "nav_0001_request_03.png"})
            events = [json.loads(line) for line in (Path(directory) / "events.jsonl").read_text(encoding="utf-8").splitlines()]
            event = next(event for event in events if event["event"] == "autonomous_frame_queued")
            images = event["image_requests"][1]["images"]
            self.assertEqual(images[0]["origin"], "reused")
            self.assertEqual(images[0]["annotation_after"]["version"], 2)
            self.assertNotIn("image", images[0])
            self.assertNotIn("base64", json.dumps(events))
            self.assertNotIn("frame_error", [event["event"] for event in events])

    def test_many_input_images_paginate_without_overwriting_repeated_inputs(self):
        pictures = [picture("reused", annotation(1), annotation(2), image_id="img_" + str(number)) for number in range(7)]
        frame = trace.build_autonomous_frame(context(requests=[request(1, pictures)]))
        rendered = []

        def render(snapshot, req, **kwargs):
            rendered.append([image["image_id"] for image in kwargs["images"]])
            return Image.new("RGB", (1680, 20))

        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            with patch.object(trace, "render_image_request_frame", side_effect=lambda snapshot, request, **kwargs: render(snapshot, request, **kwargs)):
                recorder._write(frame)
            self.assertEqual({path.name for path in Path(directory).glob("*.png")},
                             {"nav_0001.png", "nav_0001_request_01.png", "nav_0001_request_01_p2.png"})
        self.assertEqual([len(page) for page in rendered], [6, 1])
        self.assertEqual([item for page in rendered for item in page], ["img_" + str(number) for number in range(7)])

    def test_request_render_failure_does_not_change_decision_or_block_later_request_pages(self):
        ctx = context()
        original = copy.deepcopy(ctx.terminal_result)
        renderer = trace.render_image_request_frame

        def failing(frame, request, **kwargs):
            if request["model_request"] == 2:
                raise ValueError("fake_render_failure")
            return renderer(frame, request, **kwargs)

        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            with patch.object(trace, "render_image_request_frame", side_effect=failing):
                recorder.start()
                try:
                    recorder.record_autonomous_run(ctx)
                finally:
                    recorder.close()
            names = {path.name for path in Path(directory).glob("*.png")}
            self.assertIn("nav_0001_request_03.png", names)
            events = [json.loads(line) for line in (Path(directory) / "events.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertTrue(any(event["event"] == "request_frame_error" and event["model_request"] == 2 for event in events))
        self.assertEqual(ctx.terminal_result, original)

    def test_initialization_short_annotation_is_snapshotted_separately_from_detailed_description(self):
        class ReferenceStore(Store):
            current = annotation(1)

            def latest_image_annotation(self, image_id):
                return self.current

            def get_record(self, record_id):
                return {"content": {"description": "完整详细参考图说明。"}}

        store = ReferenceStore()
        ref = SimpleNamespace(reference_id="ref", name="door.png", source_path="images/door.png", image_id="img_one",
                              image_record_id="original", description_record_id="description", status="ready", error="")
        ctx = SimpleNamespace(store=store, references=[ref], request_id="request", status="ready", record_ids=[])
        frame = trace.build_reference_initialization_frame(ctx)
        store.current["summary"] = "FUTURE_SUMMARY"
        self.assertEqual(frame.entries[0].annotation["summary"], "本次任务相关公开总结1")
        self.assertEqual(frame.entries[0].description, "完整详细参考图说明。")
        canvas = trace.render_reference_initialization_frame(frame, frame.entries[0], [frame.entries[0].description])
        self.assertEqual(canvas.width, 1680)


@unittest.skipIf(image_context is None, "SDK/MCP packages are unavailable")
class ImageRequestFailureSnapshotTests(unittest.IsolatedAsyncioTestCase):
    async def exercise(self, fail_archive):
        store = Store()
        store.add_record = Mock(side_effect=OSError("archive unavailable")) if fail_archive else Mock(return_value="error-record")
        raw = request(1, [picture("new")])
        raw["status"] = "sent"
        raw["images"][0]["annotation_status"] = "pending"
        ctx = context(store=store, requests=[raw])
        ctx.terminal_result = None
        snapshots = []
        recorder = SimpleNamespace(event=Mock(), record_run=Mock())

        def record(state, result, error, **kwargs):
            snapshots.append(trace.build_autonomous_frame(state, result, error, **kwargs))

        recorder.record_autonomous_run = record
        hooks = SimpleNamespace(_llm_n=0, timings=lambda: [], pending=lambda: [], partial_result=lambda: None)
        original_error = RuntimeError("offline model failure")

        async def original(*args, **kwargs):
            raise original_error

        with patch.object(trace, "_make_timing_hooks", return_value=hooks):
            wrapped = trace._wrap_run(original, recorder)
            with self.assertRaises(RuntimeError) as raised:
                await wrapped(None, SimpleNamespace(name="offline"), [], context=ctx)
        self.assertIs(raised.exception, original_error)
        self.assertEqual(len(snapshots), 1)
        failed = snapshots[0].image_requests[0]
        self.assertEqual(failed["status"], "failed")
        self.assertEqual(failed["images"][0]["annotation_status"], "missing")
        self.assertIn("RuntimeError", " ".join(failed["issues"]))
        if fail_archive:
            self.assertTrue(any(call.args[0] == "image_request_archive_error" for call in recorder.event.call_args_list))
        else:
            failures = [call for call in store.add_record.call_args_list if call.args[0] == "image_request_failed"]
            self.assertEqual(len(failures), 1)
            image_context.mark_image_request_failed(ctx, "RuntimeError")
            self.assertEqual(len([call for call in store.add_record.call_args_list if call.args[0] == "image_request_failed"]), 1)

    async def test_wrapper_marks_failure_before_snapshot_and_outer_fallback_is_idempotent(self):
        await self.exercise(fail_archive=False)

    async def test_failure_archive_error_preserves_original_exception_and_failed_snapshot(self):
        await self.exercise(fail_archive=True)


if __name__ == "__main__":
    unittest.main()
