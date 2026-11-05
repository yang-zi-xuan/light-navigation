import asyncio
import base64
import io
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

from PIL import Image

from agent_harness import trace_recorder as trace


COLORS = [(10, 190, 80), (180, 20, 140), (30, 70, 210), (220, 140, 20)]


def picture(color):
    output = io.BytesIO()
    Image.new("RGB", (64, 36), color).save(output, format="PNG")
    return output.getvalue()


def camera_call(call_id, pan=0, resolution="hd", batch=1, colors=None):
    order = ["low", "hd"] if resolution == "both" else [resolution]
    colors = colors or COLORS[:len(order)]
    metadata = {"ok": True, "image_stream_order": order, "stamp_ns": 1700000000000000000,
                "requested_position": {"pan_deg": pan, "tilt_deg": 0},
                "reported_position": {"pan_deg": pan, "tilt_deg": 0},
                "frames": {stream: {"width": 640 if stream == "low" else 1280,
                                    "height": 360 if stream == "low" else 720}
                           for stream in order}}
    content = [{"type": "text", "text": json.dumps(metadata)}]
    content.extend({"type": "image", "mimeType": "image/png",
                    "data": base64.b64encode(picture(color)).decode()}
                   for color in colors)
    return {"call_id": call_id, "name": "observe_pocket3_at", "batch": batch,
            "arguments": {"pan_deg": pan, "tilt_deg": 0, "resolution": resolution},
            "record_id": "request-" + call_id, "result_record_id": "result-" + call_id,
            "output": {"content": content}}


class ReadOnlyStore:
    def __init__(self, images=None, records=None):
        self.images = images or {}
        self.records = records or {}

    def get_image(self, image_id):
        return self.images[image_id]

    def get_record(self, record_id):
        return self.records[record_id]


def context(calls=(), **overrides):
    values = dict(autonomous=True, cycle=7, store=ReadOnlyStore(),
                  prompt_record_ids=["raw-prompt"], model_record_ids=["raw-model"],
                  batches_used=1 if calls else 0, batch_calls=list(calls),
                  terminal_result={"kind": "step", "reason": "按观察规划", "arguments": {},
                                   "receipt": {"ok": True, "accepted": True}, "model_requests": 1},
                  final_record_id="raw-final", initial_input=[{"role": "user", "content": "用户任务：走到门口"}],
                  trace_written=False)
    return SimpleNamespace(**{**values, **overrides})


class AutonomousTraceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Production Linux uses Noto CJK; use the existing Windows font for local
        # image checks without changing either machine's font installation.
        cls.previous_face = trace._FONT_FACE
        cls.previous_fonts = dict(trace._FONTS)
        font = Path("C:/Windows/Fonts/msyh.ttc")
        if font.is_file():
            trace._FONT_FACE = (str(font), 0)
            trace._FONTS.clear()

    @classmethod
    def tearDownClass(cls):
        trace._FONT_FACE = cls.previous_face
        trace._FONTS.clear()
        trace._FONTS.update(cls.previous_fonts)

    def test_same_camera_different_directions_are_not_overwritten(self):
        ctx = context([camera_call("right", 30, colors=[COLORS[0]]),
                       camera_call("left", -20, colors=[COLORS[1]])])
        frame = trace.build_autonomous_frame(ctx)
        self.assertEqual(len(frame.images), 1)
        self.assertEqual(frame.images[0].count, 2)
        self.assertEqual(frame.images[0].metadata["reported_position"]["pan_deg"], -20)
        self.assertEqual(len(frame.batch_calls), 2)
        details = [image for call in frame.batch_calls for image in call.images]
        self.assertEqual(len({image.key for image in details}), 2)
        canvas = trace.render_autonomous_frame(frame, pictures=details, batch=1)
        self.assertEqual(canvas.width, 1680)
        rendered_colors = {color for count, color in canvas.getcolors(maxcolors=200000)}
        self.assertIn(COLORS[0], rendered_colors)
        self.assertIn(COLORS[1], rendered_colors)

    def test_both_streams_keep_order_and_separate_low_and_hd_sources(self):
        frame = trace.build_autonomous_frame(context([camera_call("both", 25, "both")]))
        self.assertEqual([image.source for image in frame.images],
                         ["observe_pocket3_image", "observe_pocket3_image_hd"])
        self.assertEqual([Image.open(io.BytesIO(image.image)).getpixel((0, 0)) for image in frame.images], COLORS[:2])
        self.assertIn("pan=25", trace.autonomous_image_caption(frame.images[0]))

    def test_batch_diagnostics_precede_raw_preview_and_preserve_original_result(self):
        call = camera_call("timeout", 25, "both")
        data = {"ok": False, "stage": "read_images", "failure_stage": "read_images",
                "waiting_axis": None, "wait_reason": "new_images", "pending_streams": ["hd"],
                "error_code": "observation_timeout",
                "angle_error_deg": {"pan_deg": 0.7, "tilt_deg": 0.9},
                "angle_tolerance_deg": {"pan_deg": 5, "tilt_deg": 5},
                "requested_position": {"pan_deg": 25, "tilt_deg": 0},
                "reported_position": {"pan_deg": 25.7, "tilt_deg": 0.9},
                "error": "timed out waiting for hd", "image_stream_order": []}
        original = json.dumps(data)
        call["output"] = {"content": [{"type": "text", "text": original}]}
        frame = trace.build_autonomous_frame(context([call]))
        self.assertFalse(frame.images)
        sections = trace._autonomous_sections(frame, frame.batch_calls)
        text = next(text for title, text in sections if "call_id=timeout" in title)
        self.assertIn("失败阶段：等待新图像(read_images)", text)
        self.assertIn("pan=0.7°/±5°", text)
        self.assertIn("tilt=0.9°/±5°", text)
        self.assertIn("待获取图流：hd", text)
        self.assertIn("等待原因：等待转向后的新图(new_images)", text)
        self.assertLess(text.index("云台诊断"), text.index("返回预览"))
        self.assertEqual(frame.batch_calls[0].text, original)
        self.assertIn("result-timeout", text)
        self.assertEqual(trace.render_autonomous_frame(frame, batch=1).width, 1680)

    def test_unlabeled_both_does_not_guess_image_streams(self):
        call = camera_call("both", resolution="both")
        header = json.loads(call["output"]["content"][0]["text"])
        del header["image_stream_order"]
        call["output"]["content"][0]["text"] = json.dumps(header)
        frame = trace.build_autonomous_frame(context([call]))
        self.assertTrue(all("Pocket 3 图像（清晰度未标明）" in image.label for image in frame.images))

    def test_history_asset_is_labeled_with_original_cycle_and_time(self):
        payload = picture(COLORS[2])
        metadata = {"cycle": 2, "source": "observe_phone_image", "created_at_ns": 123456789,
                    "record_id": "old-result"}
        store = ReadOnlyStore(images={"img_test": (metadata, payload)})
        call = {"name": "memory_read_image", "call_id": "past", "batch": 2,
                "arguments": {"image_id": "img_test"}, "result_record_id": "history-result",
                "output": {"content": [{"type": "memory_image_ref", "image_id": "img_test"}]}}
        frame = trace.build_autonomous_frame(context([call], store=store))
        image = frame.images[0]
        self.assertTrue(image.history)
        self.assertEqual(image.image, payload)
        caption = trace.autonomous_image_caption(image)
        self.assertIn("原第 2 轮", caption)
        self.assertIn("原归档时间=123456789", caption)
        self.assertNotIn("原第 7 轮", caption)

    def test_historical_pocket_low_and_hd_have_distinct_overview_sources(self):
        images, calls = {}, []
        for stream, alias, color in (("low", "observe_pocket3_image", COLORS[0]),
                                     ("hd", "observe_pocket3_image_hd", COLORS[1])):
            image_id = "img_" + stream
            images[image_id] = ({"cycle": 2, "source": "observe_pocket3_at",
                                 "source_tool": "observe_pocket3_at", "source_stream": alias,
                                 "historical": True, "stamp_ns": 1700000000000000001,
                                 "reported_position": {"pan_deg": 35, "tilt_deg": -10}}, picture(color))
            calls.append({"name": "memory_read_image", "call_id": stream, "batch": 1,
                          "arguments": {"image_id": image_id}, "output": {"content": [
                              {"type": "memory_image_ref", "image_id": image_id}]}})
        frame = trace.build_autonomous_frame(context(calls, store=ReadOnlyStore(images=images)))
        self.assertEqual(len(frame.images), 2)
        self.assertEqual([image.source for image in frame.images],
                         ["history:observe_pocket3_image", "history:observe_pocket3_image_hd"])
        self.assertEqual([image.label for image in frame.images],
                         ["历史 · Pocket 3 低清图 64×36", "历史 · Pocket 3 高清图 64×36"])
        self.assertTrue(all(image.count == 1 for image in frame.images))
        self.assertIn("原图时间=1700000000000000001", trace.autonomous_image_caption(frame.images[0]))
        self.assertIn("回读 pan=35° tilt=-10°", trace.autonomous_image_caption(frame.images[0]))

    def test_missing_in_memory_output_can_be_loaded_from_raw_record(self):
        call = camera_call("archived", resolution="low")
        output = call.pop("output")
        store = ReadOnlyStore(records={call["result_record_id"]: {"content": output}})
        frame = trace.build_autonomous_frame(context([call], store=store))
        self.assertEqual(len(frame.images), 1)
        self.assertEqual(frame.images[0].source, "observe_pocket3_image")

    def test_real_memory_asset_references_render_without_rewriting_original_record(self):
        from agent_harness.memory_store import MemoryStore

        call = camera_call("stored", 15, "both")
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), task_id="trace_test")
            try:
                record_id = store.add_record("tool_result", call["output"], cycle=7,
                                             source=call["name"], batch=1, call_id="stored")
                before = store.get_record(record_id)
                call["output"] = before["content"]
                call["result_record_id"] = record_id
                frame = trace.build_autonomous_frame(context([call], store=store))
                self.assertEqual(len(frame.images), 2)
                self.assertTrue(all(not image.history for image in frame.images))
                self.assertEqual([Image.open(io.BytesIO(image.image)).getpixel((0, 0)) for image in frame.images], COLORS[:2])
                self.assertEqual(trace.render_autonomous_frame(frame).width, 1680)
                self.assertEqual(store.get_record(record_id), before)
            finally:
                store.close()

    def test_direct_step_needs_no_observation_and_uses_receipt_without_final_reply(self):
        arguments = {"lx": 0, "ly": 0.8, "rx": 0, "duration_s": 2, "reason": "使用已知方向"}
        receipt = {"ok": True, "accepted": True, "deadline_monotonic_s": 100}
        call = {"name": "step", "call_id": "move", "batch": 0, "arguments": arguments,
                "output": {"content": [{"type": "text", "text": json.dumps(receipt)}]}}
        frame = trace.build_autonomous_frame(context([call], batches_used=0), SimpleNamespace(final_output=""))
        self.assertFalse(frame.images)
        self.assertEqual(frame.terminal["step_arguments"]["reason"], "使用已知方向")
        self.assertTrue(frame.terminal["step_receipt"]["accepted"])
        sections = trace._autonomous_sections(frame)
        self.assertIn("自主获取 0/4 批", sections[0][1])
        self.assertIn("本轮决策与执行结果", [title for title, _ in sections])
        terminal_preview = next(text for title, text in sections if title == "本轮决策与执行结果")
        self.assertIn("accepted=true", terminal_preview)
        self.assertIn("使用已知方向", terminal_preview)
        self.assertIn('"duration_s": 2', terminal_preview)
        self.assertEqual(trace.render_autonomous_frame(frame).width, 1680)

    def test_pages_preserve_every_picture_and_keep_legacy_overview_filename(self):
        calls = [camera_call(str(index), pan=index) for index in range(7)]
        frame = trace.build_autonomous_frame(context(calls))
        self.assertEqual(frame.images[0].count, 7)
        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            pages = []

            def render(snapshot, **kwargs):
                pages.append([image.key for image in kwargs.get("pictures", snapshot.images)])
                return Image.new("RGB", (1680, 20))

            with patch.object(trace, "render_autonomous_frame", side_effect=render):
                recorder._write(frame)
            self.assertEqual({p.name for p in Path(directory).glob("*.png")},
                             {"nav_0007.png", "nav_0007_batch_01.png", "nav_0007_batch_01_p2.png"})
            self.assertEqual([len(page) for page in pages], [1, 6, 1])
            self.assertEqual(len(set(pages[1] + pages[2])), 7)

    def test_no_pillow_does_not_read_or_change_memory_store(self):
        store = Mock()
        ctx = context(store=store)
        with tempfile.TemporaryDirectory() as directory, patch.object(trace, "Image", None):
            recorder = trace.TraceRecorder(Path(directory))
            recorder.record_autonomous_run(ctx)
        self.assertFalse(ctx.trace_written)
        self.assertFalse(store.mock_calls)

    def test_two_tasks_starting_at_cycle_one_get_different_trace_filenames(self):
        first, second = context(cycle=1), context(cycle=1)
        first.store.task_id, second.store.task_id = "task_first", "task_second"
        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            with patch.object(trace, "render_autonomous_frame", return_value=Image.new("RGB", (1680, 20))) as render:
                recorder.start()
                recorder.record_autonomous_run(first)
                recorder.record_autonomous_run(second)
                recorder.close()
            self.assertEqual({path.name for path in Path(directory).glob("*.png")},
                             {"nav_0001.png", "nav_0002.png"})
            snapshots = [call.args[0] for call in render.call_args_list]
            self.assertEqual([frame.index for frame in snapshots], [1, 2])
            self.assertEqual([frame.cycle for frame in snapshots], [1, 1])
            self.assertEqual([frame.task_id for frame in snapshots], ["task_first", "task_second"])

    def test_renderer_failure_does_not_modify_archive_or_abort_run(self):
        store = Mock()
        ctx = context(store=store)
        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            recorder._thread = object()
            with patch.object(trace, "build_autonomous_frame", side_effect=ValueError("broken preview")), \
                    patch.object(recorder, "event"), patch.object(trace.traceback, "print_exc"):
                recorder.record_autonomous_run(ctx)
        self.assertFalse(store.mock_calls)


class AutonomousWrapperTests(unittest.IsolatedAsyncioTestCase):
    async def test_model_numbers_continue_across_runner_fragments_in_one_round(self):
        recorder = SimpleNamespace(event=Mock(), record_run=Mock(), record_autonomous_run=Mock())
        ctx = context(terminal_result=None, model_requests=3)
        seen = []

        def make_hooks(*args):
            return SimpleNamespace(_llm_n=0, timings=lambda: [], pending=lambda: [], partial_result=lambda: None)

        async def original(cls, agent, input, **kwargs):
            hook = kwargs["hooks"]
            hook._llm_n += 1
            ctx.model_requests += 1
            seen.append(hook._llm_n)
            if len(seen) == 2:
                ctx.terminal_result = {"kind": "finish"}
            return SimpleNamespace(final_output="plain text")

        with patch.object(trace, "_make_timing_hooks", side_effect=make_hooks):
            wrapped = trace._wrap_run(original, recorder)
            await wrapped(None, SimpleNamespace(name="nav"), [], context=ctx)
            await wrapped(None, SimpleNamespace(name="nav"), [], context=ctx)
        self.assertEqual(seen, [4, 5])
        recorder.record_autonomous_run.assert_called_once()

    async def test_plain_text_retry_accumulates_timings_and_renders_terminal_once(self):
        recorder = SimpleNamespace(event=Mock(), record_run=Mock(), record_autonomous_run=Mock())
        hooks = SimpleNamespace(timings=lambda: [trace.ToolTiming("model", 0.1, "model")],
                                pending=lambda: [], partial_result=lambda: None)
        ctx = context(terminal_result=None)
        responses = 0

        async def original(cls, agent, input, **kwargs):
            nonlocal responses
            responses += 1
            if responses == 2:
                kwargs["context"].terminal_result = {"kind": "step", "receipt": {"accepted": True}}
            return SimpleNamespace(final_output="plain text")

        with patch.object(trace, "_make_timing_hooks", return_value=hooks):
            wrapped = trace._wrap_run(original, recorder)
            await wrapped(None, SimpleNamespace(name="nav"), [], context=ctx)
            recorder.record_autonomous_run.assert_not_called()
            await wrapped(None, SimpleNamespace(name="nav"), [], context=ctx)
        recorder.record_autonomous_run.assert_called_once()
        self.assertEqual(len(recorder.record_autonomous_run.call_args.kwargs["calls"]), 2)
        recorder.record_run.assert_not_called()


if __name__ == "__main__":
    unittest.main()
