"""Reference initialization is logged separately from navigation and live cameras."""
import asyncio
import base64
import io
import json
import math
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from PIL import Image

from agent_harness import trace_recorder as trace
from agent_harness.memory_store import MemoryStore

try:
    from agents import ModelSettings, Runner
    from agents.items import ModelResponse
    from agents.models.interface import Model
    from agents.usage import Usage
    from openai.types.responses import ResponseOutputMessage, ResponseOutputText
    from agent_harness import task_references
except ModuleNotFoundError as exc:
    if exc.name not in {"agents", "mcp", "openai"}:
        raise
    Model = None


def image_bytes():
    output = io.BytesIO()
    Image.new("RGB", (64, 36), (20, 180, 80)).save(output, format="PNG")
    return output.getvalue()


def add_reference(store, description="这是用户提供的目标门参考图。", name="door.png"):
    payload = image_bytes()
    image_record = store.add_record("task_reference", {
        "role": "task_reference", "reference_id": "reference_1", "name": name,
        "source_path": "/images/" + name, "source_request_id": "request_1",
        "imported_at_unix_ns": 1793520000000000000, "width": 64, "height": 36,
        "image": {"type": "image", "data": base64.b64encode(payload).decode(), "mimeType": "image/png"}},
        source="user_reference")
    image_id = store.get_record(image_record)["image_ids"][0]
    description_record = store.add_record("reference_description", {
        "role": "reference_description", "model_generated": True, "reference_id": "reference_1",
        "source_request_id": "request_1", "image_id": image_id, "description": description},
        source="astra", refs=[image_record])
    return SimpleNamespace(reference_id="reference_1", name=name, source_path="/images/" + name,
                           source_request_id="request_1", image_record_id=image_record, image_id=image_id,
                           description_record_id=description_record, status="ready", error="")


def initialization(store, references):
    return SimpleNamespace(reference_initialization=True, store=store, cycle=0, prompt="请理解参考图。",
                           request_id="request_1", references=references, record_ids=[
                               record for ref in references for record in (ref.image_record_id, ref.description_record_id)],
                           status="ready", error="", model_requests=1,
                           trace_timings=[trace.ToolTiming("模型 #1", .5, "model")], trace_total_s=.6)


class ReferenceTraceTests(unittest.TestCase):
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

    def test_reference_memory_images_and_descriptions_are_labeled_without_camera_history(self):
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_reference_trace")
            try:
                reference = add_reference(store)
                metadata, payload = store.get_image(reference.image_id)
                calls = [{"name": "memory_read_image", "call_id": "reference-image", "batch": 1,
                          "arguments": {"image_id": reference.image_id}, "output": {"content": [
                              {"type": "text", "text": json.dumps({"ok": True, **metadata})},
                              {"type": "image", "data": base64.b64encode(payload).decode(), "mimeType": "image/png"}]}},
                         {"name": "memory_read", "call_id": "reference-description", "batch": 2,
                          "arguments": {"record_id": reference.description_record_id}, "output": {"content": [
                              {"type": "text", "text": json.dumps({"ok": True, **store.read_text(reference.description_record_id)})}]}}]
                ctx = SimpleNamespace(store=store, cycle=1, batch_limit=5, batches_used=2,
                                      batch_calls=calls, model_requests=3)
                frame = trace.build_autonomous_frame(ctx)
                self.assertEqual(frame.batch_calls[0].label, "任务参考图")
                self.assertEqual(frame.batch_calls[1].label, "参考图说明")
                self.assertFalse(frame.images[0].history)
                self.assertTrue(frame.images[0].source.startswith("task_reference:"))
                self.assertFalse(frame.images[0].metadata["fresh"])
                caption = trace.autonomous_image_caption(frame.images[0])
                self.assertIn("非实时传感器观测", caption)
                self.assertIn("导入时间", caption)
                self.assertNotIn("原第 0 轮", caption)
                text = "\n".join(body for _, body in trace._autonomous_sections(frame, frame.batch_calls))
                self.assertIn("任务参考图", text)
                self.assertIn("参考图说明", text)
            finally:
                store.close()

    def test_initialization_snapshot_survives_closed_store_and_uses_separate_files_and_events(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            store = MemoryStore(root / "memory", "task_reference_trace")
            reference = add_reference(store)
            ctx = initialization(store, [reference])
            recorder = trace.TraceRecorder(root / "trace")
            recorder.start()
            try:
                recorder.record_reference_initialization(ctx)
                frame = recorder.last_frame
                store.close()
                self.assertEqual(frame.entries[0].description, "这是用户提供的目标门参考图。")
                self.assertEqual(frame.entries[0].image, image_bytes())
                self.assertNotIn("nav", recorder._counts)
                self.assertEqual(recorder._counts["reference_init"], 1)
            finally:
                recorder.close()
                store.close()
            names = {path.name for path in (root / "trace").glob("*.png")}
            self.assertEqual(names, {"reference_init_0001.png"})
            events = [json.loads(line) for line in (root / "trace/events.jsonl").read_text().splitlines()]
            event = next(event for event in events if event["event"] == "reference_initialization")
            self.assertEqual(event["phase"], "reference_initialization")
            self.assertEqual(event["reference_ids"], ["reference_1"])
            self.assertFalse(any("base64" in json.dumps(event) for event in events))

    def test_long_description_pages_preserve_all_text_and_multiple_reference_assets(self):
        description = "\n".join(f"唯一段落{index:03d}：" + "参考细节" * 20 for index in range(70))
        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_reference_trace")
            try:
                first = add_reference(store, description)
                second = add_reference(store, "第二张参考图的独立说明。", "another.png")
                frame = trace.build_reference_initialization_frame(initialization(store, [first, second]))
                pages = trace._reference_pages(frame)
                first_lines = [line for entry, lines in pages if entry is frame.entries[0] for line in lines]
                self.assertEqual("".join(first_lines), description.replace("\n", ""))
                self.assertGreater(len(pages), 2)
                self.assertEqual(pages[-1][0].name, "another.png")
                self.assertEqual("".join(pages[-1][1]), "第二张参考图的独立说明。")
                canvas = trace.render_reference_initialization_frame(frame, *pages[0], page=1, pages=len(pages))
                self.assertEqual(canvas.width, 1680)
            finally:
                store.close()

    def test_missing_pillow_and_preview_failure_do_not_change_ready_status(self):
        ctx = SimpleNamespace(status="ready", store=Mock())
        with tempfile.TemporaryDirectory() as directory, patch.object(trace, "Image", None):
            recorder = trace.TraceRecorder(Path(directory))
            recorder.record_reference_initialization(ctx)
        self.assertEqual(ctx.status, "ready")
        ctx.store.assert_not_called()
        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            recorder._thread = object()
            with patch.object(trace, "build_reference_initialization_frame", side_effect=ValueError("bad preview")), \
                    patch.object(recorder, "event") as event:
                recorder.record_reference_initialization(ctx)
            event.assert_called_once_with("reference_initialization_error", phase="reference_initialization", error_type="ValueError")
        self.assertEqual(ctx.status, "ready")


class ReferenceInitializationWrapperTests(unittest.IsolatedAsyncioTestCase):
    async def test_runner_records_timing_but_finalizes_only_after_description_is_saved(self):
        recorder = SimpleNamespace(event=Mock(), record_run=Mock(), record_autonomous_run=Mock(),
                                   record_reference_initialization=Mock())
        ctx = SimpleNamespace(reference_initialization=True, store=None, cycle=0, model_requests=0,
                              status="initializing", references=[])
        hooks = SimpleNamespace(_llm_n=0, timings=lambda: [trace.ToolTiming("模型 #1", .5, "model")],
                                pending=lambda: [], partial_result=lambda: None)

        async def original(cls, agent, input, **kwargs):
            kwargs["hooks"]._llm_n += 1
            return SimpleNamespace(final_output="即将保存的原始说明")

        with patch.object(trace, "_make_timing_hooks", return_value=hooks):
            wrapped = trace._wrap_run(original, recorder)
            await wrapped(None, SimpleNamespace(name="Reference initializer"), [], context=ctx)
        recorder.record_reference_initialization.assert_not_called()
        recorder.record_run.assert_not_called()
        recorder.record_autonomous_run.assert_not_called()
        self.assertEqual(ctx.model_requests, 1)
        self.assertEqual(len(ctx.trace_timings), 1)
        self.assertGreaterEqual(ctx.trace_total_s, 0)
        ctx.status = "ready"
        ctx.trace_finalize(ctx)
        recorder.record_reference_initialization.assert_called_once_with(ctx)
        self.assertTrue(all(call.kwargs.get("phase") == "reference_initialization" for call in recorder.event.call_args_list))


if Model is not None:
    class OfflineInitializationModel(Model):
        """Real SDK Model interface, with no provider client or network access."""
        def __init__(self, output=None, error=None, checkpoint=None):
            self.output, self.error, self.checkpoint = output, error, checkpoint
            self.requests = []

        def __str__(self):
            return "offline-reference-trace-model"

        async def get_response(self, system_instructions, input, model_settings, tools, output_schema,
                               handoffs, tracing, **kwargs):
            self.requests.append({"input": input, "tools": list(tools), "handoffs": list(handoffs)})
            if len(self.requests) != 1:
                raise AssertionError("Reference initialization must never retry the fake model")
            if self.checkpoint:
                self.checkpoint()
            if self.error is not None:
                raise self.error
            message = ResponseOutputMessage(id="reference_trace_message", type="message", role="assistant",
                status="completed", content=[ResponseOutputText(type="output_text",
                    text=json.dumps(self.output, ensure_ascii=False), annotations=[])])
            return ModelResponse(output=[message], usage=Usage(), response_id="offline_reference_trace")

        async def stream_response(self, *args, **kwargs):
            raise AssertionError("No network or streaming is used in these tests")
            yield


@unittest.skipIf(Model is None, "Agents SDK/MCP is unavailable")
class RealReferenceInitializationTraceTests(unittest.IsolatedAsyncioTestCase):
    async def exercise(self, *, fail):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shared = task_references.ensure_shared_directories(root / "library")
            original = image_bytes()
            (shared / "images/ref.png").write_bytes(original)
            store = MemoryStore(root / "memory", "reference_trace_integration")
            refs = task_references.import_references(store, ["images/ref.png"], "source_request_1", shared_root=shared)
            recorder = trace.TraceRecorder(root / "trace")
            recorder.start()
            description = "门框为深色，门右侧有把手。\n这是参考照片，不代表机器人当前位置。"
            snapshots = []
            finalize = recorder.record_reference_initialization

            def checkpoint():
                self.assertIsNone(recorder.last_frame)
                self.assertIsNone(refs[0].description_record_id)
                self.assertEqual(store.list_records(kind="reference_description")["records"], [])

            model = OfflineInitializationModel(
                {"references": [{"reference_id": refs[0].reference_id,
                                 "name": "目标门参考", "description": description}]},
                error=RuntimeError("PROVIDER_SECRET_MUST_NOT_ENTER_TRACE") if fail else None,
                checkpoint=checkpoint)

            def capture_finalization(context):
                self.assertEqual(len(model.requests), 1)
                snapshots.append(context)
                if fail:
                    self.assertEqual(context.status, "failed")
                    self.assertIsNone(refs[0].description_record_id)
                    self.assertEqual(len(store.list_records(kind="reference_initialization_error")["records"]), 1)
                else:
                    self.assertEqual(context.status, "ready")
                    self.assertIn(refs[0].description_record_id, context.record_ids)
                    self.assertEqual(store.get_record(refs[0].description_record_id)["content"]["description"], description)
                finalize(context)

            # Patch only Runner's outer decorator. Its original SDK execution,
            # schema validation, initialization hooks and recorder are all real.
            original_run = Runner.run.__func__
            wrapped = trace._wrap_run(original_run, recorder)
            try:
                with patch.object(recorder, "record_reference_initialization", side_effect=capture_finalization), \
                        patch.object(Runner, "run", classmethod(wrapped)):
                    if fail:
                        with self.assertRaises(task_references.ReferenceInitializationError):
                            await task_references.understand_references(store, refs, "寻找参考图中的门", model,
                                                                       ModelSettings(), math.inf)
                    else:
                        await task_references.understand_references(store, refs, "寻找参考图中的门", model,
                                                                   ModelSettings(), math.inf)
                self.assertEqual(len(snapshots), 1)
                self.assertEqual(len(model.requests), 1)
                self.assertEqual((model.requests[0]["tools"], model.requests[0]["handoffs"]), ([], []))
                parts = [part for message in model.requests[0]["input"] for part in message.get("content", [])
                         if isinstance(part, dict) and part.get("type") == "input_image"]
                self.assertEqual(base64.b64decode(parts[0]["image_url"].partition(",")[2]), original)
                frame = recorder.last_frame
                self.assertIsInstance(frame, trace.ReferenceInitializationFrame)
                self.assertEqual(frame.entries[0].image, original)
                self.assertEqual(frame.entries[0].description, "" if fail else description)
                self.assertEqual(frame.status, "failed" if fail else "ready")
                self.assertEqual(len(frame.calls), 1)
                self.assertEqual(frame.calls[0].kind, "model")
                self.assertGreaterEqual(frame.calls[0].seconds, 0)
                self.assertEqual(snapshots[0].model_requests, 1)
                requests = store.list_records(kind="model_request")["records"]
                self.assertEqual(len(requests), 1)
                self.assertEqual(requests[0]["cycle"], 0)
                if fail:
                    saved_error = store.list_records(kind="reference_initialization_error")["records"][0]
                    self.assertIn("RuntimeError", store.get_record(saved_error["record_id"])["content"]["error"])
                    self.assertNotIn("PROVIDER_SECRET_MUST_NOT_ENTER_TRACE", frame.error)
                self.assertEqual(store.get_image(refs[0].image_id)[1], original)
                self.assertNotIn("nav", recorder._counts)
                self.assertEqual(recorder._counts["reference_init"], 1)
                # A subsequent navigation page starts at one and carries only
                # its own model counter; initialization did not consume a batch.
                nav = SimpleNamespace(autonomous=True, cycle=1, store=None, goal="后续导航",
                    batch_calls=[], batches_used=0, batch_limit=5, model_requests=1,
                    initial_input=[], prompt_record_ids=[], model_record_ids=[], final_record_id=None,
                    terminal_result={"kind": "answer", "receipt": {"answered": True, "answer": "下一轮"}},
                    trace_written=False)
                recorder.record_autonomous_run(nav, calls=[trace.ToolTiming("模型 #1", .1, "model")], total_s=.1)
                self.assertEqual(recorder.last_frame.index, 1)
                self.assertEqual(recorder.last_frame.model_count, 1)
                self.assertEqual(recorder.last_frame.batches_used, 0)
                store.close()  # Queued reference pages must not query it again.
            finally:
                recorder.close()
                store.close()
            names = {path.name for path in (root / "trace").glob("*.png")}
            self.assertEqual(names, {"reference_init_0001.png", "nav_0001.png"})
            events_text = (root / "trace/events.jsonl").read_text(encoding="utf-8")
            events = [json.loads(line) for line in events_text.splitlines()]
            initialization = next(event for event in events if event["event"] == "reference_initialization")
            self.assertEqual(initialization["phase"], "reference_initialization")
            self.assertEqual(len(initialization["timings"]), 1)
            self.assertFalse(any(event["event"] == "round_timing" for event in events))
            self.assertNotIn("PROVIDER_SECRET_MUST_NOT_ENTER_TRACE", events_text)
            self.assertNotIn("frame_error", [event["event"] for event in events])

    async def test_real_sdk_success_finalizes_after_description_and_keeps_navigation_separate(self):
        await self.exercise(fail=False)

    async def test_real_sdk_model_failure_keeps_error_original_asset_and_initialization_page(self):
        await self.exercise(fail=True)


if __name__ == "__main__":
    unittest.main()
