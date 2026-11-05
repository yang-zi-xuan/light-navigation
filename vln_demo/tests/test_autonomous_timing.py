"""Offline timing/scope contracts for autonomous overview and acquisition pages."""
import io
import json
import re
import tempfile
import unittest
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

from agent_harness import trace_recorder as trace


class EmptyStore:
    task_id = "timing_test"

    def get_record(self, record_id):
        raise KeyError(record_id)


def timing(name, start, end, *, call_id="", model_request=None, batch=None, **overrides):
    epoch = datetime(2026, 11, 1, 16, 20)
    values = dict(name=name, seconds=end - start,
                  kind="model" if name.startswith("模型 #") else "mcp",
                  started_s=start, ended_s=end,
                  started_at=(epoch + timedelta(seconds=start)).isoformat(timespec="milliseconds"),
                  ended_at=(epoch + timedelta(seconds=end)).isoformat(timespec="milliseconds"),
                  call_id=call_id, model_request=model_request, batch=batch)
    return trace.ToolTiming(**{**values, **overrides})


def call(call_id, name, batch, model_request, seconds, **overrides):
    values = dict(call_id=call_id, name=name, batch=batch, model_request=model_request, seconds=seconds,
                  arguments={}, record_id="request-" + call_id, result_record_id="result-" + call_id,
                  output={"content": [{"type": "text", "text": json.dumps({"ok": True, "source": call_id})}]})
    return {**values, **overrides}


def sample_context(raw_calls=None, **overrides):
    if raw_calls is None:
        raw_calls = [call("phone", "observe_phone_image", 1, 1, .015),
                     call("pocket-left", "observe_pocket3_at", 2, 2, 4.915),
                     call("pocket-right", "observe_pocket3_at", 3, 3, 4.032),
                     call("move", "step", None, 4, .010)]
    values = dict(autonomous=True, cycle=2, store=EmptyStore(), goal="寻找敞开的门",
                  batch_limit=5, batches_used=3, model_requests=4, batch_calls=raw_calls,
                  initial_input=[{"role": "user", "content": "本轮初始任务提示"}],
                  prompt_record_ids=["initial-prompt"],
                  model_record_ids=["model-record-1", "model-record-2", "model-record-3", "model-record-4"],
                  final_record_id="round-final", trace_written=False,
                  terminal_result={"kind": "step", "reason": "FINAL_STEP_ONLY_IN_OVERVIEW",
                                   "arguments": {"ly": .8, "duration_s": 10},
                                   "receipt": {"ok": True, "accepted": True}, "model_requests": 4})
    values.update(overrides)
    if "terminal_result" not in overrides:
        values["terminal_result"]["model_requests"] = values["model_requests"]
    return SimpleNamespace(**values)


def sample_timings():
    return [timing("模型 #1", 0, 3.2, model_request=1),
            timing("observe_phone_image", 3.2, 3.215, call_id="phone", model_request=1, batch=1),
            timing("模型 #2", 3.215, 8.315, model_request=2),
            timing("observe_pocket3_at", 8.315, 13.230, call_id="pocket-left", model_request=2, batch=2),
            timing("模型 #3", 13.230, 60.176, model_request=3),
            timing("observe_pocket3_at", 60.176, 64.208, call_id="pocket-right", model_request=3, batch=3),
            timing("模型 #4", 64.208, 68.090, model_request=4),
            timing("step", 68.090, 68.100, call_id="move", model_request=4)]


def section_text(frame, batch_calls=None):
    return "\n".join(title + "\n" + body for title, body in trace._autonomous_sections(frame, batch_calls))


def timing_text(frame, batch_calls=None):
    return "\n".join(trace._autonomous_timing_rows(frame, batch_calls))


class AutonomousTimingTests(unittest.TestCase):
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

    def make_frame(self):
        return trace.build_autonomous_frame(sample_context(), calls=sample_timings(), total_s=68.1)

    def test_old_six_argument_timing_constructor_and_new_frame_fields_are_preserved(self):
        old = trace.ToolTiming("模型 #1", 3.12, "model", .16, 2.96, True)
        self.assertEqual((old.name, old.network_s, old.server_s, old.estimate), ("模型 #1", .16, 2.96, True))
        self.assertIsNone(old.model_request)
        frame = self.make_frame()
        self.assertEqual(len(frame.calls), 8)
        self.assertEqual([item.call_id for item in frame.calls if item.kind == "mcp"],
                         ["phone", "pocket-left", "pocket-right", "move"])
        self.assertEqual(frame.batch_limit, 5)
        self.assertEqual(frame.goal, "寻找敞开的门")
        self.assertEqual([item.model_request for item in frame.batch_calls], [1, 2, 3, 4])
        self.assertAlmostEqual(frame.batch_calls[2].seconds, 4.032)

    def test_overview_keeps_all_requests_total_and_final_decision(self):
        frame = self.make_frame()
        text = section_text(frame) + "\n" + timing_text(frame)
        self.assertIn("3/5", text)
        self.assertRegex(text, r"模型请求\s*4\s*次")
        self.assertIn(trace._format_seconds(68.1), text)
        self.assertIn("FINAL_STEP_ONLY_IN_OVERVIEW", text)
        for number in range(1, 5):
            self.assertRegex(text, rf"模型\s*#{number}\b")
        for seconds in (.015, 4.915, 4.032, 46.946):
            self.assertIn(trace._format_seconds(seconds), text)

    def test_batch_pages_only_show_their_model_call_and_record_scope(self):
        frame = self.make_frame()
        batches = {number: [item for item in frame.batch_calls if item.batch == number] for number in (1, 2, 3)}
        for number, calls in batches.items():
            with self.subTest(batch=number):
                text = section_text(frame, calls) + "\n" + timing_text(frame, calls)
                self.assertIn(f"{number}/5", text)
                self.assertRegex(text, rf"模型\s*#{number}\b")
                self.assertNotIn("68.1", text)
                self.assertNotRegex(text, r"模型请求\s*4\s*次")
                self.assertNotRegex(text, r"模型\s*#4\b")
                self.assertNotIn("FINAL_STEP_ONLY_IN_OVERVIEW", text)
                self.assertNotIn("round-final", text)
                self.assertIn("result-" + calls[0].call_id, text)
                for other in frame.batch_calls:
                    if other.batch != number:
                        self.assertNotIn("result-" + other.call_id, text)
                for other in range(1, 5):
                    if other != number:
                        self.assertNotIn(f"model-record-{other}", text)
                if number in (1, 2):
                    self.assertNotIn(trace._format_seconds(46.946), text)
                else:
                    self.assertIn(trace._format_seconds(46.946), text)
        self.assertIn(trace._label("observe_phone_image"), section_text(frame, batches[1]))
        self.assertNotIn(trace._label("observe_pocket3_at"), section_text(frame, batches[1]))
        self.assertNotIn(trace._label("observe_phone_image"), section_text(frame, batches[2]))

    def test_same_named_camera_calls_keep_their_own_duration_by_call_id(self):
        frame = self.make_frame()
        second = timing_text(frame, [frame.batch_calls[1]])
        third = timing_text(frame, [frame.batch_calls[2]])
        self.assertIn(trace._format_seconds(4.915), second)
        self.assertNotIn(trace._format_seconds(4.032), second)
        self.assertIn(trace._format_seconds(4.032), third)
        self.assertNotIn(trace._format_seconds(4.915), third)

    def test_parallel_wall_clock_is_distinct_from_tool_accumulation(self):
        raw = [call("a", "observe_phone_image", 1, 1, 4), call("b", "sensor_health", 1, 1, 2)]
        timings = [timing("模型 #1", 9, 12, model_request=1),
                   timing("observe_phone_image", 12, 16, call_id="a", model_request=1, batch=1),
                   timing("sensor_health", 13, 15, call_id="b", model_request=1, batch=1)]
        frame = trace.build_autonomous_frame(sample_context(raw, batches_used=1, model_requests=1),
                                             calls=timings, total_s=7)
        rows = trace._autonomous_timing_rows(frame, frame.batch_calls)
        for label, seconds in (("批次历时", 7), ("取数历时", 4), ("工具累计", 6)):
            self.assertTrue(any(label in row and trace._format_seconds(seconds) in row for row in rows), rows)

    def test_missing_legacy_association_is_not_guessed_from_tool_name(self):
        raw = call("old-camera", "observe_pocket3_at", 1, None, None)
        raw.pop("model_request")
        raw.pop("seconds")
        frame = trace.build_autonomous_frame(sample_context([raw], model_requests=1, batches_used=1),
            calls=[trace.ToolTiming("模型 #99", 46.946, "model"),
                   trace.ToolTiming("observe_pocket3_at", 12.345)], total_s=68.1)
        text = timing_text(frame, frame.batch_calls)
        self.assertRegex(text, r"未记录|未测得")
        self.assertNotIn("#99", text)
        self.assertNotIn(trace._format_seconds(12.345), text)
        self.assertNotIn("68.1", text)

    def test_network_split_distinguishes_reported_estimated_unknown_and_unattributed(self):
        timings = [timing("模型 #1", 0, 3.2, model_request=1, network_s=.2, server_s=2.6,
                          estimate=False, unattributed_s=.4,
                          phases={"network_s": .2, "server_s": 2.6, "server_header_s": 2.6, "estimate": False}),
                   timing("模型 #2", 4, 9.1, model_request=2, network_s=.15, server_s=4.95,
                          estimate=True, phases={"rtt_s": .05, "estimate": True}),
                   timing("模型 #3", 10, 56.946, model_request=3)]
        frame = trace.build_autonomous_frame(sample_context([]), calls=timings, total_s=56.946)
        rows = trace._autonomous_timing_rows(frame)
        text = "\n".join(rows)
        self.assertRegex(text, r"服务端报告|服务端上报")
        self.assertIn("估算", text)
        self.assertRegex(text, r"未归因|未分配")
        self.assertIn(trace._format_seconds(.4), text)
        unknown = next(row for row in rows if re.search(r"模型\s*#3\b", row))
        self.assertRegex(unknown, r"未测得|未记录")
        self.assertNotIn("纯推理", unknown)
        self.assertNotRegex(unknown, r"模型约\s*46\.9")

    def test_real_renderer_emits_correct_batch_title_and_scoped_text(self):
        frame = self.make_frame()
        real_text = trace.ImageDraw.ImageDraw.text
        for number in (1, 2, 3):
            drawn = []

            def capture(draw, xy, text, *args, **kwargs):
                drawn.append(str(text))
                return real_text(draw, xy, text, *args, **kwargs)

            with patch.object(trace.ImageDraw.ImageDraw, "text", new=capture):
                canvas = trace.render_autonomous_frame(frame, batch=number, pictures=[])
            buffer = io.BytesIO()
            canvas.save(buffer, format="PNG")
            self.assertTrue(buffer.getvalue().startswith(b"\x89PNG"))
            self.assertEqual(canvas.width, 1680)
            visible = "\n".join(drawn)
            self.assertIn(f"第{number}/5", visible.replace(" ", ""))
            self.assertNotIn("68.1", visible)
            self.assertNotIn("FINAL_STEP_ONLY_IN_OVERVIEW", visible)
            if number < 3:
                self.assertNotIn(trace._format_seconds(46.946), visible)
            else:
                self.assertIn(trace._format_seconds(46.946), visible)

    def test_recorded_events_keep_full_timing_identity_and_measurements(self):
        ctx, timings = sample_context(), sample_timings()
        timings[0].network_s, timings[0].server_s = .2, 2.6
        timings[0].unattributed_s = .4
        timings[0].phases = {"network_s": .2, "server_s": 2.6, "estimate": False}
        with tempfile.TemporaryDirectory() as directory:
            recorder = trace.TraceRecorder(Path(directory))
            with patch.object(trace, "render_autonomous_frame", return_value=Image.new("RGB", (1680, 20))):
                recorder.start()
                try:
                    recorder.record_autonomous_run(ctx, calls=timings, total_s=68.1)
                finally:
                    recorder.close()
            events = [json.loads(line) for line in (Path(directory) / "events.jsonl").read_text().splitlines()]

        def walk(value):
            if isinstance(value, dict):
                yield value
                for child in value.values():
                    yield from walk(child)
            elif isinstance(value, list):
                for child in value:
                    yield from walk(child)

        recorded = [row for row in walk(events) if "seconds" in row and "name" in row]
        camera = next(row for row in recorded if row.get("call_id") == "pocket-right")
        self.assertEqual((camera["model_request"], camera["batch"]), (3, 3))
        self.assertAlmostEqual(camera["seconds"], 4.032)
        self.assertEqual(camera["started_at"], timings[5].started_at)
        self.assertEqual(camera["ended_at"], timings[5].ended_at)
        model = next(row for row in recorded if row["name"] == "模型 #1")
        self.assertEqual(model["network_s"], .2)
        self.assertEqual(model["server_s"], 2.6)
        self.assertEqual(model["unattributed_s"], .4)
        self.assertEqual(model["phases"], timings[0].phases)
        self.assertFalse(any("base64" in json.dumps(row) for row in recorded))


if __name__ == "__main__":
    unittest.main()
