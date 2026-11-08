import asyncio
import base64
import io
import json
import queue
import threading
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

from legacy_agent import requires_agents
from agent_harness.trace_recorder import (
    PLACEHOLDER,
    IMAGE_SLOTS,
    ToolTiming,
    TraceRecorder,
    _timing_rows,
    _image_call_status,
    _image_dimensions,
    http_phases,
    _wrap_run,
    _wrap,
    build_frame,
    image_content_box,
    render_frame,
)


def _png(color, size=(32, 24)) -> str:
    buf = io.BytesIO()
    Image.new("RGB", size, color).save(buf, format="PNG")
    return "data:image/png;base64," + base64.b64encode(buf.getvalue()).decode("ascii")


def _call(call_id, name, arguments="{}"):
    return SimpleNamespace(
        type="tool_call_item",
        call_id=call_id,
        tool_name=name,
        raw_item=SimpleNamespace(arguments=arguments),
    )


def _output(call_id, output):
    return SimpleNamespace(type="tool_call_output_item", call_id=call_id, output=output)


def _result():
    phone = [{"type": "text", "text": '{"ok":true,"age_ms":12,"error":null}'},
             {"type": "image", "image_url": _png((255, 0, 0), (64, 48))}]
    depth = [{"type": "text", "text": '{"ok":true,"center_m":1.2,"age_ms":8}'},
             {"type": "image", "image_url": _png((0, 180, 40), (85, 48))}]
    livox = '{"ok":true,"livox_cloud":{"sample_xyz_m":[[1,2,3]]}}'
    health = '{"d435":{"fresh":true},"livox_cloud":true,"livox_imu":false}'
    step_args = '{"lx":0.0,"ly":0.2,"rx":-0.1,"duration_s":1.2}'
    step_out = '{"ok":true,"accepted":true,"lx":0.0,"ly":0.2,"rx":-0.1,"duration_s":1.2}'
    items = [
        _call("1", "observe_phone_image"),
        _output("1", phone),
        _call("2", "observe_d435"),
        _output("2", depth),
        _call("3", "VLN sensors.observe_livox"),
        _output("3", livox),
        _call("4", "sensor_health"),
        _output("4", health),
        _call("5", "step", step_args),
        _output("5", step_out),
    ]
    return SimpleNamespace(
        new_items=items,
        final_output='VLN {"verdict":"step","box":"center","range":"far","reason":"向前靠近箱子"}',
    )


def _center(image, slot, frame):
    x0, y0, x1, y1 = image_content_box(slot, frame)
    return image.getpixel(((x0 + x1) // 2, (y0 + y1) // 2))


def _corner(image, slot, frame):
    x0, y0, _x1, _y1 = image_content_box(slot, frame)
    return image.getpixel((x0 + 2, y0 + 2))


class TraceRecorderTests(unittest.TestCase):
    def _assert_close_drains_slow_writer(self, delay, capacity):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            recorder._queue = queue.Queue(maxsize=capacity)
            started = threading.Event()
            release = threading.Event()
            written = []

            def write(frame):
                if not written:
                    started.set()
                    release.wait(timeout=10)
                written.append(frame.index)

            recorder._write = write
            recorder.start()
            timer = threading.Timer(delay, release.set)
            try:
                recorder.record_run(SimpleNamespace(name="VLN Navigator"), "第一轮", None)
                self.assertTrue(started.wait(timeout=1))
                recorder.record_run(SimpleNamespace(name="VLN Navigator"), "第二轮", None)
                timer.start()
                recorder.close()
                self.assertFalse(recorder._thread.is_alive())
                self.assertEqual(written, [1, 2])
                self.assertEqual(recorder._queue.unfinished_tasks, 0)
            finally:
                release.set()
                recorder.close()
                recorder._thread.join(timeout=2)
                timer.cancel()

    def test_close_drains_rendering_that_exceeds_the_old_five_second_timeout(self):
        self._assert_close_drains_slow_writer(delay=5.3, capacity=8)

    def test_close_does_not_discard_a_frame_when_the_queue_is_full(self):
        self._assert_close_drains_slow_writer(delay=2.3, capacity=1)

    def test_write_failure_is_logged_and_does_not_block_later_frames(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            written = []

            def write(frame):
                if frame.index == 1:
                    raise OSError("simulated trace write failure")
                written.append(frame.index)

            recorder._write = write
            with patch("sys.stderr", new=io.StringIO()):
                recorder.start()
                recorder.record_run(SimpleNamespace(name="VLN Navigator"), "第一轮", None)
                recorder.record_run(SimpleNamespace(name="VLN Navigator"), "第二轮", None)
                recorder.close()
            self.assertEqual(written, [2])
            self.assertEqual(recorder._queue.unfinished_tasks, 0)
            events = [json.loads(line) for line in (Path(tmp) / "events.jsonl").read_text().splitlines()]
            failure = next(row for row in events if row["event"] == "frame_error")
            self.assertEqual((failure["kind"], failure["index"], failure["error_type"]), ("nav", 1, "OSError"))
            self.assertEqual(events[-1]["event"], "flush_end")
            self.assertEqual(events[-1]["pending"], 0)

    def test_render_reuses_prompt_layout_for_all_four_image_slots(self):
        from agent_harness import trace_recorder
        frame = build_frame(SimpleNamespace(name="VLN Navigator"), "用户任务：前往门口", _result())
        with patch.object(trace_recorder, "_prompt_lines", wraps=trace_recorder._prompt_lines) as layout:
            render_frame(frame)
            self.assertEqual(layout.call_count, 1)

    def test_wrap_stops_after_the_visible_limit_and_preserves_ellipsis(self):
        class Font:
            def __init__(self):
                self.calls = 0

            def getlength(self, text):
                self.calls += 1
                return len(text)

        for text, width, limit, expected in [
            ("", 3, 2, [""]),
            ("abcdef", 3, 2, ["abc", "def"]),
            ("abcdefg", 3, 2, ["abc", "de…"]),
            ("a\n\nb", 5, 2, ["a", "…"]),
            ("机器人向前走到门口", 4, 2, ["机器人向", "前走到…"]),
        ]:
            with self.subTest(text=text):
                self.assertEqual(_wrap(text, Font(), width, limit), expected)
        font = Font()
        self.assertEqual(_wrap("x" * 10000, font, 5, 2), ["xxxxx", "xxxx…"])
        self.assertLess(font.calls, 50)

    def test_build_frame_keeps_images_and_drops_livox(self):
        agent = SimpleNamespace(name="VLN Navigator")
        frame = build_frame(agent, "目标：走到木头箱子右侧", _result(), None)
        self.assertEqual(frame.kind, "nav")
        self.assertIn("observe_phone_image", frame.images)
        self.assertIn("observe_d435", frame.images)
        self.assertNotIn("observe_realsense_color", frame.images)
        names = [snap.name for snap in frame.texts]
        self.assertIn("step", names)
        self.assertIn("sensor_health", names)
        self.assertNotIn("observe_livox", names)
        blob = " ".join(snap.text + snap.name for snap in [*frame.images.values(), *frame.texts])
        self.assertNotIn("livox", blob.lower())
        self.assertNotIn("sample_xyz", blob)
        self.assertNotIn("Livox", " ".join(frame.sequence))
        self.assertIn("向前靠近箱子", frame.model_text)
        self.assertIn("ly", frame.texts[0].arguments)
        self.assertEqual(
            [call.name for call in frame.calls],
            ["observe_phone_image", "observe_d435", "observe_livox", "sensor_health", "step"],
        )

    def test_render_places_phone_depth_and_empty_color_slot(self):
        frame = build_frame(SimpleNamespace(name="VLN Navigator"), "目标：测试", _result(), None)
        frame.index = 7
        image = render_frame(frame)
        self.assertEqual(image.size[0], 1680)
        self.assertGreater(image.size[1], 700)
        self.assertEqual(_center(image, 0, frame), (255, 0, 0))
        self.assertEqual(_corner(image, 1, frame), PLACEHOLDER)
        self.assertEqual(_center(image, 2, frame), (0, 180, 40))
        self.assertEqual(_corner(image, 3, frame), PLACEHOLDER)

    def test_thread_writes_one_png_per_round(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            recorder.start()
            try:
                recorder.record_run(SimpleNamespace(name="VLN Navigator"), "目标：测试", _result(), None)
                recorder.record_run(SimpleNamespace(name="VLN Agent"), "前面有什么", _result(), None)
            finally:
                recorder.close()
            files = sorted(path.name for path in Path(tmp).glob("*.png"))
            self.assertEqual(files, ["chat_0001.png", "nav_0001.png"])
            events = [json.loads(line) for line in (Path(tmp) / "events.jsonl").read_text().splitlines()]
            self.assertEqual([row["file"] for row in events if row["event"] == "frame_written"], ["nav_0001.png", "chat_0001.png"])
            self.assertEqual(events[-1]["event"], "flush_end")
            self.assertEqual(events[-1]["pending"], 0)
            saved = Image.open(Path(tmp) / "nav_0001.png")
            frame = build_frame(SimpleNamespace(name="VLN Navigator"), "目标：测试", _result(), None)
            self.assertEqual(_center(saved, 0, frame), (255, 0, 0))

    @requires_agents
    def test_wrapper_records_failure_and_reraises(self):
        class Boom(Exception):
            pass

        boom = Boom("本圈工具调用次数用尽")
        boom.run_data = SimpleNamespace(new_items=_result().new_items[:4])

        class Dummy:
            @classmethod
            async def run(cls, starting_agent, input, **kwargs):
                raise boom

        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            recorder.start()
            wrapped = _wrap_run(Dummy.run.__func__, recorder)
            try:
                with self.assertRaises(Boom):
                    asyncio.run(wrapped(Dummy, SimpleNamespace(name="VLN Navigator"), "目标：测试"))
            finally:
                recorder.close()
            saved = list(Path(tmp).glob("nav_*.png"))
            self.assertEqual(len(saved), 1)
            image = Image.open(saved[0])
            frame = recorder.last_frame
            self.assertIsNotNone(frame)
            self.assertIsNotNone(frame.total_s)
            self.assertGreaterEqual(frame.total_s, 0)
            self.assertIn("目标：测试", frame.prompt)
            self.assertEqual(_center(image, 0, frame), (255, 0, 0))
            self.assertEqual(_center(image, 2, frame), (0, 180, 40))
            rows = [json.loads(line) for line in (Path(tmp) / "events.jsonl").read_text().splitlines()]
            failure = next(row for row in rows if row["event"] == "run_error")
            self.assertEqual(failure["error_type"], "Boom")

    @requires_agents
    def test_waiting_is_logged_live_and_cancellation_saves_completed_images(self):
        async def scenario(recorder):
            ready = asyncio.Event()

            class Dummy:
                @classmethod
                async def run(cls, starting_agent, input, **kwargs):
                    hooks = kwargs["hooks"]
                    ctx = SimpleNamespace(tool_name="observe_phone_image_hd", tool_call_id="hd")
                    tool = SimpleNamespace(name="observe_phone_image_hd")
                    await hooks.on_tool_start(ctx, starting_agent, tool)
                    await hooks.on_tool_end(ctx, starting_agent, tool, [
                        {"type": "image", "image_url": _png((0, 0, 255))},
                    ])
                    await hooks.on_llm_start(None, starting_agent, None, [])
                    ready.set()
                    await asyncio.Future()

            wrapped = _wrap_run(Dummy.run.__func__, recorder)
            task = asyncio.create_task(wrapped(Dummy, SimpleNamespace(name="VLN Navigator"), "private-task-text"))
            await asyncio.wait_for(ready.wait(), timeout=2)
            await asyncio.sleep(0.03)
            journal = (recorder.directory / "events.jsonl").read_text()
            rows = [json.loads(line) for line in journal.splitlines()]
            self.assertIn("model_start", [row["event"] for row in rows])
            waiting = [row for row in rows if row["event"] == "waiting"]
            self.assertTrue(waiting)
            self.assertEqual(waiting[-1]["pending"], ["模型 #1"])
            self.assertFalse(list(recorder.directory.glob("*.png")))
            self.assertNotIn("private-task-text", journal)
            self.assertNotIn("data:image", journal)
            task.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await task

        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            recorder.start()
            try:
                with patch("agent_harness.trace_recorder.PROGRESS_INTERVAL_S", 0.005):
                    asyncio.run(scenario(recorder))
            finally:
                recorder.close()
            frame = recorder.last_frame
            self.assertIn("CancelledError", frame.error)
            self.assertEqual(frame.images["observe_phone_image_hd"].pending_count, 0)
            image = Image.open(Path(tmp) / "nav_0001.png")
            self.assertEqual(_center(image, 1, frame), (0, 0, 255))
            rows = [json.loads(line) for line in (Path(tmp) / "events.jsonl").read_text().splitlines()]
            cancelled = next(row for row in rows if row["event"] == "run_cancelled")
            self.assertEqual(cancelled["error_type"], "CancelledError")

    @requires_agents
    def test_cancelling_the_first_model_request_still_writes_a_trace(self):
        class Dummy:
            @classmethod
            async def run(cls, starting_agent, input, **kwargs):
                await kwargs["hooks"].on_llm_start(None, starting_agent, None, [])
                raise asyncio.CancelledError()

        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            recorder.start()
            try:
                wrapped = _wrap_run(Dummy.run.__func__, recorder)
                with self.assertRaises(asyncio.CancelledError):
                    asyncio.run(wrapped(Dummy, SimpleNamespace(name="VLN Navigator"), "走向平台"))
            finally:
                recorder.close()
            self.assertTrue((Path(tmp) / "nav_0001.png").is_file())
            self.assertIn("CancelledError", recorder.last_frame.error)
            self.assertEqual(recorder.last_frame.calls[0].name, "模型 #1")

    def test_hd_image_has_its_own_slot_and_is_not_a_text_section(self):
        result = _result()
        result.new_items += [
            _call("hd", "VLN sensors.observe_phone_image_hd"),
            _output("hd", [{"type":"text","text":'{"ok":true,"width":1280,"height":720}'},
                           {"type":"image","image_url":_png((20,70,240),(1280,720))}]),
        ]
        frame = build_frame(SimpleNamespace(name="VLN Agent"), "检查高清图", result)
        self.assertEqual(len(IMAGE_SLOTS),4)
        self.assertIn("observe_phone_image_hd",frame.images)
        self.assertNotIn("observe_phone_image_hd",[s.name for s in frame.texts])
        self.assertEqual(_center(render_frame(frame),1,frame),(20,70,240))
        self.assertEqual(_image_call_status(frame.images['observe_phone_image_hd']),"本轮已调用 · 返回图像")
        self.assertEqual(_image_dimensions(frame.images['observe_phone_image_hd']),"原图 1280×720 · 返回图 1280×720")

    def test_batched_camera_outputs_keep_each_image_in_its_own_slot(self):
        tools = [('phone', 'observe_phone_image', (255, 0, 0)),
                 ('hd', 'observe_phone_image_hd', (0, 0, 255)),
                 ('depth', 'observe_d435', (0, 180, 40)),
                 ('rgb', 'observe_realsense_color', (180, 40, 180))]
        items = [_call(call_id, name) for call_id, name, _ in tools]
        items += [_output(call_id, [{'type': 'text', 'text': '{"ok":true}'},
                                    {'type': 'image', 'image_url': _png(color)}])
                  for call_id, _, color in reversed(tools)]
        frame = build_frame(SimpleNamespace(name='VLN Navigator'), '批量补充观测',
                            SimpleNamespace(new_items=items, final_output='完成观测'))
        image = render_frame(frame)
        for slot, (_, name, color) in enumerate(tools):
            with self.subTest(tool=name):
                self.assertEqual((frame.images[name].call_count, frame.images[name].count), (1, 1))
                self.assertEqual(_image_call_status(frame.images[name]), '本轮已调用 · 返回图像')
                self.assertEqual(_center(image, slot, frame), color)

    def test_four_slots_form_two_rows_and_two_columns(self):
        frame=build_frame(SimpleNamespace(name="VLN Agent"),"布局",_result())
        boxes=[image_content_box(i,frame) for i in range(4)]
        self.assertEqual(boxes[0][1],boxes[1][1])
        self.assertEqual(boxes[2][1],boxes[3][1])
        self.assertEqual(boxes[0][0],boxes[2][0])
        self.assertEqual(boxes[1][0],boxes[3][0])
        self.assertLess(boxes[0][2],boxes[1][0])
        self.assertLess(boxes[0][3],boxes[2][1])
        canvas=render_frame(frame)
        self.assertLess(boxes[3][3],canvas.height)

    def test_hd_not_called_never_reuses_a_previous_rounds_picture(self):
        result=SimpleNamespace(new_items=[_call('hd','observe_phone_image_hd'),_output('hd',[{'type':'image','image_url':_png((0,0,255))}])],final_output='ok')
        first=build_frame(SimpleNamespace(name="VLN Agent"),"第一轮",result)
        self.assertIsNotNone(first.images['observe_phone_image_hd'].image)
        second=build_frame(SimpleNamespace(name="VLN Agent"),"第二轮",_result())
        self.assertNotIn('observe_phone_image_hd',second.images)
        self.assertEqual(_image_call_status(second.images.get('observe_phone_image_hd')),'本轮未调用')
        self.assertEqual(_corner(render_frame(second),1,second),PLACEHOLDER)

    def test_called_hd_without_output_is_not_labelled_not_called(self):
        result=SimpleNamespace(new_items=[_call('hd','observe_phone_image_hd')],final_output=None)
        frame=build_frame(SimpleNamespace(name="VLN Agent"),"超时",result)
        snap=frame.images['observe_phone_image_hd']
        self.assertEqual((snap.call_count,snap.count,snap.pending_count),(1,0,1))
        self.assertEqual(_image_call_status(snap),'本轮已调用 · 尚无返回')
        render_frame(frame)

    def test_timing_hook_alone_still_records_a_started_hd_call(self):
        frame=build_frame(SimpleNamespace(name="VLN Agent"),"异常",None,
                          calls=[ToolTiming('observe_phone_image_hd',.2)])
        self.assertEqual(_image_call_status(frame.images['observe_phone_image_hd']),'本轮已调用 · 尚无返回')

    def test_hd_called_without_an_available_image_is_explicit(self):
        result=SimpleNamespace(new_items=[_call('hd','observe_phone_image_hd'),_output('hd',[{'type':'text','text':'{"ok":false,"error":"stale"}'}])],final_output='no image')
        frame=build_frame(SimpleNamespace(name="VLN Agent"),"检查",result)
        self.assertEqual(_image_call_status(frame.images['observe_phone_image_hd']),'本轮已调用 · 未获得图像')
        render_frame(frame)

    def test_repeated_hd_call_with_missing_return_is_visible(self):
        result=SimpleNamespace(new_items=[_call('one','observe_phone_image_hd'),_output('one',[{'type':'image','image_url':_png((0,0,255))}]),_call('two','observe_phone_image_hd')],final_output=None)
        frame=build_frame(SimpleNamespace(name="VLN Agent"),"两次",result)
        snap=frame.images['observe_phone_image_hd']
        self.assertEqual((snap.call_count,snap.count,snap.pending_count),(2,1,1))
        self.assertIn('另有 1 次未返回',_image_call_status(snap))

    def test_dimension_caption_reads_actual_returned_pixels(self):
        result=SimpleNamespace(new_items=[_call('hd','observe_phone_image_hd'),_output('hd',[{'type':'text','text':'{"width":1280,"height":720,"jpeg_width":1280}'},{'type':'image','image_url':_png((0,0,255),(640,360))}])],final_output='ok')
        frame=build_frame(SimpleNamespace(name="VLN Agent"),"分辨率",result)
        self.assertEqual(_image_dimensions(frame.images['observe_phone_image_hd']),'原图 1280×720 · 返回图 640×360')

    @requires_agents
    def test_full_prompt_and_mcp_times(self):
        prompt = "用户任务：走到办公桌前方1米\n锁定的参照：左侧办公桌\n这一圈先观察再决定。"
        calls = [
            ToolTiming("observe_phone_image", 0.842),
            ToolTiming("observe_livox", 0.210),
            ToolTiming("step", 0.044),
        ]
        frame = build_frame(
            SimpleNamespace(name="VLN Navigator"),
            prompt,
            _result(),
            None,
            calls=calls,
            total_s=12.5,
        )
        self.assertEqual(frame.prompt, prompt)
        self.assertEqual(frame.total_s, 12.5)
        self.assertEqual([call.name for call in frame.calls], ["observe_phone_image", "observe_livox", "step"])
        rows = _timing_rows(frame)
        self.assertTrue(any(row.startswith("其余（含模型）") for row in rows))
        split = build_frame(
            SimpleNamespace(name="VLN Navigator"),
            prompt,
            _result(),
            None,
            calls=[
                ToolTiming("模型 #1", 8.2, "model"),
                ToolTiming("observe_phone_image", 0.05, "mcp"),
                ToolTiming("模型 #2", 6.4, "model"),
                ToolTiming("step", 0.04, "mcp"),
            ],
            total_s=14.8,
        )
        split_rows = _timing_rows(split)
        self.assertEqual(split_rows[0], "1. 模型 #1  8.200s")
        self.assertEqual(split_rows[2], "3. 模型 #2  6.400s")
        self.assertTrue(any(row.startswith("模型合计  14.60s") for row in split_rows))
        self.assertTrue(any(row.startswith("MCP 合计  0.090s") for row in split_rows))
        self.assertFalse(any("其余（含模型）" in row for row in split_rows))
        image = render_frame(frame)
        self.assertEqual(_center(image, 0, frame), (255, 0, 0))
        self.assertGreater(image.size[1], 900)

        class Dummy:
            @classmethod
            async def run(cls, starting_agent, input, **kwargs):
                hooks = kwargs["hooks"]
                await hooks.on_llm_start(None, starting_agent, None, [])
                await asyncio.sleep(0.02)
                await hooks.on_llm_end(None, starting_agent, None)
                ctx = SimpleNamespace(tool_name="observe_d435", tool_call_id="d")
                tool = SimpleNamespace(name="observe_d435")
                await hooks.on_tool_start(ctx, starting_agent, tool)
                await asyncio.sleep(0.02)
                await hooks.on_tool_end(ctx, starting_agent, tool, "{}")
                await hooks.on_llm_start(None, starting_agent, None, [])
                await asyncio.sleep(0.02)
                await hooks.on_llm_end(None, starting_agent, None)
                return SimpleNamespace(new_items=[], final_output="ok")

        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            recorder.start()
            wrapped = _wrap_run(Dummy.run.__func__, recorder)
            try:
                asyncio.run(wrapped(Dummy, SimpleNamespace(name="VLN Agent"), prompt))
            finally:
                recorder.close()
            saved = recorder.last_frame
            self.assertEqual(saved.prompt, prompt)
            self.assertGreaterEqual(saved.total_s, 0.06)
            self.assertEqual([call.name for call in saved.calls], ["模型 #1", "observe_d435", "模型 #2"])
            self.assertEqual([call.kind for call in saved.calls], ["model", "mcp", "model"])
            self.assertGreaterEqual(saved.calls[0].seconds, 0.02)
            self.assertGreaterEqual(saved.calls[1].seconds, 0.02)
            self.assertIsNone(saved.calls[0].network_s)

    def test_http_phases_split_network_and_server(self):
        marks = {
            "connect_tcp.started": 0.0,
            "connect_tcp.complete": 0.04,
            "start_tls.complete": 0.08,
            "send_request_headers.started": 0.09,
            "send_request_body.complete": 0.11,
            "receive_response_headers.complete": 3.11,
            "receive_response_body.complete": 3.13,
        }
        phases = http_phases(marks)
        self.assertAlmostEqual(phases["network_s"], 0.16)
        self.assertAlmostEqual(phases["server_s"], 2.96)
        self.assertTrue(phases["estimate"])

        reused = http_phases(
            {
                "send_request_headers.started": 1.0,
                "send_request_body.complete": 1.02,
                "receive_response_headers.complete": 4.02,
                "receive_response_body.complete": 4.04,
            },
            remembered_rtt=0.04,
        )
        self.assertAlmostEqual(reused["network_s"], 0.08)
        self.assertAlmostEqual(reused["server_s"], 2.96)

        measured = http_phases(marks, server_header_s=2.5)
        self.assertFalse(measured["estimate"])
        self.assertAlmostEqual(measured["server_s"], 2.5)
        self.assertAlmostEqual(measured["network_s"], 0.62)

        unknown = http_phases(
            {
                "send_request_headers.started": 1.0,
                "send_request_body.complete": 1.02,
                "receive_response_headers.complete": 4.02,
            }
        )
        self.assertIsNone(unknown["network_s"])

        frame = build_frame(
            SimpleNamespace(name="VLN Navigator"),
            "prompt",
            _result(),
            None,
            calls=[
                ToolTiming("模型 #1", 3.12, "model", network_s=0.16, server_s=2.96, estimate=True),
                ToolTiming("observe_phone_image", 0.04, "mcp"),
            ],
            total_s=3.2,
        )
        rows = _timing_rows(frame)
        self.assertEqual(rows[0], "1. 模型 #1  3.120s（网络 0.160s，模型约 2.960s）")
        self.assertTrue(any(row.startswith("模型合计  3.120s（网络 0.160s，模型约 2.960s）") for row in rows))


if __name__ == "__main__":
    unittest.main()
