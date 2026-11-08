import base64
import io
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from PIL import Image

from legacy_agent import requires_agents
from agent_harness.trace_recorder import (
    IMAGE_SLOTS, TraceRecorder, _caption, _image_call_status, _make_timing_hooks, _pocket_details,
    _pocket_diagnostic_text,
    build_frame, image_content_box, image_slots, render_frame,
)


COLORS = {"low": (20, 180, 80), "hd": (180, 20, 140)}


def call(call_id="camera", name="observe_pocket3_at", **arguments):
    return SimpleNamespace(type="tool_call_item", call_id=call_id, tool_name=name,
                           raw_item={"arguments": json.dumps(arguments)})


def content(metadata, order=("hd", "low"), native=False):
    metadata = {**metadata, "image_stream_order": list(order)}
    parts = [{"type": "text", "text": json.dumps(metadata)}]
    for stream in order:
        buffer = io.BytesIO()
        Image.new("RGB", (64, 36), COLORS[stream]).save(buffer, format="PNG")
        data = base64.b64encode(buffer.getvalue()).decode("ascii")
        parts.append({"type": "image", **({"data": data, "mimeType": "image/png"} if native else
                                            {"image_url": "data:image/png;base64," + data})})
    return SimpleNamespace(content=parts) if native else parts


def metadata(pan=25, tilt=-10, ok=True):
    return {"sensor": "pocket3_observation", "ok": ok,
            "requested_position": {"pan_deg": pan, "tilt_deg": tilt},
            "reported_position": {"pan_deg": pan, "tilt_deg": tilt, "roll_deg": 0, "zoom_ratio": 1.0},
            "physical_arrival_confirmed": False,
            "frames": {"low": {"ok": ok, "width": 640, "height": 360},
                       "hd": {"ok": ok, "width": 1280, "height": 720}}}


def output(call_id="camera", data=None):
    return SimpleNamespace(type="tool_call_output_item", call_id=call_id, output=data)


def make_frame(items=(), user_input="导航到门口", error=None):
    return build_frame(SimpleNamespace(name="VLN Navigator"), user_input,
                       SimpleNamespace(new_items=list(items), final_output="完成观测"), error)


def log_text(frame):
    return next(s.text for s in frame.texts if s.name == "pocket3_observation_log")


class Pocket3DirectedTraceTests(unittest.TestCase):
    def test_native_and_normalized_images_follow_declared_stream_order(self):
        for native in [False, True]:
            with self.subTest(native=native):
                frame = make_frame([call(pan_deg=25, tilt_deg=-10, resolution="both"),
                                    output(data=content(metadata(), native=native))])
                self.assertEqual(image_slots(frame)[:4], IMAGE_SLOTS)
                self.assertEqual([name for name, _ in image_slots(frame)[4:]],
                                 ["observe_pocket3_image", "observe_pocket3_image_hd"])
                canvas = render_frame(frame)
                for index, stream in enumerate(["low", "hd"], 4):
                    x0, y0, x1, y1 = image_content_box(index, frame)
                    self.assertEqual(canvas.getpixel(((x0 + x1) // 2, (y0 + y1) // 2)), COLORS[stream])
                self.assertTrue(frame.pocket3["image_requested"])
                operation = frame.pocket3["operations"][0]
                self.assertEqual(operation["requested_position"], {"pan_deg": 25, "tilt_deg": -10})
                self.assertEqual(operation["reported_position"]["pan_deg"], 25)
                self.assertIn("pan=25°", log_text(frame))
                self.assertIn("目标", _caption(frame.images["observe_pocket3_image_hd"]))

    def test_failed_capture_keeps_target_and_explicit_missing_images(self):
        data = metadata(ok=False)
        data["error"] = "Pocket 3 state did not reach target before timeout"
        frame = make_frame([call(pan_deg=25, tilt_deg=-10, resolution="both"),
                            output(data=content(data, order=()))])
        self.assertTrue(frame.pocket3["image_requested"])
        self.assertEqual(frame.pocket3["operations"][0]["requested_position"]["tilt_deg"], -10)
        for name in ["observe_pocket3_image", "observe_pocket3_image_hd"]:
            self.assertIsNone(frame.images[name].image)
            self.assertEqual(_image_call_status(frame.images[name]), "本轮已调用 · 未获得图像")
        self.assertIn("timeout", log_text(frame))

    def test_pending_or_cancelled_capture_keeps_requested_angles(self):
        frame = make_frame([call(pan_deg=-40, tilt_deg=12, resolution="hd")], error=RuntimeError("cancelled"))
        self.assertEqual([name for name, _ in image_slots(frame)[4:]], ["observe_pocket3_image_hd"])
        snap = frame.images["observe_pocket3_image_hd"]
        self.assertEqual((snap.call_count, snap.count, snap.pending_count), (1, 0, 1))
        self.assertIn("pan=-40°", log_text(frame))
        self.assertIn("尚无返回", log_text(frame))

    def test_prefetched_state_is_visible_even_beyond_prompt_display_limit(self):
        state = {"ok": True, "fresh": True,
                 "controls": {"pan_deg": {"value": -15}, "tilt_deg": {"value": 20},
                              "zoom_ratio": {"value": 1.5}}}
        user_input = [{"role": "user", "content": "旧历史" * 10000},
                      {"role": "user", "content": "[Pocket 3 初始云台状态]\n" + json.dumps(state)}]
        frame = make_frame(user_input=user_input)
        self.assertNotIn("[Pocket 3 初始云台状态]", frame.prompt)
        self.assertFalse(frame.pocket3["image_requested"])
        self.assertEqual(frame.pocket3["initial_state"]["reported_position"],
                         {"pan_deg": -15, "tilt_deg": 20, "zoom_ratio": 1.5})
        self.assertIn("初始设备回读位置", log_text(frame))
        self.assertIn("本轮未调用Pocket3图像", log_text(frame))
        self.assertEqual(image_slots(frame), IMAGE_SLOTS)

    def test_state_or_control_lookup_is_not_counted_as_photography(self):
        frame = make_frame([call("state", "observe_pocket3_state"),
                            output("state", content({"ok": True, "controls": {"pan_deg": {"value": 3}}}, order=())),
                            call("control", "set_pocket3_control", control="pan_deg", value=20),
                            output("control", content({"ok": True, "applied_value": 20}, order=()))])
        self.assertFalse(frame.pocket3["image_requested"])
        self.assertIn("本轮未调用Pocket3图像", log_text(frame))
        self.assertIn("查询云台状态", log_text(frame))
        self.assertIn("云台控制", log_text(frame))
        self.assertIn("pan_deg=20", log_text(frame))
        self.assertEqual(image_slots(frame), IMAGE_SLOTS)

    def test_direct_image_reads_are_labeled_and_later_round_never_reuses_images(self):
        first = make_frame([call("legacy", "observe_pocket3_image"),
                            output("legacy", content({"ok": True}, order=("low",)))])
        second = make_frame()
        self.assertTrue(first.pocket3["image_requested"])
        self.assertIn("直接读图", log_text(first))
        self.assertFalse(second.pocket3["image_requested"])
        self.assertFalse(second.images)
        self.assertEqual(image_slots(second), IMAGE_SLOTS)

    def test_invalid_stream_mapping_does_not_put_a_photo_into_the_wrong_slot(self):
        parts = content(metadata())
        header = json.loads(parts[0]["text"])
        header["image_stream_order"] = ["low", "low"]
        parts[0]["text"] = json.dumps(header)
        frame = make_frame([call(pan_deg=25, tilt_deg=-10, resolution="both"), output(data=parts)])
        for snap in frame.images.values():
            self.assertIsNone(snap.image)
            self.assertTrue(snap.decode_error)

    def test_structured_round_event_records_called_and_uncalled_without_base64(self):
        with tempfile.TemporaryDirectory() as tmp:
            recorder = TraceRecorder(Path(tmp))
            recorder.start()
            try:
                recorder.record_run(SimpleNamespace(name="VLN Navigator"), "第一轮",
                                    SimpleNamespace(new_items=[], final_output="没有取图"))
                recorder.record_run(SimpleNamespace(name="VLN Navigator"), "第二轮",
                                    SimpleNamespace(new_items=[call(pan_deg=25, tilt_deg=-10, resolution="both"),
                                                               output(data=content(metadata()))], final_output="已取图"))
            finally:
                recorder.close()
            events = [json.loads(line) for line in (Path(tmp) / "events.jsonl").read_text().splitlines()]
            rounds = [e for e in events if e["event"] == "pocket3_round"]
            self.assertEqual([e["image_requested"] for e in rounds], [False, True])
            self.assertEqual(rounds[1]["operations"][0]["requested_position"]["pan_deg"], 25)
            self.assertNotIn("base64", json.dumps(rounds))


@requires_agents
class Pocket3HookEventTests(unittest.IsolatedAsyncioTestCase):
    async def test_timeout_event_and_legacy_log_identify_stage_angles_and_pending_streams(self):
        for stage, axis, label, pending, reason in (
                ("confirm_pan", "pan_deg", "水平转向确认", ["low"], "angle_tolerance"),
                ("confirm_tilt", "tilt_deg", "俯仰转向确认", ["low"], "readback_stability"),
                ("read_images", None, "等待新图像", ["hd"], "new_images")):
            with self.subTest(stage=stage):
                data = {**metadata(ok=False), "stage": stage, "failure_stage": stage,
                        "waiting_axis": axis, "wait_reason": reason, "error_code": "observation_timeout",
                        "angle_error_deg": {"pan_deg": 0.7, "tilt_deg": 5.1},
                        "angle_tolerance_deg": {"pan_deg": 5.0, "tilt_deg": 5.0},
                        "pending_streams": pending, "error": "timed out during " + stage,
                        "jpeg_base64": "SHOULD_NOT_ENTER_EVENTS"}
                events = []
                hooks = _make_timing_hooks(None, lambda event, **details: events.append({"event": event, **details}))
                context = SimpleNamespace(tool_call_id="timeout", tool_name="observe_pocket3_at",
                                          tool_arguments='{"pan_deg":25,"tilt_deg":-10,"resolution":"both"}')
                tool = SimpleNamespace(name="observe_pocket3_at")
                await hooks.on_tool_start(context, None, tool)
                await hooks.on_tool_end(context, None, tool,
                                        content(data, order=(), native=True))
                self.assertEqual([event["event"] for event in events], ["tool_start", "tool_end"])
                event = events[-1]
                self.assertEqual(event["failure_stage"], stage)
                self.assertEqual(event["waiting_axis"], axis)
                self.assertEqual(event["wait_reason"], reason)
                self.assertEqual(event["angle_error_deg"], data["angle_error_deg"])
                self.assertEqual(event["angle_tolerance_deg"], data["angle_tolerance_deg"])
                self.assertEqual(event["pending_streams"], pending)
                self.assertEqual(event["error_code"], "observation_timeout")
                self.assertNotIn("SHOULD_NOT_ENTER_EVENTS", json.dumps(events))
                frame = make_frame([call(pan_deg=25, tilt_deg=-10, resolution="both"),
                                    output(data=content(data, order=()))])
                text = log_text(frame)
                self.assertIn(label + "(" + stage + ")", text)
                self.assertIn("pan=0.7°/±5°", text)
                self.assertIn("tilt=5.1°/±5°", text)
                self.assertIn("待获取图流：" + ",".join(pending), text)
                self.assertIn("等待原因：", text)
                self.assertIn("(" + reason + ")", text)
                if axis:
                    self.assertIn("等待轴：" + axis, text)

    def test_diagnostic_fields_are_bounded_and_old_records_need_no_new_fields(self):
        details = _pocket_details("observe_pocket3_at", metadata={
            "stage": "future_stage", "angle_error_deg": {"pan_deg": float("nan"), "tilt_deg": "bad", "extra": 3},
            "angle_tolerance_deg": {"pan_deg": 5, "tilt_deg": True},
            "pending_streams": ["hd", "hd", "unexpected", {"jpeg_base64": "not_an_id"}],
            "unknown_field": {"jpeg_base64": "private_image"}})
        self.assertEqual(details["angle_error_deg"], {"pan_deg": None, "tilt_deg": None})
        self.assertEqual(details["angle_tolerance_deg"], {"pan_deg": 5, "tilt_deg": None})
        self.assertEqual(details["pending_streams"], ["hd"])
        self.assertNotIn("private_image", json.dumps(details))
        self.assertIn("future_stage", _pocket_diagnostic_text(details))
        for reason, label in (("fresh_post_command_state", "等待指令之后的新鲜状态"),
                              ("control_response", "等待控制回执")):
            detail = _pocket_details("observe_pocket3_at", metadata={"wait_reason": reason})
            self.assertEqual(detail["wait_reason"], reason)
            self.assertIn(label, _pocket_diagnostic_text(detail))
        self.assertEqual(_pocket_diagnostic_text(_pocket_details("observe_pocket3_at", metadata=metadata())), "")

    async def test_start_and_end_events_keep_target_and_readback_without_images(self):
        events = []
        hooks = _make_timing_hooks(None, lambda event, **details: events.append({"event": event, **details}))
        context = SimpleNamespace(tool_call_id="pocket", tool_name="observe_pocket3_at",
                                  tool_arguments='{"pan_deg":25,"tilt_deg":-10,"resolution":"both"}')
        tool = SimpleNamespace(name="observe_pocket3_at")
        await hooks.on_tool_start(context, None, tool)
        await hooks.on_tool_end(context, None, tool, content(metadata(), native=True))
        self.assertEqual([e["event"] for e in events], ["tool_start", "tool_end"])
        self.assertEqual(events[0]["requested_position"], {"pan_deg": 25, "tilt_deg": -10})
        self.assertEqual(events[1]["reported_position"]["tilt_deg"], -10)
        self.assertEqual(events[1]["image_stream_order"], ["hd", "low"])
        self.assertNotIn("base64", json.dumps(events))


if __name__ == "__main__":
    unittest.main()
