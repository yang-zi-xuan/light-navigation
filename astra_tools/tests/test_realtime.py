import asyncio
import base64
from contextlib import redirect_stderr
import functools
import hashlib
from http import HTTPStatus
import io
import json
import os
import tempfile
import threading
import time
import unittest
from unittest.mock import AsyncMock, patch

from agent_harness import amap_switch
from agent_harness.realtime import Session, _run, catalogue, main
from agent_harness.realtime_diagnostics import AudioUploadWindow
from agent_harness.realtime_video import VideoFrame
from agent_harness.codex_runtime import RobotRuntime


def frame(source, stamp, data, **metadata):
    return VideoFrame(source, stamp, stamp, base64.b64encode(data).decode("ascii"),
                      hashlib.sha256(data).hexdigest(), **metadata)


class Socket:
    def __init__(self):
        self.inbox = asyncio.Queue()
        self.sent = []
        self.ready_received = False

    async def send(self, payload):
        message = json.loads(payload)
        self.sent.append((time.monotonic(), message))
        if message["type"] == "session.create":
            self.push("session.created")
        elif message["type"] == "session.close":
            self.push("session.closed")

    async def recv(self):
        message = await self.inbox.get()
        if json.loads(message)["type"] == "session.created":
            self.ready_received = True
        return message

    def __aiter__(self):
        return self

    async def __anext__(self):
        return await self.recv()

    def push(self, kind, **data):
        self.inbox.put_nowait(json.dumps({"type": kind, **data}))

    def call(self, call_id, name, **args):
        self.push("response.function_call_arguments.done", items=[
            {"call_id": call_id, "name": name, "arguments": json.dumps(args)}
        ])

    def transcribe(self, item_id, transcript):
        self.push("conversation.item.input_audio_transcription.started", item_id=item_id)
        self.push("conversation.item.input_audio_transcription.completed", item_id=item_id,
                  text=transcript)

    async def wait_for(self, predicate):
        async def poll():
            while True:
                for timestamp, event in self.sent:
                    if predicate(event):
                        return timestamp, event
                await asyncio.sleep(.002)
        return await asyncio.wait_for(poll(), timeout=1)

    async def result(self, call_id):
        _, event = await self.wait_for(
            lambda event: event["type"] == "conversation.item.create"
            and any(item["call_id"] == call_id for item in event["items"])
        )
        item = next(item for item in event["items"] if item["call_id"] == call_id)
        assert item["role"] == "tool" and item["content"][0]["type"] == "input_text"
        return json.loads(item["content"][0]["text"])

    async def video_frame(self, frame):
        return await self.wait_for(lambda event: event["type"] == "input_image_buffer.append"
                                   and event.get("image") == frame.jpeg_base64)


class Runtime:
    def __init__(self):
        self.submitted = []
        self.previews = []
        self.finished = {}
        self.stops = []
        self.rpc_calls = []
        self.events = []
        self.journal_runtime = RobotRuntime(source="doubao_realtime", journal_enabled=False)

    async def status(self):
        return {"ok": True}

    async def netnav_submit(self, instruction, **selected):
        self.submitted.append((instruction, selected))
        return {"ok": True, "accepted": True, "request_id": str(len(self.submitted)), "state": "waiting_frame"}

    async def netnav_preview(self, instruction, **selected):
        self.previews.append((instruction, selected))
        return {"ok": True, "state": "preview_completed", "motion_issued": False, "candidates": [
            {"waypoints": [[0.1, 0.0, 0.0]]},
        ]}

    async def query(self, request_id, quiet=False):
        return {"ok": True, "request_id": request_id, **self.finished.get(request_id, {"state": "tracking"})}

    async def stop(self, reason, *, close_session=False):
        self.stops.append(reason)
        return {"ok": True}

    async def rpc(self, command):
        self.rpc_calls.append(command)
        return {"ok": True, "command": command}

    def emit(self, name, **fields):
        self.journal_runtime.emit(name, **fields)
        self.events.append((name, fields))


class Audio:
    pending_mic_frames = 0
    mic_packet_received_ns = None

    def __init__(self, socket=None):
        self.metrics = {}
        self.playback = []
        self.socket = socket

    async def __aenter__(self):
        if self.socket is not None:
            assert self.socket.ready_received, "subscribe after consuming session.created"
        return self

    async def __aexit__(self, *exc):
        pass

    async def microphone(self):
        while True:
            await asyncio.sleep(.005)
            yield bytes(640)

    def begin_response(self, response_id):
        self.playback.append(("begin", response_id))

    async def play(self, response_id, pcm):
        self.playback.append(("play", response_id, pcm))

    async def end_response(self, response_id):
        self.playback.append(("end", response_id))

    async def cancel_response(self, response_id):
        self.playback.append(("cancel", response_id))

    async def tool(self, name, args):
        return {"ok": True, "tool": name}


class Video:
    def __init__(self):
        self.read_sources = []
        self.current = {
            "phone": frame("phone", 100, b"first phone jpeg"),
            "pocket3": frame("pocket3", 201, b"pocket3 jpeg"),
            "pocket4": frame("pocket4", 200, b"first pocket jpeg"),
        }

    async def read(self, source):
        self.read_sources.append(source)
        return self.current.get(source)


class RealtimeConnectionTests(unittest.IsolatedAsyncioTestCase):
    def test_upload_window_distinguishes_shared_writer_wait_from_socket_send(self):
        initial = {"mic_packets": 100, "mic_dropped": 5, "client_mic_dropped": 2}
        window = AudioUploadWindow(40_000_000, initial)
        window.record(50_000_000, 82_000_000, 83_000_000, 81_000_000, mic_received_ns=3_000_000)
        window.record(90_000_000, 91_000_000, 135_000_000, 81_000_000)
        fields = window.fields(140_000_000, {**initial, "mic_packets": 105, "client_mic_dropped": 5})
        self.assertEqual(fields["max_writer_queue_wait_ms"], 32)
        self.assertEqual(fields["max_socket_send_ms"], 44)
        self.assertEqual(fields["max_mic_receive_to_socket_send_ms"], 80)
        self.assertEqual(fields["send_over_20ms"], 2)
        self.assertEqual(fields["queue_over_20ms_with_video_write"], 1)
        self.assertEqual(fields["sent_packets"], 2)
        self.assertEqual(fields["mic_packets"], 5)
        self.assertEqual(fields["mic_dropped"], 0)
        self.assertEqual(fields["client_mic_dropped"], 3)

    async def test_connects_to_provider_without_consulting_shell_proxy(self):
        from websockets.asyncio.server import serve

        def reject(connection, request):
            self.assertEqual(request.headers["X-Api-Key"], "test-key")
            return connection.respond(HTTPStatus.FORBIDDEN, "test rejection")

        async def unexpected_session(_):
            self.fail("rejected connections cannot start a voice session")

        async with serve(unexpected_session, "127.0.0.1", 0, process_request=reject) as server:
            port = server.sockets[0].getsockname()[1]
            with patch("agent_harness.realtime.ENDPOINT", f"ws://127.0.0.1:{port}/realtime"), \
                 patch("agent_harness.realtime.RobotRuntime", return_value=RobotRuntime(journal_enabled=False)), \
                 patch("websockets.asyncio.client.get_proxy", side_effect=AssertionError("shell proxy consulted")):
                self.assertEqual(await asyncio.wait_for(_run(None, "test-key", ()), timeout=3), 1)


class Insta360CliTests(unittest.TestCase):
    def test_realtime_initial_source_uses_video_capture(self):
        async def run(args, key, sources):
            session = Session(Socket(), Runtime(), Audio(), Video(), source=args.source, sources=sources)
            self.assertIn("insta360_video", session.tools)
            self.assertEqual(session.source, "insta360_video")
            return 0
        with tempfile.TemporaryDirectory() as config, patch.dict(os.environ, {"XDG_CONFIG_HOME": config}), \
                patch("agent_harness.realtime._read_key", return_value="test"), patch("agent_harness.realtime._run", run):
            self.assertEqual(main([]), 0)
            self.assertEqual(main(["--source", "insta360"]), 0)

    def test_each_navigation_capable_launch_starts_with_amap_off(self):
        states = []
        async def run(args, key, sources):
            states.append(amap_switch.enabled())
            if not args.observe_only:
                session = Session(Socket(), Runtime(), Audio(), Video(), sources=sources,
                                  waypoints_only=args.waypoints_only)
                result = await session.switch_amap_guidance("on")
                self.assertTrue(result["amap_guidance_enabled"])
            return 0

        with tempfile.TemporaryDirectory() as config, patch.dict(os.environ, {"XDG_CONFIG_HOME": config}), \
                patch("agent_harness.realtime._read_key", return_value="test"), patch("agent_harness.realtime._run", run):
            amap_switch.configure("on")
            for argv in ([], [], ["--waypoints-only"], ["--observe-only"]):
                self.assertEqual(main(argv), 0)
            self.assertEqual(states, [False, False, False, True])


class Insta360RealtimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_initial_insta360_stream_needs_only_video_capture(self):
        socket, video = Socket(), Video()
        video.current["insta360_video"] = frame("insta360_video", 281, b"native live JPEG")
        shutdown = asyncio.Event()
        session = Session(socket, Runtime(), Audio(socket), video,
                          sources=("phone", "insta360", "insta360_video"), video_interval=.015)
        task = asyncio.create_task(session.run(shutdown))
        try:
            await socket.video_frame(video.current["insta360_video"])
            self.assertEqual(video.read_sources[0], "insta360_video")
            _, hello = await socket.wait_for(lambda event: event["type"] == "session.create")
            self.assertIn("初始持续画面来自影石全景相机", hello["session"]["instructions"])
            self.assertNotIn("insta360", video.read_sources)
            socket.call("still", "navigation_observe", source="insta360")
            self.assertEqual((await socket.result("still"))["error"], "camera_unavailable")
        finally:
            shutdown.set()
            await asyncio.wait_for(task, timeout=2)

    async def test_video_switch_uses_live_capture_and_stills_use_the_other_input(self):
        socket, runtime, video = Socket(), Runtime(), Video()
        video.current["insta360"] = frame("insta360", 201, b"still",
                                         projection="equirectangular", bearing_frame="camera")
        shutdown = asyncio.Event()
        session = Session(socket, runtime, Audio(socket), video, source="phone",
                          sources=("phone", "insta360", "insta360_video"), video_interval=.02)
        task = asyncio.create_task(session.run(shutdown))
        try:
            await socket.video_frame(video.current["phone"])
            socket.call("offline", "insta360_video", enabled=True)
            self.assertEqual((await socket.result("offline"))["active_source"], "phone")
            socket.call("photo", "navigation_observe", source="insta360")
            receipt = await socket.result("photo")
            self.assertEqual(receipt["source"], "insta360")
            self.assertEqual(receipt["projection"], "equirectangular")
            self.assertEqual(receipt["bearing_frame"], "camera")
            self.assertEqual(session.source, "phone")
            video.current["insta360_video"] = frame("insta360_video", 300, b"video one")
            socket.transcribe("switch", "请切到影石相机。")
            await socket.video_frame(video.current["insta360_video"])
            video.current["insta360_video"] = frame("insta360_video", 301, b"video two")
            await socket.video_frame(video.current["insta360_video"])
            video.current["phone"] = frame("phone", 400, b"phone again")
            socket.transcribe("back", "切回手机")
            await socket.video_frame(video.current["phone"])
            self.assertEqual(session.source, "phone")
        finally:
            shutdown.set()
            await asyncio.wait_for(task, timeout=2)


class Pocket3RealtimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_configured_pocket3_has_generic_tools_and_switches_by_voice(self):
        self.assertNotIn("pocket_video", catalogue(("phone",)))
        self.assertNotIn("pocket_set_view", catalogue(("phone",)))
        socket = Socket()
        runtime = Runtime()
        video = Video()
        shutdown = asyncio.Event()
        session = Session(socket, runtime, Audio(socket), video, source="phone", sources=("phone", "pocket3", "pocket3_hd"),
                          video_interval=.015)
        task = asyncio.create_task(session.run(shutdown))
        try:
            await socket.video_frame(video.current["phone"])
            self.assertIn("pocket_video", session.tools)
            self.assertIn("pocket_set_view", session.tools)
            self.assertNotIn("pocket4_video", session.tools)
            self.assertNotIn("pocket4_set_view", session.tools)
            socket.transcribe("wrong-model", "切到 Pocket 四")
            socket.call("still-phone", "navigation_status")
            self.assertEqual((await socket.result("still-phone"))["active_video_source"], "phone")
            socket.transcribe("to-pocket3", "请切到大疆 Pocket 三")
            await socket.video_frame(video.current["pocket3"])
            socket.call("view", "pocket_set_view", tilt_delta_deg=-10)
            self.assertEqual((await socket.result("view"))["command"],
                             {"op": "pocket_set_view", "tilt_delta_deg": -10})
            video.current["phone"] = frame("phone", 300, b"phone after switching back")
            socket.transcribe("back-phone", "切回手机")
            await socket.video_frame(video.current["phone"])
            self.assertNotIn("pocket4", video.read_sources)
        finally:
            shutdown.set()
            await asyncio.wait_for(task, timeout=1)


def isolated_amap_config(case):
    directory = tempfile.TemporaryDirectory()
    case.addCleanup(directory.cleanup)
    environment = patch.dict(os.environ, {"XDG_CONFIG_HOME": directory.name})
    environment.start()
    case.addCleanup(environment.stop)


class WaypointsOnlyTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        isolated_amap_config(self)

    async def test_voice_preview_can_only_submit_an_instruction(self):
        runtime=Runtime()
        session=Session(Socket(),runtime,Audio(),Video(),sources=("phone","pocket3"),waypoints_only=True)
        session.motion_enabled=True
        result=await session.submit("full route",call_id="x",epoch=session.motion_epoch)
        self.assertTrue(result["accepted"])
        self.assertEqual(runtime.submitted,[("full route",{"call_id":"x","preview":True})])
        self.assertNotIn("pocket_set_view",session.tools)

    async def test_phone_destination_in_preview_uses_only_the_waypoints_executor(self):
        session = Session(Socket(), Runtime(), Audio(), Video(), sources=("phone",), waypoints_only=True)
        session.motion_enabled = True
        instruction = "请带我去中国科学技术大学高新区图书馆北门"
        destination = "中国科学技术大学高新区图书馆北门"

        def phone(place, *, request_id):
            return {"ok": True, "destination": place, "target_request_id": request_id, "state": "planning"}

        try:
            with patch("agent_harness.realtime.set_amap_destination", side_effect=phone) as set_target:
                result = await session.submit(instruction, destination, call_id="preview", epoch=session.motion_epoch)
            target_id = set_target.call_args.kwargs["request_id"]
            self.assertEqual(set_target.call_args.args, (destination,))
            self.assertEqual(result["phone_navigation"]["state"], "planning")
            self.assertTrue(result["accepted"])
            self.assertEqual(session.runtime.submitted, [(instruction, {
                "preview": True, "call_id": "preview", "amap_target_request_id": target_id})])
        finally:
            await session.notices.close()


class RealtimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        isolated_amap_config(self)

    async def test_voice_controls_operator_amap_flag_without_submitting_a_goal(self):
        with tempfile.TemporaryDirectory() as config, patch.dict(os.environ, {"XDG_CONFIG_HOME": config}):
            for index, (operation, expected) in enumerate([
                    ("status", False), ("on", True), ("on", True), ("status", True), ("off", False)]):
                call = f"switch-{index}"
                self.socket.call(call, "amap_guidance_switch", operation=operation)
                self.assertEqual(await self.socket.result(call), {"ok": True, "amap_guidance_enabled": expected})
                self.assertEqual(amap_switch.enabled(), expected)
            self.socket.call("bad-op", "amap_guidance_switch", operation="toggle")
            self.assertEqual((await self.socket.result("bad-op"))["error"], "invalid_arguments")
            self.assertFalse(amap_switch.enabled())
        self.assertEqual(self.runtime.submitted, [])
        self.assertEqual(self.runtime.stops, [])

    async def test_amap_switch_precedes_a_submit_in_the_same_event(self):
        with tempfile.TemporaryDirectory() as config, patch.dict(os.environ, {"XDG_CONFIG_HOME": config}):
            observed = []
            async def submit(*args, **kwargs):
                observed.append(amap_switch.enabled())
                return {"ok": True}
            with patch.object(self.session, "submit", side_effect=submit):
                self.socket.push("response.function_call_arguments.done", items=[
                    {"call_id": "goal", "name": "netnav_submit", "arguments": '{"instruction":"去门口"}'},
                    {"call_id": "enable", "name": "amap_guidance_switch", "arguments": '{"operation":"on"}'}])
                self.assertTrue((await self.socket.result("goal"))["ok"])
                self.assertTrue((await self.socket.result("enable"))["amap_guidance_enabled"])
            self.assertEqual(observed, [True])
            with patch.object(amap_switch, "configure", side_effect=PermissionError), \
                    patch.object(self.session, "submit", new=AsyncMock()) as dispatch:
                self.socket.push("response.function_call_arguments.done", items=[
                    {"call_id": "disable", "name": "amap_guidance_switch", "arguments": '{"operation":"off"}'},
                    {"call_id": "another-goal", "name": "netnav_submit", "arguments": '{"instruction":"去门口"}'}])
                self.assertEqual((await self.socket.result("disable"))["error"], "amap_switch_unavailable")
                self.assertFalse((await self.socket.result("another-goal"))["accepted"])
                dispatch.assert_not_awaited()

    async def test_read_walking_guidance_over_tool_protocol(self):
        phone = {"available": True, "ok": True, "navigable": True, "freshness_limit_ms": 5000,
                 "age_ms": 15, "snapshot_age_seconds": 0.1, "state": "navigating", "status": "ok",
                 "destination": {"name": "终点", "longitude": 110}, "navigation": {
                     "instruction": "前方左转", "step_index": 0, "step_count": 3,
                     "distance_to_next_turn_m": 0, "remaining_distance_m": 120, "next_waypoint": {}}}
        bridge = {"ok": True, "sensors": {"phone_navigation": phone}}
        with patch.object(self.runtime, "rpc", new=AsyncMock(return_value=bridge)) as rpc:
            self.socket.call("walking", "amap_read_guidance")
            result = await self.socket.result("walking")
            rpc.assert_awaited_once_with({"op": "snapshot"}, timeout_ms=1500)
        self.assertEqual(result, {"ok": True, "state": "navigating", "status": "ok",
                                  "destination": "终点", "guidance_available": True, "guidance": {
                                      "instruction": "在当前路口，按高德标注的“左转”进入下一段；转向以原路线进入路口的方向为基准。",
                                      "map_instruction": "前方左转", "phase": "junction", "junction_maneuver": "左转",
                                      "step_number": 1, "step_count": 3,
                                      "distance_to_next_turn_m": 0, "remaining_distance_m": 120}})
        self.assertEqual(self.runtime.submitted, [])

    async def test_voice_reads_planned_route_without_location_or_prior_fix(self):
        phone = {"available": True, "age_ms": 12, "snapshot_age_seconds": .1,
                 "freshness_limit_ms": 5000, "state": "waiting_location", "ok": False,
                 "destination": {"name": "图书馆"}, "route_id": "r1", "route_version": "a" * 64}
        read_plan = "agent_harness.realtime.read_walking_plan"
        plan = {"distance_m": 303, "duration_s": 242, "step_count": 4,
                "steps": [{"instruction": "向南步行45米右转"}]}
        response = {"ok": True, "sensors": {"phone_navigation": phone}}
        with patch.object(self.runtime, "rpc", new=AsyncMock(return_value=response)), patch(read_plan, return_value=plan) as read:
            self.socket.call("amap-indoor", "amap_read_guidance")
            result = await self.socket.result("amap-indoor")
            read.assert_called_once_with("r1", "a" * 64)
            self.assertEqual(result["planned_route"], plan)
            self.assertEqual(result["destination"], "图书馆")
            self.assertFalse(result["guidance_available"])
            self.assertNotIn("last_confirmed_guidance", result)
            self.assertNotIn("guidance", result)
            phone.pop("route_id")
            self.assertNotIn("planned_route", await self.session.read_amap_guidance())
            read.assert_called_once()
            self.assertEqual(self.runtime.submitted, [])

    async def test_phone_route_entry_is_separate_from_the_first_planned_step(self):
        entry = {"phase": "approaching_route", "entry_distance_m": 41, "entry_bearing_deg": 38,
                 "instruction": "接近步行路线起点（直线约41米，按现场可通行路径接入）", "step_count": 2}
        phone = {"available": True, "age_ms": 2, "snapshot_age_seconds": .1, "freshness_limit_ms": 5000,
                 "ok": True, "navigable": True, "state": "navigating", "navigation": entry,
                 "route_id": "r1", "route_version": "a" * 64, "destination": {"name": "图书馆"},
                 "compass": {"axis": "rear_camera", "reference": "true_north", "accuracy": 3,
                             "heading_deg": 65, "age_seconds": .2}}
        plan = {"step_count": 2, "distance_m": 303, "duration_s": 242,
                "steps": [{"instruction": "向南步行45米后右转"}, {"instruction": "穿过广场"}]}
        with patch.object(self.runtime, "rpc", return_value={"ok": True, "sensors": {"phone_navigation": phone}}), \
                patch("agent_harness.realtime.read_walking_plan", return_value=plan):
            self.socket.call("entry", "amap_read_guidance")
            result = await self.socket.result("entry")
        self.assertEqual(result["route_entry"]["instruction"], entry["instruction"])
        self.assertEqual(result["route_entry"]["entry_body_bearing_deg"], -27)
        self.assertEqual(result["route_entry"]["entry_distance_m"], 41)
        self.assertEqual(result["next_planned_step"], {"step_number": 1, **plan["steps"][0]})
        self.assertEqual(result["planned_route"], plan)
        self.assertFalse(result["guidance_available"])
        self.assertNotIn("guidance", result)
        self.assertNotIn("remaining_distance_m", result["route_entry"])
        self.assertNotIn("remaining_duration_s", result["route_entry"])
        self.assertNotIn("departure_from_current_heading", result["planned_route"])

    async def test_off_route_reads_saved_plan_with_lightnav_amap_disabled(self):
        phone = {"available": True, "age_ms": 20, "snapshot_age_seconds": .2,
                 "freshness_limit_ms": 5000, "state": "off_route", "destination": {"name": "图书馆"},
                 "route_id": "r1", "route_version": "a" * 64,
                 "compass": {"axis": "rear_camera", "heading_deg": 90, "age_seconds": .1,
                             "reference": "true_north", "accuracy": 3}}
        plan = {"step_count": 1, "steps": [{"instruction": "向南步行45米右转"}]}
        with tempfile.TemporaryDirectory() as config, patch.dict(os.environ, {"XDG_CONFIG_HOME": config}):
            self.assertFalse(amap_switch.enabled())
            for fields, expected in (({"off_route_distance_m": 32.0}, "32 米"),
                                     ({"off_route_reversed": True}, "路线进度已明显回退"),
                                     ({}, "偏离规划路线")):
                bridge = {"ok": True, "sensors": {"phone_navigation": {**phone, **fields}}}
                with self.subTest(fields=fields), patch.object(self.runtime, "rpc", new=AsyncMock(return_value=bridge)), \
                        patch("agent_harness.realtime.read_walking_plan", return_value=plan):
                    call_id = "off-route-" + str(len(self.socket.sent))
                    self.socket.call(call_id, "amap_read_guidance")
                    result = await self.socket.result(call_id)
                    self.assertTrue(result["ok"])
                    self.assertFalse(result["guidance_available"])
                    self.assertEqual(result["state"], "off_route")
                    self.assertIn(expected, result["status_detail"])
                    self.assertIn("等待重新规划", result["status_detail"])
                    self.assertEqual(result["destination"], "图书馆")
                    self.assertEqual(result["planned_route"], plan)
                    self.assertNotIn("departure_from_current_heading", result["planned_route"])
                    self.assertNotIn("guidance", result)
                    self.assertNotIn("next_planned_step", result)
                    self.assertEqual({k: v for k, v in result.items() if k.startswith("off_route_")}, fields)
            self.assertFalse(amap_switch.enabled())
            self.assertEqual(self.runtime.submitted, [])

    async def test_next_planned_step_follows_only_a_confirmed_current_step(self):
        phone = {"available": True, "ok": True, "navigable": True, "freshness_limit_ms": 5000,
                 "age_ms": 15, "snapshot_age_seconds": .1, "state": "navigating",
                 "route_id": "r1", "route_version": "a" * 64,
                 "navigation": {"instruction": "沿路直行，到路口右转", "step_index": 0, "step_count": 2}}
        plan = {"step_count": 2, "steps": [{"instruction": "起点向南步行"}, {"instruction": "沿巷步行40米"}]}
        bridge = {"ok": True, "sensors": {"phone_navigation": phone}}
        with patch.object(self.runtime, "rpc", new=AsyncMock(return_value=bridge)), \
                patch("agent_harness.realtime.read_walking_plan", return_value=plan):
            result = await self.session.read_amap_guidance()
            self.assertEqual(result["guidance"]["instruction"], "沿路直行，到路口右转")
            self.assertEqual(result["next_planned_step"], {"step_number": 2, "instruction": "沿巷步行40米"})
            phone["navigation"]["step_index"] = 1
            self.assertNotIn("next_planned_step", await self.session.read_amap_guidance())
            phone["navigation"].update(step_index=0, step_count=3)
            self.assertNotIn("next_planned_step", await self.session.read_amap_guidance())

    async def test_saved_plan_keeps_future_bearings_and_labels_departure(self):
        phone = {"available": True, "age_ms": 12, "snapshot_age_seconds": .1,
                 "freshness_limit_ms": 5000, "state": "waiting_location", "ok": False,
                 "destination": {"name": "图书馆"}, "route_id": "r1", "route_version": "a" * 64,
                 "compass": {"axis": "rear_camera", "heading_deg": 90, "age_seconds": .2,
                             "reference": "true_north", "accuracy": 3}}
        plan = {"steps": [{"instruction": "向南步行45米右转"}, {"instruction": "向西步行34米右转"}],
                "distance_m": 79, "step_count": 2, "duration_s": 100}
        response = {"ok": True, "sensors": {"phone_navigation": phone}}
        with patch.object(self.runtime, "rpc", new=AsyncMock(return_value=response)), \
                patch("agent_harness.realtime.read_walking_plan", return_value=plan):
            result = await self.session.read_amap_guidance()
        self.assertFalse(result["guidance_available"])
        self.assertEqual(result["planned_route"]["departure_from_current_heading"], "向右转，再步行45米后右转")
        self.assertEqual(result["planned_route"]["steps"][1]["instruction"], "向西步行34米右转")

    async def test_voice_marks_previous_steps_with_age_only_during_location_gaps(self):
        phone = {"available": True, "age_ms": 20, "snapshot_age_seconds": .2,
                 "freshness_limit_ms": 5000, "destination": {"name": "图书馆"},
                 "last_confirmed_guidance": {"age_seconds": 16.73, "navigation": {
                     "instruction": "沿路向南右转", "remaining_distance_m": 230, "step_index": 0,
                     "next_waypoint": {"longitude": 117.0}}}}
        for state in ("waiting_location", "navigating", "idle", "stopped", "planning", "arrived"):
            snapshot = {"ok": True, "sensors": {"phone_navigation": {**phone, "state": state}}}
            with self.subTest(state=state), patch.object(self.runtime, "rpc", new=AsyncMock(return_value=snapshot)):
                result = await self.session.read_amap_guidance()
                self.assertFalse(result["guidance_available"])
                self.assertNotIn("guidance", result)
                if state in {"waiting_location", "navigating"}:
                    self.assertEqual(result["last_confirmed_guidance"], {
                        "age_seconds": 16.7, "instruction": "沿路向南右转",
                        "remaining_distance_m": 230, "step_number": 1})
                else:
                    self.assertNotIn("last_confirmed_guidance", result)

    async def test_walking_guidance_reports_waits_and_drops_stale_steps(self):
        base = {"available": True, "freshness_limit_ms": 5000, "age_ms": 12,
                "snapshot_age_seconds": .1, "navigation": {"instruction": "上次的路段"}}
        for fields, state in [
                ({"state": "waiting_location"}, "waiting_location"), ({"state": "idle"}, "idle"),
                ({"state": "navigating", "status": "stale_location"}, "navigating"),
                ({"state": "arrived", "ok": True}, "arrived"),
                ({"state": "arrived", "ok": False}, "unconfirmed_arrival"),
                ({"state": "navigating", "age_ms": 5100, "navigable": True}, "unavailable")]:
            snapshot = {"ok": True, "sensors": {"phone_navigation": {**base, **fields}}}
            with self.subTest(state=state), patch.object(self.runtime, "rpc", new=AsyncMock(return_value=snapshot)):
                result = await self.session.read_amap_guidance()
                self.assertEqual(result["state"], state)
                self.assertNotIn("guidance", result)
        for reply, reason in [({"ok": False, "reason": "bridge_unavailable"}, "bridge_unavailable"),
                              ({"ok": True, "sensors": {}}, "phone_navigation_unavailable")]:
            with patch.object(self.runtime, "rpc", new=AsyncMock(return_value=reply)):
                self.assertEqual((await self.session.read_amap_guidance())["reason"], reason)

    async def asyncSetUp(self):
        self.socket = Socket()
        self.runtime = Runtime()
        self.audio = Audio(self.socket)
        self.video = Video()
        self.shutdown = asyncio.Event()
        self.session = Session(
            self.socket, self.runtime, self.audio, self.video, sources=("phone", "pocket4"),
            source="phone", video_interval=.015,
        )
        task = asyncio.create_task(self.session.run(self.shutdown))
        self.addCleanup(self.shutdown.set)
        self.addAsyncCleanup(functools.partial(self.close_session, task))
        _, handshake = await self.socket.wait_for(lambda event: event["type"] == "session.create")
        self.assertEqual(handshake["session"]["model"], "1.3.0.0")
        self.assertEqual(handshake["extension"]["video"]["frame_rate"], 2)
        navigation_tool = next(tool for tool in handshake["session"]["tools"] if tool["name"] == "netnav_submit")
        self.assertEqual(set(navigation_tool["parameters"]["properties"]), {"instruction", "destination", "use_amap"})
        self.assertEqual(navigation_tool["parameters"]["required"], ["instruction"])

    async def close_session(self, task):
        self.shutdown.set()
        await asyncio.wait_for(task, timeout=1)
        self.assertEqual(self.runtime.stops[-1], "doubao_session_closed")
        self.assertEqual(self.socket.sent[-1][1]["type"], "session.close")

    async def test_only_live_preview_yields_to_microphone_pressure(self):
        self.audio.pending_mic_frames = 4
        self.assertTrue(self.session._defer_live_preview())
        self.assertTrue(self.session._defer_live_preview())
        self.audio.pending_mic_frames = 0
        self.audio.metrics["client_mic_dropped"] = 2
        self.assertTrue(self.session._defer_live_preview())
        self.assertFalse(self.session._defer_live_preview())
        self.assertFalse(self.session._defer_live_preview())
        self.audio.pending_mic_frames = 6
        observed = await asyncio.wait_for(self.session.observe("pocket4"), 1)
        self.assertTrue(observed["ok"])
        await self.socket.video_frame(self.video.current["pocket4"])

    async def test_writer_checks_audio_after_a_live_image_has_been_read(self):
        image = frame("phone", 500, b"late live preview")
        self.audio.pending_mic_frames = 8
        self.assertIsNone(await self.session._upload(image, live=True))
        self.assertFalse(any(message.get("image") == image.jpeg_base64 for _, message in self.socket.sent))
        self.audio.pending_mic_frames = 0
        self.assertIsNotNone(await self.session._upload(image, live=True))
        await self.socket.video_frame(image)

    async def test_full_route_submitted_once_without_user_choosing_an_image(self):
        self.socket.push("input_audio_buffer.committed")
        self.socket.call("walk", "netnav_submit", instruction="walk to the door and stop")
        self.socket.call("walk", "netnav_submit", instruction="walk to the door and stop")
        self.assertTrue((await self.socket.result("walk"))["accepted"])
        self.assertEqual(self.runtime.submitted,[("walk to the door and stop",{"call_id":"walk","preview":False})])

    async def test_spoken_place_submits_same_task_once_and_reports_waiting_for_gps(self):
        place = "中国科学技术大学高新区图书馆北门"
        task = f"请带我走到{place}"
        self.socket.transcribe("turn", task)

        def phone(destination, *, request_id):
            return {"ok": True, "destination": destination, "state": "waiting_location", "target_request_id": request_id}

        with patch("agent_harness.realtime.set_amap_destination", side_effect=phone) as set_target:
            for _ in range(2):
                self.socket.call("both", "netnav_submit", instruction=task, destination=place)
            result = await self.socket.result("both")
        target_id = result["phone_navigation"]["target_request_id"]
        set_target.assert_called_once_with(place, request_id=target_id)
        self.assertTrue(result["accepted"])
        self.assertTrue(result["amap_guidance_enabled"])
        self.assertTrue(amap_switch.enabled())
        self.assertEqual(result["phone_navigation"]["state"], "waiting_location")
        self.assertEqual(self.runtime.submitted, [(task, {
            "preview": False, "call_id": "both", "amap_target_request_id": target_id})])

    async def test_existing_amap_route_binds_target_while_gps_waits(self):
        self.socket.transcribe("start", "按手机上的路线走")
        phone = {"available": True, "age_ms": 12, "snapshot_age_seconds": .3, "freshness_limit_ms": 5000,
                 "state": "waiting_location", "target_request_id": "map-target", "destination": {"name": "图书馆"}}
        with patch.object(self.runtime, "rpc", new=AsyncMock(return_value={"ok": True, "sensors": {"phone_navigation": phone}})):
            self.socket.call("guide", "netnav_submit", instruction="按手机上的路线走", use_amap="True")
            result = await self.socket.result("guide")
        self.assertTrue(result["accepted"] and result["amap_guidance_enabled"])
        self.assertEqual(self.runtime.submitted[-1][1]["amap_target_request_id"], "map-target")
        self.socket.call("visual", "netnav_submit", instruction="这次只看图向前走", use_amap=False)
        self.assertFalse((await self.socket.result("visual"))["amap_guidance_enabled"])
        self.assertFalse(amap_switch.enabled())

    async def test_missing_or_stale_saved_route_does_not_submit_or_change_switch(self):
        self.socket.transcribe("start", "沿已经选好的高德路线走")
        phone = {"available": True, "age_ms": 6000, "snapshot_age_seconds": .3, "freshness_limit_ms": 5000,
                 "state": "waiting_location", "target_request_id": "previous", "destination": {"name": "图书馆"}}
        for i, item in enumerate((None,phone)):
            with patch.object(self.runtime, "rpc", new=AsyncMock(return_value={"ok": True, "sensors": {"phone_navigation": item}})):
                self.socket.call(str(i), "netnav_submit", instruction="沿已经选好的高德路线走", use_amap=True)
                self.assertEqual((await self.socket.result(str(i)))["error"], "amap_current_target_unavailable")
        self.assertFalse(amap_switch.enabled())
        self.assertFalse(self.runtime.submitted)

    async def test_ambiguous_phone_destination_or_wrong_receipt_never_launches_lightnav(self):
        self.socket.transcribe("turn", "请带我去图书馆")
        ambiguous = {"ok": False, "reason": "ambiguous_destination", "candidates": ["东区图书馆", "西区图书馆"]}
        wrong_target = {"ok": True, "target_request_id": "previous", "state": "navigating"}
        with patch("agent_harness.realtime.set_amap_destination", side_effect=[ambiguous, wrong_target]):
            self.socket.call("ambiguous", "netnav_submit", instruction="请带我去图书馆", destination="图书馆")
            result = await self.socket.result("ambiguous")
            self.assertFalse(result["accepted"])
            self.assertEqual(result["phone_navigation"], ambiguous)
            self.socket.call("wrong", "netnav_submit", instruction="请带我去东区图书馆", destination="东区图书馆")
            rejected = await self.socket.result("wrong")
            self.assertEqual(rejected["error"], "phone_target_unconfirmed")
        self.assertFalse(self.runtime.submitted)
        self.assertFalse(amap_switch.enabled())

    async def test_lightnav_failure_preserves_confirmed_phone_destination(self):
        def phone(place, *, request_id):
            return {"ok": True, "state": "navigating", "destination": place, "target_request_id": request_id}

        self.socket.transcribe("turn", "到图书馆北门")
        with patch("agent_harness.realtime.set_amap_destination", side_effect=phone), \
             patch.object(self.runtime, "netnav_submit", return_value={
                 "ok": False, "accepted": False, "reason": "motion_executor_unavailable"}):
            self.socket.call("split", "netnav_submit", instruction="到图书馆北门", destination="图书馆北门")
            result = await self.socket.result("split")
        self.assertFalse(result["accepted"])
        self.assertEqual(result["reason"], "motion_executor_unavailable")
        self.assertEqual(result["phone_navigation"]["state"], "navigating")

    async def test_stop_while_setting_phone_target_preserves_receipt_and_skips_lightnav(self):
        started = asyncio.Event()
        loop = asyncio.get_running_loop()
        release = threading.Event()

        def phone(place, *, request_id):
            loop.call_soon_threadsafe(started.set)
            release.wait(2)
            return {"ok": True, "destination": place, "target_request_id": request_id, "state": "navigating"}

        self.socket.transcribe("turn", "去高新区图书馆")
        with patch("agent_harness.realtime.set_amap_destination", side_effect=phone):
            self.socket.call("pending", "netnav_submit", instruction="去高新区图书馆", destination="高新区图书馆")
            try:
                await asyncio.wait_for(started.wait(), 1)
                self.socket.call("stop", "navigation_stop", reason="用户要求停止")
                self.assertTrue((await self.socket.result("stop"))["ok"])
            finally:
                release.set()
            result = await self.socket.result("pending")
        self.assertEqual(result["error"], "awaiting_user_instruction")
        self.assertTrue(result["phone_navigation"]["ok"])
        self.assertFalse(self.runtime.submitted)
        self.assertFalse(amap_switch.enabled())

    async def test_navigation_displays_wait_recovery_and_failure_while_voice_stays_live(self):
        request_id = "voice-nav-1"
        accepted = dict(ok=True, accepted=True, request_id=request_id, state="waiting_localization",
                        odometry_source="lidar")
        history = [dict(id=1, state="waiting_localization", odometry_source="lidar"),
                   dict(id=2, state="tracking", odometry_source="lidar")]
        query_started = asyncio.Event()
        allow_receipts = asyncio.Event()
        queries = []
        receipts = iter((
            {"state": "submitted"},
            {"state": "interrupted", "reason": "episode_interrupted:ConnectionResetError"},
        ))

        async def query(task_id, *, quiet=False):
            queries.append((task_id, quiet))
            query_started.set()
            await allow_receipts.wait()
            return dict(next(receipts), ok=True, request_id=task_id, notice_events=history)

        terminal = io.StringIO()

        async def await_terminal_reason():
            while "ConnectionResetError" not in terminal.getvalue():
                await asyncio.sleep(.01)

        with redirect_stderr(terminal), patch.object(self.runtime, "netnav_submit", return_value=accepted), \
                patch.object(self.runtime, "query", side_effect=query):
            self.socket.push("input_audio_buffer.committed")
            self.socket.call("walk", "netnav_submit", instruction="走到门口")
            self.assertEqual(await self.socket.result("walk"), accepted)
            self.assertIn("等待雷达", terminal.getvalue())
            await asyncio.wait_for(query_started.wait(), timeout=2)
            self.socket.push("response.created", response={"id": "speech"})
            self.socket.push("response.output_audio.delta", response_id="speech", delta="AAE=")
            self.socket.call("status", "navigation_status")
            self.assertTrue((await self.socket.result("status"))["ok"])
            self.assertIn(("play", "speech", b"\x00\x01"), self.audio.playback)
            allow_receipts.set()
            await asyncio.wait_for(await_terminal_reason(), timeout=4)

        lines = [line for line in terminal.getvalue().splitlines() if request_id in line]
        self.assertEqual(sum("等待雷达" in line for line in lines), 1)
        self.assertEqual(sum("已接入新轨迹" in line for line in lines), 1)
        self.assertEqual(sum("中断" in line and "ConnectionResetError" in line for line in lines), 1)
        self.assertEqual(queries, [(request_id, True)] * 2)
        delivered = [item["call_id"] for _, event in self.socket.sent
                     if event["type"] == "conversation.item.create" for item in event["items"]]
        self.assertEqual(delivered, ["walk", "status"])

    async def test_session_close_cancels_inflight_navigation_query(self):
        started = asyncio.Event()
        ended = asyncio.Event()

        async def pending_query(request_id, *, quiet=False):
            self.assertEqual((request_id, quiet), ("1", True))
            started.set()
            try:
                await asyncio.Future()
            finally:
                ended.set()

        with patch.object(self.runtime, "query", side_effect=pending_query):
            self.socket.push("input_audio_buffer.committed")
            self.socket.call("walk", "netnav_submit", instruction="到门口")
            self.assertTrue((await self.socket.result("walk"))["accepted"])
            await asyncio.wait_for(started.wait(), timeout=2)
            self.shutdown.set()
            await asyncio.wait_for(ended.wait(), timeout=2)

    async def test_switch_rate_and_view_only_pocket(self):
        await self.socket.wait_for(lambda event: event["type"] == "input_image_buffer.append")
        self.video.current.pop("pocket4")
        self.socket.call("unplugged", "pocket_video", enabled=True)
        self.assertEqual((await self.socket.result("unplugged"))["active_source"], "phone")
        self.video.current["pocket4"] = frame("pocket4", 200, b"first pocket jpeg")
        self.socket.call("switch", "pocket_video", enabled=True)
        self.assertEqual((await self.socket.result("switch"))["active_source"], "pocket4")
        self.socket.call("gimbal", "pocket_set_view", pan_deg=10)
        self.assertEqual((await self.socket.result("gimbal"))["command"],
                         {"op": "pocket_set_view", "pan_deg": 10})
        self.socket.call("gimbal-relative", "pocket_set_view", pan_delta_deg=-10)
        self.assertEqual((await self.socket.result("gimbal-relative"))["command"],
                         {"op": "pocket_set_view", "pan_delta_deg": -10})
        self.socket.call("gimbal-ambiguous", "pocket_set_view", pan_deg=10, pan_delta_deg=-10)
        self.assertEqual((await self.socket.result("gimbal-ambiguous"))["error"], "invalid_arguments")
        self.socket.call("pocket", "navigation_observe", source="pocket4")
        selected = await self.socket.result("pocket")
        self.assertEqual(selected["source"],"pocket4")
        sent = [when for when, msg in self.socket.sent if msg["type"] == "input_image_buffer.append"]
        self.assertEqual(len(sent), 2)
        self.assertGreaterEqual(sent[1] - sent[0], self.session.video_interval - .002)

    async def test_gimbal_relative_and_absolute_tilt(self):
        for label, arguments in (
            ("raise", {"tilt_delta_deg": 10}),
            ("lower", {"tilt_delta_deg": -10}),
            ("absolute", {"tilt_deg": 0}),
            ("mixed-axes", {"pan_deg": 5, "tilt_delta_deg": -10}),
        ):
            self.socket.call(label, "pocket_set_view", **arguments)
            self.assertEqual((await self.socket.result(label))["command"],
                             {"op": "pocket_set_view", **arguments})
        self.socket.call("tilt-ambiguous", "pocket_set_view", tilt_deg=0, tilt_delta_deg=10)
        self.assertEqual((await self.socket.result("tilt-ambiguous"))["error"], "invalid_arguments")

    async def test_final_voice_commands_switch_continuous_video_both_ways(self):
        await self.socket.video_frame(self.video.current["phone"])
        self.socket.push("conversation.item.input_audio_transcription.started", item_id="to-pocket")
        self.socket.push("conversation.item.input_audio_transcription.delta", item_id="to-pocket",
                         delta="切到 Pocket 4")
        self.socket.call("before-final", "navigation_status")
        self.assertEqual((await self.socket.result("before-final"))["active_video_source"], "phone")
        self.socket.push("conversation.item.input_audio_transcription.completed", item_id="to-pocket",
                         text="切到 Pocket 4。")
        _, first = await self.socket.video_frame(self.video.current["pocket4"])
        self.video.current["pocket4"] = frame("pocket4", 300, b"second pocket jpeg")
        _, second = await self.socket.video_frame(self.video.current["pocket4"])
        self.assertNotEqual(first["frame_id"], second["frame_id"])

        self.video.current["phone"] = frame("phone", 400, b"phone on return")
        self.socket.transcribe("to-phone", "切回手机")
        await self.socket.video_frame(self.video.current["phone"])
        self.video.current["phone"] = frame("phone", 500, b"next phone jpeg")
        await self.socket.video_frame(self.video.current["phone"])

        self.socket.push("conversation.item.input_audio_transcription.completed", item_id="to-pocket",
                         text="切到 Pocket 4。")
        self.socket.call("after-late-final", "navigation_status")
        self.assertEqual((await self.socket.result("after-late-final"))["active_video_source"], "phone")
        receipts = [fields for event, fields in self.runtime.events if event == "realtime.voice_video_switch"]
        self.assertEqual([(item["requested_source"], item["active_source"], item["ok"]) for item in receipts],
                         [("pocket4", "pocket4", True), ("phone", "phone", True)])
        self.assertEqual(self.runtime.submitted, [])

    async def test_voice_switch_ignores_noncommands_and_keeps_video_if_target_is_unavailable(self):
        await self.socket.video_frame(self.video.current["phone"])
        self.socket.transcribe("description", "我刚才切到 Pocket 4 了。")
        self.socket.transcribe("negative", "不要切到 Pocket 4。")
        self.socket.call("after-noncommands", "navigation_status")
        self.assertEqual((await self.socket.result("after-noncommands"))["active_video_source"], "phone")
        self.assertNotIn("pocket4", self.video.read_sources)

        self.video.current.pop("pocket4")
        self.socket.transcribe("unplugged-pocket", "切到 Pocket 4")

        async def wait_for_pocket_probe():
            while "pocket4" not in self.video.read_sources:
                await asyncio.sleep(.002)

        await asyncio.wait_for(wait_for_pocket_probe(), timeout=1)
        self.video.current["phone"] = frame("phone", 300, b"phone with pocket missing")
        await self.socket.video_frame(self.video.current["phone"])
        self.socket.call("after-unplugged", "navigation_status")
        self.assertEqual((await self.socket.result("after-unplugged"))["active_video_source"], "phone")
        receipts = [fields for event, fields in self.runtime.events if event == "realtime.voice_video_switch"]
        self.assertEqual([(item["requested_source"], item["active_source"], item["ok"]) for item in receipts],
                         [("pocket4", "phone", False)])
        self.assertEqual(receipts[0]["error"], "camera_unavailable")
        self.assertEqual(self.runtime.submitted, [])

    async def test_same_response_video_tool_cannot_override_explicit_voice_switch(self):
        self.socket.push("conversation.item.input_audio_transcription.started", item_id="switch-request")
        self.socket.push("response.created", response={"id": "switch-response"})
        self.socket.push("response.function_call_arguments.done", response_id="switch-response", items=[{
            "call_id": "early-tool", "name": "phone_video", "arguments": '{"enabled":"False"}',
        }])
        self.socket.call("while-transcribing", "navigation_status")
        self.assertEqual((await self.socket.result("while-transcribing"))["active_video_source"], "phone")
        self.assertFalse(any(event["type"] == "conversation.item.create"
                             and any(item["call_id"] == "early-tool" for item in event["items"])
                             for _, event in self.socket.sent))

        self.socket.push("conversation.item.input_audio_transcription.completed", item_id="switch-request",
                         transcript="请切到 Pocket 四！")
        await self.socket.video_frame(self.video.current["pocket4"])
        self.assertEqual(await self.socket.result("early-tool"), {"ok": True, "active_source": "pocket4"})

        self.socket.push("response.function_call_arguments.done", response_id="switch-response", items=[{
            "call_id": "conflicting-tool", "name": "phone_video", "arguments": '{"enabled":"True"}',
        }])
        self.assertEqual((await self.socket.result("conflicting-tool"))["error"], "voice_video_source_selected")
        self.socket.call("after-conflict", "navigation_status")
        self.assertEqual((await self.socket.result("after-conflict"))["active_video_source"], "pocket4")

        self.socket.transcribe("later-request", "我们继续观察。")
        self.socket.push("response.created", response={"id": "later-response"})
        self.socket.push("response.function_call_arguments.done", response_id="later-response", items=[{
            "call_id": "later-tool", "name": "phone_video", "arguments": '{"enabled":"True"}',
        }])
        self.assertEqual((await self.socket.result("later-tool"))["active_source"], "phone")

    async def test_interrupt_flushes_buffer_and_old_audio_is_dropped(self):
        audio = base64.b64encode(b"\x00\x01").decode("ascii")
        self.socket.push("response.created", response={"id": "old"})
        self.socket.push("response.output_audio.delta", response_id="old", delta=audio)
        self.socket.push("response.done", response={"id": "old"})
        self.socket.push("response.canceled", response={"id": "old"})
        self.socket.push("response.output_audio.delta", response_id="old", delta=audio)
        self.socket.call("speak", "voice_speak", text="hello", request_id="speak1")
        self.assertTrue((await self.socket.result("speak"))["ok"])
        self.assertEqual(self.audio.playback, [
            ("begin", "old"), ("play", "old", b"\x00\x01"), ("end", "old"), ("cancel", "old")
        ])

    async def test_new_spoken_goal_can_replace_an_accepted_goal_without_stopping(self):
        self.socket.transcribe("first-goal", "走到门口")
        self.socket.call("first-submit", "netnav_submit", instruction="走到门口")
        first = await self.socket.result("first-submit")
        self.socket.transcribe("second-goal", "改去窗前")
        self.socket.call("second-submit", "netnav_submit", instruction="走到窗前")
        second = await self.socket.result("second-submit")

        self.assertTrue(first["accepted"])
        self.assertTrue(second["accepted"])
        self.assertNotEqual(first["request_id"], second["request_id"])
        self.assertEqual([instruction for instruction, _ in self.runtime.submitted], ["走到门口", "走到窗前"])
        self.assertEqual(self.runtime.stops, [])

    async def test_stop_wins_over_submit_in_either_order_in_one_batch(self):
        for order in ("stop-first", "submit-first"):
            with self.subTest(order=order):
                self.socket.transcribe(order, "请停下")
                stop = {"call_id": order + "-stop", "name": "navigation_stop", "arguments": '{"reason":"请停下"}'}
                submit = {"call_id": order + "-submit", "name": "netnav_submit", "arguments": '{"instruction":"走到门口"}'}
                items = [stop, submit] if order == "stop-first" else [submit, stop]
                previous_stops = len(self.runtime.stops)
                terminal = io.StringIO()
                with redirect_stderr(terminal):
                    self.socket.push("response.function_call_arguments.done", items=items)
                    self.assertTrue((await self.socket.result(stop["call_id"]))["ok"])
                    rejected = await self.socket.result(submit["call_id"])
                self.assertFalse(rejected["ok"])
                self.assertTrue(rejected.get("error"))
                self.assertIn("导航提交失败", terminal.getvalue())
                self.assertEqual(self.runtime.submitted, [])
                self.assertEqual(self.runtime.stops[previous_stops:], ["请停下"])

    async def test_invalid_stop_in_batch_does_not_block_valid_submit(self):
        self.socket.transcribe("new-goal", "走到门口")
        self.socket.push("response.function_call_arguments.done", items=[
            {"call_id": "bad-stop", "name": "navigation_stop", "arguments": '{"reason":"   "}'},
            {"call_id": "valid-submit", "name": "netnav_submit", "arguments": '{"instruction":"走到门口"}'},
        ])
        self.assertEqual((await self.socket.result("bad-stop"))["error"], "invalid_arguments")
        self.assertTrue((await self.socket.result("valid-submit"))["accepted"])
        self.assertEqual([instruction for instruction, _ in self.runtime.submitted], ["走到门口"])
        self.assertEqual(self.runtime.stops, [])

    async def test_stop_blocks_follow_up_until_next_utterance(self):
        self.socket.push("input_audio_buffer.committed")
        self.socket.call("stop", "navigation_stop", reason="user stop")
        await self.socket.result("stop")
        self.socket.call("no", "netnav_submit", instruction="go")
        self.assertEqual((await self.socket.result("no"))["error"], "awaiting_user_instruction")
        self.socket.push("input_audio_buffer.committed")
        self.socket.call("new", "netnav_submit", instruction="go")
        self.assertTrue((await self.socket.result("new"))["accepted"])

    async def test_old_response_cannot_dispatch_after_stop_and_next_utterance(self):
        self.socket.push("input_audio_buffer.committed")
        self.socket.push("response.created", response={"id": "old"})
        self.socket.call("stop", "navigation_stop", reason="user stop")
        await self.socket.result("stop")
        self.socket.push("input_audio_buffer.committed")
        self.socket.push("response.function_call_arguments.done", response_id="old", items=[{
            "call_id": "delayed", "name": "netnav_submit",
            "arguments": '{"instruction":"go"}'
        }])
        self.assertEqual((await self.socket.result("delayed"))["error"], "awaiting_user_instruction")

    async def test_observe_only_catalogue_has_no_motion_or_gimbal_write(self):
        session = Session(
            self.socket, self.runtime, self.audio, self.video, sources=("phone", "pocket4"),
            observe_only=True,
        )
        self.assertNotIn("netnav_submit", session.tools)
        self.assertNotIn("amap_guidance_switch", session.tools)
        self.assertNotIn("pocket_set_view", session.tools)

    async def test_auto_vad_tools_can_precede_final_transcription_without_commit(self):
        self.socket.push("conversation.item.input_audio_transcription.started", item_id="speech1")
        self.socket.push("response.created", response={"id": "response1"})
        self.socket.call("select", "navigation_observe", source="phone")
        selected = await self.socket.result("select")
        self.runtime.finished["1"] = {"state": "completed"}
        self.socket.push("response.function_call_arguments.done", response_id="response1", items=[{
            "call_id": "navigation", "name": "netnav_submit",
            "arguments": json.dumps({"instruction": "go"}),
        }])
        self.assertTrue((await self.socket.result("navigation"))["accepted"])
        self.assertNotIn("completed", self.session.utterance.events)
        self.socket.push("conversation.item.input_audio_transcription.completed", item_id="speech1")
        self.socket.push("response.output_audio.delta", response_id="response1", delta="AAAAAA==")
        self.socket.call("status", "navigation_status")
        await self.socket.result("status")
        self.assertIn("completed", self.session.utterance.events)
        self.assertTrue(any(name == "realtime.first_audio" for name, _ in self.runtime.events))

    async def test_reply_timing_preserves_turn_during_barge_in_and_late_speaker_report(self):
        self.socket.transcribe("speech-a", "private user transcript")
        self.socket.push("response.created", response={"id": "reply-a"})
        self.socket.push("conversation.item.input_audio_transcription.started", item_id="speech-b")
        self.socket.push("response.output_audio.delta", response_id="reply-a", delta="")
        self.socket.push("response.output_audio.delta", response_id="reply-a", delta="AAAAAA==")
        self.socket.push("response.output_audio.delta", response_id="reply-a", delta="AAAAAA==")
        self.socket.push("response.done", response_id="reply-a")
        self.socket.push("response.created", response={"id": "reply-b"})
        self.socket.push("response.output_audio.delta", response_id="reply-b", delta="AAAAAA==")
        self.socket.call("heard", "navigation_status")
        await self.socket.result("heard")

        first = [fields for name, fields in self.runtime.events if name == "realtime.first_audio"]
        self.assertEqual([(f["utterance_id"], f["response_id"]) for f in first],
                         [("speech-a", "reply-a"), ("speech-b", "reply-b")])
        self.assertEqual(first[0]["elapsed_anchor"], "asr_completed")
        self.assertNotIn("elapsed_ms", first[1])
        self.assertNotIn("since_asr_completed_ms", first[1])
        for _ in range(2):
            self.audio.on_speaker_accept("reply-a", first[0]["monotonic_ns"] + 74_000_000)
        accepted = [fields for name, fields in self.runtime.events if name == "realtime.first_speaker_accept"]
        self.assertEqual(len(accepted), 1)
        self.assertEqual(accepted[0]["since_first_audio_ms"], 74)
        self.assertEqual(accepted[0]["turn_seq"], first[0]["turn_seq"])
        self.assertEqual(accepted[0]["response_id"], "reply-a")
        events = [fields for name, fields in self.runtime.events if name == "realtime.input_speech"]
        self.assertEqual([(e["utterance_id"], e["stage"]) for e in events],
                         [("speech-a", "started"), ("speech-a", "completed"), ("speech-b", "started")])
        self.assertNotIn("private user transcript", repr(self.runtime.events))

    async def test_late_commit_from_same_utterance_does_not_rearm_after_stop(self):
        self.socket.push("conversation.item.input_audio_transcription.started", item_id="speech1")
        self.socket.call("stop", "navigation_stop", reason="user stop")
        await self.socket.result("stop")
        self.socket.push("input_audio_buffer.committed", item_id="speech1")
        self.socket.push("conversation.item.input_audio_transcription.completed", item_id="speech1")
        self.socket.call("late", "netnav_submit", instruction="go")
        self.assertEqual((await self.socket.result("late"))["error"], "awaiting_user_instruction")
