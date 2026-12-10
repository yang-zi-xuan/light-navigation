"""Exercise the interactive LightNav console against a simulated bridge."""

import asyncio
import json
import os
import tempfile
import threading
import unittest
from unittest.mock import patch

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.lightnav_console import TaskNotices, run_console


class FakeBridge:
    def __init__(self, *, stop_confirmed=True, on_submit=None, query_state="tracking"):
        self.submissions = 0
        self.stop_confirmed = stop_confirmed
        self.on_submit = on_submit
        self.query_state = query_state
        self.requests = []

    def __call__(self, request, timeout_ms):
        self.requests.append(request)
        operation = request["op"]
        if operation == "phone_image":
            return {"ok": True, "fresh": True, "stamp_ns": 123, "jpeg_base64": "YQ=="}
        if operation == "archive_information":
            return {"ok": True, "information_archive": {"status": "queued"}}
        if operation == "lightnav_navigate":
            if self.on_submit is not None:
                self.on_submit()
            self.submissions += 1
            request_id = "fixture-request" if self.submissions == 1 else f"fixture-request-{self.submissions}"
            return {"ok": True, "accepted": True, "request_id": request_id, "state": "pending"}
        if operation == "lightnav_status":
            return {"ok": True, "state": "ready", "camera_frames": 1}
        if operation == "lightnav_query":
            return {"ok": True, "request_id": request["request_id"], "state": self.query_state}
        if operation == "lightnav_stop":
            if not self.stop_confirmed:
                return {"ok": False, "stopped": False, "reason": "lightnav_tracker_cancel_timeout"}
            return {"ok": True, "stopped": True}
        raise AssertionError(f"unexpected bridge operation: {operation}")

    def operations(self):
        return [request if isinstance(request, str) else request["op"] for request in self.requests]

    def request_for(self, operation):
        return next(request for request in self.requests
                    if isinstance(request, dict) and request["op"] == operation)


class CapturedJournal:
    def __init__(self):
        self.events = []
        self.closed = False

    def emit(self, event, **fields):
        self.events.append({"event": event, **fields})

    def emit_with_images(self, event, images, **fields):
        self.emit(event, archived_images=images, **fields)

    def close(self, timeout):
        self.closed = True


def console_runtime(bridge, journal=None):
    return RobotRuntime(request=bridge, journal=journal, source="lightnav_console", archive_observations=False)


def read_lines(*lines):
    pending = iter(lines)

    async def read_line():
        return next(pending, "")

    return read_line


class LightNavConsoleTests(unittest.IsolatedAsyncioTestCase):
    async def test_amap_preference_is_shared_across_console_sessions(self):
        with tempfile.TemporaryDirectory() as directory, patch.dict(os.environ, {"XDG_CONFIG_HOME": directory}):
            bridge = FakeBridge()
            for commands, states in (
                (("/amap", "/amap on"), ["已关闭", "已开启"]),
                (("/amap status", "/amap off", "/amap off"), ["已开启", "已关闭", "已关闭"]),
            ):
                messages = []
                await run_console(console_runtime(bridge), read_lines(*commands, "/exit"),
                                  messages.append, asyncio.Event())
                self.assertEqual([line.split(" · ")[1] for line in messages if line.startswith("高德导航文字接入")],
                                 states)
            self.assertEqual(bridge.submissions, 0)

    async def test_amap_model_stop_waits_for_arrival_and_announces_tracking_once(self):
        messages = []
        notices = TaskNotices(None, messages.append)
        try:
            notices.track("route", "去图书馆")
            for reason in ("waiting_heading", "waiting_location", "target_mismatch", "amap_model_stop",
                           "stale", "amap_model_stop"):
                notices.observe("route", dict(ok=True, request_id="route", state="waiting_amap", reason=reason))
            self.assertEqual(len(messages), 2)
            self.assertIn("等待手机更新机身朝向", messages[0])
            self.assertIn("执行器已确认停止。高德尚未确认到达", messages[1])
            self.assertIn("route", notices.pending)
            for state in ("waiting_frame", "tracking", "tracking"):
                notices.observe("route", dict(ok=True, request_id="route", state=state))
            self.assertEqual(len(messages), 3)
            self.assertIn("已接入新轨迹", messages[-1])
            notices.observe("route", dict(ok=True, request_id="route", state="completed", reason="amap_arrived"))
            self.assertIn("高德已确认到达目的地，执行器已确认停止", messages[-1])
            self.assertNotIn("route", notices.pending)
            notices.track("preview", "去图书馆", preview=True)
            notices.observe("preview", dict(ok=True, request_id="preview", state="completed", reason="amap_arrived"))
            self.assertIn("高德已确认到达目的地，航点预览已完成", messages[-1])
        finally:
            await notices.close()

    async def test_localization_wait_announces_resume_only_after_tracking(self):
        messages = []
        notices = TaskNotices(None, messages.append)
        try:
            for request_id in ("resume", "cancel"):
                notices.track(request_id, "走到门口")
                for state in ("waiting_localization", "waiting_localization", "waiting_frame", "submitted"):
                    notices.observe(request_id, dict(ok=True, request_id=request_id, state=state, odometry_source="body"))
            self.assertEqual(len(messages), 2)
            self.assertIn("等待机身里程计恢复", messages[0])
            notices.observe("cancel", dict(ok=True, request_id="cancel", state="stopped", reason="manual_takeover"))
            for request_id in ("cancel", "resume", "resume"):
                notices.observe(request_id, dict(ok=True, request_id=request_id, state="tracking"))
            self.assertEqual(len(messages), 4)
            self.assertIn("手柄已接管", messages[2])
            self.assertIn("已接入新轨迹", messages[3])
            self.assertIn("resume", messages[3])
        finally:
            await notices.close()

    async def test_idle_prompt_announces_only_confirmed_task_completion(self):
        replies = iter(({"ok": True, "state": "waiting_trajectory", "reason": "trajectory_exhausted"},
                        {"ok": False, "error": "timeout", "transport_unknown": True},
                        {"ok": True, "state": "completed", "reason": "model_stop"}))

        class FinishingBridge(FakeBridge):
            def __call__(self, request, timeout_ms):
                if request["op"] == "lightnav_query" and request.get("quiet"):
                    self.requests.append(request)
                    return dict(next(replies), request_id=request["request_id"])
                return super().__call__(request, timeout_ms)

        bridge = FinishingBridge(query_state="completed")
        finished = asyncio.Event()
        messages = []
        lines = iter(("走到门口\n", "/query\n", "/exit\n"))

        async def read_line():
            line = next(lines)
            if line.startswith("/query"):
                await finished.wait()
            return line

        def output(line):
            messages.append(line)
            if line.startswith("任务已完成"):
                finished.set()

        await asyncio.wait_for(run_console(console_runtime(bridge), read_line, output, asyncio.Event()), 5)
        notices = [line for line in messages if line.startswith("任务已完成")]
        self.assertEqual(len(notices), 1)
        self.assertIn("走到门口", notices[0])
        self.assertIn("fixture-request", notices[0])
        self.assertEqual(sum(r.get("quiet") is True for r in bridge.requests), 3)

    async def test_replacement_and_unconfirmed_stop_have_distinct_notices(self):
        class ReplacedBridge(FakeBridge):
            def __call__(self, request, timeout_ms):
                if request["op"] == "lightnav_query":
                    state = "superseded" if request["request_id"] == "fixture-request" else "stop_unconfirmed"
                    return {"ok": True, "state": state, "request_id": request["request_id"]}
                return super().__call__(request, timeout_ms)

        messages = []
        await run_console(console_runtime(ReplacedBridge()), read_lines(
            "去门口\n", "向前走\n", "/query fixture-request\n", "/watch\n", "/exit\n",
        ), messages.append, asyncio.Event())
        self.assertTrue(any("任务已被新指令替换 · 去门口" in line for line in messages))
        self.assertTrue(any("任务停车未确认 · 向前走" in line for line in messages))
        self.assertFalse(any(line.startswith("任务已完成") for line in messages))

    async def test_source_only_changes_subsequent_submissions(self):
        bridge = FakeBridge()
        journal = CapturedJournal()
        messages = []
        await run_console(console_runtime(bridge, journal), read_lines(
            "/source\n", "first\n", "/source phone\n", "/source unknown\n", "second\n", "/exit\n",
        ), messages.append, asyncio.Event(), source="insta360")
        self.assertIn("(insta360)", messages[0])
        self.assertEqual(bridge.operations(), ["lightnav_navigate", "lightnav_navigate", "lightnav_stop"])
        self.assertEqual([r["camera_source"] for r in bridge.requests[:2]], ["insta360", "phone"])
        self.assertEqual([e["camera_source"] for e in journal.events if e["event"] == "lightnav.console.input"],
                         ["insta360", "phone"])

    async def test_instruction_submits_directly_and_replacement_is_queried(self):
        bridge = FakeBridge()
        runtime = console_runtime(bridge)
        result = await run_console(runtime, read_lines("first route\n","second route\n","/query\n","/exit\n"),
                                   lambda _:None,asyncio.Event())
        self.assertEqual(result,0)
        self.assertEqual(bridge.operations(),["lightnav_navigate","lightnav_navigate","lightnav_query","lightnav_stop"])
        self.assertEqual(bridge.request_for("lightnav_query")["request_id"],"fixture-request-2")
        self.assertTrue(all(r["owner_id"] == runtime.owner for r in bridge.requests))

    async def test_watch_reports_completed_segment_and_exit_still_stops_the_session(self):
        bridge = FakeBridge(query_state="completed")
        runtime = console_runtime(bridge)
        published = asyncio.Event()
        pending = iter(("向左转\n", "/watch fixture-request\n"))

        async def read_line():
            line = next(pending, None)
            if line is not None:
                return line
            await published.wait()
            return "/exit\n"

        def output(line):
            _, delimiter, document = line.partition("{")
            if delimiter and json.loads(delimiter + document).get("state") == "completed":
                published.set()

        result = await asyncio.wait_for(run_console(runtime, read_line, output, asyncio.Event()), timeout=5)

        self.assertEqual(result, 0)
        self.assertEqual(bridge.operations(), ["lightnav_navigate", "lightnav_query", "lightnav_stop"])
        self.assertEqual(bridge.request_for("lightnav_query")["request_id"], "fixture-request")
        self.assertEqual(bridge.request_for("lightnav_stop")["owner_id"], runtime.owner)

    async def test_eof_and_exit_stop_own_motion_and_report_unconfirmed_stop(self):
        for ending, stop_confirmed in (("", True), ("/exit\n", False)):
            with self.subTest(ending=ending, stop_confirmed=stop_confirmed):
                bridge = FakeBridge(stop_confirmed=stop_confirmed)
                runtime = console_runtime(bridge)
                messages = []

                result = await asyncio.wait_for(run_console(
                    runtime, read_lines("向前走\n", ending), messages.append, asyncio.Event(),
                ), timeout=5)

                self.assertEqual(bridge.operations(), ["lightnav_navigate", "lightnav_stop"])
                self.assertEqual(bridge.request_for("lightnav_stop")["owner_id"], runtime.owner)
                self.assertEqual(result == 0, stop_confirmed)
                self.assertEqual(runtime.dispatched, not stop_confirmed)
                if not stop_confirmed:
                    self.assertIn("lightnav_tracker_cancel_timeout", "\n".join(messages))

    async def test_unconfirmed_submit_is_logged_and_exit_requests_one_scoped_stop(self):
        def lose_reply():
            raise TimeoutError("simulated lost submit reply")

        bridge = FakeBridge(on_submit=lose_reply)
        journal = CapturedJournal()
        runtime = console_runtime(bridge, journal)
        result = await asyncio.wait_for(run_console(
            runtime, read_lines("向前走\n"), lambda _: None, asyncio.Event(),
        ), timeout=5)

        self.assertEqual(result, 0)
        self.assertEqual(bridge.operations(), ["lightnav_navigate", "lightnav_stop"])
        recorded = next(event for event in journal.events if event["event"] == "lightnav.console.result")
        self.assertEqual(recorded["outcome"], "unconfirmed")
        self.assertNotIn("request_id", recorded)
        self.assertEqual(bridge.request_for("lightnav_stop")["owner_id"], runtime.owner)

    async def test_shutdown_during_submit_stops_that_owner_without_sending_next_line(self):
        loop = asyncio.get_running_loop()
        reached_submit = asyncio.Event()
        release_submit = threading.Event()

        def pending_submit():
            loop.call_soon_threadsafe(reached_submit.set)
            if not release_submit.wait(5):
                raise TimeoutError("test did not release simulated submit")

        bridge = FakeBridge(on_submit=pending_submit)
        runtime = console_runtime(bridge)
        shutdown = asyncio.Event()
        messages = []
        console = asyncio.create_task(run_console(
            runtime, read_lines("向前走\n", "这条指令不能发送\n"), messages.append, shutdown,
        ))
        try:
            await asyncio.wait_for(reached_submit.wait(), timeout=5)
            shutdown.set()
        finally:
            release_submit.set()
        self.assertEqual(await asyncio.wait_for(console, timeout=5), 0)
        self.assertEqual(bridge.operations(), ["lightnav_navigate", "lightnav_stop"])
        self.assertEqual(bridge.request_for("lightnav_navigate")["instruction"], "向前走")
        self.assertEqual(bridge.request_for("lightnav_stop")["owner_id"], runtime.owner)
        self.assertFalse(runtime.dispatched)


class RuntimeSourceTests(unittest.IsolatedAsyncioTestCase):
    async def test_astra_archives_observations_and_logs_polling_but_not_unknown_tools(self):
        for source in ("astra_cli", "astra_mcp"):
            with self.subTest(source=source):
                bridge = FakeBridge()
                journal = CapturedJournal()
                runtime = RobotRuntime(request=bridge, journal=journal, source=source)
                try:
                    await runtime.call("navigation_status", {})
                    await runtime.call("navigation_query", {"request_id": "fixture-request"})
                    rejected, _ = await runtime.call("robot_move", {})
                    observed, frames = await runtime.call("navigation_observe", {"sources": ["phone"]})
                finally:
                    await runtime.close(cancel=False)

                self.assertEqual(rejected["error"], "unknown_tool")
                self.assertEqual(observed["information_archive"]["status"], "queued")
                self.assertEqual(len(frames), 1)
                self.assertEqual(bridge.request_for("archive_information")["tool"], "navigation_observe")
                self.assertEqual([(event["event"], event.get("tool")) for event in journal.events], [
                    ("runtime.started", None),
                    ("tool.started", "navigation_status"),
                    ("tool.completed", "navigation_status"),
                    ("tool.started", "navigation_query"),
                    ("tool.completed", "navigation_query"),
                    ("tool.started", "navigation_observe"),
                    ("tool.completed", "navigation_observe"),
                ])
                self.assertTrue(all(event["source"] == source for event in journal.events))


if __name__ == "__main__":
    unittest.main()
