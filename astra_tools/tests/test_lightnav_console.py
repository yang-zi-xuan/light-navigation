"""Exercise the interactive LightNav console against a simulated bridge."""

import asyncio
import json
import threading
import unittest

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.lightnav_console import run_console


class FakeBridge:
    def __init__(self, *, token="phone-frame", observation_tokens=None, observation_op="phone_image",
                 stop_confirmed=True, on_observe=None, on_submit=None, query_state="tracking"):
        self.token = token
        self.observation_op = observation_op
        self.observation_tokens = iter(observation_tokens) if observation_tokens is not None else None
        self.observations = 0
        self.submissions = 0
        self.stop_confirmed = stop_confirmed
        self.on_observe = on_observe
        self.on_submit = on_submit
        self.query_state = query_state
        self.requests = []

    def __call__(self, request, timeout_ms):
        self.requests.append(request)
        operation = request["op"]
        if operation == self.observation_op:
            if self.on_observe is not None:
                self.on_observe()
            self.observations += 1
            token = next(self.observation_tokens, None) if self.observation_tokens is not None else self.token
            frame = {"ok": True, "fresh": True, "stamp_ns": 123 + self.observations, "jpeg_base64": "YQ=="}
            if token is None:
                frame["navigation_observation_error"] = "camera_observation_unavailable"
            else:
                frame["observation_token"] = token
            return frame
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
    async def test_observes_and_submits_exact_instruction_then_queries_and_stops_same_owner(self):
        bridge = FakeBridge()
        journal = CapturedJournal()
        runtime = console_runtime(bridge, journal)
        messages = []
        instruction = "向左转  进入画面中「A 区」的门，然后继续向前。"

        result = await asyncio.wait_for(run_console(
            runtime, read_lines(instruction + "\n", "/status\n", "/query\n", "/stop\n", "/exit\n"),
            messages.append, asyncio.Event(),
        ), timeout=5)

        self.assertEqual(result, 0)
        self.assertEqual(bridge.operations(), [
            "phone_image", "lightnav_navigate", "lightnav_status", "lightnav_query", "lightnav_stop",
        ])
        navigate = bridge.request_for("lightnav_navigate")
        self.assertEqual(navigate["observation_tokens"], ["phone-frame"])
        self.assertEqual(navigate["instruction"], instruction)
        self.assertEqual(bridge.request_for("lightnav_query")["request_id"], "fixture-request")
        for request in bridge.requests:
            self.assertEqual({key: request[key] for key in runtime.task_context()}, runtime.task_context())
            self.assertTrue(request["call_id"])
        receipts = "\n".join(messages)
        self.assertIn("fixture-request", receipts)
        self.assertIn("tracking", receipts)
        self.assertFalse(runtime.dispatched)
        self.assertEqual([event["event"] for event in journal.events[:3]],
                         ["runtime.started", "lightnav.console.input", "tool.started"])
        self.assertTrue(all(event["source"] == "lightnav_console" for event in journal.events))
        self.assertTrue(all(event["owner_id"] == runtime.owner and event["task_id"] == runtime.task_id
                            for event in journal.events))
        recorded_input = journal.events[1]
        self.assertEqual(recorded_input["instruction"], instruction)
        recorded_result = next(event for event in journal.events if event["event"] == "lightnav.console.result")
        self.assertEqual(recorded_result["input_id"], recorded_input["input_id"])
        self.assertEqual(recorded_result["outcome"], "accepted")
        self.assertEqual(recorded_result["request_id"], "fixture-request")
        completed = [event for event in journal.events if event["event"] == "tool.completed"]
        self.assertEqual([event["tool"] for event in completed],
                         ["navigation_observe", "navigation_submit", "navigation_status", "navigation_query",
                          "navigation_stop"])
        self.assertEqual(completed[0]["input_id"], completed[1]["input_id"])
        self.assertEqual(completed[0]["archived_images"], ("YQ==",))
        self.assertEqual(completed[0]["archive_model"], "lightnav")
        self.assertEqual(completed[1]["request_id"], "fixture-request")
        self.assertTrue(journal.closed)

    async def test_missing_phone_token_does_not_send_a_navigation_request(self):
        bridge = FakeBridge(token=None)
        journal = CapturedJournal()
        runtime = console_runtime(bridge, journal)
        messages = []

        result = await asyncio.wait_for(run_console(
            runtime, read_lines("\n", "沿走廊前进\n"), messages.append, asyncio.Event(),
        ), timeout=5)

        self.assertEqual(result, 0)
        self.assertTrue(bridge.operations())
        self.assertEqual(set(bridge.operations()), {"phone_image"})
        self.assertFalse(runtime.dispatched)
        self.assertIn("camera_observation_unavailable", "\n".join(messages))
        recorded_input, recorded_result = [event for event in journal.events
                                           if event["event"].startswith("lightnav.console.")]
        self.assertEqual(recorded_input["instruction"], "沿走廊前进")
        self.assertEqual(recorded_result["input_id"], recorded_input["input_id"])
        self.assertEqual(recorded_result["outcome"], "no_frame")
        self.assertEqual(recorded_result["reason"], "camera_observation_unavailable")
        self.assertNotIn("request_id", recorded_result)

    async def test_shutdown_after_observation_is_logged_as_interrupted_without_submit(self):
        loop = asyncio.get_running_loop()
        shutdown = asyncio.Event()
        bridge = FakeBridge(on_observe=lambda: loop.call_soon_threadsafe(shutdown.set))
        journal = CapturedJournal()
        runtime = console_runtime(bridge, journal)

        result = await asyncio.wait_for(run_console(
            runtime, read_lines("向前走\n"), lambda _: None, shutdown,
        ), timeout=5)

        self.assertEqual(result, 0)
        self.assertEqual(bridge.operations(), ["phone_image"])
        self.assertEqual(journal.events[-1]["event"], "lightnav.console.result")
        self.assertEqual(journal.events[-1]["outcome"], "interrupted")
        self.assertEqual(journal.events[-1]["input_id"], journal.events[1]["input_id"])

    async def test_replacement_uses_a_new_observation_and_query_defaults_to_newest_request(self):
        bridge = FakeBridge(observation_tokens=["frame-1", "frame-2"])
        runtime = console_runtime(bridge)
        first, second = "向前走到门边", "改为向右转，沿走廊前进"

        result = await asyncio.wait_for(run_console(
            runtime, read_lines(first + "\n", second + "\n", "/query\n"), lambda _: None, asyncio.Event(),
        ), timeout=5)

        self.assertEqual(result, 0)
        self.assertEqual(bridge.operations(), [
            "phone_image", "lightnav_navigate", "phone_image", "lightnav_navigate",
            "lightnav_query", "lightnav_stop",
        ])
        submissions = [request for request in bridge.requests
                       if isinstance(request, dict) and request["op"] == "lightnav_navigate"]
        self.assertEqual([(request["observation_tokens"], request["instruction"]) for request in submissions],
                         [(["frame-1"], first), (["frame-2"], second)])
        self.assertEqual(bridge.request_for("lightnav_query")["request_id"], "fixture-request-2")

    async def test_selected_camera_is_used_instead_of_the_phone(self):
        bridge = FakeBridge(token="color-frame", observation_op="realsense_color")
        runtime = console_runtime(bridge)
        await run_console(runtime, read_lines("向前走\n"), lambda _: None, asyncio.Event(),
                          camera_source="color")
        self.assertEqual(bridge.operations(), ["realsense_color", "lightnav_navigate", "lightnav_stop"])
        self.assertEqual(bridge.request_for("lightnav_navigate")["observation_tokens"], ["color-frame"])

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
        self.assertEqual(bridge.operations(), ["phone_image", "lightnav_navigate", "lightnav_query", "lightnav_stop"])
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

                self.assertEqual(bridge.operations(), ["phone_image", "lightnav_navigate", "lightnav_stop"])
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
        self.assertEqual(bridge.operations(), ["phone_image", "lightnav_navigate", "lightnav_stop"])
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
        self.assertEqual(bridge.operations(), ["phone_image", "lightnav_navigate", "lightnav_stop"])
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
