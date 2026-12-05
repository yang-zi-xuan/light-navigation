"""Exercise the interactive LightNav console against a simulated bridge."""

import asyncio
import json
import threading
import unittest

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.lightnav_console import run_console


class FakeBridge:
    def __init__(self, *, token="phone-window", observation_tokens=None,
                 stop_confirmed=True, on_submit=None, query_state="tracking"):
        self.token = token
        self.observation_tokens = iter(observation_tokens) if observation_tokens is not None else None
        self.observations = 0
        self.submissions = 0
        self.stop_confirmed = stop_confirmed
        self.on_submit = on_submit
        self.query_state = query_state
        self.requests = []

    def __call__(self, request, timeout_ms):
        self.requests.append(request)
        if request == "phone_image":
            self.observations += 1
            token = next(self.observation_tokens, None) if self.observation_tokens is not None else self.token
            frame = {"ok": True, "fresh": True, "stamp_ns": 123 + self.observations, "jpeg_base64": "YQ=="}
            if token is None:
                frame["navigation_observation_error"] = "continuous_camera_observation_unavailable"
            else:
                frame["observation_token"] = token
            return frame
        operation = request["op"]
        if operation == "archive_information":
            return {"ok": True, "information_archive": {"status": "queued"}}
        if operation == "lightnav_navigate":
            if self.on_submit is not None:
                self.on_submit()
            self.submissions += 1
            request_id = "fixture-request" if self.submissions == 1 else f"fixture-request-{self.submissions}"
            return {"ok": True, "accepted": True, "request_id": request_id, "state": "pending"}
        if operation == "lightnav_status":
            return {"ok": True, "state": "ready", "camera_frames": 8}
        if operation == "lightnav_query":
            return {"ok": True, "request_id": request["request_id"], "state": self.query_state}
        if operation == "lightnav_stop":
            if not self.stop_confirmed:
                return {"ok": False, "stopped": False, "reason": "lightnav_tracker_cancel_timeout"}
            return {"ok": True, "stopped": True}
        raise AssertionError(f"unexpected bridge operation: {operation}")

    def operations(self):
        return [request if isinstance(request, str) else request["op"]
                for request in self.requests
                if not isinstance(request, dict) or request["op"] != "archive_information"]

    def request_for(self, operation):
        return next(request for request in self.requests
                    if isinstance(request, dict) and request["op"] == operation)


def read_lines(*lines):
    pending = iter(lines)

    async def read_line():
        return next(pending, "")

    return read_line


class LightNavConsoleTests(unittest.IsolatedAsyncioTestCase):
    async def test_observes_and_submits_exact_instruction_then_queries_and_stops_same_owner(self):
        bridge = FakeBridge()
        runtime = RobotRuntime(request=bridge)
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
        self.assertEqual(bridge.request_for("lightnav_navigate"), {
            "op": "lightnav_navigate", "owner_id": runtime.owner,
            "observation_token": "phone-window", "instruction": instruction,
        })
        self.assertEqual(bridge.request_for("lightnav_query"), {
            "op": "lightnav_query", "owner_id": runtime.owner, "request_id": "fixture-request",
        })
        self.assertEqual(bridge.request_for("lightnav_stop")["owner_id"], runtime.owner)
        receipts = "\n".join(messages)
        self.assertIn("fixture-request", receipts)
        self.assertIn("tracking", receipts)
        self.assertFalse(runtime.dispatched)

    async def test_missing_phone_token_does_not_send_a_navigation_request(self):
        bridge = FakeBridge(token=None)
        runtime = RobotRuntime(request=bridge)
        messages = []

        result = await asyncio.wait_for(run_console(
            runtime, read_lines("\n", "沿走廊前进\n"), messages.append, asyncio.Event(),
        ), timeout=5)

        self.assertEqual(result, 0)
        self.assertTrue(bridge.operations())
        self.assertEqual(set(bridge.operations()), {"phone_image"})
        self.assertFalse(runtime.dispatched)
        self.assertIn("continuous_camera_observation_unavailable", "\n".join(messages))

    async def test_replacement_uses_a_new_window_and_query_defaults_to_newest_request(self):
        bridge = FakeBridge(observation_tokens=["window-1", "window-2"])
        runtime = RobotRuntime(request=bridge)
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
        self.assertEqual(submissions, [
            {"op": "lightnav_navigate", "owner_id": runtime.owner,
             "observation_token": "window-1", "instruction": first},
            {"op": "lightnav_navigate", "owner_id": runtime.owner,
             "observation_token": "window-2", "instruction": second},
        ])
        self.assertEqual(bridge.request_for("lightnav_query"), {
            "op": "lightnav_query", "owner_id": runtime.owner, "request_id": "fixture-request-2",
        })

    async def test_watch_reports_completed_segment_and_exit_still_stops_the_session(self):
        bridge = FakeBridge(query_state="completed")
        runtime = RobotRuntime(request=bridge)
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
                runtime = RobotRuntime(request=bridge)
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

    async def test_shutdown_during_submit_stops_that_owner_without_sending_next_line(self):
        loop = asyncio.get_running_loop()
        reached_submit = asyncio.Event()
        release_submit = threading.Event()

        def pending_submit():
            loop.call_soon_threadsafe(reached_submit.set)
            if not release_submit.wait(5):
                raise TimeoutError("test did not release simulated submit")

        bridge = FakeBridge(on_submit=pending_submit)
        runtime = RobotRuntime(request=bridge)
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


if __name__ == "__main__":
    unittest.main()
