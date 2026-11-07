"""Public tool events preserve dispatch, receipts and cancellation semantics."""
import asyncio
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from agent_harness.codex_runtime import RobotRuntime
from test_codex_runtime import Backend
from test_codex_protocol import FakeRobot, ROOT, payload


class Journal:
    def __init__(self, broken=False):
        self.events = []
        self.broken = broken
        self.closed = False

    def emit(self, event, **fields):
        if self.broken:
            raise OSError("disk unavailable")
        self.events.append({"event": event, **copy.deepcopy(fields)})
        return True

    def close(self, timeout=2):
        self.closed = True
        if self.broken:
            raise OSError("disk unavailable")
        return True


class RuntimeJournalTests(unittest.IsolatedAsyncioTestCase):
    def runtime(self, broken=False):
        backend, journal = Backend(), Journal(broken)
        runtime = RobotRuntime(request=backend.request, journal=journal, task_id="audit-task")
        return runtime, backend, journal

    async def test_rejection_and_replay_have_distinct_call_ids_without_extra_dispatch(self):
        runtime, backend, journal = self.runtime()
        rejected, _ = await runtime.call("robot_goal", {})
        self.assertFalse(rejected["ok"])
        self.assertEqual(backend.calls, [])
        args = {"request_id": "one", "reason": "沿通道前进", "x": 2, "y": 1}
        first, _ = await runtime.call("robot_goal", args)
        again, _ = await runtime.call("robot_goal", args)
        self.assertTrue(first["accepted"])
        self.assertTrue(again["replayed"])
        self.assertEqual(len(backend.motions()), 1)
        starts = [e for e in journal.events if e["event"] == "tool.started"]
        ends = [e for e in journal.events if e["event"] == "tool.completed"]
        self.assertEqual(len(starts), 3)
        self.assertEqual(len({e["call_id"] for e in starts}), 3)
        for start, end in zip(starts, ends):
            self.assertEqual(start["call_id"], end["call_id"])
            self.assertEqual(start["task_id"], "audit-task")
            self.assertGreaterEqual(end["elapsed_ms"], 0)
        self.assertEqual(starts[1]["arguments"]["reason"], "沿通道前进")
        self.assertEqual(ends[1]["result"]["command_id"], first["command_id"])
        self.assertEqual(ends[2]["result"], again)
        await runtime.close(cancel=False)

    async def test_concurrent_calls_keep_their_own_spans(self):
        runtime, backend, journal = self.runtime()
        await asyncio.gather(runtime.call("robot_status", {}),
                             runtime.call("robot_query", {"request_id": "missing"}))
        starts = {e["call_id"]: e for e in journal.events if e["event"] == "tool.started"}
        ends = {e["call_id"]: e for e in journal.events if e["event"] == "tool.completed"}
        self.assertEqual(len(starts), 2)
        self.assertEqual(starts.keys(), ends.keys())
        for call_id, start in starts.items():
            self.assertEqual(start["tool"], ends[call_id]["tool"])
        await runtime.close(cancel=False)

    async def test_image_archive_reference_logged_without_image_contents(self):
        runtime, backend, journal = self.runtime()
        result, frames = await runtime.call("robot_observe", {"sources": ["pocket3"]})
        completed = [e for e in journal.events if e["event"] == "tool.completed"][0]
        self.assertEqual(completed["image_count"], 1)
        self.assertEqual(completed["result"]["information_archive"], result["information_archive"])
        self.assertEqual(completed["images"], [{"source": "pocket3", "mime_type": frames[0]["mime_type"]}])
        self.assertNotIn(backend.image, str(journal.events))
        self.assertEqual(frames[0]["data"], backend.image)
        await runtime.close(cancel=False)

    async def test_log_failure_does_not_change_motion_or_shutdown(self):
        runtime, backend, journal = self.runtime(broken=True)
        result, _ = await runtime.call("robot_goal", {
            "request_id": "one", "reason": "test", "x": 2, "y": 1})
        self.assertTrue(result["accepted"])
        await runtime.close()
        self.assertTrue(journal.closed)
        self.assertEqual(len(backend.motions()), 1)
        self.assertEqual(len([c for c in backend.calls if c.get("op") == "cancel_lidar_goal"]), 1)

    async def test_cancellation_is_recorded_and_propagated_without_motion_retry(self):
        runtime, backend, journal = self.runtime()
        entered = asyncio.Event()

        async def wait_for_status(**args):
            entered.set()
            await asyncio.Event().wait()

        runtime.status = wait_for_status
        task = asyncio.create_task(runtime.call("robot_status", {}))
        await entered.wait()
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        events = [e for e in journal.events if e["event"].startswith("tool.")]
        self.assertEqual([e["event"] for e in events], ["tool.started", "tool.cancelled"])
        self.assertEqual(events[0]["call_id"], events[1]["call_id"])
        self.assertEqual(backend.calls, [])
        await runtime.close(cancel=False)

    async def test_stop_span_keeps_original_owner_and_shutdown_stop_is_logged(self):
        runtime, backend, journal = self.runtime()
        await runtime.call("robot_goal", {"request_id": "one", "reason": "test", "x": 2, "y": 1})
        owner = runtime.owner
        await runtime.call("robot_stop", {"reason": "done"})
        events = [e for e in journal.events if e.get("tool") == "robot_stop"]
        self.assertEqual([e["owner_id"] for e in events], [owner, owner])
        self.assertNotEqual(owner, runtime.owner)
        await runtime.close()
        shutdown = [e for e in journal.events if e["event"] == "runtime.shutdown_stop"]
        self.assertEqual(shutdown[0]["result"]["reason"], "no_session_motion")


class ProtocolJournalTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_mcp_automatically_records_reads_rejections_and_archive_ids(self):
        robot = FakeRobot()
        try:
            with tempfile.TemporaryDirectory() as directory:
                parameters = StdioServerParameters(command=sys.executable,
                    args=["-m", "agent_harness.codex_mcp"], cwd=str(ROOT),
                    env={**robot.env(), "LONGAN_DECISION_LOG_DIR": directory,
                         "LONGAN_NAVIGATION_TASK_ID": "public-event-test"})
                async with stdio_client(parameters) as (read, write):
                    async with ClientSession(read, write) as client:
                        await client.initialize()
                        status = payload(await client.call_tool("robot_status", {}))
                        self.assertTrue(status["ok"])
                        observation = payload(await client.call_tool("robot_observe", {"sources": ["pocket3"]}))
                        self.assertTrue(observation["ok"])
                        rejected = payload(await client.call_tool("robot_goal", {}))
                        self.assertFalse(rejected["ok"])
                records = [json.loads(line) for path in sorted(Path(directory).glob("codex_tools-*.jsonl"))
                           for line in path.read_text().splitlines()]
                starts = [r for r in records if r["event"] == "tool.started"]
                ends = [r for r in records if r["event"] == "tool.completed"]
                self.assertEqual([r["tool"] for r in starts], ["robot_status", "robot_observe", "robot_goal"])
                self.assertEqual([r["call_id"] for r in starts], [r["call_id"] for r in ends])
                self.assertTrue(all(r["task_id"] == "public-event-test" for r in starts))
                self.assertEqual(ends[0]["result"]["observation_token"], status["observation_token"])
                self.assertEqual(ends[1]["result"]["information_archive"], observation["information_archive"])
                self.assertEqual(ends[2]["result"]["error"], rejected["error"])
                self.assertNotIn(robot.backend.image, str(records))
                self.assertEqual(records[-1]["event"], "runtime.closed")
                self.assertEqual([c["op"] if isinstance(c, dict) else c for c in robot.backend.calls],
                                 ["lidar_state", "pocket3_image", "archive_information"])
                self.assertEqual(robot.backend.motions(), [])
        finally:
            robot.close()


if __name__ == "__main__":
    unittest.main()
