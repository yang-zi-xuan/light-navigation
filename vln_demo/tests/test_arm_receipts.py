"""Shared planner completion, replacement and handback ordering without hardware."""
import asyncio
import json
import socket
import unittest
from unittest.mock import AsyncMock, Mock, patch

from agent_harness.arm_submission import ArmSubmission, completion_receipt, serve_commands
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue


class FakeArmRuntime:
    def __init__(self):
        self.tools = catalogue("pocket4", "official")[1]
        self.records = {}
        self.arm_requests = {}
        self.close = AsyncMock()
        self.started = asyncio.Event()
        self.release_started = asyncio.Event()
        self.stopped = asyncio.Event()
        self.plan_gate = None
        self.stop_count = 0

    async def arm_move(self, args):
        self.started.set()
        if self.plan_gate is not None:
            await self.plan_gate.wait()
        for record in self.records.values():
            if record["receipt"].get("status") == "executing":
                record["receipt"].update(ok=False, status="cancelled", reason="superseded")
        rid = args["request_id"]
        result = {"ok": True, "accepted": True, "request_id": rid, "status": "executing"}
        self.records[rid] = {"backend": "arm", "wire_id": rid, "receipt": result}
        return dict(result)

    async def arm_query(self, rid, record):
        return dict(record["receipt"])

    async def arm_step(self, args):
        result = await self.arm_move(args)
        self.records[args["request_id"]].update(backend="arm_step", closed=False)
        return result

    async def arm_step_update(self, record, operation):
        if record["receipt"]["status"] != "executing":
            record["closed"] = True
        return dict(record["receipt"])

    async def arm_release(self, args):
        self.release_started.set()
        while any(r["receipt"].get("status") == "executing" for r in self.records.values()):
            if self.stopped.is_set():
                return {"ok": False, "error": "arm_release_interrupted"}
            await asyncio.sleep(.01)
        if self.stopped.is_set():
            return {"ok": False, "error": "arm_release_interrupted"}
        return {"ok": True, "released": True, "state": "released", "mode_restore_confirmed": True}

    async def arm_stop(self, reason):
        self.stop_count += 1
        self.stopped.set()
        for record in self.records.values():
            record["receipt"].update(ok=False, status="cancelled", reason=reason)
        return {"ok": True}


class ArmReceipts(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.runtime = FakeArmRuntime()
        self.sender, self.receiver = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.sender.setblocking(False)
        self.submissions = ArmSubmission("unused")
        self.submissions.stream = self.sender
        self.submissions.process = Mock()
        self.submissions.process.poll.return_value = None
        self.patcher = patch("agent_harness.codex_runtime.RobotRuntime", return_value=self.runtime)
        self.patcher.start()
        self.worker = asyncio.create_task(serve_commands(self.receiver, "receipt-test"))

    async def asyncTearDown(self):
        self.sender.close()
        await asyncio.wait_for(self.worker, 2)
        self.receiver.close()
        self.patcher.stop()

    def send(self, rid="move", tool="robot_arm_move", client="alice"):
        args = {"request_id": rid, "reason": "test"}
        if tool == "robot_arm_move":
            args.update(side="right", x=.04, y=-.25, z=-.14)
        elif tool == "robot_arm_step":
            args.update(forward_m=.01)
        elif tool == "robot_stop":
            args.pop("request_id")
        return self.submissions.submit({"tool": tool, "args": args, "client": client})

    def receipt(self, rid="move", client="alice"):
        return self.submissions.query({"client": client, "request_id": rid})

    async def until(self, condition):
        async def wait():
            while not condition():
                await asyncio.sleep(.01)
        await asyncio.wait_for(wait(), 2)

    def finish(self):
        for record in self.runtime.records.values():
            if record["receipt"].get("status") == "executing":
                record["receipt"].update(ok=True, status="finished", reason="arrived")

    async def test_submission_is_pending_until_measured_completion_and_replay_does_not_move(self):
        pending = self.send()
        self.assertFalse(pending["completed"])
        await self.until(lambda: self.runtime.records)
        self.assertFalse(self.receipt()["terminal"])
        self.assertEqual(self.receipt(client="bob")["error"], "request_id_unknown")
        self.finish()
        await self.until(lambda: self.receipt().get("terminal"))
        result = self.receipt()
        self.assertTrue(result["completed"])
        self.assertEqual(result["request_id"], "move")
        self.assertTrue(self.send()["replayed"])
        self.assertEqual(len(self.runtime.records), 1)

    async def test_replacement_returns_cancelled_for_old_call_and_finishes_new_call(self):
        self.send("first")
        await self.until(lambda: self.runtime.records)
        self.send("second", client="bob")
        await self.until(lambda: self.receipt("first").get("terminal"))
        self.assertEqual(self.receipt("first")["status"], "cancelled")
        self.assertFalse(self.receipt("first")["completed"])
        self.finish()
        await self.until(lambda: self.receipt("second", "bob").get("terminal"))
        self.assertTrue(self.receipt("second", "bob")["completed"])

    async def test_release_preserves_pending_lowering_and_waits_for_finished_move(self):
        self.runtime.plan_gate = asyncio.Event()
        self.send()
        await self.runtime.started.wait()
        self.send("release", "robot_arm_release")
        await asyncio.sleep(.05)
        self.assertFalse(self.runtime.release_started.is_set())
        self.assertEqual(self.runtime.stop_count, 0)
        self.runtime.plan_gate.set()
        await self.runtime.release_started.wait()
        self.assertFalse(self.receipt("release")["terminal"])
        self.finish()
        await self.until(lambda: self.receipt("release").get("terminal"))
        self.assertTrue(self.receipt("release")["completed"])
        self.assertEqual(self.runtime.stop_count, 0)

    async def test_stop_stays_responsive_while_a_move_waits_for_completion(self):
        self.send()
        await self.until(lambda: self.runtime.records)
        self.send(tool="robot_stop")
        await asyncio.wait_for(self.runtime.stopped.wait(), .5)
        await self.until(lambda: self.receipt().get("terminal"))
        self.assertFalse(self.receipt()["completed"])
        self.assertEqual(self.receipt()["status"], "cancelled")

    async def test_step_also_waits_for_completion(self):
        self.send(tool="robot_arm_step")
        await self.until(lambda: self.runtime.records)
        self.assertFalse(self.receipt()["terminal"])
        self.finish()
        await self.until(lambda: self.receipt().get("terminal"))
        self.assertTrue(self.receipt()["completed"])

    async def test_stop_interrupts_release_waiting_for_lowering(self):
        self.send()
        await self.until(lambda: self.runtime.records)
        self.send("release", "robot_arm_release")
        await self.runtime.release_started.wait()
        self.send(tool="robot_stop")
        await asyncio.wait_for(self.runtime.stopped.wait(), .5)
        await self.until(lambda: self.receipt("release").get("terminal"))
        result = self.receipt("release")
        self.assertFalse(result["completed"])
        self.assertEqual(result["error"], "arm_release_interrupted")

    async def test_timeout_is_a_failure_not_a_completed_move(self):
        with patch("agent_harness.arm_submission.COMPLETION_TIMEOUT_S", .03):
            self.send()
            await self.until(lambda: self.receipt().get("terminal"))
        result = self.receipt()
        self.assertFalse(result["ok"])
        self.assertFalse(result["completed"])
        self.assertEqual(result["status"], "timed_out")
        self.assertTrue(result["current_status_unknown"])

    async def test_runtime_call_waits_without_occupying_bridge_dispatch(self):
        def request(payload, timeout_ms):
            if payload["op"] == "arm_submit":
                return self.submissions.submit(payload)
            return self.submissions.query(payload)
        client = RobotRuntime(controller="official", task_id="client", request=request)
        try:
            call = asyncio.create_task(client.submit_arm("robot_arm_move", {
                "request_id": "client-move", "reason": "test", "side": "right", "x": .04, "y": -.25, "z": -.14}))
            await self.until(lambda: self.runtime.records)
            self.assertFalse(call.done())
            self.finish()
            result = await asyncio.wait_for(call, 2)
            self.assertTrue(result["completed"])
            self.assertNotIn("terminal", result)
        finally:
            await client.close(cancel=False)


class CompletionSemantics(unittest.TestCase):
    def test_acceptance_or_unknown_release_cannot_claim_completion(self):
        for tool, result in (
                ("robot_arm_move", {"ok": True, "accepted": True, "status": "executing"}),
                ("robot_arm_move", {"ok": True, "status": "finished", "arm_outcome_unknown": True}),
                ("robot_arm_release", {"ok": True, "released": True, "state": "unavailable"}),
                ("robot_arm_release", {"ok": True, "released": True, "completed": False}),
                ("robot_arm_release", {"ok": True, "accepted": True, "released": True, "state": "released"}),
                ("robot_arm_release", {"ok": True, "released": True, "state": "released",
                                       "mode_restore_confirmed": True, "fault": "manual_takeover"}),
                ("robot_arm_release", {"ok": True, "released": True, "state": "released",
                                       "mode_restore_confirmed": True, "arm": {"fault": "manual_takeover"}}),
                ("robot_arm_release", {"ok": True, "released": True, "mode_restore_confirmed": False})):
            with self.subTest(tool=tool, result=result):
                receipt = completion_receipt(result, "id", tool)
                self.assertFalse(receipt["completed"])
                self.assertFalse(receipt["ok"])

    def test_confirmed_handback_keeps_lowering_evidence(self):
        receipt = completion_receipt({"ok": True, "released": True, "state": "released",
                                      "mode_restore_confirmed": True, "arms_lowered": True},
                                     "release-id", "robot_arm_release")
        self.assertTrue(receipt["completed"])
        self.assertTrue(receipt["arms_lowered"])
        self.assertTrue(receipt["mode_restore_confirmed"])
