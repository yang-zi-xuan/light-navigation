"""Completion receipts, shared-client idempotency and stop priority without hardware."""
import asyncio
from pathlib import Path
import tempfile
import unittest

from agent_harness.inspire_dfq_broker import _CommandService, _options
from agent_harness.inspire_dfq_control import InspireDFQController
from test_inspire_dfq_control import DFQHand


class HandReceiptTests(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.options = _options(right_port=str(Path(self.directory.name) / "right"),
                                state_dir=self.directory.name, actuate=True)
        self.hand = DFQHand(follows=False)
        self.hand.data.update(force_limits=[100] * 6, speed_settings=[100] * 6)
        self.controller = InspireDFQController(**self.options, protocol_factory=lambda *args: self.hand)
        self.service = _CommandService(self.controller, self.options)

    async def asyncTearDown(self):
        pending = list(self.service.pending.values())
        for _, _, cancelled, _, _ in pending:
            cancelled.set()
        await asyncio.gather(*(entry[-1] for entry in pending), return_exceptions=True)
        self.service.reader.close()
        self.controller.close()
        self.directory.cleanup()

    def move(self, request_id="move", angle=800):
        return {"request_id": request_id, "reason": "test", "side": "right",
                "finger": "pinky", "angle": angle, "duration_s": .5}

    async def call(self, name, args):
        return await self.service.call(self.options, "inspire_dfq_" + name, args)

    async def written(self):
        self.assertTrue(await asyncio.to_thread(self.hand.angle_written.wait, 2))

    async def test_same_id_waiters_receive_the_same_completed_result_with_one_write(self):
        first = asyncio.create_task(self.call("move_axis", self.move()))
        await self.written()
        second = asyncio.create_task(self.call("move_axis", self.move()))
        await asyncio.sleep(.06)
        self.assertFalse(first.done())
        self.assertFalse(second.done())
        state = await asyncio.wait_for(self.call("state", {"side": "right"}), .25)
        self.assertTrue(state["hands"]["right"]["cached"])
        self.hand.data["positions"][0] = 800
        a, b = await asyncio.gather(first, second)
        self.assertTrue(a["completed"], a)
        self.assertEqual(a, b)
        cached = await self.call("move_axis", self.move())
        self.assertTrue(cached["completed"])
        self.assertEqual("move", cached["request_id"])
        self.assertEqual([("axis_angle", 0, 800)], [x for x in self.hand.events if x[0] == "axis_angle"])

    async def test_stop_interrupts_a_waiting_move_and_confirms_hold(self):
        request = dict(self.move(), duration_s=15)
        first = asyncio.create_task(self.call("move_axis", request))
        await self.written()
        stopped = await asyncio.wait_for(self.call("stop", {
            "request_id": "stop", "reason": "test", "side": "right"}), 2)
        self.assertTrue(stopped["completed"], stopped)
        self.assertTrue(stopped["physical_hold_confirmed"])
        result = await first
        self.assertEqual("interrupted", result["status"])
        self.assertFalse(result["completed"])

    async def test_replacement_returns_superseded_and_waits_for_the_new_target(self):
        first = asyncio.create_task(self.call("move_axis", dict(self.move(), duration_s=15)))
        await self.written()
        self.hand.follows = True
        replacement = await asyncio.wait_for(self.call("move_axis", self.move("next", 500)), 2)
        self.assertTrue(replacement["completed"], replacement)
        result = await first
        self.assertEqual("superseded", result["status"])
        self.assertFalse(result["completed"])
        self.assertEqual([("axis_angle", 0, 800), ("axis_angle", 0, 500)],
                         [x for x in self.hand.events if x[0] == "axis_angle"])

    async def test_timeout_is_cached_without_retrying_the_physical_write(self):
        result = await self.call("move_axis", self.move())
        self.assertEqual("timeout", result["status"])
        self.assertFalse(result["completed"])
        self.assertFalse(result["ok"])
        retry = await self.call("move_axis", self.move())
        self.assertEqual("timeout", retry["status"])
        self.assertFalse(retry["completed"])
        self.assertEqual([("axis_angle", 0, 800)], [x for x in self.hand.events if x[0] == "axis_angle"])

    async def test_cancelled_client_does_not_cancel_the_shared_motion(self):
        first = asyncio.create_task(self.call("move_axis", dict(self.move(), duration_s=15)))
        await self.written()
        first.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await first
        self.assertFalse(self.service.pending["move"][-1].cancelled())
        self.hand.data["positions"][0] = 800
        result = await self.call("move_axis", dict(self.move(), duration_s=15))
        self.assertTrue(result["completed"], result)

    async def test_pending_id_conflict_is_rejected_without_replacing_the_original(self):
        first = asyncio.create_task(self.call("move_axis", self.move()))
        await self.written()
        conflict = await self.call("move_axis", self.move(angle=700))
        self.assertEqual("request_id_conflict", conflict["error"])
        self.hand.data["positions"][0] = 800
        self.assertTrue((await first)["completed"])
