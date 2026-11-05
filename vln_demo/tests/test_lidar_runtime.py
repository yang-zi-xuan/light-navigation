"""Real SDK scheduling with FakeModel and a simulated, task-owned goal bridge."""
import asyncio
import copy
import json
import math
import tempfile
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import AsyncMock, patch

from test_autonomous_runtime import autonomous

if autonomous is not None:
    from test_autonomous_runtime import ScriptedModel, LocalGuardedServer, function_call, native_result
    from agents import Agent, ModelSettings, Runner, RunConfig
    from mcp.types import Tool
    from agent_harness import agent as app
    from agent_harness.image_context import filter_model_input
    from agent_harness.memory_store import MemoryStore
    from agent_harness.lidar_client import LidarClient

    class OfflineServer(LocalGuardedServer):
        async def __aenter__(self):
            return self
        async def __aexit__(self, *args):
            pass

    def goal_catalogue():
        server = OfflineServer()
        server.catalogue = [t for t in server.catalogue if t.name != "step"]
        server.catalogue.extend([
            Tool(name="set_lidar_goal", description="offline map goal", inputSchema={"type": "object", "properties": {
                "x": {"type": "number"}, "y": {"type": "number"}, "yaw_deg": {"type": "number"},
                "reason": {"type": "string"}}, "required": ["x", "y", "reason"], "additionalProperties": False}),
            Tool(name="observe_lidar", description="offline lidar map", inputSchema={"type": "object", "properties": {
                "include_image": {"type": "boolean"}}, "additionalProperties": False})])
        return server


@unittest.skipIf(autonomous is None, "Agents SDK unavailable")
class LidarRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.store = MemoryStore(Path(self.tmp.name) / "memory", "lidar_test")
        self.addCleanup(self.store.close)
        self.calls = []
        self.epoch = 7
        def transport(body):
            self.calls.append(copy.deepcopy(body))
            if body["op"] == "lidar_state":
                return {"ok": True, "ready": True, "manual_latched": False, "map_session_id": "map1", "control_epoch": self.epoch}
            if body["op"] == "set_lidar_goal":
                return {"ok": True, "accepted": True, "status": "accepted", "goal_id": body["goal_id"]}
            if body["op"] == "cancel_lidar_goal":
                return {"ok": True, "cancelled": True}
            raise AssertionError(body)
        self.client = LidarClient("task1", transport)
        self.server = goal_catalogue()
        self.state = autonomous.RoundContext(1, "前进到门口", self.store, "原始任务", math.inf,
                                              motion_backend="lidar", lidar_client=self.client)
        self.server.bind(self.state)

    async def run_model(self, outputs, checkpoint=None):
        model = ScriptedModel(outputs, checkpoint)
        agent = Agent(name="Offline map navigator", model=model, model_settings=ModelSettings(parallel_tool_calls=True),
            instructions=lambda ctx, _: ctx.context.budget_text(), mcp_servers=[self.server],
            tool_use_behavior=autonomous.terminal_output)
        result = await Runner.run(agent, "前进到门口", context=self.state, hooks=autonomous.NavigationHooks(),
                                  run_config=RunConfig(call_model_input_filter=filter_model_input))
        return result, model

    async def test_goal_accepted_ends_without_extra_request_and_is_not_arrival(self):
        _, model = await self.run_model([[function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "门口"}, 1)]])
        self.assertEqual(len(model.requests), 1)
        self.assertEqual(self.state.terminal_result["kind"], "goal")
        self.assertEqual(self.state.terminal_result["receipt"]["status"], "accepted")
        self.assertEqual(self.state.batches_used, 0)
        self.assertFalse(any(op["op"] == "step" for op in self.calls))

    async def test_four_information_batches_then_goal_no_fifth_batch(self):
        self.state.model_limit = 6  # Exercise the information cap independently.
        outputs = [[function_call("observe_lidar", {"include_image": False}, i)] for i in range(1, 5)]
        outputs.append([function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "沿路径"}, 5)])
        _, model = await self.run_model(outputs)
        self.assertEqual(self.state.batches_used, 4)
        self.assertEqual(len(model.requests), 5)
        self.assertNotIn("observe_lidar", model.requests[-1]["tools"])
        self.state.terminal_result = None
        self.state.authorize([{"type": "function_call", "call_id": "illegal5", "name": "observe_lidar", "arguments": "{}"}])
        count = len(self.server.backend_calls)
        result = await self.server.call_tool("observe_lidar", {})
        self.assertEqual(autonomous.payload(result)["error"], "observation_budget_exhausted")
        self.assertEqual(len(self.server.backend_calls), count)

    async def test_epoch_metadata_change_does_not_block_model_goal(self):
        def take_over(_):
            self.epoch = 8
        _, model = await self.run_model([[function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "late"}, 1)]], take_over)
        self.assertEqual(self.state.terminal_result["kind"], "goal")
        self.assertTrue(any(c["op"] == "set_lidar_goal" for c in self.calls))

    async def test_epoch_metadata_change_does_not_invalidate_finish(self):
        def take_over_and_release(_):
            self.epoch = 9

        await self.run_model([
            [function_call("finish_navigation", {"status": "arrived", "reason": "old view"}, 1)]
        ], take_over_and_release)
        self.assertEqual(self.state.terminal_result["kind"], "finish")
        self.assertTrue(any(name == "finish_navigation" for name, _ in self.server.backend_calls))

    async def test_manual_pause_does_not_call_model_or_restore_an_old_goal(self):
        async def state():
            return {"ok": True, "map_session_id": "map1", "control_epoch": 8, "manual_latched": True}
        with patch.object(self.client, "state", side_effect=state):
            with self.assertRaises(autonomous.ManualControlPause):
                await self.run_model([])
        self.assertEqual(self.state.model_requests, 0)
        self.assertFalse(any(c["op"] == "set_lidar_goal" for c in self.calls))

    async def test_epoch_change_between_requests_keeps_observation_round(self):
        original = self.client._request

        def transport(body):
            # The user took over and released between model requests. By the
            # next status sample, the active flag has already gone back to zero.
            if body["op"] == "lidar_state" and self.server.backend_calls:
                self.epoch = 9
            return original(body)

        self.client._request = transport
        await self.run_model([
            [function_call("observe_lidar", {}, 1)],
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "existing observation"}, 2)],
        ])
        self.assertEqual(self.state.model_requests, 2)
        self.assertTrue(any(c["op"] == "set_lidar_goal" for c in self.calls))

    async def test_release_resumes_task_without_handheld_heartbeat_or_resume_rpc(self):
        original = self.client._request
        status_reads = 0

        def transport(body):
            nonlocal status_reads
            result = original(body)
            if body["op"] == "lidar_state":
                status_reads += 1
                manual = status_reads <= 2
                self.epoch = 7 if manual else 9
                result.update(manual_latched=manual, remote_active=manual,
                              remote_fresh=False, operator_paused=False,
                              control_epoch=self.epoch)
            return result

        self.client._request = transport
        model = ScriptedModel([
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "new plan"}, 1)],
            [function_call("finish_navigation", {"status": "arrived", "reason": "done"}, 2)],
        ])
        sensor, memory = OfflineServer(), OfflineServer()
        sensor.catalogue, memory.catalogue = [], []
        settings = NS(motion_backend="lidar", model=model, service_tier=None, reasoning_effort=None,
                      vln_max_cycles=3, vln_max_seconds=30)
        with ExitStack() as stack:
            for manager in [patch.object(app, "_require_api_key", lambda: None),
                            patch.object(app, "Settings", lambda: settings),
                            patch.object(app, "_sensor_server", lambda *a, **k: sensor),
                            patch.object(app, "_step_server", lambda: self.server),
                            patch.object(app, "_memory_server", lambda _: memory),
                            patch.object(app, "LidarClient", lambda _: self.client),
                            patch.object(app, "release_stick", side_effect=AssertionError("direct stick used")),
                            patch.object(app.asyncio, "sleep", new_callable=AsyncMock),
                            patch.dict("os.environ", {"VLN_TRACE_RUN_DIR": self.tmp.name})]:
                stack.enter_context(manager)
            result = await app.run_task("leave the room")
            self.assertIn("导航成功", result)
            self.assertEqual(app.asyncio.sleep.await_count, 2)
        submissions = [c for c in self.calls if c["op"] == "set_lidar_goal"]
        self.assertEqual(len(submissions), 1)
        self.assertEqual(submissions[0]["control_epoch"], 9)
        self.assertFalse(any("resume" in c["op"] for c in self.calls))
        self.assertEqual(len(model.requests), 2)

    async def test_image_summary_is_saved_before_goal_execution_and_round_drops_reuse(self):
        self.server.responses["observe_phone_image"] = native_result({"ok": True, "stamp_ns": 1234}, image=b"actual_original_image")
        model = ScriptedModel([[function_call("observe_phone_image", {}, 1)],
                               [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "门口"}, 2)]])
        def checkpoint(number):
            if number == 2:
                image_id = self.state.image_visible_ids[0]
                args = {"x": 2., "y": 1., "reason": "门口", "image_context": {
                    "summaries": [{"image_id": image_id, "label": "门口", "summary": "当前目标在前方，距离未标定"}],
                    "reuse_image_ids": [image_id]}}
                model.outputs[0][0].arguments = json.dumps(args)
        model.checkpoint = checkpoint
        original = self.client._request
        def transport(body):
            if body["op"] == "set_lidar_goal":
                annotation = self.store.latest_image_annotation(self.state.image_visible_ids[0])
                self.assertEqual(annotation["label"], "门口")
                self.assertNotIn("image_context", body)
            return original(body)
        self.client._request = transport
        agent = Agent(name="offline", model=model, mcp_servers=[self.server],
                      tool_use_behavior=autonomous.terminal_output)
        await Runner.run(agent, "前进", context=self.state, hooks=autonomous.NavigationHooks(),
                         run_config=RunConfig(call_model_input_filter=filter_model_input))
        self.assertEqual(self.state.terminal_result["kind"], "goal")
        self.assertEqual(self.state.image_next_reuse_ids, [])
        self.assertEqual(self.state.image_pending, [])
        self.assertEqual(len(model.requests), 2)

    async def test_mixed_goal_and_observation_never_execute(self):
        await self.run_model([
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "mixed"}, 1),
             function_call("observe_lidar", {}, 2)],
            [function_call("set_lidar_goal", {"x": 3., "y": 1., "reason": "alone"}, 3)]])
        self.assertEqual(sum(c["op"] == "set_lidar_goal" for c in self.calls), 1)
        self.assertFalse(self.server.backend_calls)

    async def test_unknown_submission_is_fenced_without_new_round_or_budget_refresh(self):
        tombstone = False
        original = self.client._request
        def transport(body):
            nonlocal tombstone
            if body["op"] == "set_lidar_goal":
                self.calls.append(copy.deepcopy(body))
                return {"ok": False, "error": "bridge_unavailable"}
            if body["op"] == "query_lidar_goal":
                self.calls.append(copy.deepcopy(body))
                return {"ok": True, "found": True, "accepted": False, "status": "cancelled"} if tombstone else {"ok": False, "found": False, "error": "unknown_goal"}
            if body["op"] == "cancel_lidar_goal":
                self.calls.append(copy.deepcopy(body))
                tombstone = True
                return {"ok": True, "cancelled": False}
            return original(body)
        self.client._request = transport
        _, model = await self.run_model([
            [function_call("observe_phone_image", {}, 1)],
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "门口"}, 2)],
            [function_call("finish_navigation", {"status": "stopped", "reason": "已核实撤销，保留本轮预算"}, 3)]])
        self.assertEqual(len(model.requests), 3)
        self.assertEqual(self.state.cycle, 1)
        self.assertEqual(self.state.batches_used, 1)
        self.assertIn("本轮已获取 1/4", model.requests[-1]["system_prompt"])
        self.assertEqual(self.state.terminal_result["kind"], "finish")
        self.assertEqual(sum(c["op"] == "set_lidar_goal" for c in self.calls), 1)
        self.assertTrue(tombstone)
        self.assertIsNone(self.client.unresolved_goal_id)

    async def test_api_retry_keeps_budget_and_goal_immediately_starts_next_round(self):
        goal = {"x": 2., "y": 1., "reason": "门口"}
        model = ScriptedModel([[function_call("observe_phone_image", {}, 1)],
                               [function_call("set_lidar_goal", goal, 2)],
                               [function_call("finish_navigation", {"status": "arrived", "reason": "完成"}, 3)]])
        failed = False
        def checkpoint(number):
            nonlocal failed
            if number == 2 and not failed:
                failed = True
                raise type("APIConnectionError", (RuntimeError,), {})("offline transient failure")
        model.checkpoint = checkpoint
        self.server.responses["observe_phone_image"] = native_result({"ok": True}, image=b"offline_picture_bytes")
        sensor, memory = OfflineServer(), OfflineServer()
        sensor.catalogue, memory.catalogue = [], []
        settings = NS(motion_backend="lidar", model=model, service_tier=None, reasoning_effort=None,
                      vln_max_cycles=3, vln_max_seconds=30)
        with ExitStack() as stack:
            for manager in [patch.object(app, "_require_api_key", lambda: None),
                            patch.object(app, "Settings", lambda: settings),
                            patch.object(app, "_sensor_server", lambda *a, **k: sensor),
                            patch.object(app, "_step_server", lambda: self.server),
                            patch.object(app, "_memory_server", lambda _: memory),
                            patch.object(app, "LidarClient", lambda _: self.client),
                            patch.object(app, "release_stick", side_effect=AssertionError("direct stick used")),
                            patch.object(app.asyncio, "sleep", new_callable=AsyncMock),
                            patch.dict("os.environ", {"VLN_TRACE_RUN_DIR": self.tmp.name})]:
                stack.enter_context(manager)
            result = await app.run_task("前进到门口")
            self.assertIn("导航成功", result)
            app.asyncio.sleep.assert_awaited_once_with(1)
        self.assertEqual(len(model.requests), 4)
        # Failed and retried request retain the same visible image and completed
        # observation result; the camera is not called a second time.
        self.assertEqual(sum(name == "observe_phone_image" for name, _ in self.server.backend_calls), 1)
        self.assertIn("data:image", str(model.requests[1]["input"]))
        self.assertIn("data:image", str(model.requests[2]["input"]))
        self.assertEqual(sum(c["op"] == "set_lidar_goal" for c in self.calls), 1)
        self.assertFalse(any(c["op"] == "cancel_lidar_goal" for c in self.calls))

    async def _run_handoff_app(self, model, max_cycles=3):
        sensor, memory = OfflineServer(), OfflineServer()
        sensor.catalogue, memory.catalogue = [], []
        settings = NS(motion_backend="lidar", model=model, service_tier=None, reasoning_effort=None,
                      vln_max_cycles=max_cycles, vln_max_seconds=30)
        session = app.ExecutionSession(self.store, Path(self.tmp.name) / "history")
        with ExitStack() as stack:
            for manager in [patch.object(app, "_require_api_key", lambda: None),
                            patch.object(app, "Settings", lambda: settings),
                            patch.object(app, "_sensor_server", lambda *a, **k: sensor),
                            patch.object(app, "_step_server", lambda: self.server),
                            patch.object(app, "_memory_server", lambda _: memory),
                            patch.object(app, "LidarClient", lambda _: self.client),
                            patch.object(app, "release_stick", side_effect=AssertionError("direct stick used"))]:
                stack.enter_context(manager)
            return await app.run_task("前进到目标点", session=session)

    async def test_model_finish_does_not_cancel_radar_owned_goal(self):
        for status in ("arrived", "stopped"):
            with self.subTest(status=status):
                self.calls.clear()
                model = ScriptedModel([
                    [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "目标"}, 1)],
                    [function_call("finish_navigation", {"status": status, "reason": "模型结束本次规划"}, 2)],
                ])
                await self._run_handoff_app(model)
                self.assertEqual(sum(c["op"] == "set_lidar_goal" for c in self.calls), 1)
                self.assertFalse(any(c["op"] == "cancel_lidar_goal" for c in self.calls))
        handoffs = self.store.list_records(kind="navigation_handoff")["records"]
        self.assertEqual(len(handoffs), 2)

    async def test_model_answer_and_cycle_limit_leave_goal_with_radar(self):
        for max_cycles in (1, 3):
            with self.subTest(max_cycles=max_cycles):
                self.calls.clear()
                model = ScriptedModel([
                    [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "目标"}, 1)],
                    [function_call("answer_user", {"answer": "规划已交给雷达"}, 2)],
                ])
                await self._run_handoff_app(model, max_cycles=max_cycles)
                self.assertFalse(any(c["op"] == "cancel_lidar_goal" for c in self.calls))
                self.assertEqual(len(model.requests), 1 if max_cycles == 1 else 2)

    async def test_unrecoverable_model_error_does_not_cancel_accepted_goal(self):
        def checkpoint(number):
            if number == 2:
                raise ValueError("offline invalid provider response")
        model = ScriptedModel([
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "目标"}, 1)],
        ], checkpoint)
        result = await self._run_handoff_app(model)
        self.assertIn("offline invalid provider response", result)
        self.assertFalse(any(c["op"] == "cancel_lidar_goal" for c in self.calls))

    async def test_operator_task_cancellation_still_cancels_goal(self):
        model = ScriptedModel([
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "目标"}, 1)],
        ])
        started = asyncio.Event()
        original = model.get_response
        async def wait_after_goal(*args, **kwargs):
            if model.requests:
                started.set()
                await asyncio.Event().wait()
            return await original(*args, **kwargs)
        model.get_response = wait_after_goal
        task = asyncio.create_task(self._run_handoff_app(model))
        try:
            await asyncio.wait_for(started.wait(), 5)
            task.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await task
        finally:
            if not task.done():
                task.cancel()
                await asyncio.gather(task, return_exceptions=True)
        cancels = [c for c in self.calls if c["op"] == "cancel_lidar_goal"]
        self.assertEqual(len(cancels), 1)
        self.assertEqual(cancels[0]["reason"], "operator_interrupt")
        self.assertEqual(cancels[0]["owner_id"], "task1")

    async def test_provider_cancelled_error_is_not_an_operator_stop(self):
        def checkpoint(number):
            if number == 2:
                raise asyncio.CancelledError("offline provider cancelled request")
        model = ScriptedModel([
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "目标"}, 1)],
        ], checkpoint)
        with self.assertRaises(asyncio.CancelledError):
            await self._run_handoff_app(model)
        self.assertEqual(sum(c["op"] == "set_lidar_goal" for c in self.calls), 1)
        self.assertFalse(any(c["op"] == "cancel_lidar_goal" for c in self.calls))

    async def test_operator_interrupt_during_handoff_still_cancels_goal(self):
        model = ScriptedModel([
            [function_call("set_lidar_goal", {"x": 2., "y": 1., "reason": "目标"}, 1)],
        ])
        started, released = asyncio.Event(), asyncio.Event()
        original = self.client.handoff
        async def waiting_handoff():
            started.set()
            await released.wait()
            return await original()
        with patch.object(self.client, "handoff", side_effect=waiting_handoff):
            task = asyncio.create_task(self._run_handoff_app(model, max_cycles=1))
            try:
                await asyncio.wait_for(started.wait(), 5)
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
            finally:
                released.set()
                if not task.done():
                    task.cancel()
                    await asyncio.gather(task, return_exceptions=True)
        cancels = [c for c in self.calls if c["op"] == "cancel_lidar_goal"]
        self.assertEqual(len(cancels), 1)
        self.assertEqual(cancels[0]["reason"], "operator_interrupt")
