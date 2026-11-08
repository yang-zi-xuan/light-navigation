"""Whole-task limit contracts with an offline model, fake transport and clock."""
import asyncio
import importlib.util
import io
import math
import os
import sys
import tempfile
import unittest
from contextlib import ExitStack, redirect_stderr, redirect_stdout
from types import SimpleNamespace as NS
from unittest.mock import AsyncMock, Mock, patch

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness import agent as app
from agent_harness import autonomous as core
from agent_harness import config
from agent_harness.navigation import NavigationSession, StepReport
from test_phone_prefetch_navigation import (
    FakeServer, NavigationHarness, finish_call, step_call,
)


def fresh_settings(environment=None, **overrides):
    """Read env-backed defaults again without reloading shared production modules."""
    name = "_session_limits_config_fixture"
    with patch.dict(os.environ):
        os.environ.pop("VLN_MAX_CYCLES", None)
        os.environ.pop("VLN_MAX_SECONDS", None)
        os.environ.update(environment or {})
        spec = importlib.util.spec_from_file_location(name, config.__file__)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        try:
            spec.loader.exec_module(module)
            return module.Settings(**overrides)
        finally:
            sys.modules.pop(name, None)


class ClosingServer(FakeServer):
    def __init__(self, handlers=None):
        super().__init__(handlers)
        self.exit_count = 0

    async def __aexit__(self, *args):
        self.exit_count += 1
        return await super().__aexit__(*args)


class LimitsHarness(NavigationHarness):
    """Run the real task lifecycle with no network, ROS, child processes or sleep."""
    def __init__(self, directory, script, *, max_cycles=0, max_seconds=0):
        super().__init__(directory, script, max_cycles=max_cycles)
        self.max_seconds = max_seconds
        self.wait_timeouts = []
        self.session = None
        for name in ("sensor", "step", "memory"):
            setattr(self, name, ClosingServer(getattr(self, name).handlers))

    async def run(self, goal="走到门口"):
        settings = NS(model="fake", service_tier=None, vln_max_cycles=self.max_cycles,
                      vln_max_seconds=self.max_seconds)
        self.release = Mock()
        self.bridge = Mock(side_effect=AssertionError("No execution bridge in limit tests"))
        self.sleep = AsyncMock()
        new_session = app._new_session

        def capture_session():
            self.session = new_session()
            return self.session

        async def fake_wait_for(awaitable, timeout):
            # Time-limit tests advance the clock directly; never create a real
            # timer or let a synthetic long-running task wait in wall time.
            self.wait_timeouts.append(timeout)
            return await awaitable

        with ExitStack() as stack:
            for manager in [
                redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()),
                patch.dict(os.environ, {"VLN_TRACE_RUN_DIR": str(self.directory)}),
                patch.object(app, "_require_api_key", lambda: None),
                patch.object(app, "Settings", lambda: settings),
                patch.object(app, "_new_session", capture_session),
                patch.object(app, "_sensor_server", lambda *args, **kwargs: self.sensor),
                patch.object(app, "_step_server", lambda: self.step),
                patch.object(app, "_memory_server", lambda store: self.memory),
                patch.object(app, "Agent", lambda **kwargs: NS(**kwargs)),
                patch.object(app, "Runner", NS(run=self.run_model)),
                patch.object(app, "release_stick", self.release),
                patch.object(core, "bridge_request", self.bridge),
                patch.object(app.asyncio, "wait_for", side_effect=fake_wait_for),
                patch.object(app.asyncio, "sleep", self.sleep),
            ]:
                stack.enter_context(manager)
            try:
                return await app.run_task(goal)
            finally:
                self.bridge.assert_not_called()
                self.sleep.assert_not_awaited()

    def assert_closed(self, case, *, released):
        case.assertIsNotNone(self.session)
        case.assertTrue(self.session.closed)
        for server in (self.sensor, self.step, self.memory):
            case.assertEqual(server.exit_count, 1)
        if released:
            self.release.assert_called_once_with()
        else:
            self.release.assert_not_called()


class SessionLimitSettingsTests(unittest.TestCase):
    def test_default_limits_are_zero_and_positive_limits_remain_configurable(self):
        defaults = fresh_settings()
        self.assertEqual(defaults.vln_max_cycles, 0)
        self.assertEqual(defaults.vln_max_seconds, 0)
        limited = fresh_settings({"VLN_MAX_CYCLES": "4", "VLN_MAX_SECONDS": "12.5"})
        self.assertEqual(limited.vln_max_cycles, 4)
        self.assertEqual(limited.vln_max_seconds, 12.5)
        explicit_zero = fresh_settings({"VLN_MAX_CYCLES": "0", "VLN_MAX_SECONDS": "0"})
        self.assertEqual((explicit_zero.vln_max_cycles, explicit_zero.vln_max_seconds), (0, 0))

    def test_invalid_environment_limits_are_rejected(self):
        for key, values in (
            ("VLN_MAX_CYCLES", ("-1", "1.5", "nan", "inf")),
            ("VLN_MAX_SECONDS", ("-1", "nan", "inf", "-inf")),
        ):
            for value in values:
                with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                    fresh_settings({key: value})

    def test_direct_invalid_limits_are_rejected(self):
        for values in ({"vln_max_cycles": -1}, {"vln_max_cycles": 1.5},
                       {"vln_max_cycles": True}, {"vln_max_seconds": -1},
                       {"vln_max_seconds": math.inf}, {"vln_max_seconds": math.nan},
                       {"vln_max_seconds": True}):
            with self.subTest(values=values), self.assertRaises(ValueError):
                fresh_settings(**values)

    def test_legacy_session_zero_limit_keeps_running_past_one_hundred_rounds(self):
        session = NavigationSession(goal="继续向前")
        self.assertEqual(session.max_cycles, 0)
        verdict = {"verdict": "step", "place": "center", "range": "far", "reason": "继续"}
        step = StepReport(ok=True, duration_s=1, ly=.8)
        for _ in range(105):
            self.assertEqual(session.observe_cycle(verdict, step).kind, "wait")
        self.assertEqual(session.cycles, 105)

    def test_legacy_positive_round_limit_still_stops(self):
        session = NavigationSession(goal="继续向前", max_cycles=2)
        verdict = {"verdict": "step", "place": "center", "range": "far", "reason": "继续"}
        step = StepReport(ok=True, duration_s=1, ly=.8)
        self.assertEqual(session.observe_cycle(verdict, step).kind, "wait")
        self.assertEqual(session.observe_cycle(verdict, step).kind, "wait")
        self.assertEqual(session.observe_cycle(verdict, step).kind, "stop")


class UnlimitedTaskTests(unittest.IsolatedAsyncioTestCase):
    async def test_unlimited_task_passes_one_hundred_rounds_and_finishes_naturally(self):
        async def script(harness, agent, inputs, state, hooks):
            self.assertTrue(math.isinf(state.deadline))
            self.assertLessEqual(state.cycle, 102, "Offline script must terminate")
            await harness.response(agent, inputs, state, hooks,
                                   [finish_call() if state.cycle == 102 else step_call()])

        with tempfile.TemporaryDirectory() as directory:
            harness = LimitsHarness(directory, script)
            self.assertIn("导航成功", await harness.run())
            self.assertEqual(len(harness.runner_contexts), 102)
            self.assertEqual(harness.wait_timeouts, [None] * 102)
            harness.assert_closed(self, released=True)
            store = harness.read_store()
            try:
                requests = store.list_records(kind="user_request")["records"]
                request = store.get_record(requests[0]["record_id"])["content"]
                self.assertEqual(request["max_cycles"], 0)
                self.assertEqual(request["max_seconds"], 0)
            finally:
                store.close()

    async def test_unlimited_task_keeps_running_after_old_2700_second_limit(self):
        clock = [100.0]

        async def script(harness, agent, inputs, state, hooks):
            self.assertTrue(math.isinf(state.deadline))
            self.assertLessEqual(state.cycle, 2, "Offline script must terminate")
            await harness.response(agent, inputs, state, hooks,
                                   [step_call() if state.cycle == 1 else finish_call()])
            clock[0] = 4000.0

        with tempfile.TemporaryDirectory() as directory, patch.object(app.time, "monotonic", side_effect=lambda: clock[0]):
            harness = LimitsHarness(directory, script)
            self.assertIn("导航成功", await harness.run())
            self.assertEqual([state.cycle for state in harness.runner_contexts], [1, 2])
            self.assertEqual(harness.wait_timeouts, [None, None])
            harness.assert_closed(self, released=True)

    async def test_positive_round_limit_stops_and_cleans_up_with_no_time_limit(self):
        async def script(harness, agent, inputs, state, hooks):
            self.assertLessEqual(state.cycle, 3, "Configured round limit was bypassed")
            await harness.response(agent, inputs, state, hooks, [step_call()])

        with tempfile.TemporaryDirectory() as directory:
            harness = LimitsHarness(directory, script, max_cycles=3)
            self.assertIn("总轮数上限 3", await harness.run())
            self.assertEqual(len(harness.runner_contexts), 3)
            self.assertEqual(harness.wait_timeouts, [None] * 3)
            harness.assert_closed(self, released=True)

    async def test_positive_time_limit_stops_and_cleans_up_with_no_round_limit(self):
        clock = [100.0]

        async def script(harness, agent, inputs, state, hooks):
            self.assertEqual(state.cycle, 1, "Configured time limit was bypassed")
            self.assertEqual(state.deadline, 110.0)
            await harness.response(agent, inputs, state, hooks, [step_call()])
            clock[0] = 111.0

        with tempfile.TemporaryDirectory() as directory, patch.object(app.time, "monotonic", side_effect=lambda: clock[0]):
            harness = LimitsHarness(directory, script, max_seconds=10)
            self.assertIn("总时长上限", await harness.run())
            self.assertEqual(len(harness.runner_contexts), 1)
            self.assertEqual(harness.wait_timeouts, [10.0])
            harness.assert_closed(self, released=True)

    async def test_unlimited_task_can_finish_without_dispatching_a_step(self):
        async def script(harness, agent, inputs, state, hooks):
            self.assertEqual(state.cycle, 1, "Natural finish was ignored")
            await harness.response(agent, inputs, state, hooks, [finish_call("已到目标")])

        with tempfile.TemporaryDirectory() as directory:
            harness = LimitsHarness(directory, script)
            self.assertIn("导航成功：已到目标", await harness.run())
            self.assertEqual(len(harness.runner_contexts), 1)
            harness.assert_closed(self, released=False)

    async def test_unlimited_task_cancellation_releases_and_closes_every_resource(self):
        entered = asyncio.Event()
        pending = asyncio.Event()
        real_wait_for = asyncio.wait_for

        async def script(harness, agent, inputs, state, hooks):
            if state.cycle == 1:
                await harness.response(agent, inputs, state, hooks, [step_call()])
            else:
                entered.set()
                await pending.wait()

        with tempfile.TemporaryDirectory() as directory:
            harness = LimitsHarness(directory, script)
            task = asyncio.create_task(harness.run())
            try:
                await real_wait_for(entered.wait(), timeout=1)
                task.cancel()
                with self.assertRaises(asyncio.CancelledError):
                    await task
            finally:
                if not task.done():
                    task.cancel()
                await asyncio.gather(task, return_exceptions=True)
            harness.assert_closed(self, released=True)
            self.assertEqual(harness.wait_timeouts, [None, None])


if __name__ == "__main__":
    unittest.main()
