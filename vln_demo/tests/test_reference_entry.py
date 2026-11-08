"""Task-reference entry and session contracts; fake models and servers only."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import AsyncMock, patch

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness import agent as app
from test_phone_prefetch_navigation import FakeServer, finish_call, picture, step_call
from test_unified_entry import UnifiedHarness, answer_call


DESCRIPTION = "REFERENCE_DESCRIPTION_NOT_DEFAULT_INPUT\n门上有蓝色标识，左侧有窄窗。" + "完整说明原文。" * 100


class EnterTrackedServer(FakeServer):
    def __init__(self, name, timeline, handlers):
        super().__init__(handlers)
        self.label, self.timeline = name, timeline

    async def __aenter__(self):
        self.timeline.append("enter_" + self.label)
        return self


class ReferenceHarness(UnifiedHarness):
    def __init__(self, directory, script, timeline):
        super().__init__(directory, script)
        for name in ("sensor", "step", "memory"):
            original = getattr(self, name)
            setattr(self, name, EnterTrackedServer(name, timeline, original.handlers))


def image_fixture(shared, name="目标 门.jpg", color="blue"):
    path = Path(shared) / "images" / name
    path.parent.mkdir(parents=True, exist_ok=True)
    payload = picture(color)
    path.write_bytes(payload)
    return path, payload


def summary_stub(timeline, seen, *, fill_directory=False):
    async def understand(store, refs, prompt, model, model_settings, deadline):
        if timeline:
            raise AssertionError("Reference pre-understanding must precede every server enter")
        timeline.append("understand")
        seen.extend(refs)
        for reference in refs:
            record_id = store.add_record("reference_description", DESCRIPTION,
                                         source="user_reference_summary", refs=[reference.image_record_id])
            reference.description_record_id = record_id
            reference.status = "ready"
        if fill_directory:
            for index in range(30):
                store.add_record("fixture_padding", {"index": index}, source="offline_test")
    return AsyncMock(side_effect=understand)


class ReferenceEntryTests(unittest.IsolatedAsyncioTestCase):
    async def test_no_image_skips_preunderstanding_and_preserves_unified_aliases(self):
        self.assertIs(app.chat, app.run_task)
        self.assertIs(app.navigate, app.run_task)

        async def script(harness, agent, inputs, state, hooks):
            self.assertEqual(state.store.overview()["counts"]["images"], 0)
            await harness.response(agent, inputs, state, hooks, [answer_call("直接回答原文")])

        with tempfile.TemporaryDirectory() as directory:
            timeline = []
            harness = ReferenceHarness(directory, script, timeline)
            with patch.object(app, "understand_references", new=AsyncMock()) as understand:
                answer = await harness.invoke(lambda: app.chat("无需导航关键词的问题"))
            self.assertEqual(answer, "直接回答原文")
            understand.assert_not_awaited()
        harness.release.assert_not_called()
        self.assertFalse(harness.sensor.calls)

    async def test_reference_preunderstanding_runs_once_before_servers_and_index_survives_recent_twenty(self):
        timeline, refs, contexts = [], [], []

        async def script(harness, agent, inputs, state, hooks):
            self.assertEqual(timeline[:4], ["understand", "enter_sensor", "enter_step", "enter_memory"])
            contexts.append(state)
            self.assertEqual(len(refs), 1)
            reference = refs[0]
            for value in (reference.reference_id, reference.name, reference.image_id, reference.description_record_id):
                self.assertIn(value, state.own_prompt)
            self.assertNotIn("REFERENCE_DESCRIPTION_NOT_DEFAULT_INPUT", str(inputs))
            self.assertNotIn("data:image", str(inputs))
            self.assertEqual(state.batches_used, 0)
            self.assertFalse(harness.sensor.calls)
            self.assertFalse(harness.memory.calls)
            await harness.response(agent, inputs, state, hooks,
                [step_call("原地进入下一轮", lx=0, ly=0, rx=0) if state.cycle == 1 else finish_call("已完成参考图任务")])

        with tempfile.TemporaryDirectory() as directory:
            shared = Path(directory) / "shared"
            image, original = image_fixture(shared)
            harness = ReferenceHarness(Path(directory) / "trace", script, timeline)
            understand = summary_stub(timeline, refs, fill_directory=True)
            with patch.dict(os.environ, {"VLN_SHARED_KNOWLEDGE_DIR": str(shared)}), \
                    patch.object(app, "understand_references", new=understand):
                result = await harness.invoke(lambda: app.run_task("找到参考图中的门", images=[str(image)]))
            self.assertIn("已完成参考图任务", result)
            understand.assert_awaited_once()
            store = harness.read_store()
            try:
                self.assertEqual(store.get_image(refs[0].image_id)[1], original)
                self.assertEqual(store.get_record(refs[0].description_record_id)["content"], DESCRIPTION)
            finally:
                store.close()
        self.assertEqual(len(contexts), 2)
        self.assertEqual(timeline, ["understand", "enter_sensor", "enter_step", "enter_memory"])
        harness.release.assert_called_once()

    async def test_failed_preunderstanding_never_enters_servers_or_cleans_up_motion(self):
        timeline = []

        async def forbidden(*args):
            raise AssertionError("The navigation model must not run after failed pre-understanding")

        async def fail(store, refs, *args, **kwargs):
            self.assertFalse(timeline)
            for reference in refs:
                reference.status, reference.error = "failed", "offline pre-understanding failure"
            raise RuntimeError("offline pre-understanding failure")

        with tempfile.TemporaryDirectory() as directory:
            shared = Path(directory) / "shared"
            image, _ = image_fixture(shared)
            harness = ReferenceHarness(Path(directory) / "trace", forbidden, timeline)
            with patch.dict(os.environ, {"VLN_SHARED_KNOWLEDGE_DIR": str(shared)}), \
                    patch.object(app, "understand_references", new=AsyncMock(side_effect=fail)) as understand:
                try:
                    await harness.invoke(lambda: app.run_task("附图任务", images=[str(image)]))
                except RuntimeError as exc:
                    self.assertIn("offline pre-understanding failure", str(exc))
            understand.assert_awaited_once()
        self.assertFalse(timeline)
        self.assertFalse(harness.runner_contexts)
        self.assertFalse(harness.step.calls)
        harness.release.assert_not_called()
        harness.bridge.assert_not_called()

    async def test_invalid_reference_fails_before_preunderstanding_or_server_entry(self):
        async def forbidden(*args):
            raise AssertionError("Invalid reference must not enter a model round")

        with tempfile.TemporaryDirectory() as directory:
            shared = Path(directory) / "shared"
            shared.mkdir()
            missing = shared / "missing.jpg"
            timeline = []
            harness = ReferenceHarness(Path(directory) / "trace", forbidden, timeline)
            with patch.dict(os.environ, {"VLN_SHARED_KNOWLEDGE_DIR": str(shared)}), \
                    patch.object(app, "understand_references", new=AsyncMock()) as understand:
                try:
                    await harness.invoke(lambda: app.run_task("附图任务", images=[str(missing)]))
                except (OSError, ValueError):
                    pass
            understand.assert_not_awaited()
        self.assertFalse(timeline)
        self.assertFalse(harness.runner_contexts)
        self.assertFalse(harness.step.calls)
        harness.release.assert_not_called()

    async def test_interactive_plain_followup_reuses_references_without_reunderstanding(self):
        timeline, refs, contexts = [], [], []

        async def script(harness, agent, inputs, state, hooks):
            contexts.append(state)
            self.assertIn(refs[0].reference_id, state.own_prompt)
            self.assertIn(refs[0].description_record_id, state.own_prompt)
            self.assertNotIn("REFERENCE_DESCRIPTION_NOT_DEFAULT_INPUT", str(inputs))
            self.assertNotIn("data:image", str(inputs))
            await harness.response(agent, inputs, state, hooks, [answer_call("已保留参考图索引")])

        with tempfile.TemporaryDirectory() as directory:
            shared = Path(directory) / "shared"
            image_fixture(shared)
            harness = ReferenceHarness(Path(directory) / "trace", script, timeline)
            understand = summary_stub(timeline, refs)
            commands = ['--image "images/目标 门.jpg" 请找到参考图里的门', "刚才的参考图继续保留吗？", "exit"]
            with patch.dict(os.environ, {"VLN_SHARED_KNOWLEDGE_DIR": str(shared)}), \
                    patch("builtins.input", side_effect=commands), \
                    patch.object(app, "understand_references", new=understand):
                await harness.invoke(app.interactive)
            understand.assert_awaited_once()
        self.assertEqual(len(contexts), 2)
        self.assertIs(contexts[0].store, contexts[1].store)
        self.assertEqual([state.cycle for state in contexts], [1, 2])
        harness.release.assert_not_called()

    async def test_independent_tasks_do_not_inherit_reference_indexes_or_images(self):
        timeline, refs, contexts = [], [], []

        async def script(harness, agent, inputs, state, hooks):
            contexts.append(state)
            if len(contexts) == 1:
                self.assertIn(refs[0].reference_id, state.own_prompt)
            else:
                self.assertNotIn(refs[0].image_id, state.own_prompt)
                self.assertNotIn(refs[0].description_record_id, state.own_prompt)
                self.assertEqual(state.store.overview()["counts"]["images"], 0)
            await harness.response(agent, inputs, state, hooks, [answer_call("独立任务回答")])

        with tempfile.TemporaryDirectory() as directory:
            shared = Path(directory) / "shared"
            image, _ = image_fixture(shared)
            harness = ReferenceHarness(Path(directory) / "trace", script, timeline)
            understand = summary_stub(timeline, refs)

            async def tasks():
                await app.chat("第一项附图任务", images=[str(image)])
                return await app.navigate("第二项没有附图的独立任务")

            with patch.dict(os.environ, {"VLN_SHARED_KNOWLEDGE_DIR": str(shared)}), \
                    patch.object(app, "understand_references", new=understand):
                self.assertEqual(await harness.invoke(tasks), "独立任务回答")
            understand.assert_awaited_once()
        self.assertEqual(len(contexts), 2)
        self.assertNotEqual(contexts[0].store.task_id, contexts[1].store.task_id)
        harness.release.assert_not_called()


class ReferenceCliTests(unittest.TestCase):
    def test_cli_preserves_image_path_spaces_and_passes_images_to_the_unified_entry(self):
        with tempfile.TemporaryDirectory() as directory:
            shared = Path(directory) / "shared"
            image, _ = image_fixture(shared)
            argv = ["agent_harness", "--image", str(image), "请找到参考图里的门"]
            with patch.dict(os.environ, {"VLN_SHARED_KNOWLEDGE_DIR": str(shared)}), \
                    patch("sys.argv", argv), patch.object(app, "chat", new=AsyncMock(return_value="完成")) as chat, \
                    patch("builtins.print"):
                app.main()
            chat.assert_awaited_once()
            self.assertEqual(chat.await_args.args[0], "请找到参考图里的门")
            self.assertEqual([str(path) for path in chat.await_args.kwargs["images"]], [str(image)])


if __name__ == "__main__":
    unittest.main()
