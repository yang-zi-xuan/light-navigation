"""Explicit phone reads in autonomous navigation; no camera/model/ROS processes."""
import base64
import copy
import io
import json
import os
import tempfile
import time
import unittest
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

from PIL import Image
from mcp.types import CallToolResult, ImageContent, TextContent
from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agent_harness import agent as app
from agent_harness import autonomous as core


def picture(color):
    output = io.BytesIO()
    Image.new("RGB", (64, 36), color).save(output, "JPEG")
    return output.getvalue()


def tool_result(data, image=None):
    content = [TextContent(type="text", text=json.dumps(data, ensure_ascii=False))]
    if image is not None:
        content.append(ImageContent(type="image", data=base64.b64encode(image).decode(), mimeType="image/jpeg"))
    return CallToolResult(content=content, isError=False)


def camera_result(image):
    return tool_result({"ok": image is not None, "fresh": image is not None,
                        "stamp_ns": time.time_ns(), "width": 64, "height": 36}, image)


def model_call(name, arguments=None, call_id=None):
    return {"type": "function_call", "name": name, "arguments": json.dumps(arguments or {}, ensure_ascii=False),
            "call_id": call_id or name + "_call"}


def step_call(reason="向任务目标前进", **values):
    return model_call("step", {"lx": 0, "ly": .8, "rx": 0, "duration_s": 2, "reason": reason, **values})


def finish_call(reason="任务完成"):
    return model_call("finish_navigation", {"status": "arrived", "reason": reason})


class FakeServer(core.GuardedMCPServer):
    """Use the production permission/archiving path, replace only transport."""
    def __init__(self, handlers=None):
        self.round_context, self.handlers = None, handlers or {}
        self.calls, self.bound = [], []

    async def __aenter__(self):
        return self

    async def __aexit__(self, *args):
        return False

    def bind(self, state):
        super().bind(state)
        self.bound.append(state)

    async def _backend_call(self, name, arguments, meta=None):
        self.calls.append((name, copy.deepcopy(arguments)))
        if name not in self.handlers:
            raise AssertionError("Unexpected backend call: " + name)
        handler = self.handlers[name]
        if isinstance(handler, list):
            return handler.pop(0)
        return handler(arguments) if callable(handler) else handler


class FakeResult:
    def __init__(self, inputs, text=""):
        self.final_output, self.new_items, self.inputs = text, [], inputs

    def to_input_list(self):
        return list(self.inputs) + [{"role": "assistant", "content": self.final_output}]


class NavigationHarness:
    def __init__(self, directory, script, sensor_handlers=None, step_handler=None, max_cycles=8):
        self.directory, self.script = Path(directory), script
        self.sensor = FakeServer(sensor_handlers)
        self.step = FakeServer({"step": step_handler or self.accept_step,
                                "finish_navigation": lambda args: tool_result({"ok": True, "finished": True, **args})})
        self.memory = FakeServer()
        self.requests, self.runner_contexts = [], []
        self.max_cycles = max_cycles

    @staticmethod
    def accept_step(args):
        return tool_result({"ok": True, "accepted": True, **args,
                            "deadline_monotonic_s": time.monotonic() - 1})

    async def response(self, agent, inputs, state, hooks, calls=(), text=""):
        wrapper = NS(context=state)
        instructions = agent.instructions(wrapper, agent)
        self.requests.append({"state": state, "cycle": state.cycle,
                              "batches_before": state.batches_used, "inputs": copy.deepcopy(inputs)})
        await hooks.on_llm_start(wrapper, agent, instructions, inputs)
        output = list(calls) or [{"type": "message", "role": "assistant", "content": text}]
        await hooks.on_llm_end(wrapper, agent, NS(output=output, usage=None, response_id="fake"))
        results = []
        for call in calls:
            name = call["name"]
            server = self.step if name in core.TERMINAL_TOOLS else self.memory if name.startswith("memory_") else self.sensor
            results.append(await server.call_tool(name, json.loads(call["arguments"])))
        return results

    async def run_model(self, agent, inputs, **kwargs):
        state = kwargs["context"]
        self.runner_contexts.append(state)
        result = await self.script(self, agent, inputs, state, kwargs["hooks"])
        return result or FakeResult(inputs)

    async def run(self, goal="走到门口"):
        settings = NS(model="fake", service_tier=None, vln_max_cycles=self.max_cycles, vln_max_seconds=30)
        self.release = Mock()
        self.bridge = Mock(side_effect=AssertionError("Tests must not contact the execution bridge"))
        with ExitStack() as stack:
            for manager in [
                patch.dict(os.environ, {"VLN_TRACE_RUN_DIR": str(self.directory)}),
                patch.object(app, "_require_api_key", lambda: None), patch.object(app, "Settings", lambda: settings),
                patch.object(app, "_sensor_server", lambda *args, **kwargs: self.sensor),
                patch.object(app, "_step_server", lambda: self.step),
                patch.object(app, "_memory_server", lambda store: self.memory),
                patch.object(app, "Agent", lambda **kwargs: NS(**kwargs)),
                patch.object(app, "Runner", NS(run=self.run_model)),
                patch.object(app, "release_stick", self.release), patch.object(core, "bridge_request", self.bridge),
            ]:
                stack.enter_context(manager)
            result = await app.navigate(goal)
        if any(name == "step" for name, _ in self.step.calls):
            self.release.assert_called_once_with()
        else:
            self.release.assert_not_called()
        self.bridge.assert_not_called()
        return result

    def read_store(self):
        state = self.runner_contexts[0]
        return app.MemoryStore.open_readonly(state.store.directory, state.store.task_id)


class ExplicitPhoneNavigationTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_phone_rereads_keep_both_raw_images_and_latest_legacy_history(self):
        first, refreshed = picture("green"), picture("red")

        async def script(harness, agent, inputs, state, hooks):
            self.assertFalse(harness.sensor.calls)
            self.assertNotIn("data:image", str(inputs))
            await harness.response(agent, inputs, state, hooks, [model_call("observe_phone_image", call_id="first")])
            await harness.response(agent, inputs, state, hooks, [model_call("observe_phone_image", call_id="second")])
            self.assertEqual(state.batches_used, 2)
            self.assertEqual((state.history_dir / "1.jpg").read_bytes(), refreshed)
            await harness.response(agent, inputs, state, hooks, [finish_call()])

        with tempfile.TemporaryDirectory() as directory:
            harness = NavigationHarness(directory, script,
                                        {"observe_phone_image": [camera_result(first), camera_result(refreshed)]})
            self.assertIn("导航成功", await harness.run())
            store = harness.read_store()
            try:
                records = store.list_records(kind="tool_result", source="observe_phone_image")["records"]
                image_ids = [store.get_record(record["record_id"])["image_ids"][0] for record in records]
                self.assertEqual(len(set(image_ids)), 2)
                self.assertEqual([store.get_image(image_id)[1] for image_id in image_ids], [first, refreshed])
            finally:
                store.close()
        self.assertEqual([name for name, _ in harness.sensor.calls], ["observe_phone_image", "observe_phone_image"])

    async def test_legacy_history_disk_failure_preserves_raw_image_and_navigation(self):
        image, original_write = picture("blue"), Path.write_bytes

        def fail_legacy(path, payload):
            if path.name == "1.jpg":
                raise OSError("legacy history disk full")
            return original_write(path, payload)

        async def script(harness, agent, inputs, state, hooks):
            await harness.response(agent, inputs, state, hooks, [model_call("observe_phone_image")])
            await harness.response(agent, inputs, state, hooks, [finish_call()])

        with tempfile.TemporaryDirectory() as directory:
            harness = NavigationHarness(directory, script, {"observe_phone_image": [camera_result(image)]})
            with patch.object(Path, "write_bytes", fail_legacy):
                self.assertIn("导航成功", await harness.run())
            store = harness.read_store()
            try:
                self.assertEqual(len(store.list_records(kind="legacy_history_error")["records"]), 1)
                records = store.list_records(kind="tool_result", source="observe_phone_image")["records"]
                image_id = store.get_record(records[0]["record_id"])["image_ids"][0]
                self.assertEqual(store.get_image(image_id)[1], image)
            finally:
                store.close()

    def test_legacy_history_helper_failure_does_not_abort_navigation(self):
        with patch.object(app, "save_phone_history", side_effect=OSError("disk full")):
            self.assertFalse(app._store_cycle_phone(Path("/unused"), 1, "data:image/jpeg;base64,YQ=="))
