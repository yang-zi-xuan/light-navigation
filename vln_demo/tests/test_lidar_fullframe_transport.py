"""Real SDK input preservation for radar PNGs; all transports are in-process."""
import base64
import copy
import io
import json
import tempfile
import threading
import time
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from PIL import Image
from agent_harness import mcp_server
from agent_harness.lidar_ros import LidarRosBridge
from agent_harness.memory_store import MemoryStore
from agent_harness.image_context import filter_model_input
import test_autonomous_runtime as support
from test_image_context_runtime import DynamicImageModel, image_bytes, assert_api_items


class RadarServer(support.LocalGuardedServer):
    async def _backend_call(self, name, arguments, meta=None):
        if name == "observe_lidar":
            self.backend_calls.append((name, copy.deepcopy(arguments)))
            return await mcp_server.call_tool(None, SimpleNamespace(name=name, arguments=arguments))
        return await super()._backend_call(name, arguments, meta)


class LidarFullframeTransportTests(unittest.IsolatedAsyncioTestCase):
    async def check_view(self, view):
        # Deliberately wide and larger than the usual 960px output: any crop,
        # HD cap, thumbnail substitution or re-encoding changes these bytes.
        picture = Image.new("RGB", (1800, 600), (30, 40, 50))
        corners = [(0, 0), (1799, 0), (0, 599), (1799, 599)]
        for point, color in zip(corners, [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0)]):
            picture.putpixel(point, color)
        stream = io.BytesIO()
        picture.save(stream, format="PNG")
        original = stream.getvalue()
        geometry = {"xmin": -30, "xmax": 60, "ymin": -15, "ymax": 15,
                    "source_bounds": {"xmin": -29, "xmax": 59, "ymin": -14, "ymax": 14},
                    "width": 1800, "height": 600, "crop_applied": False,
                    "scaling": "uniform_fit", "source_grid_width": 881, "source_grid_height": 281}
        bridge = object.__new__(LidarRosBridge)
        bridge.lock = threading.Lock()
        bridge.snapshot_cache = {"ok": True, "ready": True, "frame_id": "map", "map_session_id": "test-map",
            "snapshot_id": "test-snapshot", "observation_stamp_ns": time.time_ns(),
            "views": {view: geometry}, "images": {view: base64.b64encode(original).decode()}}
        bridge.state_cache = None
        bridge.received = {"snapshot": time.monotonic()}
        frozen = copy.deepcopy(bridge.snapshot_cache)

        def bridge_read(command, timeout_ms=400):
            self.assertEqual(json.loads(command), {"op": "observe_lidar", "include_image": True, "view": view})
            return bridge.observe(True, view)

        with tempfile.TemporaryDirectory() as directory:
            store = MemoryStore(Path(directory), "task_fullframe")
            try:
                state, inputs = support.autonomous.initial_context("读取完整雷达图并说明", 1, store, None, [])
                server = RadarServer()
                tools = (await mcp_server.list_tools(None, None)).tools
                server.catalogue = [next(t for t in tools if t.name == "observe_lidar"),
                                    next(t for t in support.tool_catalogue() if t.name == "answer_user")]
                server.bind(state)

                def script(number, request):
                    assert_api_items(self, request["input"])
                    if number == 1:
                        self.assertFalse(image_bytes(request["input"]))
                        return [support.function_call("observe_lidar", {"include_image": True, "view": view}, "read-map")]
                    self.assertEqual(number, 2)
                    self.assertEqual(image_bytes(request["input"]), [original])
                    record = store.list_records(kind="tool_result", source="observe_lidar")["records"][0]
                    metadata, saved = store.get_image(record["image_ids"][0])
                    self.assertEqual(saved, original)
                    self.assertEqual(metadata["views"][view], geometry)
                    with Image.open(io.BytesIO(saved)) as decoded:
                        self.assertEqual(decoded.size, (1800, 600))
                        self.assertEqual([decoded.getpixel(p) for p in corners],
                                         [(255, 0, 0), (0, 255, 0), (0, 0, 255), (255, 255, 0)])
                    return [support.function_call("answer_user", {"answer": "完整地图已读取"}, "answer")]

                model = DynamicImageModel(script)
                agent = support.Agent(name="offline-full-map", model=model, instructions="读取地图并回答",
                    mcp_servers=[server], tool_use_behavior=support.autonomous.terminal_output)
                with patch.object(mcp_server, "_bridge_request", side_effect=bridge_read), \
                     patch.object(support.autonomous, "bridge_request", side_effect=AssertionError("no real bridge")):
                    await support.Runner.run(agent, inputs, context=state, hooks=support.autonomous.NavigationHooks(),
                        max_turns=4, run_config=support.RunConfig(tracing_disabled=True, call_model_input_filter=filter_model_input))
                self.assertEqual(len(model.requests), 2)
                self.assertEqual(state.batches_used, 1)
                self.assertEqual(bridge.snapshot_cache, frozen)
            finally:
                store.close()

    async def test_overview_preserves_original_png_until_actual_model_request(self):
        await self.check_view("overview")

    async def test_local_preserves_original_png_until_actual_model_request(self):
        await self.check_view("local")


if __name__ == "__main__":
    unittest.main()
