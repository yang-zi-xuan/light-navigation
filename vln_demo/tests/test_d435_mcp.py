import base64
import io
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image
from agent_harness import mcp_server


def observation(**updates):
    frame = {"frame_id": 5, "width": 640, "height": 480, "age_ms": 20.0,
             "grid_width": 3, "grid_height": 1, "depth_grid_m": [0.0, 1.0, 7.0],
             "min_m": 1.0, "max_m": 7.0, "center_m": 1.0, "valid_fraction": 0.8}
    frame.update(updates)
    return frame


class D435McpTests(unittest.IsolatedAsyncioTestCase):
    async def test_depth_is_discoverable_with_the_other_camera_tools(self):
        tools = {tool.name: tool for tool in (await mcp_server.list_tools(None, None)).tools}
        self.assertTrue({"observe_d435", "observe_phone_image", "observe_phone_image_hd",
                         "observe_realsense_color"} <= set(tools))
        self.assertEqual(tools["observe_d435"].model_dump(by_alias=True)["inputSchema"]["properties"], {})

    async def call_depth(self, frame, error=None):
        subscriber = SimpleNamespace(latest=lambda: frame, error=error)
        with patch.object(mcp_server, "d435", subscriber), \
             patch.object(mcp_server, "_bridge_snapshot", side_effect=AssertionError("Depth must not depend on the ROS bridge")):
            return await mcp_server.call_tool(None, SimpleNamespace(name="observe_d435", arguments={}))

    async def test_fresh_depth_returns_metric_statistics_and_a_png(self):
        result = await self.call_depth(observation())
        metadata = json.loads(result.content[0].text)
        self.assertTrue(metadata["ok"])
        self.assertEqual(metadata["depth_unit"], "m")
        self.assertEqual(metadata["max_m"], 7.0)
        self.assertNotIn("depth_grid_m", metadata)
        self.assertEqual(result.content[1].model_dump(by_alias=True)["mimeType"], "image/png")
        image = Image.open(io.BytesIO(base64.b64decode(result.content[1].data)))
        self.assertEqual(image.size, (3, 1))
        self.assertEqual(image.getpixel((0, 0)), (0, 0, 0))
        self.assertGreater(image.getpixel((1, 0))[0], image.getpixel((2, 0))[0])
        self.assertEqual(image.getpixel((2, 0)), (1, 1, 1))

    async def test_unavailable_or_stale_depth_never_returns_an_image(self):
        for frame, error in ((None, "No depth frame received"),
                             (observation(age_ms=1000), "depth frame is stale"),
                             (observation(depth_grid_m=[0, 0, 0]), "depth frame has no valid pixels")):
            with self.subTest(error=error):
                result = await self.call_depth(frame)
                self.assertEqual([part.type for part in result.content], ["text"])
                metadata = json.loads(result.content[0].text)
                self.assertFalse(metadata["ok"])
                self.assertEqual(metadata["error"], error)

    async def test_subscriber_error_is_reported(self):
        result = await self.call_depth(None, "depth publisher disconnected")
        self.assertEqual(json.loads(result.content[0].text)["error"], "depth publisher disconnected")


if __name__ == "__main__":
    unittest.main()
