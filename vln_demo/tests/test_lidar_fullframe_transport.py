"""Legacy MCP transports the fused radar image while keeping pixel actions absent."""
import base64
import copy
import io
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from PIL import Image

from agent_harness import mcp_server


class LidarStateTransportTests(unittest.IsolatedAsyncioTestCase):
    async def test_schema_offers_optional_fused_image_with_state_only_default(self):
        tools = (await mcp_server.list_tools(None, None)).tools
        tool = next(tool for tool in tools if tool.name == "observe_lidar")
        schema = tool.model_dump(by_alias=True)["inputSchema"]
        self.assertEqual(schema["properties"]["include_image"], {"type": "boolean", "default": False})
        self.assertEqual(schema["properties"]["view"]["enum"], ["fused"])
        self.assertFalse(schema["additionalProperties"])
        self.assertIn("map x/y", tool.description)
        self.assertIn("视觉为主", tool.description)

    async def test_state_only_request_never_returns_bridge_images(self):
        state = {"ok": True, "ready": True, "pose": {"x": 1, "y": 2, "yaw": 0},
                 "image_base64": "cmFkYXI=", "full_image_base64": "ZnVsbA==",
                 "images": [{"data": "cmFkYXI="}]}
        for arguments in ({}, {"include_image": False}):
            with self.subTest(arguments=arguments), patch.object(
                    mcp_server, "_bridge_request", return_value=copy.deepcopy(state)) as request:
                result = await mcp_server.call_tool(
                    None, SimpleNamespace(name="observe_lidar", arguments=arguments))
            command = json.loads(request.call_args.args[0])
            self.assertEqual(command, {"op": "observe_lidar", "include_image": False, "view": "fused"})
            self.assertEqual([part.type for part in result.content], ["text"])
            self.assertEqual(json.loads(result.content[0].text), {
                "ok": True, "ready": True, "pose": {"x": 1, "y": 2, "yaw": 0}})

    async def test_fused_image_preserves_native_png_geometry_and_snapshot_identity(self):
        buffer = io.BytesIO()
        Image.new("RGB", (19, 13), "orange").save(buffer, format="PNG")
        source = buffer.getvalue()
        metadata = {"ok": True, "fresh": True, "snapshot_id": "map-one:123", "map_session_id": "map-one",
                    "pose": {"x": 1, "y": 2, "yaw": .5}, "view": "fused",
                    "geometry": {"width": 19, "height": 13, "plot_rect": [1, 1, 18, 12]},
                    "layer_legend": {"obstacles": "orange"}}
        value = {**copy.deepcopy(metadata), "image_base64": base64.b64encode(source).decode(),
                 "full_image_base64": "ZnVsbA=="}
        with patch.object(mcp_server, "_bridge_request", return_value=value) as request:
            result = await mcp_server.call_tool(None, SimpleNamespace(
                name="observe_lidar", arguments={"include_image": True, "view": "fused"}))
        self.assertEqual(json.loads(request.call_args.args[0]), {
            "op": "observe_lidar", "include_image": True, "view": "fused"})
        self.assertFalse(result.model_dump(by_alias=True)["isError"])
        self.assertEqual([part.type for part in result.content], ["text", "image"])
        self.assertEqual(json.loads(result.content[0].text), metadata)
        self.assertEqual(base64.b64decode(result.content[1].data), source)
        self.assertEqual(result.content[1].mime_type, "image/png")

    async def test_old_bridge_selection_policy_is_removed_without_losing_visual_metadata(self):
        encoded = base64.b64encode(b"original radar PNG bytes").decode()
        legend = {"obstacles": "orange", "warning": {"code": "uncertain", "text": "keep warning"},
                  "selection_guidance": "Old Pocket-first selection policy"}
        geometry = {"width": 19, "height": 13, "legend": copy.deepcopy(legend), "x-backend": 5}
        value = {"ok": True, "fresh": True, "image_base64": encoded,
                 "full_image_base64": "ZnVsbCBzb3VyY2U=", "layer_legend": copy.deepcopy(legend),
                 "geometry": copy.deepcopy(geometry), "views": {"fused": copy.deepcopy(geometry)},
                 "new_warning": {"code": "external_warning", "details": [1, 2]}}
        with patch.object(mcp_server, "_bridge_request", return_value=value):
            result = await mcp_server.call_tool(None, SimpleNamespace(
                name="observe_lidar", arguments={"include_image": True}))
        metadata = json.loads(result.content[0].text)
        self.assertNotIn("selection_guidance", result.content[0].text)
        expected_legend = {key: child for key, child in legend.items() if key != "selection_guidance"}
        self.assertEqual(metadata["layer_legend"], expected_legend)
        self.assertEqual(metadata["geometry"], {**geometry, "legend": expected_legend})
        self.assertEqual(metadata["views"]["fused"], metadata["geometry"])
        self.assertEqual(metadata["new_warning"], value["new_warning"])
        self.assertEqual(result.content[1].data, encoded)
        self.assertEqual(value["full_image_base64"], "ZnVsbCBzb3VyY2U=")
        self.assertEqual(value["layer_legend"], legend)

    async def test_failed_or_stale_map_does_not_deliver_an_image(self):
        for state in ({"ok": False, "error": "esdf_not_received"}, {"ok": True, "fresh": False}):
            with self.subTest(state=state), patch.object(mcp_server, "_bridge_request", return_value={
                    **state, "image_base64": "cmFkYXI="}):
                result = await mcp_server.call_tool(None, SimpleNamespace(
                    name="observe_lidar", arguments={"include_image": True}))
            self.assertEqual([part.type for part in result.content], ["text"])

    async def test_grid_views_and_invalid_image_requests_are_rejected_before_bridge_access(self):
        for arguments in ({"view": "grid"}, {"view": "overview"},
                          {"include_image": True, "view": "local"},
                          {"include_image": 1}, {"include_image": "false"}, {"u": 4, "v": 5}):
            with self.subTest(arguments=arguments), patch.object(mcp_server, "_bridge_request") as request:
                result = await mcp_server.call_tool(
                    None, SimpleNamespace(name="observe_lidar", arguments=arguments))
            request.assert_not_called()
            self.assertTrue(result.model_dump(by_alias=True)["isError"])
            self.assertEqual(json.loads(result.content[0].text)["error"],
                             "invalid_lidar_observation_arguments")


if __name__ == "__main__":
    unittest.main()
