"""Legacy MCP keeps lidar state readable without exposing radar pictures."""
import copy
import json
from types import SimpleNamespace
import unittest
from unittest.mock import patch

from agent_harness import mcp_server


class LidarStateTransportTests(unittest.IsolatedAsyncioTestCase):
    async def test_state_schema_does_not_offer_image_or_view_parameters(self):
        tools = (await mcp_server.list_tools(None, None)).tools
        tool = next(tool for tool in tools if tool.name == "observe_lidar")
        self.assertEqual(tool.model_dump(by_alias=True)["inputSchema"]["properties"], {})
        self.assertFalse(tool.model_dump(by_alias=True)["inputSchema"]["additionalProperties"])
        self.assertNotIn("include_image", tool.description)
        self.assertNotIn("wide-field", tool.description)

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
            self.assertEqual(command, {"op": "observe_lidar", "include_image": False})
            self.assertEqual([part.type for part in result.content], ["text"])
            self.assertEqual(json.loads(result.content[0].text), {
                "ok": True, "ready": True, "pose": {"x": 1, "y": 2, "yaw": 0}})

    async def test_old_image_requests_are_rejected_before_bridge_access(self):
        for arguments in ({"include_image": True}, {"view": "fused"},
                          {"include_image": True, "view": "fused"},
                          {"include_image": 1}, {"include_image": "false"}):
            with self.subTest(arguments=arguments), patch.object(mcp_server, "_bridge_request") as request:
                result = await mcp_server.call_tool(
                    None, SimpleNamespace(name="observe_lidar", arguments=arguments))
            request.assert_not_called()
            self.assertTrue(result.model_dump(by_alias=True)["isError"])
            self.assertEqual(json.loads(result.content[0].text)["error"],
                             "lidar_image_observation_disabled")


if __name__ == "__main__":
    unittest.main()
