import base64
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness import mcp_server


class PhoneHdMcpTests(unittest.IsolatedAsyncioTestCase):
    async def test_hd_is_discoverable_alongside_existing_camera_tools(self):
        tools = (await mcp_server.list_tools(None, None)).tools
        by_name = {tool.name: tool for tool in tools}
        self.assertTrue({"observe_phone_image", "observe_phone_image_hd", "observe_realsense_color", "observe_phone_history", "sensor_health"} <= set(by_name))
        self.assertEqual(by_name["observe_phone_image_hd"].model_dump(by_alias=True)["inputSchema"]["properties"], {})

    async def test_each_camera_returns_image_content_with_its_own_metadata(self):
        encoded = base64.b64encode(b"jpeg-payload").decode("ascii")
        for tool, command in [("observe_phone_image_hd", "phone_image_hd"),
                              ("observe_phone_image", "phone_image"),
                              ("observe_realsense_color", "realsense_color")]:
            with self.subTest(tool=tool):
                frame = {"ok": True, "sensor": command, "width": 1280, "height": 720,
                         "jpeg_base64": encoded, "mime_type": "image/jpeg", "age_ms": 12.0}
                with patch.object(mcp_server, "_bridge_request", return_value=frame) as request:
                    result = await mcp_server.call_tool(None, SimpleNamespace(name=tool, arguments={}))
                request.assert_called_once_with(command, timeout_ms=1500)
                meta = json.loads(result.content[0].text)
                self.assertEqual(meta["sensor"], command)
                self.assertNotIn("jpeg_base64", meta)
                self.assertEqual(result.content[1].type, "image")
                self.assertEqual(result.content[1].model_dump(by_alias=True)["mimeType"], "image/jpeg")
                self.assertEqual(base64.b64decode(result.content[1].data), b"jpeg-payload")

    async def test_missing_or_stale_hd_returns_status_without_image(self):
        for error in ["No color frame received", "color frame is stale"]:
            with self.subTest(error=error), patch.object(mcp_server, "_bridge_request", return_value={"ok": False, "error": error}):
                result = await mcp_server.call_tool(None, SimpleNamespace(name="observe_phone_image_hd", arguments={}))
                self.assertEqual([part.type for part in result.content], ["text"])
                self.assertEqual(json.loads(result.content[0].text)["error"], error)

    async def test_health_tracks_hd_independently_of_ordinary_phone(self):
        for hd in [None, {"age_ms": 5.0}, {"age_ms": 5000.0}]:
            with self.subTest(hd=hd):
                sensors = {"phone_image": {"age_ms": 5.0}, "phone_image_hd": hd}
                with patch.object(mcp_server, "_bridge_snapshot", return_value={"ok": True, "sensors": sensors}):
                    result = await mcp_server.call_tool(None, SimpleNamespace(name="sensor_health", arguments={}))
                state = json.loads(result.content[0].text)
                self.assertTrue(state["phone_image"]["fresh"])
                self.assertEqual(state["phone_image_hd"]["fresh"], hd is not None and hd["age_ms"] < 2500)


if __name__ == "__main__":
    unittest.main()
