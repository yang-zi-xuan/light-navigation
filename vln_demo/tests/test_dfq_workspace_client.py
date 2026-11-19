"""Discover the hand tools through the workspace JSON client, without robot hardware."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


class WorkspaceHandClientTests(unittest.IsolatedAsyncioTestCase):
    async def test_new_client_discovers_hand_with_direction_and_independent_status(self):
        project = Path(__file__).resolve().parents[2]
        servers = json.loads((project / ".mcp.json").read_text())["mcpServers"]
        self.assertIn("longan_robot", servers)
        hand = servers["inspire_dfq"]
        args = hand["args"].copy()
        package_dir = Path(hand["env"]["PYTHONPATH"]).relative_to("/home/unitree/astra-navigation")
        self.assertEqual(package_dir, Path("vln_demo"))
        with tempfile.TemporaryDirectory() as directory:
            for side, expected_channel in (("left", "if02"), ("right", "if01")):
                port = args.index(f"--{side}-port") + 1
                self.assertIn(expected_channel, args[port])
                args[port] = str(Path(directory) / f"absent-{side}")
            args.extend(["--state-dir", directory])
            parameters = StdioServerParameters(
                command=sys.executable, args=args, cwd=directory,
                env={"PYTHONPATH": str(project / package_dir)})
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    await client.initialize()
                    tools = {tool.name: tool for tool in (await client.list_tools()).tools}
                    angle = tools["inspire_dfq_move_axis"].input_schema["properties"]["angle"]
                    self.assertIn("1000 为伸展端", angle["description"])
                    result = await client.call_tool("inspire_dfq_state", {"side": "left"})
                    state = json.loads(result.content[0].text)
                    self.assertTrue(state["actuate"])
                    self.assertFalse(state["hands"]["left"]["available"])

                    async with stdio_client(parameters) as (other_read, other_write):
                        async with ClientSession(other_read, other_write) as other:
                            await other.initialize()
                            blocked = await other.call_tool("inspire_dfq_state", {"side": "left"})
                            self.assertEqual(json.loads(blocked.content[0].text)["error"], "controller_in_use")
                            move = {"side": "left", "finger": "index", "angle": 1000,
                                    "reason": "check duplicate client", "request_id": "busy-hand"}
                            rejected = await other.call_tool("inspire_dfq_move_axis", move)
                            self.assertFalse(json.loads(rejected.content[0].text)["dispatched"])
                    again = await client.call_tool("inspire_dfq_state", {"side": "left"})
                    self.assertIn("left", json.loads(again.content[0].text)["hands"])
