"""Independent workspace MCP clients share one simulated Modbus hand."""
import asyncio
from contextlib import asynccontextmanager
import json
from pathlib import Path
import struct
import sys
import tempfile
import threading
import unittest

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from test_inspire_dfq_protocol import VirtualDFQ, frame


@asynccontextmanager
async def connected(parameters):
    async with stdio_client(parameters) as (read, write):
        async with ClientSession(read, write) as client:
            await client.initialize()
            yield client


class WorkspaceHandClientTests(unittest.IsolatedAsyncioTestCase):
    async def test_clients_share_state_and_write_each_distinct_target_once(self):
        project = Path(__file__).resolve().parents[2]
        servers = json.loads((project / ".mcp.json").read_text())["mcpServers"]
        hand = servers["inspire_dfq"]
        args = hand["args"].copy()
        package_dir = Path(hand["env"]["PYTHONPATH"]).relative_to("/home/unitree/astra-navigation")
        device = VirtualDFQ()
        self.addCleanup(device.close)
        registers = {
            1486: [100] * 6, 1498: [500] * 6, 1522: [100] * 6,
            1546: [100] * 6, 1582: [0] * 6, 1594: [0] * 6,
            1606: [0] * 6, 1612: [2] * 6, 1618: [30] * 6,
        }
        writes = []
        angle_acknowledged = threading.Event()
        follow_targets = threading.Event()

        def respond(request):
            self.assertEqual(request, frame(request[:-2]))
            hand_id, op, address, count = struct.unpack(">BBHH", request[:6])
            self.assertEqual(hand_id, 1)
            if op == 3:
                self.assertEqual(count, 6)
                if follow_targets.is_set():
                    registers[1546] = list(registers[1486])
                device.answer(frame(bytes((1, 3, 12)) + struct.pack(">6H", *registers[address])))
            else:
                self.assertEqual((op, address), (16, 1486))
                self.assertIn(count, (1, 6))
                angles = list(struct.unpack(f">{count}H", request[7:-2]))
                writes.append(angles)
                registers[1486][:count] = angles
                if angles == [250]:
                    angle_acknowledged.set()
                device.answer(frame(request[:6]))

        device.run(respond, count=None, external_client=True)

        async def state(client, *, actuate=True):
            result = await client.call_tool("inspire_dfq_state", {"side": "right"})
            self.assertFalse(result.is_error, result.content)
            snapshot = json.loads(result.content[0].text)
            self.assertEqual(snapshot["actuate"], actuate)
            self.assertTrue(snapshot["hands"]["right"]["available"])
            return snapshot["hands"]["right"]

        def axis_request(request_id, angle):
            return {"side": "right", "finger": "pinky", "angle": angle,
                    "reason": "shared hand test", "request_id": request_id}

        async def submit(client, tool, arguments):
            result = await client.call_tool(tool, arguments)
            self.assertFalse(result.is_error, result.content)
            receipt = json.loads(result.content[0].text)
            self.assertEqual(receipt["request_id"], arguments["request_id"])
            self.assertTrue(receipt["completed"], receipt)
            self.assertEqual("holding" if tool == "inspire_dfq_stop" else "completed", receipt["status"])
            return receipt

        async def wait_for_target(client, target):
            async def poll():
                while (await state(client))["angle_targets"][0] != target:
                    await asyncio.sleep(.02)
            await asyncio.wait_for(poll(), timeout=5)

        with tempfile.TemporaryDirectory() as directory:
            for side, channel in (("left", "if02"), ("right", "if01")):
                port = args.index(f"--{side}-port") + 1
                self.assertIn(channel, args[port])
                args[port] = device.path if side == "right" else str(Path(directory) / "missing-left")
            args.extend(["--state-dir", directory])
            parameters = StdioServerParameters(
                command=sys.executable, args=args, cwd=directory,
                env={"PYTHONPATH": str(project / package_dir)})
            async with connected(parameters) as first:
                tools = {tool.name: tool for tool in (await first.list_tools()).tools}
                self.assertEqual(set(tools), {"inspire_dfq_state", "inspire_dfq_move",
                                               "inspire_dfq_move_axis", "inspire_dfq_stop"})
                angle = tools["inspire_dfq_move_axis"].input_schema["properties"]["angle"]
                self.assertIn("1000 为伸展端", angle["description"])
                single_axis = "inspire_dfq_move_axis"
                move_a = axis_request("shared-a", 250)
                async with connected(parameters) as second:
                    initial = await asyncio.gather(state(first), state(second))
                    for snapshot in initial:
                        self.assertEqual(snapshot["positions"], [100] * 6)
                    pending = asyncio.create_task(submit(second, single_axis, move_a))
                    try:
                        self.assertTrue(await asyncio.to_thread(angle_acknowledged.wait, 3))
                        await asyncio.sleep(.1)
                        self.assertFalse(pending.done(), "write ACK must not be reported as physical completion")
                    finally:
                        follow_targets.set()
                    receipt = await pending
                    await wait_for_target(first, 250)
                    self.assertEqual(receipt, await submit(first, single_axis, move_a))
                    await submit(first, "inspire_dfq_move", {"side": "right", "angles": [310] * 6,
                                 "reason": "whole hand", "request_id": "shared-b"})
                    await wait_for_target(second, 310)
                readonly = parameters.model_copy(update={"args": [arg for arg in args if arg != "--actuate"]})
                async with connected(readonly) as reader:
                    self.assertEqual((await state(reader, actuate=False))["angle_targets"], [310] * 6)
                    denied = await reader.call_tool(single_axis, axis_request("readonly", 999))
                    self.assertTrue(denied.is_error)
                await submit(first, "inspire_dfq_stop", {"side": "right", "finger": "pinky",
                             "reason": "hold", "request_id": "shared-c"})
                await wait_for_target(first, 310)
                self.assertEqual((await state(first))["positions"], [310] * 6)
                self.assertEqual(writes, [[250], [310] * 6])
