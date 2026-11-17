"""Independent hand MCP contract: no robot runtime and no implicit actuation."""
import asyncio
import contextlib
import json
import math
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import threading
import unittest
from unittest.mock import patch

import anyio
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from agent_harness import inspire_hand_mcp as hand_mcp


ROOT = Path(__file__).resolve().parents[1]


def body(result):
    return json.loads(next(item.text for item in result.content if item.type == "text"))


class FakeController:
    def __init__(self):
        self.calls = []

    def state(self, side="both"):
        self.calls.append(("state", {"side": side}, threading.get_ident()))
        return {"ok": True, "available": False, "inventory": [], "actuate": False}

    def move(self, **args):
        self.calls.append(("move", args, threading.get_ident()))
        return {"ok": False, "accepted": False, "error": "read_only"}

    def stop(self, **args):
        self.calls.append(("stop", args, threading.get_ident()))
        return {"ok": False, "accepted": True, "status": "failed", "software_cancelled": True,
                "physical_hold_confirmed": False, "holding_force_may_remain": True}

    def query(self, request_id):
        self.calls.append(("query", {"request_id": request_id}, threading.get_ident()))
        return {"ok": True, "request_id": request_id, "status": "finished"}

    def close(self):
        pass


@contextlib.asynccontextmanager
async def client_for(controller):
    server = hand_mcp.create_server(controller)
    client_send, server_read = anyio.create_memory_object_stream(0)
    server_send, client_read = anyio.create_memory_object_stream(0)
    async with anyio.create_task_group() as tasks:
        tasks.start_soon(server.run, server_read, server_send, server.create_initialization_options())
        async with ClientSession(client_read, client_send) as client:
            await client.initialize()
            yield client
        tasks.cancel_scope.cancel()


class ToolContractTests(unittest.IsolatedAsyncioTestCase):
    async def test_invalid_motion_never_reaches_controller(self):
        controller = FakeController()
        valid = {"request_id": "trial-1", "reason": "test", "side": "left", "angles": [900] * 6}
        for change in ({"side": "both"}, {"angles": [900] * 5}, {"angles": [1001] * 6},
                       {"angles": [True] * 6}, {"duration_s": math.inf}, {"duration_s": math.nan},
                       {"duration_s": 0.1}, {"duration_s": 16}, {"port": "/dev/ttyUSB0"},
                       {"actuate": True}, {"request_id": ""}):
            with self.subTest(change=change):
                reply = await hand_mcp.dispatch_tool(controller, "inspire_hand_move", {**valid, **change})
                self.assertFalse(reply["ok"])
                self.assertFalse(reply["dispatched"])
        for args in (None, [], "bad"):
            reply = await hand_mcp.dispatch_tool(controller, "inspire_hand_state", args)
            self.assertFalse(reply["ok"])
        unknown = await hand_mcp.dispatch_tool(controller, "robot_arm_move", valid)
        self.assertEqual(unknown["error"], "unknown_tool")
        self.assertEqual(controller.calls, [])

    async def test_controller_io_runs_outside_mcp_event_loop(self):
        controller = FakeController()
        await hand_mcp.dispatch_tool(controller, "inspire_hand_state", {"side": "left"})
        await hand_mcp.dispatch_tool(controller, "inspire_hand_stop", {
            "request_id": "stop-1", "reason": "test", "side": "both"})
        await hand_mcp.dispatch_tool(controller, "inspire_hand_query", {"request_id": "stop-1"})
        self.assertEqual([entry[0] for entry in controller.calls], ["state", "stop", "query"])
        self.assertTrue(all(entry[2] != threading.get_ident() for entry in controller.calls))

    async def test_only_hand_tools_are_exposed_and_errors_survive_mcp(self):
        controller = FakeController()
        async with client_for(controller) as client:
            listed = {tool.name: tool for tool in (await client.list_tools()).tools}
            self.assertEqual(set(listed), {"inspire_hand_state", "inspire_hand_move",
                                           "inspire_hand_stop", "inspire_hand_query"})
            self.assertTrue(listed["inspire_hand_state"].annotations.read_only_hint)
            self.assertFalse(listed["inspire_hand_move"].annotations.read_only_hint)
            state = await client.call_tool("inspire_hand_state", {})
            self.assertFalse(state.is_error)
            self.assertFalse(body(state)["available"])
            refused = await client.call_tool("inspire_hand_move", {
                "request_id": "readonly-trial", "reason": "test", "side": "left", "angles": [900] * 6})
            self.assertTrue(refused.is_error)
            self.assertFalse(body(refused)["accepted"])
            self.assertEqual(body(refused)["error"], "read_only")
            stopped = await client.call_tool("inspire_hand_stop", {
                "request_id": "hold-unconfirmed", "reason": "test", "side": "left"})
            self.assertTrue(stopped.is_error)
            self.assertTrue(body(stopped)["software_cancelled"])
            self.assertFalse(body(stopped)["physical_hold_confirmed"])
            invalid = await client.call_tool("inspire_hand_move", {
                "request_id": "bad-trial", "reason": "test", "side": "both", "angles": [900] * 6})
            self.assertTrue(invalid.is_error)
        self.assertEqual([entry[0] for entry in controller.calls], ["state", "move", "stop"])

    async def test_transport_failure_never_claims_write_was_not_sent(self):
        controller = FakeController()
        with patch.object(controller, "move", side_effect=OSError("serial disconnected")):
            result = await hand_mcp.dispatch_tool(controller, "inspire_hand_move", {
                "request_id": "unknown-trial", "reason": "test", "side": "left", "angles": [900] * 6})
        self.assertFalse(result["ok"])
        self.assertTrue(result["outcome_unknown"])
        self.assertNotIn("accepted", result)


class ReadOnlyProcessTests(unittest.IsolatedAsyncioTestCase):
    def environment(self):
        return {**os.environ, "PYTHONPATH": str(ROOT)}

    async def test_unconfigured_subprocess_can_connect_and_reject_motion(self):
        with tempfile.TemporaryDirectory() as directory:
            parameters = StdioServerParameters(command=sys.executable,
                args=["-m", "agent_harness.inspire_hand_mcp", "--state-dir", directory],
                env=self.environment(), cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    initialized = await client.initialize()
                    self.assertIn("不接管", initialized.instructions)
                    self.assertEqual(len((await client.list_tools()).tools), 4)
                    state = body(await client.call_tool("inspire_hand_state", {}))
                    self.assertTrue(all(not item["available"] for item in state["hands"].values()))
                    result = await client.call_tool("inspire_hand_move", {
                        "request_id": "no-ports", "reason": "test", "side": "left", "angles": [900] * 6})
                    self.assertTrue(result.is_error)
                    self.assertFalse(body(result).get("accepted", False))

    def test_status_is_one_json_result_and_signal_does_not_wait_for_stdin(self):
        with tempfile.TemporaryDirectory() as directory:
            command = [sys.executable, "-m", "agent_harness.inspire_hand_mcp", "--state-dir", directory]
            status = subprocess.run([*command, "--status"], cwd=str(ROOT), env=self.environment(),
                                    capture_output=True, text=True, timeout=10)
            self.assertIn(status.returncode, (0, 1), status.stderr)
            data = json.loads(status.stdout)
            self.assertTrue(all(not item["available"] for item in data["hands"].values()))
            process = subprocess.Popen(command, cwd=str(ROOT), env=self.environment(),
                                       stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            try:
                process.stdin.write((json.dumps({"jsonrpc": "2.0", "id": 1, "method": "initialize",
                    "params": {"protocolVersion": "2025-11-25", "capabilities": {},
                               "clientInfo": {"name": "lifecycle-test", "version": "1"}}}) + "\n").encode())
                process.stdin.flush()
                ready, _, _ = select.select([process.stdout], [], [], 5)
                self.assertTrue(ready, "MCP did not initialize")
                initialized = json.loads(process.stdout.readline())
                self.assertIn("result", initialized)
                process.send_signal(signal.SIGTERM)
                self.assertEqual(process.wait(timeout=3), 0)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait(timeout=3)
                for stream in (process.stdin, process.stdout, process.stderr):
                    stream.close()


if __name__ == "__main__":
    unittest.main()
