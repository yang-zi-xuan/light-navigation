"""Independent CLI and MCP clients submit to one simulated arm through the public bridge."""
import asyncio
import json
import os
import subprocess
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from agent_harness.arm_mode import ArmModeBridge
from agent_harness.arm_submission import ArmSubmission
from agent_harness.ros_sensor_bridge import dispatch_request
from test_arm_control import Simulator, simulator_binary
from test_arm_mode import status
from test_arm_runtime import ArmBackend
from test_codex_protocol import FakeRobot, ROOT


@unittest.skipUnless(simulator_binary(), "requires the DDS-free arm simulator")
class SharedArmClients(unittest.IsolatedAsyncioTestCase):
    async def test_mcp_and_cli_share_the_engaged_arm_and_disconnect_independently(self):
        sim = Simulator(scale=8)
        self.addCleanup(sim.close)
        robot = FakeRobot()
        self.addCleanup(robot.close)
        submissions = ArmSubmission(robot.endpoint, python=sys.executable)
        self.addCleanup(submissions.close)
        # Locomotion reservations and the lidar clear are simulated. IK and the arm
        # outlet run their normal code without a DDS publisher.
        mode = Mock()
        restored = threading.Event()
        phases = iter([1, 2, 3, 4, 0])

        def mode_response(*unused):
            phase = next(phases)
            if phase == 0:
                restored.set()
            return status(phase)

        mode.request.side_effect = mode_response
        lidar = Mock()
        lidar.clear_for_arm.return_value = {"ok": True}
        arm = Mock(wraps=sim.client)

        def simulated_controller(payload):
            reply = sim.client.request(payload)
            if "arm" in reply:
                reply["arm"]["controller"].update(arm_regular_reserved=True, fsm_id=501, fsm_mode=0)
                # The DDS-free outlet has no native target publisher to acknowledge handback.
                reply["arm"]["handback_confirmed"] = reply["arm"]["state"] == "released"
            return reply

        arm.request.side_effect = simulated_controller
        node = SimpleNamespace(arm_submission=submissions, arm_mode=ArmModeBridge(arm, lidar, mode))

        class Backend(ArmBackend):
            def request(self, payload, timeout_ms=0):
                if isinstance(payload, dict) and payload.get("op", "").startswith("arm_"):
                    return dispatch_request(json.dumps(payload), node, None, None, None)
                return super().request(payload, timeout_ms)

        robot.backend = Backend()
        env = {**robot.env(), "LONGAN_CONTROLLER": "official"}
        if "G1_ARM_IK_SOCKET" in os.environ:
            env["G1_ARM_IK_SOCKET"] = os.environ["G1_ARM_IK_SOCKET"]
        first = {"request_id": "raise", "reason": "shared arm test", "side": "left",
                 "x": 0, "y": 0, "z": 0.03, "relative": True}
        params = StdioServerParameters(command=sys.executable, cwd=str(ROOT),
                                     args=["-m", "agent_harness.codex_mcp"], env=env)
        with tempfile.TemporaryDirectory() as directory:
            async def cli(tool, args):
                cmd = [sys.executable, "-m", "agent_harness.codex_cli", "--state-dir", directory,
                       "--session", "second", tool, json.dumps(args)]
                result = await asyncio.to_thread(subprocess.run, cmd, cwd=ROOT, env=env,
                                                 capture_output=True, text=True, timeout=60)
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                receipt = json.loads(result.stdout)
                self.assertTrue(receipt["completed"], receipt)
                self.assertEqual(receipt["status"], "finished")
                return receipt

            def finished_moves():
                return [c.args[0] for c in arm.request.call_args_list if c.args[0]["op"] == "arm_move"]

            async with stdio_client(params) as (read, write):
                async with ClientSession(read, write) as client:
                    await client.initialize()
                    sent = await client.call_tool("robot_arm_move", first)
                    self.assertFalse(sent.is_error, sent.content)
                    receipt = json.loads(sent.content[0].text)
                    self.assertEqual(receipt["request_id"], "raise")
                    self.assertTrue(receipt["completed"], receipt)
                    self.assertEqual(receipt["status"], "finished")
                    await asyncio.to_thread(sim.wait, lambda a: len(finished_moves()) == 1 and
                                            a["state"] == "holding", 12)
                    await cli("robot_arm_move", first)
                    await asyncio.to_thread(sim.wait, lambda a: len(finished_moves()) == 2 and
                                            a["state"] == "holding", 12)
                    replay = await cli("robot_arm_move", first)
                    self.assertTrue(replay["replayed"])
            self.assertEqual(sim.state()["state"], "holding")
            for side, sign in (("left", 1), ("right", -1)):
                await cli("robot_arm_move", {"request_id": "lower-" + side, "reason": "lower before handback",
                                            "side": side, "x": .04, "y": sign * .25, "z": -.12})
            await cli("robot_arm_release", {"request_id": "release", "reason": "finished"})
            await asyncio.to_thread(sim.wait, lambda a: a["state"] == "released")
            self.assertTrue(await asyncio.to_thread(restored.wait, 3))
            self.assertEqual(len(finished_moves()), 4)
            self.assertNotEqual(finished_moves()[0]["id"], finished_moves()[1]["id"])
            lidar.clear_for_arm.assert_called_once()


class SharedArmScheduling(unittest.IsolatedAsyncioTestCase):
    async def test_stop_interrupts_planning_with_a_saturated_queue(self):
        import socket
        from unittest.mock import AsyncMock, patch
        from agent_harness.arm_submission import serve_commands
        from agent_harness.codex_tools import catalogue

        started, stopped = asyncio.Event(), asyncio.Event()
        finish_plan = asyncio.Event()

        class Runtime:
            tools = catalogue("pocket4", "official")[1]
            records = {}
            arm_requests = {}
            close = AsyncMock()

            async def arm_move(self, args):
                started.set()
                await finish_plan.wait()
                return {"ok": True}

            async def arm_step(self, args):
                raise AssertionError("queued steps should be cancelled by stop")

            async def arm_stop(self, reason):
                stopped.set()
                finish_plan.set()
                return {"ok": True}

        sender, receiver = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        sender.setblocking(False)
        loop = asyncio.get_running_loop()
        with patch("agent_harness.codex_runtime.RobotRuntime", return_value=Runtime()):
            worker = asyncio.create_task(serve_commands(receiver, "isolated-test"))
            try:
                async def send(tool, args):
                    await loop.sock_sendall(sender, json.dumps([tool, args, "test"]).encode())

                await send("robot_arm_move", {"request_id": "move", "reason": "test", "side": "left",
                                              "x": 0, "y": 0, "z": .03, "relative": True})
                await asyncio.wait_for(started.wait(), 1)
                with self.assertLogs(level="WARNING"):
                    for i in range(40):
                        await send("robot_arm_step", {"request_id": f"step-{i}", "reason": "test",
                                                      "forward_m": .01})
                    await send("robot_stop", {"reason": "stop now"})
                    await asyncio.wait_for(stopped.wait(), 1)
            finally:
                sender.close()
                await asyncio.wait_for(worker, 2)
                receiver.close()
