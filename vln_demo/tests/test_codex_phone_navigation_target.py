"""Phone target dispatch through Codex must stay independent of robot control."""
import asyncio
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import AsyncMock, patch

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

from agent_harness.codex_mcp import INSTRUCTIONS
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import validate
from agent_harness.phone_navigation_target import PhoneNavigationTargetWriter, TargetFailure, normalize_request
from test_phone_navigation_target import arguments, response


ROOT = Path(__file__).resolve().parents[1]


class RuntimeTests(unittest.IsolatedAsyncioTestCase):
    def runtime(self, backend='lidar'):
        rpc = AsyncMock(side_effect=AssertionError('phone target must not access robot bridge'))
        runtime = RobotRuntime(backend)
        runtime.rpc = rpc
        runtime.phone_target = PhoneNavigationTargetWriter()
        return runtime, rpc

    async def test_idle_and_start_on_both_backends_without_state_binding_or_motion(self):
        for backend in ('lidar', 'direct'):
            for start in (False, True):
                with self.subTest(backend=backend, start=start):
                    runtime, rpc = self.runtime(backend)
                    args = {**arguments(), 'start_navigation': start}
                    reply = response(normalize_request(args))
                    reply['navigation_state'] = 'navigating' if start else 'idle'
                    with patch.object(runtime.phone_target, '_execute', AsyncMock(return_value=reply)) as execute:
                        data, images = await runtime.call('set_phone_navigation_target', args)
                    self.assertTrue(data['confirmed'], data)
                    self.assertEqual(data['navigation_started'], start)
                    self.assertIn("robot_observe sources=['route']", data['message'])
                    self.assertNotIn('observe_phone_navigation', data['message'])
                    self.assertEqual(images, [])
                    self.assertFalse(runtime.dispatched)
                    self.assertEqual(runtime.records, {})
                    self.assertEqual(runtime.tokens, {})
                    self.assertEqual(execute.await_args.args[2]['waypoints'], args['waypoints'])
                    await runtime.close()
                    rpc.assert_not_awaited()

    async def test_confirmation_while_waiting_for_gps_does_not_claim_navigation_started(self):
        runtime, rpc = self.runtime()
        args = {**arguments(), 'start_navigation': True}
        reply = response(normalize_request(args))
        reply['navigation_state'] = 'waiting_location'
        with patch.object(runtime.phone_target, '_execute', AsyncMock(return_value=reply)):
            data, _ = await runtime.call('set_phone_navigation_target', args)
        self.assertTrue(data['confirmed'])
        self.assertFalse(data['navigation_started'])
        self.assertEqual(data['navigation_state'], 'waiting_location')
        rpc.assert_not_awaited()

    async def test_timeout_is_unknown_and_never_retried_or_added_to_robot_ledger(self):
        runtime, rpc = self.runtime()
        with patch.object(runtime.phone_target, '_execute', AsyncMock(side_effect=TargetFailure('writer_timeout'))) as execute:
            data, _ = await runtime.call('set_phone_navigation_target', arguments())
        self.assertIsNone(data['accepted'])
        self.assertEqual(data['outcome'], 'unknown')
        self.assertEqual(data['request_id'], arguments()['request_id'])
        self.assertEqual(runtime.records, {})
        self.assertIn("robot_observe sources=['route']", data['message'])
        execute.assert_awaited_once()
        rpc.assert_not_awaited()

    async def test_disabled_and_invalid_requests_never_launch_writer(self):
        runtime, rpc = self.runtime()
        with patch.object(runtime.phone_target, '_execute', AsyncMock()) as execute:
            with patch.dict(os.environ, {'PHONE_NAVIGATION_TARGET_ENABLED': '0'}):
                data, _ = await runtime.call('set_phone_navigation_target', arguments())
            self.assertEqual(data['outcome'], 'not_sent')
            self.assertEqual(data['status'], 'disabled')
            cases = []
            for field, value in [('coordinate_system', 'wgs84'), ('start_navigation', 1),
                                 ('waypoints', [arguments()['destination']] * 9),
                                 ('observation_token', 'unnecessary')]:
                cases.append({**arguments(), field: value})
            missing_id = arguments(); del missing_id['request_id']; cases.append(missing_id)
            for value in [True, float('nan'), float('inf'), 181, '116']:
                item = copy.deepcopy(arguments()); item['destination']['longitude'] = value; cases.append(item)
            for args in cases:
                with self.subTest(args=args):
                    data, _ = await runtime.call('set_phone_navigation_target', args)
                    self.assertFalse(data['ok'])
            execute.assert_not_awaited()
        rpc.assert_not_awaited()


class ProtocolTests(unittest.IsolatedAsyncioTestCase):
    def fixture(self, directory):
        reader = Path(directory) / 'target_reader.py'
        reader.write_text('''import json, sys
assert sys.argv[1:] == ['--target-request-stdin', '--serial', 'fixture-phone']
p = json.load(sys.stdin)
assert p['action'] == 'set' and p['schema_version'] == 1
print(json.dumps(dict(request_id=p['request_id'], action=p['action'],
    coordinate_system=p['coordinate_system'], destination=p['destination'], waypoints=p['waypoints'],
    start_requested=p['start_navigation'], ok=True, accepted=True, confirmed=True,
    receipt_received=True, current_target_matches=True, replayed=False, status='accepted', outcome='accepted',
    navigation_state='waiting_location' if p['start_navigation'] else 'idle')))
''')
        return {**os.environ, 'PYTHONPATH': str(ROOT), 'VLN_MOTION_BACKEND': 'lidar',
                'PHONE_NAVIGATION_TARGET_ENABLED': '1', 'PHONE_NAVIGATION_SERIAL': 'fixture-phone',
                'VLN_PHONE_NAVIGATION_TARGET_READER': str(reader),
                'VLN_PHONE_NAVIGATION_TARGET_PYTHON': sys.executable,
                'VLN_SENSOR_BRIDGE_ENDPOINT': 'ipc:///tmp/phone-target-test-no-robot-bridge'}

    async def test_launcher_cli_lists_and_executes_phone_target_without_robot_bridge(self):
        with tempfile.TemporaryDirectory() as directory:
            env = self.fixture(directory)
            env['VLN_CODEX_PYTHON'] = sys.executable
            command = ['bash', str(ROOT / 'run_codex.sh'), '--cli']
            listed = await asyncio.to_thread(subprocess.run, command + ['--list-tools'],
                env=env, capture_output=True, text=True, timeout=10)
            self.assertEqual(listed.returncode, 0, listed.stderr)
            schema = json.loads(listed.stdout)['set_phone_navigation_target']['inputSchema']
            self.assertIn('request_id', schema['required'])
            for start in (False, True):
                args = {**arguments(), 'start_navigation': start}
                result = await asyncio.to_thread(subprocess.run, command + [
                    '--session', 'phone-only', '--state-dir', directory, 'set_phone_navigation_target', '-'],
                    input=json.dumps(args), env=env, capture_output=True, text=True, timeout=10)
                self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
                data = json.loads(result.stdout)
                self.assertTrue(data['confirmed'])
                self.assertEqual(data['waypoints'], args['waypoints'])
                self.assertFalse(data['navigation_started'])
                self.assertEqual(data['navigation_state'], 'waiting_location' if start else 'idle')
            ledger = json.loads((Path(directory) / 'phone-only' / 'session.json').read_text())
            self.assertFalse(ledger['dispatched'])
            self.assertEqual(ledger['records'], {})

    async def test_launcher_mcp_discovery_prompt_and_phone_receipt(self):
        with tempfile.TemporaryDirectory() as directory:
            env = self.fixture(directory)
            env['VLN_CODEX_PYTHON'] = sys.executable
            parameters = StdioServerParameters(command='bash',
                args=[str(ROOT / 'run_codex.sh'), '--attach', env['VLN_SENSOR_BRIDGE_ENDPOINT']],
                env=env, cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    initialized = await client.initialize()
                    self.assertIn('set_phone_navigation_target', initialized.instructions)
                    self.assertIn('start_navigation=true', initialized.instructions)
                    listed = await client.list_tools()
                    tool = next(t for t in listed.tools if t.name == 'set_phone_navigation_target')
                    self.assertFalse(tool.annotations.model_dump(by_alias=True)['readOnlyHint'])
                    args = {**arguments(), 'start_navigation': True}
                    result = await client.call_tool(tool.name, args)
                    self.assertFalse(result.model_dump(by_alias=True)['isError'])
                    data = json.loads(result.content[0].text)
                    self.assertTrue(data['receipt_received'])
                    self.assertTrue(data['current_target_matches'])
                    self.assertTrue(data['confirmed'])
                    self.assertFalse(data['navigation_started'])
                    self.assertEqual(data['navigation_state'], 'waiting_location')

    def test_prompt_explains_receipts_and_coordinate_boundaries(self):
        validate('set_phone_navigation_target', arguments())
        for text in ('GCJ02', 'WGS84', 'target_request_id', 'target_waypoints',
                     'waiting_location', 'robot_query', 'start_navigation=true'):
            self.assertIn(text, INSTRUCTIONS)
        # Positions reach the model only as drifting long-distance context.
        for text in ('经常会飘', '长距离导航里作参考', '不能作为运控依据'):
            self.assertIn(text, INSTRUCTIONS)


if __name__ == '__main__':
    unittest.main()
