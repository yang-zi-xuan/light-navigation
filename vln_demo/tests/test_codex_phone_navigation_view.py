"""Map display controls return their own fresh pixels without robot control."""
import asyncio
import base64
import json
import math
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
from agent_harness.codex_tools import TOOLS, validate
from agent_harness import phone_navigation_map as maps
from test_phone_navigation_map import snapshot


ROOT = Path(__file__).resolve().parents[1]


def command(**changes):
    return {'request_id': 'view_test_01', 'source': 'route_map', 'zoom': 1,
            'offset_east_m': 0, 'offset_north_m': 0, **changes}


def viewport(args):
    origin = {'longitude': 116.4, 'latitude': 39.9, 'coordinate_system': 'gcj02'}
    center = {'longitude': origin['longitude'] + args['offset_east_m'] / 6378137
              / math.cos(math.radians(origin['latitude'])) * 180 / math.pi,
              'latitude': origin['latitude'] + args['offset_north_m'] / 6378137 * 180 / math.pi,
              'coordinate_system': 'gcj02'}
    return {**args, 'schema_version': 1, 'status': 'applied', 'base_zoom_level': 16,
            'zoom_level': 16 + math.log2(args['zoom']), 'actual_zoom': args['zoom'],
            'origin': origin, 'center': center, 'anchor_source': 'coarse_location',
            'bounds': {'west': center['longitude'] - .01, 'east': center['longitude'] + .01,
                       'south': center['latitude'] - .01, 'north': center['latitude'] + .01}}


def response(args=None):
    args = args or command()
    return {**snapshot(source=args['source']), 'request_id': args['request_id'],
            'view_applied': True, 'outcome': 'applied', 'map_viewport': viewport(args)}


class ContractTests(unittest.IsolatedAsyncioTestCase):
    async def test_defaults_and_views_work_on_both_backends_without_motion_rpc(self):
        for backend in ('lidar', 'direct'):
            for source in ('route_map', 'route_screen'):
                with self.subTest(backend=backend, source=source):
                    runtime = RobotRuntime(backend)
                    runtime.rpc = AsyncMock(return_value={'ok': True, 'information_archive': {'status': 'queued'}})
                    args = {'request_id': 'view_test_01', 'source': source}
                    expected = command(source=source)
                    raw = response(expected)
                    raw['api_key'] = 'private-diagnostic'
                    raw['map_viewport']['secret'] = 'private-diagnostic'
                    with patch.object(maps.PhoneNavigationMapReader, '_execute', AsyncMock(return_value=raw)) as execute:
                        data, images = await runtime.call('set_phone_navigation_view', args)
                    self.assertTrue(data['ok'], data)
                    self.assertTrue(data['view_applied'])
                    self.assertEqual(data['request_id'], args['request_id'])
                    self.assertEqual(data['map_viewport'], {
                        key: value for key, value in raw['map_viewport'].items()
                        if key not in {'schema_version', 'secret'}})
                    self.assertNotIn('private-diagnostic', json.dumps(data))
                    self.assertEqual(images[0]['source'], source)
                    self.assertEqual(images[0]['data'], raw['png_base64'])
                    self.assertNotIn('observation_token', data)
                    self.assertEqual(runtime.records, {})
                    self.assertEqual(runtime.tokens, {})
                    self.assertFalse(runtime.dispatched)
                    execute.assert_awaited_once()
                    await runtime.close()
                    runtime.rpc.assert_awaited_once()
                    archive = runtime.rpc.await_args.args[0]
                    self.assertEqual(archive["op"], "archive_information")
                    self.assertEqual(archive["tool"], "set_phone_navigation_view")
                    self.assertEqual(archive["images"][0]["data"], raw["png_base64"])

    async def test_invalid_arguments_do_not_start_a_reader(self):
        cases = [{}, command(zoom=True), command(zoom=0), command(zoom=.124), command(zoom=8.001),
                 command(zoom=float('nan')), command(zoom=float('inf')), command(zoom='1'),
                 command(offset_east_m=50001), command(offset_north_m=-50001),
                 command(offset_north_m=True), command(source='map_fused'),
                 command(request_id='unsafe;id'), {**command(), 'observation_token': 'unused'},
                 {**command(), 'destination': {'longitude': 116.4, 'latitude': 39.9}}]
        runtime = RobotRuntime()
        runtime.rpc = AsyncMock(side_effect=AssertionError('unexpected robot request'))
        with patch.object(maps.PhoneNavigationMapReader, '_execute', AsyncMock()) as execute:
            for args in cases:
                with self.subTest(args=args):
                    data, images = await runtime.call('set_phone_navigation_view', args)
                    self.assertFalse(data['ok'])
                    self.assertEqual(images, [])
            execute.assert_not_awaited()
        runtime.rpc.assert_not_awaited()

    async def test_matching_image_is_required_not_just_an_applied_acknowledgement(self):
        cases = []
        raw = response(); raw['map_viewport']['request_id'] = 'older_view'; cases.append(raw)
        raw = response(); raw['request_id'] = 'older_view'; cases.append(raw)
        raw = response(); raw['map_viewport']['zoom'] = 2; cases.append(raw)
        raw = response(); raw['map_viewport']['offset_east_m'] = 100; cases.append(raw)
        raw = response(); raw['map_viewport']['source'] = 'route_screen'; cases.append(raw)
        raw = response(); raw['map_viewport']['status'] = 'applying'; cases.append(raw)
        raw = response(); raw['age_ms'] = 5001; cases.append(raw)
        raw = response(); del raw['map_viewport']; cases.append(raw)
        for raw in cases:
            with self.subTest(raw=raw), patch.object(maps.PhoneNavigationMapReader, '_execute', AsyncMock(return_value=raw)) as execute:
                data, images = await maps.PhoneNavigationMapReader().adjust(command())
            self.assertFalse(data['ok'], data)
            self.assertEqual(images, [])
            execute.assert_awaited_once()

    async def test_timeout_remains_unknown_without_retry_or_private_diagnostics(self):
        with patch.object(maps.PhoneNavigationMapReader, '_execute', AsyncMock(
                side_effect=maps.MapReadFailure('map_reader_timeout'))) as execute:
            data, images = await maps.PhoneNavigationMapReader().adjust(command())
        self.assertFalse(data['ok'])
        self.assertEqual(data['request_id'], command()['request_id'])
        self.assertEqual(data['outcome'], 'unknown')
        self.assertEqual(images, [])
        execute.assert_awaited_once()

    def test_prompt_and_schema_explain_view_controls_and_boundaries(self):
        validate('set_phone_navigation_view', {'request_id': 'view_default'})
        for args in (command(zoom=.125, offset_north_m=-50000), command(zoom=8, offset_east_m=50000)):
            validate('set_phone_navigation_view', args)
        schema = TOOLS['set_phone_navigation_view']['inputSchema']
        for field in ('zoom', 'offset_east_m', 'offset_north_m'):
            self.assertIn(field, schema['properties'])
        for text in ('map_viewport', 'GCJ02', '手机截图像素不能直接作 map 目标'):
            self.assertIn(text, INSTRUCTIONS)


class ProtocolTests(unittest.IsolatedAsyncioTestCase):
    def fixture(self, directory):
        reader = Path(directory) / 'view_reader.py'
        call_log = Path(directory) / 'requests.jsonl'
        raw = response()
        png = base64.b64decode(raw['png_base64'])
        reader.write_text('''import json, math, sys
from pathlib import Path
assert sys.argv[1:] == ['--view-request-stdin', '--serial', 'fixture-phone']
p = json.load(sys.stdin)
assert set(p) <= {'schema_version', 'request_id', 'source', 'zoom', 'offset_east_m', 'offset_north_m'}
assert all(k in p for k in ['request_id', 'source', 'zoom', 'offset_east_m', 'offset_north_m'])
with Path(''' + repr(str(call_log)) + ''').open('a') as f: f.write(json.dumps(p) + '\\n')
r = ''' + repr(raw) + '''
r['request_id'] = p['request_id']
r['source'] = 'phone_navigation_screen' if p['source'] == 'route_screen' else 'phone_navigation_map'
v = r['map_viewport']
v.update({k:p[k] for k in ['request_id', 'source', 'zoom', 'offset_east_m', 'offset_north_m']})
v['zoom_level'] = 16 + math.log2(p['zoom']); v['actual_zoom'] = p['zoom']
v['center']['longitude'] = v['origin']['longitude'] + p['offset_east_m'] / 6378137 / math.cos(math.radians(v['origin']['latitude'])) * 180 / math.pi
v['center']['latitude'] = v['origin']['latitude'] + p['offset_north_m'] / 6378137 * 180 / math.pi
v['bounds'] = dict(west=v['center']['longitude']-.01, east=v['center']['longitude']+.01, south=v['center']['latitude']-.01, north=v['center']['latitude']+.01)
print(json.dumps(r))
''')
        env = {**os.environ, 'PYTHONPATH': str(ROOT), 'VLN_MOTION_BACKEND': 'lidar',
               'VLN_CODEX_PYTHON': sys.executable, 'PHONE_NAVIGATION_SERIAL': 'fixture-phone',
               'VLN_PHONE_NAVIGATION_MAP_READER': str(reader),
               'VLN_PHONE_NAVIGATION_MAP_PYTHON': sys.executable,
               'VLN_SENSOR_BRIDGE_ENDPOINT': 'ipc:///tmp/phone-view-test-no-robot-bridge'}
        return env, call_log, png

    async def test_cli_discovery_defaults_and_post_adjustment_png_without_robot_bridge(self):
        with tempfile.TemporaryDirectory() as directory:
            env, call_log, png = self.fixture(directory)
            command_line = ['bash', str(ROOT / 'run_codex.sh'), '--cli']
            listed = await asyncio.to_thread(subprocess.run, command_line + ['--list-tools'],
                env=env, capture_output=True, text=True, timeout=10)
            self.assertEqual(listed.returncode, 0, listed.stderr)
            definitions = json.loads(listed.stdout)
            self.assertEqual(set(definitions), set(TOOLS))
            schema = definitions['set_phone_navigation_view']['inputSchema']
            self.assertEqual(schema['required'], ['request_id'])
            self.assertEqual(schema['properties']['zoom']['default'], 1)
            result = await asyncio.to_thread(subprocess.run, command_line + [
                '--session', 'phone-view', '--state-dir', directory, 'set_phone_navigation_view', '-'],
                input=json.dumps({'request_id': 'view_cli'}), env=env, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr + result.stdout)
            data = json.loads(result.stdout)
            self.assertTrue(data['ok'], data)
            self.assertEqual(data['map_viewport']['zoom'], 1)
            self.assertEqual(data['map_viewport']['offset_east_m'], 0)
            self.assertEqual(data['map_viewport']['offset_north_m'], 0)
            self.assertEqual(data['images'][0]['source'], 'route_map')
            self.assertEqual(Path(data['images'][0]['path']).read_bytes(), png)
            calls = [json.loads(line) for line in call_log.read_text().splitlines()]
            self.assertEqual(len(calls), 1)
            self.assertEqual(calls[0]['source'], 'route_map')
            ledger = json.loads((Path(directory) / 'phone-view/session.json').read_text())
            self.assertFalse(ledger['dispatched'])
            self.assertEqual(ledger['records'], {})

    async def test_actual_mcp_discovery_prompt_control_and_native_png_for_both_sources(self):
        with tempfile.TemporaryDirectory() as directory:
            env, call_log, png = self.fixture(directory)
            parameters = StdioServerParameters(command='bash',
                args=[str(ROOT / 'run_codex.sh'), '--attach', env['VLN_SENSOR_BRIDGE_ENDPOINT']],
                env=env, cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    initialized = await client.initialize()
                    self.assertIn('map_viewport.request_id', initialized.instructions)
                    listed = await client.list_tools()
                    self.assertEqual({tool.name for tool in listed.tools}, set(TOOLS))
                    tool = next(t for t in listed.tools if t.name == 'set_phone_navigation_view')
                    self.assertFalse(tool.annotations.model_dump(by_alias=True)['readOnlyHint'])
                    for source in ('route_map', 'route_screen'):
                        args = command(request_id='view_' + source, source=source, zoom=.25,
                                       offset_east_m=300, offset_north_m=-100)
                        result = await client.call_tool(tool.name, args)
                        wire = result.model_dump(by_alias=True)
                        self.assertFalse(wire['isError'], wire)
                        data = json.loads(next(item['text'] for item in wire['content'] if item['type'] == 'text'))
                        self.assertTrue(data['view_applied'])
                        self.assertEqual(data['source'], source)
                        self.assertEqual(data['map_viewport']['request_id'], args['request_id'])
                        self.assertEqual(data['map_viewport']['actual_zoom'], .25)
                        frame = next(item for item in wire['content'] if item['type'] == 'image')
                        self.assertEqual(frame['mimeType'], 'image/png')
                        self.assertEqual(base64.b64decode(frame['data']), png)
            self.assertEqual(len(call_log.read_text().splitlines()), 2)


if __name__ == '__main__':
    unittest.main()
