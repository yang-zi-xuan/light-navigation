"""Real subprocess MCP/CLI against an in-process ZMQ robot substitute."""
import asyncio
import base64
import io
import json
import os
import signal
from pathlib import Path
import subprocess
import sys
import tempfile
import threading
import unittest

import zmq
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from mcp.types import Implementation
from PIL import Image

from agent_harness.codex_tools import TOOLS, catalogue
from agent_harness.navigation_manual import read_manual
from agent_harness.robot_controller import _process_start_time
from test_codex_runtime import Backend

ROOT = Path(__file__).resolve().parents[1]


def payload(result):
    wire = result.model_dump(by_alias=True)
    return json.loads(next(x['text'] for x in wire['content'] if x['type'] == 'text'))


class FakeRobot:
    def __init__(self):
        self.backend = Backend()
        image = io.BytesIO()
        Image.new('RGB', (200, 100), (1, 2, 3)).save(image, format='PNG')
        self.png = image.getvalue()
        image = io.BytesIO()
        Image.new('RGB', (200, 100), (1, 2, 3)).save(image, format='JPEG')
        self.jpeg = image.getvalue()
        self.backend.image = base64.b64encode(self.jpeg).decode()
        self.ready = threading.Event()
        self.stop = threading.Event()
        self.cancel_requested = threading.Event()
        self.cancel_delay = 0.0
        self.thread = threading.Thread(target=self.run)
        self.thread.start()
        assert self.ready.wait(2)

    def run(self):
        socket = zmq.Context.instance().socket(zmq.REP)
        socket.setsockopt(zmq.LINGER, 0)
        port = socket.bind_to_random_port('tcp://127.0.0.1')
        self.endpoint = 'tcp://127.0.0.1:' + str(port)
        self.ready.set()
        try:
            while not self.stop.is_set():
                if not socket.poll(50):
                    continue
                text = socket.recv_string()
                message = json.loads(text) if text.startswith('{') else text
                if isinstance(message, dict) and message.get('op') == 'cancel_lidar_goal':
                    self.cancel_requested.set()
                    self.stop.wait(self.cancel_delay)
                reply = self.backend.request(message)
                if isinstance(message, dict) and message.get('op') == 'observe_lidar' and 'image_base64' in reply:
                    reply['image_base64'] = base64.b64encode(self.png).decode()
                socket.send_json(reply)
        finally:
            socket.close(0)

    def close(self):
        self.stop.set()
        self.thread.join(2)

    def env(self):
        keep = ('PATH', 'LANG', 'LC_ALL', 'LD_LIBRARY_PATH', 'HOME')
        return {**{key: os.environ[key] for key in keep if key in os.environ},
                'PYTHONPATH': str(ROOT), 'VLN_MOTION_BACKEND': 'lidar',
                'VLN_SENSOR_BRIDGE_ENDPOINT': self.endpoint}


class ProtocolTests(unittest.IsolatedAsyncioTestCase):
    async def test_automatic_connection_initializes_from_live_official_before_start_record(self):
        robot = FakeRobot()
        self.addCleanup(robot.close)
        robot.backend.state['control'] = {'available': True, 'controller': 'official'}
        with tempfile.TemporaryDirectory() as directory:
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], cwd=str(ROOT),
                env={**robot.env(), 'LONGAN_CONTROLLER_FILE': str(Path(directory) / 'missing.json')})
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    initialized = await client.initialize()
                    self.assertIn('## 手臂', initialized.instructions)
                    self.assertIn('robot_arm_move', {t.name for t in (await client.list_tools()).tools})
                    self.assertFalse(robot.backend.motions())

    async def test_cold_mcp_discovers_stationary_official_arm_when_velocity_outlet_is_closed(self):
        robot = FakeRobot()
        self.addCleanup(robot.close)
        robot.backend.state.update(
            lidar_available=False,
            control={'available': False, 'controller': 'official', 'reason': 'controller_not_ready',
                     'official': {'arm_sdk_available': True, 'walking': False, 'scope': 'stationary'}})
        fake_request = robot.backend.request

        def service(message):
            if message == {'op': 'arm_state'}:
                robot.backend.calls.append(message)
                return {'ok': True, 'arm': {'state': 'released', 'engaged': False,
                    'controller': {'walking': False, 'state': 'arms_only', 'arm_sdk_available': True},
                    'end_effector': 'inspire_dfq', 'joint_state_age_s': .01, 'q': [0.] * 17}}
            return fake_request(message)

        robot.backend.request = service
        with tempfile.TemporaryDirectory() as directory:
            env = {**robot.env(), 'LONGAN_CONTROLLER_FILE': str(Path(directory) / 'missing.json'),
                   'D435_ZMQ_ADDR': 'ipc://' + str(Path(directory) / 'no-depth-source')}
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], env=env, cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    initialized = await client.initialize()
                    self.assertIn('## 手臂', initialized.instructions)
                    names = {t.name for t in (await client.list_tools()).tools}
                    self.assertTrue({'robot_arm_move', 'robot_arm_release', 'robot_arm_step'} <= names)
                    result = payload(await client.call_tool('robot_status', {'sections': ['readiness']}))
                    ready = result['readiness']
                    self.assertTrue(ready['arm_tools_listed'])
                    self.assertEqual(ready['tools_loaded_for'], 'official')
                    self.assertEqual(ready['arm_state'], 'released')
                    self.assertFalse(ready['ordinary_velocity_available'])
        reads = [call.get('op') if isinstance(call, dict) else call for call in robot.backend.calls]
        self.assertTrue(set(reads) <= {'lidar_state', 'arm_state', 'phone_image', 'pocket4_image', 'realsense_color'}, reads)

    async def test_stdio_reloads_catalogue_and_calibration_after_fusion_starts(self):
        robot = FakeRobot()
        self.addCleanup(robot.close)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'controller.json'
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], cwd=str(ROOT),
                env={**robot.env(), 'LONGAN_CONTROLLER_FILE': str(path)})
            changed = asyncio.Event()

            async def notification(message):
                if getattr(message, 'method', None) == 'notifications/tools/list_changed':
                    changed.set()

            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write, message_handler=notification) as client:
                    init = await client.initialize()
                    self.assertTrue(init.capabilities.tools.list_changed)
                    self.assertNotIn('robot_arm_move', {t.name for t in (await client.list_tools()).tools})
                    old_token = payload(await client.call_tool('robot_status', {}))['observation_token']
                    path.write_text(json.dumps({'controller': 'official', 'end_effector': 'inspire_dfq',
                        'owner_pid': os.getpid(), 'owner_start_time': _process_start_time(os.getpid(), '/proc')}))
                    await asyncio.wait_for(changed.wait(), 5)
                    names = {t.name for t in (await client.list_tools()).tools}
                    self.assertTrue({'robot_arm_move', 'robot_arm_release', 'robot_arm_step'} <= names)
                    args = {'request_id': 'after-start', 'reason': 'test profile',
                            'segments': [{'forward_m': .3}], 'observation_token': old_token}
                    refused = payload(await client.call_tool('robot_move', args))
                    self.assertEqual(refused['error'], 'observation_controller_changed')
                    profile = refused['controller_transition']
                    self.assertEqual((profile['previous'], profile['current']), ('custom', 'official'))
                    self.assertIn('## 手臂', profile['instructions'])
                    self.assertNotIn('## SONIC 手臂', profile['instructions'])
                    self.assertFalse(robot.backend.motions())
                    active = payload(await client.call_tool('robot_status', {}))
                    self.assertNotIn('controller_transition', active)
                    args['observation_token'] = active['observation_token']
                    self.assertTrue(payload(await client.call_tool('robot_move', args))['accepted'])
                    sent, = robot.backend.motions()
                    self.assertEqual(sent['controller'], 'official')
                    self.assertAlmostEqual(sent['segments'][0]['duration_s'], .5)
                    changed.clear()
                    path.unlink()
                    await asyncio.wait_for(changed.wait(), 5)
                    self.assertNotIn('robot_arm_move', {t.name for t in (await client.list_tools()).tools})

    async def test_disabled_sources_and_pixels_are_absent_and_rejected_before_bridge(self):
        robot = FakeRobot()
        try:
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], env=robot.env(), cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    await client.initialize()
                    listed = await client.list_tools()
                    observe = next(tool for tool in listed.tools if tool.name == 'robot_observe')
                    sources = observe.input_schema['properties']['sources']['items']['enum']
                    self.assertEqual(observe.description, TOOLS['robot_observe']['description'])
                    self.assertNotIn('robot_goal_pixel', {tool.name for tool in listed.tools})
                    self.assertIn('set_pocket4_view', {tool.name for tool in listed.tools})
                    self.assertNotIn('robot_camera', {tool.name for tool in listed.tools})
                    self.assertNotIn('set_pocket3_control', {tool.name for tool in listed.tools})
                    self.assertIn('map_fused', sources)
                    self.assertTrue({'pocket4', 'pocket4_hd', 'camera_state'} <= set(sources))
                    for source in ('map_grid', 'gps', 'pocket3', 'pocket3_hd'):
                        self.assertNotIn(source, sources)
                        result = await client.call_tool('robot_observe', {'sources': [source]})
                        self.assertTrue(result.is_error, result)
                        self.assertFalse(any(item.type == 'image' for item in result.content))
                    result = await client.call_tool('set_pocket3_control', {'request_id': 'gone', 'control': 'pan_deg', 'value': 0})
                    self.assertTrue(result.is_error, result)
                    result = await client.call_tool('robot_goal_pixel', {
                        'request_id': 'disabled', 'reason': 'reject obsolete tool',
                        'observation_token': 'old-map-token', 'u': 80, 'v': 70})
                    self.assertTrue(result.is_error, result)
            self.assertEqual(robot.backend.calls, [{'op': 'lidar_state'}])  # Startup reads the live profile.
        finally:
            robot.close()

    async def test_claude_lists_point_tools_without_relaxing_coordinate_validation(self):
        robot = FakeRobot()
        try:
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], env=robot.env(), cwd=str(ROOT))
            point_tools = ('robot_set_final', 'robot_append_final', 'robot_add_waypoint')
            for client_name in ('claude-code', 'codex'):
                async with stdio_client(parameters) as (read, write):
                    async with ClientSession(read, write, client_info=Implementation(
                            name=client_name, version='test')) as client:
                        await client.initialize()
                        listed = {tool.name: tool for tool in (await client.list_tools()).tools}
                        for name in point_tools:
                            with self.subTest(client=client_name, tool=name):
                                self.assertNotIn('oneOf', listed[name].input_schema)
                                self.assertIn('x', listed[name].input_schema['required'])
                                self.assertIn('y', listed[name].input_schema['required'])
                                self.assertNotIn('u', listed[name].input_schema['properties'])
                                self.assertNotIn('v', listed[name].input_schema['properties'])
                                args = {'request_id': 'probe', 'reason': 'validate coordinates',
                                        'waypoint_id': 'test-point'}
                                if name == 'robot_set_final':
                                    args['clear_intermediates'] = False
                                for invalid in ({'x': 1}, {'x': 1, 'y': 2, 'u': 3},
                                                {'u': 1, 'v': 2}):
                                    reply = await client.call_tool(name, {**args, **invalid})
                                    self.assertTrue(reply.is_error, reply)
            self.assertEqual(robot.backend.calls, [{'op': 'lidar_state'}] * 2)  # One startup read per client.
        finally:
            robot.close()

    async def test_official_controller_connection_offers_the_arm_tools_to_every_client(self):
        robot = FakeRobot()
        try:
            env = {**robot.env(), 'LONGAN_CONTROLLER': 'official'}
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], env=env, cwd=str(ROOT))
            for client_name in ('claude-code', 'codex'):
                with self.subTest(client=client_name):
                    async with stdio_client(parameters) as (read, write):
                        async with ClientSession(read, write, client_info=Implementation(
                                name=client_name, version='test')) as client:
                            initialized = await client.initialize()
                            self.assertEqual(initialized.instructions, read_manual(None, 'official'))
                            self.assertIn('## 手臂', initialized.instructions)
                            self.assertIn('楼梯和坡道没有验证过', initialized.instructions)
                            self.assertNotIn('<!--', initialized.instructions)
                            listed = {tool.name: tool for tool in (await client.list_tools()).tools}
                            self.assertEqual(set(listed) - set(catalogue("pocket4", "custom")[1]), {
                                'robot_arm_move', 'robot_arm_step', 'robot_arm_release'})
                            step = listed['robot_arm_step'].input_schema
                            self.assertEqual(step['required'], ['request_id', 'reason'])
                            for axis, limit in (('forward_m', .10), ('left_m', .10), ('turn_deg', 10)):
                                self.assertEqual(step['properties'][axis]['minimum'], -limit)
                                self.assertEqual(step['properties'][axis]['maximum'], limit)
                            schema = listed['robot_arm_move'].input_schema
                            self.assertEqual(schema['required'], ['request_id', 'reason', 'side', 'x', 'y', 'z'])
                            self.assertFalse({'anyOf', 'oneOf'} & set(schema))
                            angles = {'roll_deg': 0, 'pitch_deg': 0, 'yaw_deg': 15}
                            self.assertTrue(angles.keys() <= schema['properties'].keys())
                            self.assertIn('机身坐标', listed['robot_arm_move'].description)
                            move_schema = listed['robot_move'].input_schema['properties']['segments']['items']
                            self.assertEqual(move_schema['properties']['speed_m_s']['maximum'], 0.6)
                            # This older bridge has no shared arm command input.
                            reply = await client.call_tool('robot_arm_move', {
                                'request_id': 'a1', 'reason': 'test', 'side': 'left', 'x': 0.3, 'y': 0.2, 'z': 0.2})
                            self.assertTrue(reply.is_error)
                            body = json.loads(reply.content[0].text)
                            self.assertEqual(body['error'], 'arm_dispatch_update_required')
                            rotation = {'request_id': 'rotate', 'reason': 'test', 'side': 'left',
                                        'x': 0, 'y': 0, 'z': 0, 'relative': True}
                            complete = await client.call_tool('robot_arm_move', {**rotation, **angles})
                            self.assertEqual(payload(complete)['error'], 'arm_dispatch_update_required')
                            calls_before = len(robot.backend.calls)
                            for missing in angles:
                                partial = {k: v for k, v in angles.items() if k != missing}
                                refused = await client.call_tool('robot_arm_move', {**rotation, **partial})
                                self.assertTrue(refused.is_error)
                            self.assertEqual(len(robot.backend.calls), calls_before)
                            invalid = await client.call_tool('robot_arm_move', {
                                'request_id': 'a2', 'reason': 'test', 'side': 'both', 'x': 0.3, 'y': 0.2, 'z': 0.2})
                            self.assertTrue(invalid.is_error)
            self.assertEqual(robot.backend.motions(), [])
        finally:
            robot.close()

    async def test_default_connection_never_offers_or_accepts_arm_tools(self):
        robot = FakeRobot()
        try:
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], env=robot.env(), cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    initialized = await client.initialize()
                    self.assertNotIn('## 手臂', initialized.instructions)
                    self.assertNotIn('robot_arm_move', initialized.instructions)
                    self.assertNotIn('robot_arm_step', initialized.instructions)
                    names = {tool.name for tool in (await client.list_tools()).tools}
                    self.assertFalse({'robot_arm_move', 'robot_arm_step', 'robot_arm_release'} & names)
                    reply = await client.call_tool('robot_arm_move', {
                        'request_id': 'a1', 'reason': 'test', 'side': 'left', 'x': 0.3, 'y': 0.2, 'z': 0.2})
                    self.assertTrue(reply.is_error)
            self.assertEqual([call for call in robot.backend.calls
                              if isinstance(call, dict) and str(call.get('op', '')).startswith('arm_')], [])
        finally:
            robot.close()

    async def test_visual_judgments_are_left_to_the_client_in_both_controller_modes(self):
        robot = FakeRobot()
        self.addCleanup(robot.close)
        removed = ('robot_locate_point', 'robot_arm_preview', 'robot_check_press')
        for controller in ('custom', 'official'):
            env = {**robot.env(), 'LONGAN_CONTROLLER': controller}
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], env=env, cwd=str(ROOT))
            with self.subTest(controller=controller):
                async with stdio_client(parameters) as (read, write):
                    async with ClientSession(read, write) as client:
                        initialized = await client.initialize()
                        listed = {t.name: t for t in (await client.list_tools()).tools}
                        self.assertTrue({'robot_observe', 'robot_status', 'robot_move'} <= listed.keys())
                        self.assertEqual('robot_arm_move' in listed, controller == 'official')
                        reads = len(robot.backend.calls)
                        for name in removed:
                            self.assertNotIn(name, listed)
                            self.assertNotIn(name, initialized.instructions)
                            rejected = await client.call_tool(name, {})
                            self.assertTrue(rejected.is_error, rejected)
                            self.assertEqual(payload(rejected)['error'], 'unknown_tool')
                        self.assertNotIn('press_target_label', listed['robot_observe'].input_schema['properties'])
                        rejected = await client.call_tool('robot_observe', {
                            'sources': ['phone'], 'press_target_label': '5'})
                        self.assertTrue(rejected.is_error)
                        self.assertEqual(len(robot.backend.calls), reads)

                        observed = await client.call_tool('robot_observe', {'sources': ['phone', 'pocket4']})
                        data = payload(observed)
                        self.assertTrue(data['ok'], data)
                        self.assertEqual([item['source'] for item in data['observations']], ['phone', 'pocket4'])
                        images = [part for part in observed.content if part.type == 'image']
                        self.assertEqual([base64.b64decode(image.data) for image in images], [robot.jpeg] * 2)
                        for item in data['observations']:
                            self.assertFalse({'reachable', 'contact_confirmed', 'aligned_in_image',
                                              'switch_activated', 'panel_switch', 'position_body_m'} & item.keys())
                        self.assertFalse(robot.backend.motions())

    async def test_append_final_uses_one_native_mcp_write_and_replays_without_resending(self):
        robot = FakeRobot()
        try:
            parameters = StdioServerParameters(command=sys.executable,
                args=['-m', 'agent_harness.codex_mcp'], env=robot.env(), cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    await client.initialize()
                    listed = await client.list_tools()
                    schema = next(tool for tool in listed.tools if tool.name == 'robot_append_final').model_dump(
                        by_alias=True)['inputSchema']
                    self.assertNotIn('clear_intermediates', schema['properties'])
                    self.assertNotIn('before_id', schema['properties'])
                    args = {'request_id': 'extend', 'reason': 'continue past the existing final',
                            'waypoint_id': 'next-final', 'x': 100., 'y': 5.}
                    reply = payload(await client.call_tool('robot_append_final', args))
                    self.assertTrue(reply['accepted'], reply)
                    replay = payload(await client.call_tool('robot_append_final', args))
                    self.assertTrue(replay['replayed'])
                    self.assertEqual(len(robot.backend.calls), 2)
                    initial, sent = robot.backend.calls
                    self.assertEqual(initial, {'op': 'lidar_state'})
                    self.assertEqual((sent['op'], sent['operation']), ('manage_lidar_queue_v2', 5))
                    self.assertEqual((sent['x'], sent['y']), (100., 5.))
                    query = payload(await client.call_tool('robot_query', {'request_id': 'extend'}))
                    self.assertTrue(query['found'], query)
            cancels = [call for call in robot.backend.calls if call.get('op') == 'cancel_lidar_goal']
            self.assertEqual(len(cancels), 1)
            self.assertEqual(cancels[0]['owner_id'], sent['owner_id'])
        finally:
            robot.close()

    async def test_cli_append_final_is_registered_and_persists_the_same_request(self):
        robot = FakeRobot()
        try:
            with tempfile.TemporaryDirectory() as directory:
                args = {'request_id': 'extend', 'reason': 'extend ordered route',
                        'waypoint_id': 'new-final', 'x': 25, 'y': 10}
                command = [sys.executable, '-m', 'agent_harness.codex_cli', '--state-dir', directory,
                           '--session', 'append-route', 'robot_append_final', json.dumps(args)]
                for replayed in (False, True):
                    completed = await asyncio.to_thread(subprocess.run, command, env=robot.env(), cwd=ROOT,
                        capture_output=True, text=True, timeout=10)
                    self.assertEqual(completed.returncode, 0, completed.stderr + completed.stdout)
                    result = json.loads(completed.stdout)
                    self.assertTrue(result['accepted'], result)
                    self.assertEqual(bool(result.get('replayed')), replayed)
                self.assertEqual(len(robot.backend.calls), 1)
                self.assertEqual(robot.backend.calls[0]['operation'], 5)
        finally:
            robot.close()

    async def test_attached_mcp_observe_delivers_native_phone_image_in_one_call(self):
        robot = FakeRobot()
        try:
            parameters = StdioServerParameters(
                command='bash',
                args=[str(ROOT / 'run_codex.sh'), '--backend', 'lidar', '--attach', robot.endpoint],
                env={**robot.env(), 'VLN_CODEX_PYTHON': sys.executable}, cwd=str(ROOT.parent))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    await client.initialize()
                    result = await client.call_tool('robot_observe', {'sources': ['phone'], 'include_state': True})
                    wire = result.model_dump(by_alias=True)
                    self.assertFalse(wire.get('isError'))
                    data = payload(result)
                    self.assertTrue(data['ok'])
                    self.assertEqual(data['observations'][0]['image_indices'], [0])
                    self.assertTrue(data['robot']['observation_token'])
                    content = wire['content']
                    self.assertEqual([item['type'] for item in content], ['text', 'image'])
                    self.assertEqual(content[1]['mimeType'], 'image/jpeg')
                    self.assertEqual(base64.b64decode(content[1]['data']), robot.jpeg)
                    self.assertNotIn('images', data)  # Native content, no second file-read tool.
                    self.assertIn('phone_image', robot.backend.calls)
                    self.assertIn({'op': 'lidar_state'}, robot.backend.calls)
                    self.assertFalse(any(isinstance(call, dict) and call.get('op') == 'observe_lidar'
                                         for call in robot.backend.calls))
                    archive = next(call for call in robot.backend.calls
                                   if isinstance(call, dict) and call.get('op') == 'archive_information')
                    archived = archive['images'][0]
                    self.assertEqual(archived['source'], 'phone')
                    self.assertEqual(archived['data'], content[1]['data'])
                    self.assertEqual(data['information_archive']['status'], 'queued')
            self.assertEqual(robot.backend.motions(), [])
        finally:
            robot.close()

    def phone_map_reader(self, directory, robot, source='route_map'):
        reader = Path(directory) / 'phone_map_reader.py'
        size = (1920, 850) if source == 'route_screen' else (200, 100)
        output = io.BytesIO()
        Image.new('RGB', size, (1, 2, 3)).save(output, format='PNG')
        png = output.getvalue()
        value = {'ok': True, 'fresh': True, 'map_ready': True, 'age_ms': 20,
                 'source': 'phone_navigation_screen' if source == 'route_screen' else 'phone_navigation_map',
                 'width': size[0], 'height': size[1], 'mime_type': 'image/png',
                 'png_base64': base64.b64encode(png).decode(),
                 'session_id': 'phone-session', 'seq': 1, 'state': 'navigating',
                 'coordinate_system': 'gcj02', 'reference_only': True}
        argument = '--screen' if source == 'route_screen' else '--map'
        reader.write_text("import json, sys\nassert sys.argv[1:] == [" + repr(argument) + "]\nprint(json.dumps(" + repr(value) + "))\n")
        return ({**robot.env(), 'VLN_PHONE_NAVIGATION_MAP_READER': str(reader),
                 'VLN_PHONE_NAVIGATION_MAP_PYTHON': sys.executable}, png)

    async def test_phone_navigation_views_are_discoverable_and_return_native_mcp_images(self):
        robot = FakeRobot()
        try:
            for source in ('route_map', 'route_screen'):
                with self.subTest(source=source), tempfile.TemporaryDirectory() as directory:
                    env, png = self.phone_map_reader(directory, robot, source)
                    parameters = StdioServerParameters(command=sys.executable,
                        args=['-m', 'agent_harness.codex_mcp'], env=env, cwd=str(ROOT))
                    async with stdio_client(parameters) as (read, write):
                        async with ClientSession(read, write) as client:
                            initialized = await client.initialize()
                            self.assertIn(source, initialized.instructions)
                            listed = await client.list_tools()
                            observe = next(tool for tool in listed.tools if tool.name == 'robot_observe')
                            schema = observe.model_dump(by_alias=True)['inputSchema']
                            self.assertIn(source, schema['properties']['sources']['items']['enum'])
                            self.assertEqual(observe.description, TOOLS['robot_observe']['description'])
                            result = await client.call_tool('robot_observe', {'sources': [source]})
                            data = payload(result)
                            self.assertTrue(data['ok'], data)
                            metadata = data['observations'][0]
                            self.assertEqual(metadata['source'], source)
                            self.assertEqual(metadata['coordinate_system'], 'gcj02')
                            self.assertTrue(metadata['reference_only'])
                            self.assertNotIn('png_base64', metadata)
                            self.assertEqual(metadata['image_indices'], [0])
                            image = next(item for item in result.model_dump(by_alias=True)['content'] if item['type'] == 'image')
                            self.assertEqual(image['mimeType'], 'image/png')
                            self.assertEqual(base64.b64decode(image['data']), png)
                            rejected = await client.call_tool('robot_goal_pixel', {
                                'request_id': 'phone-map-pixel',
                                'observation_token': data['robot']['observation_token'],
                                'reason': 'phone view is geographic context', 'u': 80, 'v': 70})
                            self.assertTrue(rejected.is_error)
                    self.assertEqual(robot.backend.motions(), [])
        finally:
            robot.close()

    async def test_phone_navigation_view_cli_writes_png_and_keeps_metadata_pairing(self):
        robot = FakeRobot()
        try:
            for source in ('route_map', 'route_screen'):
                with self.subTest(source=source), tempfile.TemporaryDirectory() as directory:
                    env, png = self.phone_map_reader(directory, robot, source)
                    completed = await asyncio.to_thread(subprocess.run, [
                        sys.executable, '-m', 'agent_harness.codex_cli', '--state-dir', directory,
                        '--session', 'phone-map', 'robot_observe', json.dumps({'sources': [source]})],
                        env=env, cwd=ROOT, capture_output=True, text=True, timeout=10)
                    self.assertEqual(completed.returncode, 0, completed.stderr + completed.stdout)
                    data = json.loads(completed.stdout)
                    metadata = data['observations'][0]
                    self.assertEqual(metadata['image_indices'], [0])
                    self.assertEqual(metadata['session_id'], 'phone-session')
                    saved = data['images'][0]
                    self.assertEqual(saved['source'], source)
                    self.assertEqual(saved['mime_type'], 'image/png')
                    self.assertTrue(Path(saved['path']).is_absolute())
                    self.assertEqual(Path(saved['path']).read_bytes(), png)
                    self.assertEqual(robot.backend.motions(), [])
        finally:
            robot.close()

    async def test_actual_mcp_handshake_images_action_query_and_disconnect_cleanup(self):
        robot = FakeRobot()
        try:
            env = robot.env()
            self.assertNotIn('OPENAI_API_KEY', env)
            parameters = StdioServerParameters(command=sys.executable,
                                               args=['-m', 'agent_harness.codex_mcp'], env=env, cwd=str(ROOT))
            async with stdio_client(parameters) as (read, write):
                async with ClientSession(read, write) as client:
                    initialized = await client.initialize()
                    self.assertIn('导航用相机和路线辨认方向', initialized.instructions)
                    self.assertIn('Pocket 4', initialized.instructions)
                    self.assertNotIn('Pocket 3', initialized.instructions)
                    self.assertIn('正值向左', initialized.instructions)
                    self.assertIn('最远的可靠目标', initialized.instructions)
                    self.assertIn('1.05 米', initialized.instructions)
                    self.assertIn('同一地图会话中的目标和实测指端位置闭环接近', initialized.instructions)
                    self.assertIn('tracking_step', initialized.instructions)
                    self.assertIn('玻璃、细杆、栏杆', initialized.instructions)
                    self.assertIn('雷达负责规划、避障和跟踪', initialized.instructions)
                    self.assertIn('净宽 0.7 米以上', initialized.instructions)
                    self.assertIn('map_fused', initialized.instructions)
                    self.assertNotIn('`gps`', initialized.instructions)
                    self.assertIn('手柄接管、急停和显式暂停优先', initialized.instructions)
                    self.assertEqual(initialized.instructions, read_manual())
                    listed = await client.list_tools()
                    self.assertEqual({t.name for t in listed.tools}, {'robot_status', 'robot_observe', 'robot_move',
                                                                    'robot_goal', 'robot_relative_goal', 'robot_query',
                                                                    'robot_stop', 'robot_set_final', 'robot_append_final',
                                                                    'robot_add_waypoint', 'robot_remove_waypoints',
                                                                    'set_phone_navigation_target', 'set_phone_navigation_view',
                                                                    'set_pocket4_view'})
                    relative_schema = next(t for t in listed.tools if t.name == 'robot_relative_goal').input_schema
                    self.assertEqual(set(relative_schema['properties']['method']['enum']), {'lidar', 'direct'})
                    final_schema = next(tool for tool in listed.tools if tool.name == 'robot_set_final').model_dump(
                        by_alias=True)['inputSchema']
                    self.assertIn('clear_intermediates', final_schema['required'])
                    self.assertEqual(final_schema['properties']['clear_intermediates']['type'], 'boolean')
                    status = payload(await client.call_tool('robot_status', {}))
                    self.assertTrue(status['ok'])
                    observed = await client.call_tool('robot_observe', {'sources': ['phone_hd']})
                    phone_info = payload(observed)['observations'][0]
                    self.assertEqual(phone_info['source'], 'phone_hd')
                    self.assertEqual(phone_info['image_indices'], [0])
                    images = [x for x in observed.model_dump(by_alias=True)['content'] if x['type'] == 'image']
                    self.assertEqual(base64.b64decode(images[0]['data']), robot.jpeg)
                    radar = await client.call_tool('robot_observe', {'sources': ['map_fused'], 'include_state': True})
                    radar_data = payload(radar)
                    self.assertTrue(radar_data['ok'], radar_data)
                    radar_info = radar_data['observations'][0]
                    self.assertEqual(radar_info['source'], 'map_fused')
                    self.assertTrue(radar_info['snapshot_id'])
                    self.assertTrue(radar_info['observation_token'])
                    self.assertEqual(radar_data['robot']['state']['pose'], radar_info['pose'])
                    radar_images = [item for item in radar.content if item.type == 'image']
                    self.assertEqual(len(radar_images), 1)
                    self.assertEqual(radar_images[0].mime_type, 'image/png')
                    self.assertEqual(base64.b64decode(radar_images[0].data), robot.png)
                    radar_archive = next(item for item in robot.backend.calls
                        if isinstance(item, dict) and item.get('op') == 'archive_information'
                        and item['images'][0]['source'] == 'map_fused')
                    self.assertEqual(radar_archive['result']['observations'][0]['snapshot_id'], radar_info['snapshot_id'])
                    self.assertEqual(base64.b64decode(radar_archive['images'][0]['data']), robot.png)
                    args = {'request_id': 'walk', 'reason': 'offline test', 'x': 1., 'y': 1.}
                    accepted = payload(await client.call_tool('robot_goal', args))
                    self.assertTrue(accepted['accepted'])
                    again = payload(await client.call_tool('robot_goal', args))
                    self.assertTrue(again['replayed'])
                    self.assertEqual(len(robot.backend.motions()), 1)
                    motion = robot.backend.motions()[0]
                    self.assertEqual((motion['x'], motion['y']), (1., 1.))
                    self.assertNotIn('u', motion)
                    self.assertNotIn('v', motion)
                    self.assertEqual(motion['archive_context']['source_snapshot_id'], radar_info['snapshot_id'])
                    query = payload(await client.call_tool('robot_query', {'request_id': 'walk'}))
                    self.assertTrue(query['found'])
            self.assertTrue(any(isinstance(x, dict) and x['op'] == 'cancel_lidar_goal' for x in robot.backend.calls))
        finally:
            robot.close()

    async def test_cli_persists_bindings_deduplicates_writes_images_and_binds_endpoint(self):
        robot = FakeRobot()
        try:
            with tempfile.TemporaryDirectory() as directory:
                def call(tool, arguments=None, env=None):
                    command = [sys.executable, '-m', 'agent_harness.codex_cli', '--state-dir', directory,
                               '--session', 'offline', tool, json.dumps(arguments or {})]
                    completed = subprocess.run(command, env=env or robot.env(), cwd=ROOT,
                                               capture_output=True, text=True, timeout=10)
                    return json.loads(completed.stdout), completed.returncode
                observed, code = await asyncio.to_thread(call, 'robot_observe', {'sources': ['phone'], 'include_state': True})
                self.assertEqual(code, 0)
                self.assertEqual(Path(observed['images'][0]['path']).read_bytes(), robot.jpeg)
                args = {'request_id': 'walk', 'observation_token': observed['robot']['observation_token'],
                        'reason': 'test', 'x': 1, 'y': 1}
                first, code = await asyncio.to_thread(call, 'robot_goal', args)
                self.assertEqual(code, 0)
                self.assertTrue(first['accepted'])
                again, code = await asyncio.to_thread(call, 'robot_goal', args)
                self.assertTrue(again['replayed'])
                self.assertEqual(len(robot.backend.motions()), 1)
                changed, code = await asyncio.to_thread(call, 'robot_status', {},
                                                        {**robot.env(), 'VLN_SENSOR_BRIDGE_ENDPOINT': 'ipc:///tmp/unused-offline-test'})
                self.assertEqual(code, 1)
                self.assertIn('session_endpoint_changed', changed['error'])
                stopped, code = await asyncio.to_thread(call, 'robot_stop', {'reason': 'test complete'})
                self.assertEqual(code, 0)
                self.assertTrue(stopped['cancelled'])
        finally:
            robot.close()

    async def test_sigterm_fences_owned_motion_before_process_exit(self):
        robot = FakeRobot()
        robot.cancel_delay = 0.3
        process = None
        try:
            process = await asyncio.create_subprocess_exec(
                sys.executable, '-m', 'agent_harness.codex_mcp', env=robot.env(), cwd=ROOT,
                stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.PIPE)
            async def send(message):
                process.stdin.write((json.dumps(message) + '\n').encode())
                await process.stdin.drain()
            async def call(rid, method, params):
                await send({'jsonrpc': '2.0', 'id': rid, 'method': method, 'params': params})
                while True:
                    line = await asyncio.wait_for(process.stdout.readline(), 5)
                    self.assertTrue(line)
                    answer = json.loads(line)
                    if answer.get('id') == rid:
                        self.assertNotIn('error', answer)
                        return answer['result']
            await call(1, 'initialize', {'protocolVersion': '2024-11-05', 'capabilities': {},
                                         'clientInfo': {'name': 'offline-test', 'version': '1'}})
            await send({'jsonrpc': '2.0', 'method': 'notifications/initialized'})
            status = await call(2, 'tools/call', {'name': 'robot_status', 'arguments': {}})
            token = json.loads(status['content'][0]['text'])['observation_token']
            goal = await call(3, 'tools/call', {'name': 'robot_goal', 'arguments': {
                'request_id': 'term-test', 'observation_token': token, 'reason': 'test', 'x': 1, 'y': 1}})
            self.assertTrue(json.loads(goal['content'][0]['text'])['accepted'])
            process.terminate()
            self.assertTrue(await asyncio.to_thread(robot.cancel_requested.wait, 2))
            # Terminal Ctrl+C plus launcher cleanup can deliver two signals.
            process.send_signal(signal.SIGINT)
            await asyncio.wait_for(process.wait(), 6)
            self.assertEqual(process.returncode, 0, (await process.stderr.read()).decode())
            self.assertTrue(any(isinstance(x, dict) and x['op'] == 'cancel_lidar_goal' for x in robot.backend.calls))
        finally:
            if process is not None and process.returncode is None:
                process.kill()
                await process.wait()
            robot.close()

    async def test_core_modules_import_without_model_sdk(self):
        program = '''import sys
class BlockModels:
    def find_spec(self, fullname, path=None, target=None):
        if fullname.split('.')[0] in {'agents', 'openai'} or fullname == 'agent_harness.legacy_api_contract':
            raise RuntimeError('model SDK import prohibited')
sys.meta_path.insert(0, BlockModels())
from agent_harness import codex_mcp, codex_cli
from pathlib import Path
from agent_harness.navigation_manual import read_manual
assert codex_mcp.INSTRUCTIONS == read_manual()
print('api-free')
'''
        with tempfile.TemporaryDirectory() as directory:
            completed = await asyncio.to_thread(subprocess.run, [sys.executable, '-c', program],
                                                 env={'PATH': os.environ['PATH'], 'PYTHONPATH': str(ROOT)},
                                                 cwd=directory, capture_output=True, text=True, timeout=10)
        self.assertEqual(completed.returncode, 0, completed.stderr)
        self.assertEqual(completed.stdout.strip(), 'api-free')


if __name__ == '__main__':
    unittest.main()
