"""MCP -> real ZMQ -> LidarRosBridge -> actual isolated ROS NavigationManager.

Opt in with RUN_ROS_CODEX_QUEUE_TESTS=1, source the built Foxy overlay, set
ROS_LOCALHOST_ONLY=1 and a free ROS_DOMAIN_ID in 181..190. Run with Codex's venv.
The ROS-side interpreter defaults to the workspace's Foxy bridge Python 3.8 venv.
The built C++ fusion_map_renderer runs in the same isolated domain for images.
"""
import asyncio
import base64
import json
import os
from pathlib import Path
import subprocess
import struct
import sys
import tempfile
import unittest

import zmq
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


ROOT = Path(__file__).resolve().parents[1]


def payload(result):
    return json.loads(next(item.text for item in result.content if item.type == 'text'))


@unittest.skipUnless(os.getenv('RUN_ROS_CODEX_QUEUE_TESTS') == '1',
                     'requires explicit isolated ROS/Foxy integration-test opt-in')
class ActualRosQueueTests(unittest.IsolatedAsyncioTestCase):
    async def test_mcp_queue_edits_metadata_health_and_explicit_manual_control(self):
        self.assertEqual(os.getenv('ROS_LOCALHOST_ONLY'), '1')
        self.assertIn(int(os.getenv('ROS_DOMAIN_ID', '-1')), range(181, 191))
        with tempfile.TemporaryDirectory(prefix='codex-ros-queue-') as directory:
            endpoint = 'ipc://' + str(Path(directory) / 'bridge.sock')
            env = {**os.environ, 'PYTHONPATH': str(ROOT) + os.pathsep + os.environ.get('PYTHONPATH', ''),
                   'VLN_CODEX_PYTHON': sys.executable, 'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
                   'CYCLONEDDS_URI': '<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>'
                    '<AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex>'
                    '<MaxAutoParticipantIndex>50</MaxAutoParticipantIndex><Peers><Peer address="127.0.0.1"/>'
                    '</Peers></Discovery></Domain></CycloneDDS>'}
            log_path = Path(directory) / 'fixture.log'
            with log_path.open('w') as log:
                fixture = subprocess.Popen([os.getenv('CODEX_ROS_TEST_PYTHON',
                    str(ROOT.parent / 'hiking_deploy_g1/.venv/bin/python')),
                    str(ROOT / 'tests/fixtures/codex_ros_queue_fixture.py'), '--endpoint', endpoint],
                    cwd=str(ROOT), env=env, stdout=log, stderr=subprocess.STDOUT)
                renderer = None

                def fixture_request(message):
                    socket = zmq.Context.instance().socket(zmq.REQ)
                    socket.setsockopt(zmq.LINGER, 0)
                    socket.setsockopt(zmq.SNDTIMEO, 300)
                    socket.setsockopt(zmq.RCVTIMEO, 500)
                    socket.connect(endpoint)
                    try:
                        socket.send_json(message)
                        return socket.recv_json()
                    finally:
                        socket.close(0)

                async def fixture_call(op, **arguments):
                    return await asyncio.to_thread(fixture_request, {'op': op, **arguments})

                try:
                    from ament_index_python.packages import get_package_prefix
                    renderer_path = Path(os.getenv('CODEX_ROS_TEST_RENDERER',
                        str(Path(get_package_prefix('fusion_map_renderer')) / 'lib/fusion_map_renderer/fusion_map_renderer')))
                    self.assertTrue(renderer_path.is_file(), 'build fusion_map_renderer before this isolated test')
                    renderer = subprocess.Popen([str(renderer_path)], cwd=str(ROOT), env=env,
                        stdout=log, stderr=subprocess.STDOUT)
                    deadline = asyncio.get_running_loop().time() + 10
                    while True:
                        self.assertIsNone(fixture.poll(), log_path.read_text())
                        self.assertIsNone(renderer.poll(), log_path.read_text())
                        try:
                            if (await fixture_call('fixture_status')).get('ok'):
                                break
                        except zmq.Again:
                            pass
                        self.assertLess(asyncio.get_running_loop().time(), deadline, log_path.read_text())
                        await asyncio.sleep(.05)
                    parameters = StdioServerParameters(command='bash',
                        args=[str(ROOT / 'run_codex.sh'), '--attach', endpoint], env=env, cwd=str(ROOT))
                    async with stdio_client(parameters) as (read, write):
                        async with ClientSession(read, write) as client:
                            await client.initialize()
                            listed = await client.list_tools()
                            self.assertTrue({'robot_set_final', 'robot_append_final', 'robot_add_waypoint', 'robot_remove_waypoints'}
                                            <= {tool.name for tool in listed.tools})

                            async def call(name, arguments):
                                return payload(await client.call_tool(name, arguments))

                            async def until_state(predicate):
                                deadline = asyncio.get_running_loop().time() + 8
                                while True:
                                    reply = await call('robot_status', {})
                                    if predicate(reply.get('state', {})):
                                        return reply
                                    self.assertLess(asyncio.get_running_loop().time(), deadline, reply)
                                    await asyncio.sleep(.05)

                            await until_state(lambda state: state.get('ready'))
                            deadline = asyncio.get_running_loop().time() + 8
                            while True:
                                image_result = await client.call_tool('robot_observe', {'sources': ['map_local']})
                                observed = payload(image_result)
                                info = observed['observations'][0]
                                if info.get('observation_token'):
                                    break
                                self.assertLess(asyncio.get_running_loop().time(), deadline, observed)
                                await asyncio.sleep(.1)
                            token = info['observation_token']
                            native_image = next(item for item in image_result.content if item.type == 'image')
                            png = base64.b64decode(native_image.data)
                            self.assertEqual(png[:8], b'\x89PNG\r\n\x1a\n')
                            self.assertEqual(struct.unpack('!2I', png[16:24]),
                                             (info['geometry']['width'], info['geometry']['height']))

                            async def edit(name, rid, **extra):
                                reply = await call(name, dict(request_id=rid,
                                    **({'observation_token': token} if 'u' in extra else {}),
                                    reason='isolated typed ROS queue contract', **extra))
                                self.assertTrue(reply.get('accepted'), reply)
                                return reply

                            def ids(reply):
                                return [point['waypoint_id'] for point in reply['waypoint_queue']['intermediates']]

                            final = await edit('robot_set_final', 'final-D', waypoint_id='D', x=4., y=1.,
                                               clear_intermediates=True)
                            self.assertEqual(final['waypoint_queue']['final_goal']['waypoint_id'], 'D')
                            self.assertEqual(ids(final), [])
                            await edit('robot_add_waypoint', 'add-A', waypoint_id='A', x=1.25, y=.25)
                            appended = await edit('robot_add_waypoint', 'add-B', waypoint_id='B', x=2.25, y=.25)
                            self.assertEqual(ids(appended), ['A', 'B'])
                            geometry = info['geometry']
                            left, top = geometry['plot_rect'][:2]
                            u = left + (.75-geometry['xmin'])*geometry['pixels_per_metre']
                            v = top + (geometry['ymax']-.25)*geometry['pixels_per_metre']
                            inserted = await edit('robot_add_waypoint', 'insert-X', waypoint_id='X', before_id='A', u=u, v=v)
                            self.assertEqual(ids(inserted), ['X', 'A', 'B'])
                            self.assertEqual(inserted['waypoint_queue']['active_id'], 'X')
                            self.assertAlmostEqual(inserted['target']['x'], .75)
                            self.assertAlmostEqual(inserted['target']['y'], .25)
                            replayed = await edit('robot_add_waypoint', 'insert-X', waypoint_id='X', before_id='A', u=u, v=v)
                            self.assertTrue(replayed['replayed'])
                            removed = await edit('robot_remove_waypoints', 'delete-B', ids=['B'])
                            self.assertEqual(ids(removed), ['X', 'A'])
                            queried = await call('robot_query', {'request_id': 'delete-B'})
                            self.assertTrue(queried['found'], queried)
                            self.assertFalse(queried['command_outcome_unknown'])
                            removed = await edit('robot_remove_waypoints', 'delete-X', ids=['X'])
                            self.assertEqual(removed['waypoint_queue']['active_id'], 'A')
                            await until_state(lambda state: (state.get('active_goal') or {}).get('x') == 1.25)
                            await edit('robot_add_waypoint', 'add-C', waypoint_id='C', x=3.25, y=.25)
                            active_before = await call('robot_query', {'request_id': 'add-A'})
                            before = await fixture_call('fixture_status')
                            kept = await edit('robot_set_final', 'preserve-Z', waypoint_id='Z', x=5., y=1.,
                                              clear_intermediates=False)
                            self.assertEqual(ids(kept), ['A', 'C'])
                            self.assertEqual(kept['waypoint_queue']['active_id'], 'A')
                            self.assertEqual(kept['waypoint_queue']['final_goal']['waypoint_id'], 'Z')
                            active_after = await call('robot_query', {'request_id': 'add-A'})
                            self.assertEqual(active_after['generation'], active_before['generation'])
                            self.assertEqual(active_after['status'], 'tracking')
                            await until_state(lambda state:
                                (state.get('waypoint_queue', {}).get('final_goal') or {}).get('waypoint_id') == 'Z')
                            after = await fixture_call('fixture_status')
                            self.assertEqual(after['goal_count'], before['goal_count'],
                                             'preserving intermediates republished active motion')
                            self.assertEqual(after['last_goal']['goal_id'], before['last_goal']['goal_id'])
                            old_final = await call('robot_query', {'request_id': 'final-D'})
                            self.assertEqual(old_final['status'], 'superseded')
                            new_final = await call('robot_query', {'request_id': 'preserve-Z'})
                            self.assertEqual(new_final['status'], 'queued')
                            self.assertTrue(new_final['found'])
                            replayed = await edit('robot_set_final', 'preserve-Z', waypoint_id='Z', x=5., y=1.,
                                                 clear_intermediates=False)
                            self.assertTrue(replayed['replayed'])
                            conflict = await call('robot_set_final', dict(request_id='preserve-Z',
                                observation_token=token, reason='isolated typed ROS queue contract',
                                waypoint_id='Z', x=5., y=1., clear_intermediates=True))
                            self.assertEqual(conflict['error'], 'request_id_conflict')
                            self.assertTrue((await fixture_call('fixture_reached'))['ok'])
                            await until_state(lambda state: (state.get('active_goal') or {}).get('x') == 3.25)
                            self.assertTrue((await fixture_call('fixture_reached'))['ok'])
                            await until_state(lambda state: (state.get('active_goal') or {}).get('x') == 5.)
                            removed_route = await edit('robot_add_waypoint', 'add-E', waypoint_id='E', x=3.75, y=.25)
                            await until_state(lambda state: (state.get('active_goal') or {}).get('x') == 3.75)
                            replaced = await edit('robot_set_final', 'final-W', waypoint_id='W', x=6., y=1.,
                                                  clear_intermediates=True)
                            self.assertEqual(ids(replaced), [])
                            self.assertEqual(replaced['waypoint_queue']['active_id'], 'W')
                            self.assertEqual(replaced['waypoint_queue']['final_goal']['waypoint_id'], 'W')
                            self.assertEqual((await call('robot_query', {'request_id': 'add-E'}))['status'], 'superseded')
                            self.assertEqual((await call('robot_query', {'request_id': 'preserve-Z'}))['status'], 'superseded')
                            await until_state(lambda state: (state.get('active_goal') or {}).get('x') == 6.)
                            late = await fixture_call('fixture_reached', goal_id=removed_route['command_id'])
                            self.assertTrue(late['ok'])
                            current = await until_state(lambda state:
                                state.get('observation_stamp_ns', 0) >= late['stamp_ns'] + 80000000)
                            self.assertEqual(current['state']['waypoint_queue']['active_id'], 'W')
                            # One typed request extends a live final without
                            # cancelling or publishing that active point again.
                            active_before = await call('robot_query', {'request_id': 'final-W'})
                            before = await fixture_call('fixture_status')
                            extended = await edit('robot_append_final', 'append-Y', waypoint_id='Y', x=7., y=1.)
                            self.assertEqual(ids(extended), ['W'])
                            self.assertEqual(extended['waypoint_queue']['active_id'], 'W')
                            self.assertEqual(extended['waypoint_queue']['final_goal']['waypoint_id'], 'Y')
                            self.assertEqual(extended['waypoint_queue']['intermediates'][0]['goal_id'], replaced['command_id'])
                            await until_state(lambda state:
                                (state.get('waypoint_queue', {}).get('final_goal') or {}).get('waypoint_id') == 'Y')
                            active_after = await call('robot_query', {'request_id': 'final-W'})
                            self.assertEqual(active_after['generation'], active_before['generation'])
                            self.assertEqual(active_after['status'], 'tracking')
                            after = await fixture_call('fixture_status')
                            self.assertEqual(after['goal_count'], before['goal_count'], 'append republished the current final')
                            self.assertEqual(after['last_goal'], before['last_goal'])
                            replayed = await edit('robot_append_final', 'append-Y', waypoint_id='Y', x=7., y=1.)
                            self.assertTrue(replayed['replayed'])
                            self.assertEqual(ids(replayed), ['W'])
                            self.assertEqual((await fixture_call('fixture_status'))['goal_count'], before['goal_count'])
                            self.assertTrue((await fixture_call('fixture_reached'))['ok'])
                            await until_state(lambda state: (state.get('active_goal') or {}).get('x') == 7.)
                            self.assertEqual((await call('robot_query', {'request_id': 'final-W'}))['status'], 'reached')
                            self.assertEqual((await call('robot_query', {'request_id': 'append-Y'}))['status'], 'tracking')
                            stopped = await call('robot_stop', {'reason': 'isolated queue stop'})
                            self.assertTrue(stopped['ok'], stopped)
                            state = await until_state(lambda state: state.get('ready') and
                                not state.get('waypoint_queue', {}).get('has_final', True))
                            # A stop does not invalidate this original map image geometry.
                            await fixture_call('fixture_metadata')
                            await until_state(lambda state: state.get('control_epoch', 0) > 71)
                            await edit('robot_set_final', 'after-stop', waypoint_id='F', u=u, v=v,
                                       clear_intermediates=True)
                            await fixture_call('fixture_drop_observers')
                            await until_state(lambda state: not state.get('health', {}).get('map', True))
                            await edit('robot_add_waypoint', 'without-health', waypoint_id='health-free', x=2., y=1.)
                            await fixture_call('fixture_manual')
                            state = await until_state(lambda state: state.get('manual_latched'))
                            self.assertFalse(state['state']['waypoint_queue']['has_final'])
                            rejected = await call('robot_add_waypoint', dict(request_id='old-epoch',
                                observation_token=token, reason='actual handheld takeover must reject',
                                waypoint_id='late', x=1., y=1.))
                            self.assertFalse(rejected['accepted'], rejected)
                            self.assertEqual(rejected['error'], 'manual_takeover')
                            stopped = await call('robot_stop', {'reason': 'isolated test finished'})
                            self.assertTrue(stopped['ok'], stopped)
                    evidence = await fixture_call('fixture_status')
                    self.assertFalse(evidence['sdk_started'])
                    self.assertFalse(evidence['sensor_started'])
                    self.assertGreaterEqual(evidence['goal_count'], 6)
                finally:
                    if renderer is not None:
                        renderer.terminate()
                        try:
                            renderer.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            renderer.kill()
                            renderer.wait(timeout=3)
                    fixture.terminate()
                    try:
                        fixture.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        fixture.kill()
                        fixture.wait(timeout=3)
                self.assertEqual(fixture.returncode, 0, log_path.read_text())


if __name__ == '__main__':
    unittest.main()
