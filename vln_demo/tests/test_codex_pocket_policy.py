"""Models use Pocket 3 through the native catalogue; Pocket 4 stays internal."""
import asyncio
import copy
import unittest
from unittest.mock import AsyncMock, patch

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import SOURCES, TOOLS
from test_codex_runtime import Backend


class PocketPolicyTests(unittest.IsolatedAsyncioTestCase):
    def runtime(self):
        backend = Backend()
        request = backend.request

        def rpc(payload, timeout_ms):
            if isinstance(payload, dict) and payload.get('op') == 'pocket3_control':
                backend.calls.append(copy.deepcopy(payload))
                return {'ok': True, 'success': True, 'accepted': True, 'outcome': 'accepted'}
            return request(payload, timeout_ms)

        return RobotRuntime(request=rpc), backend

    def test_catalogue_offers_pocket3_hides_pocket4_and_keeps_metric_goals(self):
        self.assertTrue({'pocket3', 'pocket3_hd', 'camera_state'} <= set(SOURCES))
        self.assertFalse({'pocket4', 'pocket4_hd'} & set(SOURCES))
        self.assertIn('map_fused', SOURCES)
        self.assertFalse({'map_grid', 'gps'} & set(SOURCES))
        self.assertNotIn('robot_goal_pixel', TOOLS)
        self.assertIn('set_pocket3_control', TOOLS)
        self.assertIn('robot_camera', TOOLS)
        self.assertNotIn('set_pocket4_view', TOOLS)
        for name in ('robot_set_final', 'robot_append_final', 'robot_add_waypoint'):
            schema = TOOLS[name]['inputSchema']
            self.assertTrue({'x', 'y'} <= set(schema['required']))
            self.assertFalse({'u', 'v'} & set(schema['properties']))

    async def test_each_control_dispatches_once_and_conflicting_reuse_is_rejected(self):
        runtime, backend = self.runtime()
        for control, value in [('pan_deg', 30), ('tilt_deg', -10), ('zoom_ratio', 2.5), ('zoom_raw', 250)]:
            args = {'request_id': control, 'control': control, 'value': value}
            result, images = await runtime.camera(args, 'set_pocket3_control')
            replay, _ = await runtime.camera(args, 'set_pocket3_control')
            conflict, _ = await runtime.camera({**args, 'value': value + 1}, 'set_pocket3_control')
            self.assertTrue(result['ok'], result)
            self.assertEqual(images, [])
            self.assertTrue(replay['replayed'])
            self.assertEqual(conflict['error'], 'request_id_conflict')
        self.assertEqual(len(backend.calls), 4)
        self.assertTrue(all(call['op'] == 'pocket3_control' for call in backend.calls))
        await runtime.close()
        self.assertEqual(len(backend.calls), 4, 'Camera-only calls must not create motion to cancel')

    async def test_model_pocket3_calls_reach_the_bridge(self):
        runtime, backend = self.runtime()
        control, _ = await runtime.call('set_pocket3_control', {'request_id': 'zoom', 'control': 'zoom_ratio', 'value': 2})
        self.assertTrue(control['ok'], control)
        self.assertEqual(backend.calls[-1], {'op': 'pocket3_control', 'control': 'zoom_ratio', 'value': 2, 'request_id': 'zoom'})
        observed, images = await runtime.call('robot_observe', {'sources': ['pocket3', 'camera_state']})
        self.assertEqual([item['source'] for item in observed['observations']], ['pocket3', 'camera_state'])
        self.assertEqual([image['source'] for image in images], ['pocket3'])
        self.assertIn('pocket3_image', backend.calls)
        self.assertIn('pocket3_state', backend.calls)
        frames = {'low': {'jpeg_base64': backend.image}}
        with patch('agent_harness.pocket3_observation.Pocket3Observer.observe',
                   AsyncMock(return_value=({'ok': True, 'resolution': 'low'}, frames))):
            aimed, aimed_images = await runtime.call('robot_camera', {'request_id': 'aim', 'pan_deg': -20,
                                                                      'tilt_deg': 5, 'resolution': 'low'})
        self.assertTrue(aimed['ok'], aimed)
        self.assertEqual([image['source'] for image in aimed_images], ['pocket3'])

    async def test_pocket4_model_calls_never_reach_bridge(self):
        runtime, backend = self.runtime()
        attempts = [('set_pocket4_view', {'request_id': 'aim', 'pan_deg': 0})]
        for source in ('pocket4', 'pocket4_hd'):
            attempts.append(('robot_observe', {'sources': [source]}))
            attempts.append(('robot_observe', {'sources': ['phone', source], 'include_state': True}))
        for name, arguments in attempts:
            with self.subTest(tool=name, arguments=arguments):
                result, images = await runtime.call(name, arguments)
                self.assertFalse(result['ok'], result)
                self.assertEqual(images, [])
        self.assertEqual(backend.calls, [])
        self.assertEqual(runtime.records, {})

    async def test_unknown_control_is_persisted_and_replay_does_not_send_again(self):
        runtime, backend = self.runtime()
        runtime.rpc = AsyncMock(return_value={'ok': False, 'transport_unknown': True,
                                               'error': 'bridge_unavailable'})
        args = {'request_id': 'uncertain', 'control': 'pan_deg', 'value': 20}
        first, _ = await runtime.camera(args, 'set_pocket3_control')
        restored = RobotRuntime(request=backend.request, saved=runtime.export())
        replay, _ = await restored.camera(args, 'set_pocket3_control')
        self.assertFalse(first['ok'])
        self.assertTrue(replay['replayed'])
        self.assertTrue(replay['transport_unknown'])
        queried = await restored.query('uncertain')
        self.assertEqual(queried, first)
        self.assertNotIn('hint', queried)
        runtime.rpc.assert_awaited_once()
        self.assertEqual(backend.calls, [])

    async def test_internal_aim_returns_both_images_without_rereading(self):
        runtime, backend = self.runtime()
        heading = {'body_bearing_deg': -30.0, 'map_yaw_deg': 60.0}
        frames = {stream: {'jpeg_base64': backend.image, 'view_heading': heading,
                           'robot_pose': {'available': True, 'x': 1.0}} for stream in ('low', 'hd')}
        observer = AsyncMock(return_value=({'ok': True, 'resolution': 'both'}, frames))
        args = {'request_id': 'look', 'pan_deg': 0, 'tilt_deg': 0, 'resolution': 'both'}
        with patch('agent_harness.pocket3_observation.Pocket3Observer.observe', observer):
            result, images = await runtime.camera(args)
            replay, duplicate_images = await runtime.camera(args)
        self.assertTrue(result['ok'], result)
        self.assertEqual(result['view_heading'], heading, 'the receipt says which way the picture looked')
        self.assertEqual(result['robot_pose']['x'], 1.0)
        self.assertTrue(replay['replayed'])
        self.assertEqual(duplicate_images, [])
        self.assertEqual([frame['source'] for frame in images], ['pocket3', 'pocket3_hd'])
        self.assertEqual(backend.calls, [])
        observer.assert_awaited_once()

    async def test_state_read_and_control_wait_for_in_progress_aim(self):
        runtime, backend = self.runtime()
        entered, release = asyncio.Event(), asyncio.Event()

        async def aim(*args, **kwargs):
            entered.set()
            await release.wait()
            return {'ok': True}, {}

        with patch('agent_harness.pocket3_observation.Pocket3Observer.observe', side_effect=aim):
            aim_task = asyncio.create_task(runtime.camera({
                'request_id': 'aim', 'pan_deg': 0, 'tilt_deg': 0, 'resolution': 'low'}))
            await entered.wait()
            state_task = asyncio.create_task(runtime.observation('camera_state'))
            control_task = asyncio.create_task(runtime.camera({
                'request_id': 'zoom', 'control': 'zoom_ratio', 'value': 2}, 'set_pocket3_control'))
            await asyncio.sleep(0)
            self.assertEqual(backend.calls, [])
            release.set()
            await asyncio.gather(aim_task, state_task, control_task)
        self.assertEqual(backend.calls[0], 'pocket3_state')
        self.assertEqual(backend.calls[1]['op'], 'pocket3_control')


if __name__ == '__main__':
    unittest.main()
