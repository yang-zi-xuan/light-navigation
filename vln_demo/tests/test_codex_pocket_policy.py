"""Each model profile offers only its selected Pocket camera."""
import asyncio
import copy
import unittest
from unittest.mock import AsyncMock, patch

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue
from test_codex_runtime import Backend


class PocketPolicyTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.sources, self.tools = catalogue('pocket4')

    def runtime(self, camera=None):
        backend = Backend()
        request = backend.request

        def rpc(payload, timeout_ms):
            if isinstance(payload, dict) and payload.get('op') == 'pocket3_control':
                backend.calls.append(copy.deepcopy(payload))
                return {'ok': True, 'success': True, 'accepted': True, 'outcome': 'accepted'}
            return request(payload, timeout_ms)

        runtime = RobotRuntime(request=rpc, **({'controller': 'custom'} if camera else {}))
        if camera:
            runtime.tools = catalogue(camera, 'custom')[1]
        return runtime, backend

    def test_catalogue_offers_pocket4_hides_pocket3_and_keeps_metric_goals(self):
        self.assertTrue({'pocket4', 'pocket4_hd', 'camera_state'} <= set(self.sources))
        self.assertFalse({'pocket3', 'pocket3_hd'} & set(self.sources))
        self.assertIn('map_fused', self.sources)
        self.assertFalse({'map_grid', 'gps'} & set(self.sources))
        self.assertNotIn('robot_goal_pixel', self.tools)
        self.assertNotIn('set_pocket3_control', self.tools)
        self.assertNotIn('robot_camera', self.tools)
        self.assertIn('set_pocket4_view', self.tools)
        for name in ('robot_set_final', 'robot_append_final', 'robot_add_waypoint'):
            schema = self.tools[name]['inputSchema']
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

    async def test_pocket3_public_calls_never_reach_the_bridge(self):
        runtime, backend = self.runtime()
        attempts = [
            ('set_pocket3_control', {'request_id': 'zoom', 'control': 'zoom_ratio', 'value': 2}),
            ('robot_camera', {'request_id': 'aim', 'pan_deg': 0, 'tilt_deg': 0, 'resolution': 'low'})]
        for source in ('pocket3', 'pocket3_hd'):
            attempts.append(('robot_observe', {'sources': [source]}))
            attempts.append(('robot_observe', {'sources': ['phone', source], 'include_state': True}))
        for name, arguments in attempts:
            with self.subTest(tool=name, arguments=arguments):
                result, images = await runtime.call(name, arguments)
                self.assertFalse(result['ok'], result)
                self.assertEqual(images, [])
        self.assertEqual(backend.calls, [])
        self.assertEqual(runtime.records, {})

    async def test_selected_pocket3_public_observation_reads_its_own_state_and_images(self):
        runtime, backend = self.runtime('pocket3')
        with patch('agent_harness.codex_runtime.ACTIVE_POCKET_CAMERA', 'pocket3'):
            result, images = await runtime.call('robot_observe', {
                'sources': ['pocket3', 'pocket3_hd', 'camera_state']})
        self.assertTrue(result['ok'], result)
        self.assertEqual([frame['source'] for frame in images], ['pocket3', 'pocket3_hd'])
        self.assertEqual([call for call in backend.calls if isinstance(call, str)],
                         ['pocket3_image', 'pocket3_image_hd', 'pocket3_state'])
        self.assertEqual([item['source'] for item in result['observations']],
                         ['pocket3', 'pocket3_hd', 'camera_state'])
        self.assertEqual(backend.motions(), [])

    async def test_selected_pocket3_public_control_dispatches_once_and_keeps_pocket4_hidden(self):
        runtime, backend = self.runtime('pocket3')
        args = {'request_id': 'zoom', 'control': 'zoom_ratio', 'value': 2}
        first, images = await runtime.call('set_pocket3_control', args)
        replay, _ = await runtime.call('set_pocket3_control', args)
        self.assertTrue(first['ok'], first)
        self.assertEqual(images, [])
        self.assertTrue(replay['replayed'], replay)
        self.assertEqual(backend.calls, [{'op': 'pocket3_control', **args}])
        for name, arguments in (
                ('set_pocket4_view', {'request_id': 'other-camera', 'pan_deg': 0}),
                ('robot_observe', {'sources': ['pocket4']})):
            result, _ = await runtime.call(name, arguments)
            self.assertFalse(result['ok'], result)
        self.assertEqual(backend.calls, [{'op': 'pocket3_control', **args}])
        await runtime.close()
        self.assertEqual(backend.calls, [{'op': 'pocket3_control', **args}])

    async def test_selected_pocket3_public_aim_returns_both_images_without_robot_motion(self):
        runtime, backend = self.runtime('pocket3')
        frames = {stream: {'jpeg_base64': backend.image} for stream in ('low', 'hd')}
        observer = AsyncMock(return_value=({'ok': True, 'resolution': 'both'}, frames))
        args = {'request_id': 'look', 'pan_deg': 30, 'tilt_deg': -10, 'resolution': 'both'}
        with patch('agent_harness.pocket3_observation.Pocket3Observer.observe', observer):
            result, images = await runtime.call('robot_camera', args)
        self.assertTrue(result['ok'], result)
        self.assertEqual([frame['source'] for frame in images], ['pocket3', 'pocket3_hd'])
        observer.assert_awaited_once()
        self.assertEqual(observer.call_args.args[0], {key: value for key, value in args.items()
                                                    if key != 'request_id'})
        self.assertEqual(backend.motions(), [])

    async def test_readiness_accepts_selected_pocket3_when_phone_has_no_frame(self):
        runtime, _ = self.runtime('pocket3')

        async def observation(source):
            available = source == 'pocket3'
            return {'ok': available}, ([{'source': source}] if available else [])

        with patch.object(runtime, 'observation', AsyncMock(side_effect=observation)) as observe, \
                patch('agent_harness.codex_runtime.ACTIVE_POCKET_CAMERA', 'pocket3'):
            result = await runtime.readiness({'control': {'controller': 'custom'}}, None, True)
        self.assertEqual([call.args[0] for call in observe.await_args_list],
                         ['phone', 'color', 'depth', 'pocket3'])
        self.assertTrue(result['frames']['pocket3']['available'])
        self.assertNotIn('手机和云台均无可用画面。', result['next_steps'])

    async def test_disabled_camera_profile_rejects_pocket4_before_bridge(self):
        runtime, backend = self.runtime()
        with patch('agent_harness.codex_tools.TOOLS', catalogue('none')[1]):
            for name, arguments in (
                ('set_pocket4_view', {'request_id': 'aim', 'pan_deg': 0}),
                ('robot_observe', {'sources': ['pocket4']}),
                ('robot_observe', {'sources': ['camera_state']})):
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
        self.assertEqual(backend.calls[0], 'pocket4_state')
        self.assertEqual(backend.calls[1]['op'], 'pocket3_control')


if __name__ == '__main__':
    unittest.main()
