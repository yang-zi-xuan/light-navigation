"""Model-facing task readiness with read-only bridge fixtures and no hardware."""
import copy
import os
from pathlib import Path
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.model_projection import compact_codex_result


class TaskReadinessTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.calibration = Path(directory.name) / 'calibration.json'
        env = patch.dict(os.environ, {'LONGAN_POINT_CALIBRATION': str(self.calibration)})
        env.start()
        self.addCleanup(env.stop)
        camera = patch('agent_harness.codex_runtime.ACTIVE_POCKET_CAMERA', 'pocket4')
        camera.start()
        self.addCleanup(camera.stop)
        ik = patch('agent_harness.official_arm_ik.request_health', return_value=True)
        self.probe_ik = ik.start()
        self.addCleanup(ik.stop)

        self.state = {'ok': True, 'fresh': True, 'ready': True, 'lidar_available': True,
                      'map_session_id': 'map-1', 'control': {'available': True, 'controller': 'official',
                      'official': {'walking': True, 'arm_sdk_available': True}}}
        self.arm = {'state': 'released', 'engaged': False, 'q': [0.] * 17, 'joint_state_age_s': .01,
                    'end_effector': 'inspire_dfq', 'controller': {'arm_sdk_available': True, 'walking': True}}
        self.frames = {'phone_image': {'ok': True, 'fresh': True, 'age_ms': 15, 'jpeg_base64': 'eA=='},
                       'realsense_color': {'ok': True, 'fresh': True, 'age_ms': 10, 'jpeg_base64': 'eA=='},
                       'pocket4_image': {'ok': True, 'fresh': True, 'age_ms': 12, 'jpeg_base64': 'eA=='}}
        self.calls = []
        self.runtime = RobotRuntime(request=self.read, controller='official')
        self.runtime.depth = SimpleNamespace(read=AsyncMock(return_value=(
            {'ok': True, 'fresh': True, 'age_ms': 10}, [{'data': 'eA=='}])))

    def read(self, request, timeout_ms):
        operation = request if isinstance(request, str) else request['op']
        self.calls.append(operation)
        if operation == 'lidar_state':
            return copy.deepcopy(self.state)
        if operation == 'arm_state':
            if self.arm is None:
                return {'ok': False, 'error': 'arm_outlet_unavailable'}
            return {'ok': True, 'arm': copy.deepcopy(self.arm)}
        return copy.deepcopy(self.frames[operation])

    async def readiness(self):
        self.calls.clear()
        result, images = await self.runtime.call('robot_status', {'sections': ['readiness']})
        shown = compact_codex_result('robot_status', result)
        self.assertEqual(images, [])
        self.assertEqual(set(self.calls), {'lidar_state', 'arm_state', 'phone_image', 'realsense_color', 'pocket4_image'})
        self.assertFalse(self.runtime.records or self.runtime.dispatched or self.runtime.arm_engaged)
        return shown['readiness']

    async def test_normal_profile_shows_fresh_frames_and_does_not_claim_calibration_validated(self):
        # File presence alone does not qualify a particular image/mount pair.
        self.calibration.write_text('{}')
        ready = await self.readiness()
        self.assertTrue(ready['ordinary_velocity_available'] and ready['lidar_available'])
        self.assertEqual(ready['tools_loaded_for'], 'official')
        self.assertTrue(ready['arm_tools_listed'])
        self.assertTrue(ready['arm_sdk_available'])
        self.assertEqual(ready['arm_state'], 'released')
        self.assertTrue(ready['official_ik_available'])
        self.assertIn('inspire_dfq_state', ready['dfq_check'])
        self.assertEqual(ready['camera_calibration'], 'file_present_verify_at_localization')
        self.assertTrue(all(ready['frames'][s]['available'] for s in ('phone', 'pocket4', 'color', 'depth')))
        self.assertFalse(ready['next_steps'])

    async def test_base_reservation_differs_from_operator_pause_or_manual_takeover(self):
        self.calibration.write_text('{}')
        self.state['control'].update(available=False, reason='paused')
        self.arm['controller']['arm_regular_reserved'] = True
        reserved = await self.readiness()
        self.assertFalse(reserved['ordinary_velocity_available'])
        self.assertFalse(any('恢复' in step for step in reserved['next_steps']))
        for flag in ('operator_paused', 'manual_latched', 'remote_active'):
            with self.subTest(flag=flag), patch.dict(self.state, {flag: True}):
                stopped = await self.readiness()
                self.assertTrue(any('恢复' in step for step in stopped['next_steps']))

    async def test_missing_bridge_profile_and_arm_outlet_report_the_unavailable_parts(self):
        self.arm = None
        self.state = {'ok': False, 'error': 'bridge_unavailable'}
        ready = await self.readiness()
        self.assertIsNone(ready['reported_controller'])
        self.assertFalse(ready['ordinary_velocity_available'])
        self.assertFalse(ready['lidar_available'])
        self.assertEqual(ready['arm_state'], 'unavailable')
        self.assertEqual(ready['arm_reason'], 'arm_outlet_unavailable')
        self.assertTrue(ready['next_steps'])

    async def test_old_capture_and_independently_missing_arm_outlet(self):
        self.arm = None
        self.frames['phone_image']['stamp_ns'] = time.time_ns() - 8_000_000_000
        ready = await self.readiness()
        self.assertIsNone(ready['arm_sdk_available'])
        self.assertTrue(ready['control_arm_sdk_available'])
        self.assertFalse(ready['frames']['phone']['available'])
        self.assertEqual(ready['frames']['phone']['error'], 'camera_capture_timestamp_stale')

    async def test_missing_ik_service_even_with_arm_outlet_and_live_camera(self):
        from agent_harness.arm_plan import ArmPlanError
        self.probe_ik.side_effect = ArmPlanError('official_ik_unavailable')
        ready = await self.readiness()
        self.assertTrue(ready['arm_sdk_available'])
        self.assertFalse(ready['official_ik_available'])
        self.assertEqual(ready['official_ik_reason'], 'official_ik_unavailable')

    async def test_outlet_stale_feedback_and_arm_fault_are_visible_even_with_the_tools_loaded(self):
        self.calibration.write_text('{}')
        self.state['control'].update(available=False, reason='actuator_bridge_stale')
        self.state['control']['official'].update(walking=False, arm_sdk_available=False)
        self.arm['controller'].update(walking=False, arm_sdk_available=False)
        self.arm.update(joint_state_age_s=2, fault='joint_state_stale')
        ready = await self.readiness()
        self.assertTrue(ready['arm_tools_listed'])
        self.assertFalse(ready['ordinary_velocity_available'] or ready['arm_sdk_available'])
        self.assertEqual(ready['arm_reason'], 'joint_state_stale')
        self.assertEqual(ready['control_reason'], 'actuator_bridge_stale')
        self.assertTrue(ready['next_steps'])

    async def test_missing_calibration_and_stale_or_absent_images_are_distinguishable(self):
        self.frames['phone_image'].update(age_ms=4000, fresh=False)
        self.frames['pocket4_image'] = {'ok': False, 'error': 'camera_offline'}
        self.frames['realsense_color'] = {'ok': False, 'error': 'color_offline'}
        self.runtime.depth.read.return_value = ({'ok': False, 'fresh': False, 'error': 'no_depth_frame'}, [])
        ready = await self.readiness()
        self.assertEqual(ready['camera_calibration'], 'missing')
        self.assertFalse(any(f['available'] for f in ready['frames'].values()))
        self.assertFalse(ready['frames']['phone']['fresh'])
        self.assertEqual(ready['frames']['pocket4']['error'], 'camera_offline')
        self.assertEqual(ready['frames']['depth']['error'], 'no_depth_frame')
        self.assertTrue(any('标定' in step for step in ready['next_steps']))
        self.assertTrue(any('画面' in step for step in ready['next_steps']))
