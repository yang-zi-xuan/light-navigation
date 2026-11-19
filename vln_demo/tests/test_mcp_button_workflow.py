"""Two MCP clients, calibrated synthetic JPEGs, private Unitree IK and DDS-free arm outlet."""
import asyncio
import base64
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, patch

import numpy as np
from mcp import Client
from PIL import Image, ImageDraw

from agent_harness.arm_kinematics import ArmModel
from agent_harness.codex_mcp import create_server as navigation_server
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.inspire_dfq_control import InspireDFQController
from agent_harness.inspire_dfq_index_plan import index_tip_in_wrist
from agent_harness.inspire_dfq_mcp import create_server as hand_server
from test_arm_control import Simulator, simulator_binary, WORKSPACE
from test_inspire_dfq_control import DFQHand
from test_point_localization import SOURCE_ID, profile, reference, render

IK_PYTHON = WORKSPACE / '.runtime/unitree-arm-ik/env/bin/python'


class PanelFixture:
    """Generate camera feedback and a simulated switch from the simulator's measured joints."""
    def __init__(self, sim, hand):
        self.sim = sim
        self.hand = hand
        self.arm_model = ArmModel.load('inspire_dfq')
        self.profiles = {name: profile(name) for name in SOURCE_ID}
        self.profiles['pocket4']['gimbal'].update(zoom_source='device', up_in_navigation_reference=[0, 0, 1],
                                                 base_tilt_tolerance_deg=.25)
        self.key = self.tip() + [.008, -.008, .008]
        self.arm_writes = []

    def tip(self):
        arm = self.arm_model.arm(self.sim.state()['q'], 'left')
        offset, _ = index_tip_in_wrist('left', self.hand.data['positions'][3])
        return arm['wrist'] + arm['rotation'] @ offset

    def switch(self, label):
        return {'available': True, 'pressed': bool(label == '5' and np.linalg.norm(self.tip() - self.key) < .005),
                'device': 'simulated-panel', 'key_code': 6}

    def read(self, command, timeout_ms):
        stamp = time.time_ns()
        reference_pose = {'frame_id': 'g1_base_link', 'stamp_ns': stamp, 'stationary': True,
                          'xyz_m': [0, 0, 0], 'quaternion_wxyz': [1, 0, 0, 0]}
        if isinstance(command, dict):
            op = command['op']
            if op.startswith('arm_'):
                if op not in ('arm_state', 'arm_query'):
                    self.arm_writes.append(op)
                return self.sim.client.request(command)
            if op == 'archive_information':
                return {'ok': True}
            if op == 'lidar_state':
                return {'ok': True, 'fresh': True, 'frame_id': 'map', 'lidar_available': True,
                        'map_session_id': 'test-panel', 'pose_stamp_ns': stamp, 'navigation_reference': reference_pose,
                        'pose': {'x': 0, 'y': 0, 'yaw': 0},
                        'control': {'available': True, 'controller': 'official',
                                    'official': {'walking': True, 'arm_sdk_available': True}}}
            raise AssertionError(command)
        name = command.partition('_image')[0]
        center = self.profiles[name]['optical_center_body_m']
        rgb = Image.new('RGB', (640, 360), 'white')
        draw = ImageDraw.Draw(rgb)
        for point, radius, color in ((self.key, 12, 'red'), (self.tip(), 3, 'blue')):
            u, v = np.rint(render(point, center, np.zeros(3), 0)).astype(int)
            draw.ellipse((u-radius, v-radius, u+radius, v+radius), outline=color, width=3)
            if color == 'red':
                draw.text((u-3, v-6), '5', fill='black')
        stream = io.BytesIO()
        rgb.save(stream, format='JPEG', quality=98)
        return {'ok': True, 'fresh': True, 'stamp_ns': stamp, 'jpeg_width': 640, 'jpeg_height': 360,
                'exposure_earliest_ns': stamp-1_000_000, 'exposure_latest_ns': stamp,
                'frame_id': SOURCE_ID[name], 'jpeg_base64': base64.b64encode(stream.getvalue()).decode(),
                'robot_pose': {'available': True, 'stationary_at_capture': True, 'measured_stamp': True,
                               'offset_from_image_ms': 0, 'navigation_reference': reference_pose,
                               'map_session_id': 'test-panel', 'x': 0, 'y': 0, 'yaw': 0},
                'gimbal': {'ok': True, 'stamp_ns': stamp, 'pan_deg': 10, 'tilt_deg': -10, 'zoom_ratio': 1, 'zoom_source': 'device'}}


def image_point(content, red):
    rgb = np.asarray(Image.open(io.BytesIO(base64.b64decode(content.data))).convert('RGB'), dtype=int)
    main, other = (0, 2) if red else (2, 0)
    v, u = np.where((rgb[:, :, main] > 150) & (rgb[:, :, main] - rgb[:, :, other] > 100))
    return [float((u.min() + u.max()) / 2), float((v.min() + v.max()) / 2)]


@unittest.skipUnless(IK_PYTHON.is_file() and simulator_binary(), 'requires offline Unitree IK and built arm simulator')
class ButtonWorkflowTests(unittest.IsolatedAsyncioTestCase):
    async def test_model_presses_button_using_two_independent_mcp_servers(self):
        with tempfile.TemporaryDirectory() as directory:
            temp = Path(directory)
            ik_socket = temp / 'ik.sock'
            sim = Simulator(scale=10, end_effector='inspire_dfq')
            self.addCleanup(sim.close)
            sim.sim(q=[0., 0., 0., -1.2, .08, -.05, .9, 0., -.2, 0., .1, -.15, 0., .5, 0., 0., 0.])
            fake_hand = DFQHand()
            fake_hand.data['positions'][3] = 930
            fake_hand.data['angle_targets'][3] = 930
            panel = PanelFixture(sim, fake_hand)
            config = temp / 'profiles.json'
            config.write_text(json.dumps({'version': 1, 'profiles': panel.profiles, 'navigation_reference': reference()}))
            runtime = RobotRuntime(request=panel.read, controller='official')
            runtime.depth = SimpleNamespace(read=AsyncMock(return_value=({'ok': False, 'error': 'no_depth'}, [])))
            with patch.dict(os.environ, {'G1_ARM_IK_SOCKET': str(ik_socket), 'LONGAN_POINT_CALIBRATION': str(config)}):
                with (temp / 'ik.log').open('w+') as log:
                    worker = subprocess.Popen([str(IK_PYTHON), '-m', 'agent_harness.official_arm_ik_worker',
                        '--socket', str(ik_socket)], cwd=WORKSPACE / 'vln_demo', stdout=log, stderr=log,
                        env={**os.environ, 'PYTHONPATH': '.', 'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '1'})
                    try:
                        deadline = time.monotonic() + 25
                        while not ik_socket.exists() and worker.poll() is None and time.monotonic() < deadline:
                            await asyncio.sleep(.05)
                        log.seek(0)
                        self.assertTrue(ik_socket.exists(), log.read())
                        with InspireDFQController(left_port=str(temp / 'simulated-left'), actuate=True,
                                state_dir=directory, protocol_factory=lambda *args: fake_hand) as dfq:
                            with (patch('agent_harness.press_evidence.read_panel_switch', side_effect=panel.switch),
                                  patch('agent_harness.inspire_hand_control.serial_inventory', return_value=[])):
                                async with (Client(navigation_server(runtime), mode='legacy') as nav,
                                            Client(hand_server(dfq), mode='legacy') as hand):
                                    await self.exercise(nav.session, hand.session)
                    finally:
                        worker.terminate()
                        worker.wait(timeout=5)
            self.assertEqual(panel.arm_writes, ['arm_engage', 'arm_move', 'arm_move', 'arm_release'])

    async def exercise(self, nav, hand):
        async def call(client, name, **args):
            result = await client.call_tool(name, args)
            body = json.loads(result.content[0].text)
            self.assertTrue(body.get('ok'), (name, body))
            return body, result.content[1:]

        async def observe(sources, keyed=False):
            args = {'sources': sources}
            if keyed:
                args['press_target_label'] = '5'
            body, images = await call(nav, 'robot_observe', **args)
            return [(meta['image_id'], images[meta['image_indices'][0]]) for meta in body['observations']]

        tools = {item.name for item in (await nav.list_tools()).tools}
        self.assertTrue({'robot_arm_move', 'robot_arm_preview', 'robot_check_press', 'robot_locate_point'} <= tools)
        self.assertIn('inspire_dfq_state', {item.name for item in (await hand.list_tools()).tools})
        status, _ = await call(nav, 'robot_status', sections=['readiness'])
        self.assertTrue(status['readiness']['arm_tools_listed'])
        frames = await observe(['phone', 'pocket4'])
        views = []
        for image_id, image in frames:
            u, v = image_point(image, red=True)
            views.append({'image_id': image_id, 'u': u, 'v': v})
        key, _ = await call(nav, 'robot_locate_point', point_kind='static_target', views=views)
        dfq, _ = await call(hand, 'inspire_dfq_state', side='left')
        left = dfq['hands']['left']
        self.assertTrue(left['available'] and not left['cached'])
        side_and_angle = {'side': 'left', 'index_angle': left['positions'][3]}
        preview, _ = await call(nav, 'robot_arm_preview', **side_and_angle, target=key['position_body_m'])
        self.assertTrue(preview['reachable'])
        original = preview['current_fingertip']['xyz_m']
        (before_id, image), = await observe(['phone'], keyed=True)
        before, _ = await call(nav, 'robot_check_press', phase='before', image_id=before_id, target_label='5',
                               key_center_px=image_point(image, True), key_radius_px=11)
        press, _ = await call(nav, 'robot_arm_move', **preview['move_arguments'])
        self.assertTrue(press['arrived'])
        (press_id, image), = await observe(['phone'], keyed=True)
        evidence, _ = await call(nav, 'robot_check_press', phase='press', image_id=press_id,
                                 attempt_id=before['attempt_id'], arm_request_id=press['request_id'],
                                 key_center_px=image_point(image, True), tip_px=image_point(image, False), key_radius_px=11)
        self.assertTrue(evidence['contact_confirmed'], evidence)
        returning, _ = await call(nav, 'robot_arm_preview', **side_and_angle, target=original)
        withdraw, _ = await call(nav, 'robot_arm_move', **returning['move_arguments'])
        self.assertTrue(withdraw['arrived'])
        (after_id, _), = await observe(['phone'], keyed=True)
        evidence, _ = await call(nav, 'robot_check_press', phase='after', image_id=after_id,
                                 attempt_id=before['attempt_id'], arm_request_id=withdraw['request_id'])
        self.assertTrue(evidence['switch_release_observed'], evidence)
        released, _ = await call(nav, 'robot_arm_release', request_id='handback', reason='模拟面板已触发且撤回')
        self.assertTrue(released['released'])
