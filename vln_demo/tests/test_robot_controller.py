"""The model-facing side follows the controller the operator started; no hardware."""
import importlib.util
import json
import os
from pathlib import Path
import re
import tempfile
import unittest
from unittest.mock import patch

from agent_harness import robot_controller
from agent_harness.codex_runtime import RobotRuntime
from agent_harness.codex_tools import catalogue
from agent_harness.motion_plan import CALIBRATIONS, UNMEASURED_WARNING, plan_move
from agent_harness.navigation_manual import (KNOWN_TAGS, filter_manual, read_manual, read_manual_source,
                                             section, tool_description)
from test_codex_runtime import Backend

WORKSPACE = Path(__file__).resolve().parents[2]


def encoder_scales(name):
    """The encoder block of an outlet parameter file, read without a YAML library."""
    text = (WORKSPACE / 'lidar_navigation/src/g1_navigation/navigation_bridge/config' / name).read_text(encoding='utf-8')
    block = re.search(r'^    encoder:\n((?:      .*\n|\s*#.*\n)+)', text, re.MULTILINE)[1]
    return {key: float(value) for key, value in re.findall(r'^      ([a-z_]+): ([0-9.]+)', block, re.MULTILINE)}


class SelectionTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='robot_controller_test_')
        self.addCleanup(self.temporary.cleanup)
        self.path = Path(self.temporary.name) / 'controller.json'

    def record(self, **changes):
        value = {'controller': 'official', 'end_effector': 'dex3', 'actuate': True, 'owner_pid': os.getpid(),
                 'owner_start_time': robot_controller._process_start_time(os.getpid(), '/proc')}
        value.update(changes)
        self.path.write_text(json.dumps(value), encoding='utf-8')

    def test_without_a_start_entry_record_the_custom_controller_is_selected(self):
        self.assertEqual(robot_controller.active_selection({}),
                         {'controller': 'custom', 'end_effector': 'rubber_hand', 'source': 'default'})
        missing = {'LONGAN_CONTROLLER_FILE': str(self.path)}
        self.assertEqual(robot_controller.active_selection(missing)['source'], 'default')
        self.path.write_text('{not json')
        self.assertEqual(robot_controller.active_controller(missing), 'custom')

    def test_the_start_entry_record_selects_controller_and_end_effector(self):
        self.record()
        environ = {'LONGAN_CONTROLLER_FILE': str(self.path)}
        self.assertEqual(robot_controller.active_selection(environ),
                         {'controller': 'official', 'end_effector': 'dex3', 'source': 'start_entry'})
        self.assertEqual(robot_controller.features(environ=environ), ('official', 'arm'))

    def test_a_record_whose_owner_is_gone_is_ignored(self):
        self.record(owner_start_time=1)                      # PID reused since the record was written
        environ = {'LONGAN_CONTROLLER_FILE': str(self.path)}
        self.assertEqual(robot_controller.active_controller(environ), 'custom')
        self.record(owner_pid=2 ** 22 + 12345)               # no such process
        self.assertEqual(robot_controller.active_controller(environ), 'custom')
        self.record(controller='vendor')
        self.assertEqual(robot_controller.active_controller(environ), 'custom')

    def test_environment_overrides_the_record(self):
        self.record()
        environ = {'LONGAN_CONTROLLER_FILE': str(self.path), 'LONGAN_CONTROLLER': 'CUSTOM'}
        self.assertEqual(robot_controller.active_selection(environ),
                         {'controller': 'custom', 'end_effector': 'dex3', 'source': 'environment'})
        self.assertEqual(robot_controller.active_end_effector({'LONGAN_END_EFFECTOR': 'dex3'}), 'dex3')
        for name, value in (('LONGAN_CONTROLLER', 'vendor'), ('LONGAN_END_EFFECTOR', 'gripper')):
            with self.subTest(name=name), self.assertRaises(ValueError):
                robot_controller.active_selection({name: value})

    def test_arm_tools_belong_to_the_official_controller_and_can_be_withheld(self):
        self.assertEqual(robot_controller.features('custom', {}), ('custom',))
        self.assertEqual(robot_controller.features('official', {}), ('official', 'arm'))
        self.assertEqual(robot_controller.features('official', {'LONGAN_ARM': '0'}), ('official',))
        self.assertFalse(robot_controller.arm_enabled('custom', {'LONGAN_ARM': '1'}))
        with self.assertRaises(ValueError):
            robot_controller.features('vendor', {})

    def test_reader_accepts_what_the_start_entry_writes(self):
        spec = importlib.util.spec_from_file_location(
            'controller_selection', WORKSPACE / 'lidar_navigation/scripts/controller_selection.py')
        writer = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(writer)
        root = Path(self.temporary.name) / 'lidar_navigation'
        writer.write(root, 'official', 'dex3', True, owner_pid=os.getpid())
        recorded = robot_controller.read_selection(writer.selection_path(root))
        self.assertEqual((recorded['controller'], recorded['end_effector']), ('official', 'dex3'))

    def test_inspire_dfq_is_selected_from_environment_and_start_record(self):
        self.assertEqual(robot_controller.active_end_effector({'LONGAN_END_EFFECTOR': 'inspire_dfq'}),
                         'inspire_dfq')
        self.record(end_effector='inspire_dfq')
        selection = robot_controller.active_selection({'LONGAN_CONTROLLER_FILE': str(self.path)})
        self.assertEqual((selection['controller'], selection['end_effector']), ('official', 'inspire_dfq'))
        self.assertEqual(robot_controller.active_end_effector({}), 'rubber_hand')


class CalibrationTests(unittest.TestCase):
    def test_each_table_matches_the_outlet_parameters_of_its_controller(self):
        for controller, name in (('custom', 'navigation_bridge.yaml'), ('official', 'navigation_bridge_official.yaml')):
            with self.subTest(controller=controller):
                table, encoder = CALIBRATIONS[controller], encoder_scales(name)
                self.assertEqual(table['deadband'], encoder['deadband'])
                self.assertEqual(table['max']['forward_m_s'], encoder['forward_speed_mps'])
                self.assertEqual(table['max']['backward_m_s'], encoder['backward_speed_mps'])
                self.assertEqual(table['max']['lateral_m_s'], encoder['lateral_speed_mps'])
                self.assertAlmostEqual(table['max']['turn_deg_s'] * 3.141592653589793 / 180,
                                       encoder['yaw_speed_rad_s'], places=9)
                for axis, limit in table['default'].items():
                    self.assertLessEqual(limit, table['max'][axis])

    def test_custom_planning_is_the_default_and_carries_no_calibration_warning(self):
        self.assertEqual(plan_move([{'forward_m': 1.0}, {'turn_deg': 40}]),
                         plan_move([{'forward_m': 1.0}, {'turn_deg': 40}], 'custom'))
        plan, _ = plan_move([{'forward_m': 1.0}])
        self.assertEqual(plan['warnings'], [])
        self.assertEqual(plan['calibration']['controller'], 'custom')

    def test_official_stick_is_linear_in_velocity_and_bounded_by_its_own_limits(self):
        plan, wire = plan_move([{'forward_m': 0.6, 'speed_m_s': 0.3}, {'left_m': 0.3}, {'turn_deg': -45}], 'official')
        self.assertAlmostEqual(wire[0]['ly'], 0.5, places=4)          # 0.3 of a 0.6 m/s scale, no deadband
        self.assertAlmostEqual(wire[0]['duration_s'], 2.0, places=3)  # no startup lag is assumed yet
        self.assertAlmostEqual(wire[1]['lx'], -1.0, places=4)         # left at the lateral limit
        self.assertAlmostEqual(wire[2]['rx'], 1.0, places=4)          # right turn at the turn limit
        self.assertEqual(plan['calibration']['controller'], 'official')
        self.assertIsNone(plan['calibration']['measured'])
        self.assertIn(UNMEASURED_WARNING, plan['warnings'])
        fast, fast_wire = plan_move([{'forward_m': 1.2, 'speed_m_s': 1.0}], 'official')
        self.assertIn('segment 1: speed_limited', fast['warnings'])
        self.assertAlmostEqual(fast['segments'][0]['speed']['forward_m_s'], 0.6, places=3)
        self.assertAlmostEqual(fast_wire[0]['ly'], 1.0, places=4)

    def test_schema_limits_follow_the_controller(self):
        def segment(controller):
            return catalogue('pocket4', controller)[1]['robot_move']['inputSchema']['properties']['segments']['items']
        custom, official = segment('custom')['properties'], segment('official')['properties']
        self.assertEqual((custom['speed_m_s']['maximum'], custom['turn_speed_deg_s']['maximum']), (1.0, 90))
        self.assertEqual((official['speed_m_s']['maximum'], official['turn_speed_deg_s']['maximum']), (0.6, 46))
        self.assertIn('前进 1.0、后退 0.6、横移 0.5', custom['speed_m_s']['description'])
        self.assertIn('前进 0.6、后退 0.4、横移 0.3', official['speed_m_s']['description'])
        with self.assertRaises(ValueError):
            catalogue('pocket4', 'vendor')


class ManualTagTests(unittest.TestCase):
    def test_each_controller_reads_only_its_own_walking_facts(self):
        custom, official = read_manual('pocket4', 'custom'), read_manual('pocket4', 'official')
        for text in ('用于楼梯、坡道、精确对正', '每秒约走 1 米', '一次走完到下一处能停的地方', '转向约 90°/s'):
            self.assertIn(text, custom)
            self.assertNotIn(text, official)
        for text in ('楼梯和坡道没有验证过', '每秒约走 0.5 米', '上限见参数说明'):
            self.assertIn(text, official)
            self.assertNotIn(text, custom)
        sonic = read_manual('pocket4', 'sonic')
        for manual in (custom, official, sonic):
            self.assertIn('雷达负责规划、避障和跟踪', manual)
            self.assertNotIn('双臂仅在官方运控下可用', manual)
        self.assertIn('sonic_palm', sonic)
        self.assertIn('inspire_dfq_move_axis', sonic)
        self.assertIn('manual_takeover', sonic)
        self.assertNotIn('robot_arm_step', sonic)

    def test_tags_never_reach_the_model_and_the_handoff_holds_every_variant(self):
        source = read_manual_source()
        for tag in ('pocket4', 'custom', 'official'):
            self.assertIn('<!--%s-->' % tag, source)
        for camera in ('pocket4', 'none'):
            for controller in ('custom', 'official'):
                with self.subTest(camera=camera, controller=controller):
                    manual = read_manual(camera, controller)
                    self.assertNotIn('<!--', manual)
                    self.assertEqual(filter_manual(source, camera, controller), manual)
                    # Every tool offered to this configuration has its row.
                    _, tools = catalogue(camera, controller)
                    for name, definition in tools.items():
                        self.assertEqual(definition['description'], tool_description(name, camera, controller))
                        self.assertNotIn('|', definition['description'])
        self.assertNotIn('Pocket', read_manual('none', 'official'))
        self.assertEqual(section('雷达图说明', 'pocket4', 'official'), section('雷达图说明', 'pocket4', 'custom'))

    def test_motion_limits_and_arm_status_are_selected_per_controller(self):
        custom, official = catalogue('pocket4', 'custom')[1], catalogue('pocket4', 'official')[1]
        self.assertEqual(set(official) - set(custom), {
            'robot_arm_move', 'robot_arm_step', 'robot_arm_release'})
        self.assertFalse(set(custom) - set(official))
        for name in custom:
            if name not in ('robot_move', 'robot_relative_goal', 'robot_status'):
                self.assertEqual(custom[name], official[name], name)
        for tools in (custom, official):
            relative = tools['robot_relative_goal']['inputSchema']['properties']['speed_m_s']
            direct = tools['robot_move']['inputSchema']['properties']['segments']['items']['properties']['speed_m_s']
            self.assertEqual(relative['maximum'], direct['maximum'])
        # The status has the same row; only the official controller can be asked for the arm parts.
        self.assertEqual(custom['robot_status']['description'], official['robot_status']['description'])
        parts = lambda tools: tools['robot_status']['inputSchema']['properties']['sections']
        self.assertEqual([name for name in parts(official)['items']['enum'] if name not in parts(custom)['items']['enum']],
                         ['arm', 'arm_joints'])
        self.assertEqual([name for name in parts(official)['items']['enum'] if not name.startswith('arm')],
                         parts(custom)['items']['enum'])
        self.assertNotIn('arm', parts(custom)['description'])
        self.assertIn('`arm_joints`', parts(official)['description'])
        self.assertNotIn('台阶', official['robot_move']['description'])
        self.assertIn('官方运控离开行走状态', official['robot_move']['description'])

    def test_an_unknown_tag_is_an_error_not_silently_shown_or_hidden(self):
        self.assertEqual(KNOWN_TAGS, {'pocket3', 'pocket4', 'custom', 'official', 'arm', 'sonic', 'sonic_arm'})
        with self.assertRaises(ValueError):
            filter_manual('## 标题\n一行 <!--offical-->\n', 'pocket4', 'custom')
        text = '## A\nkept\nonly official <!--official-->\n## B <!--arm-->\nhidden\n## C\nlast <!--custom-->\n'
        self.assertEqual(filter_manual(text, 'none', 'custom'), '## A\nkept\n## C\nlast\n')
        self.assertEqual(filter_manual(text, 'none', 'official'), '## A\nkept\nonly official\n## B\nhidden\n## C\n')
        with patch.dict(os.environ, {'LONGAN_ARM': '0'}):
            self.assertEqual(filter_manual(text, 'none', 'official'), '## A\nkept\nonly official\n## C\n')


class StandaloneManualTests(unittest.TestCase):
    """robot-harness's skill generator loads navigation_manual.py and pocket_camera.py by
    path, outside the package, in a bare interpreter (scripts/build-skills.mjs)."""

    READER = r'''
import importlib.util, json, sys
from pathlib import Path
directory = Path(sys.argv[1])
def load(name):
    spec = importlib.util.spec_from_file_location("harness_skill_" + name, directory / (name + ".py"))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module
manual = load("navigation_manual")
camera = load("pocket_camera").active_pocket_camera()
raw = manual.read_manual_source()
print(json.dumps({"camera": camera, "source": manual.filter_manual(raw, camera),
                  "packages": sorted(name for name in sys.modules if name.startswith("agent_harness"))}))
'''

    def run_reader(self, **environment):
        import subprocess
        import sys
        package = Path(__file__).resolve().parents[1] / 'agent_harness'
        env = {key: value for key, value in os.environ.items()
               if not key.startswith(('LONGAN_', 'G1_', 'PYTHONPATH'))}
        completed = subprocess.run([sys.executable, '-B', '-I', '-c', self.READER, str(package)],
                                   env={**env, **environment}, cwd='/', capture_output=True, text=True, timeout=30)
        self.assertEqual(completed.returncode, 0, completed.stderr)
        return json.loads(completed.stdout)

    def test_the_two_argument_filter_works_without_the_package(self):
        result = self.run_reader(LONGAN_POCKET_CAMERA='pocket4')
        self.assertEqual(result['packages'], [], 'the standalone load pulled in the agent_harness package')
        self.assertEqual(result['source'], read_manual('pocket4', 'custom'))
        self.assertNotIn('<!--', result['source'])
        self.assertNotIn('## 手臂', result['source'])

    def test_standalone_filter_follows_the_selected_controller(self):
        result = self.run_reader(LONGAN_POCKET_CAMERA='none', LONGAN_CONTROLLER='official')
        self.assertEqual(result['source'], read_manual('none', 'official'))
        self.assertIn('## 手臂', result['source'])
        self.assertNotIn('Pocket', result['source'])


class RuntimeControllerTests(unittest.IsolatedAsyncioTestCase):
    async def test_a_recent_passive_outlet_identifies_its_profile_without_granting_motion(self):
        with patch.dict(os.environ, {"LONGAN_CONTROLLER_FILE": "", "LONGAN_CONTROLLER": ""}):
            runtime = RobotRuntime(request=Backend().request)
            for controller in ("sonic", "official", "custom"):
                state = {"control": {"controller": controller, "available": False, "age_s": .12,
                                     "reason": "controller_not_ready"}}
                runtime.refresh_controller(state)
                self.assertEqual(runtime.controller, controller)
                self.assertFalse(state["control"]["available"])
                self.assertEqual("robot_arm_move" in runtime.tools, controller != "custom")
            for age, reason in ((1.8, "actuator_bridge_stale"), (1.0, "actuator_bridge_stale"),
                                (True, "controller_not_ready"), (-.1, "controller_not_ready")):
                runtime.refresh_controller({"control": {"controller": "sonic", "available": False,
                                                       "age_s": age, "reason": reason}})
                self.assertEqual(runtime.controller, "custom")

    async def test_automatic_connection_adopts_fresh_outlet_and_preserves_arm_disable(self):
        fake = Backend()
        with patch.dict(os.environ, {'LONGAN_CONTROLLER_FILE': '', 'LONGAN_CONTROLLER': '', 'LONGAN_ARM': '0'}):
            runtime = RobotRuntime(request=fake.request)
            fake.state['control'] = {'available': False, 'controller': 'official'}
            await runtime.status()
            self.assertEqual(runtime.controller, 'custom')
            fake.state['control']['available'] = True
            status = await runtime.status()
            self.assertEqual(runtime.controller, 'official')
            self.assertNotIn('arm', status)
            self.assertNotIn('robot_arm_move', runtime.tools)
            self.assertNotIn('controller_changed', status)
            receipt, _ = await runtime.call('robot_move', {'request_id': 'one', 'reason': 'test',
                'observation_token': status['observation_token'], 'segments': [{'forward_m': .3}]})
            self.assertTrue(receipt['accepted'], receipt)
            self.assertEqual(fake.motions()[0]['controller'], 'official')

    async def move(self, controller):
        fake = Backend()
        runtime = RobotRuntime(request=fake.request, controller=controller)
        token = (await runtime.status())['observation_token']
        receipt, _ = await runtime.call('robot_move', {'request_id': 'one', 'observation_token': token,
                                                         'reason': 'test', 'segments': [{'forward_m': 0.3}]})
        return runtime, fake, receipt

    async def test_a_direct_move_is_planned_and_labelled_for_the_connections_controller(self):
        _, fake, receipt = await self.move('custom')
        sent = fake.motions()[0]
        self.assertEqual(sent['controller'], 'custom')
        self.assertAlmostEqual(sent['segments'][0]['ly'], 1.0, places=3)
        self.assertEqual(receipt['plan']['warnings'], [])
        _, fake, receipt = await self.move('official')
        sent = fake.motions()[0]
        self.assertEqual(sent['controller'], 'official')
        self.assertAlmostEqual(sent['segments'][0]['ly'], 1.0, places=3)          # 0.6 m/s is this scale's full stick
        self.assertAlmostEqual(sent['segments'][0]['duration_s'], 0.5, places=3)  # 0.3 m at 0.6 m/s, no lag assumed
        self.assertIn(UNMEASURED_WARNING, receipt['plan']['warnings'])

    async def test_official_speed_limit_is_enforced_by_the_schema_of_that_connection(self):
        fake = Backend()
        runtime = RobotRuntime(request=fake.request, controller='official')
        token = (await runtime.status())['observation_token']
        refused, _ = await runtime.call('robot_move', {
            'request_id': 'fast', 'observation_token': token, 'reason': 'test',
            'segments': [{'forward_m': 1.0, 'speed_m_s': 0.9}]})
        self.assertFalse(refused['ok'])
        self.assertEqual(fake.motions(), [])

    async def test_sonic_odometry_segment_keeps_its_receipt_after_acceptance(self):
        fake = Backend()
        fake.state["control"] = {"controller": "sonic", "available": True, "walking_available": True}
        runtime = RobotRuntime(request=fake.request, controller="sonic", sonic_request=lambda *_: {"ok": False})
        token = (await runtime.status())["observation_token"]
        args = {"request_id": "walk1", "observation_token": token, "reason": "test",
                "segments": [{"forward_m": .3, "left_m": .1, "turn_deg": 10}]}
        receipt, _ = await runtime.call("robot_move", args)
        self.assertTrue(receipt.get("accepted"), receipt)
        self.assertEqual(receipt["plan"]["tracking"], "odometry_pose")
        self.assertEqual(fake.motions()[0]["controller"], "sonic")
        self.assertAlmostEqual(fake.motions()[0]["segments"][0]["turn_rad"], .174532925)
        self.assertNotIn("ly", fake.motions()[0]["segments"][0])
        replay, _ = await runtime.call("robot_move", args)
        self.assertEqual(replay["plan"], receipt["plan"])
        query, _ = await runtime.call("robot_query", {"request_id": "walk1"})
        self.assertEqual(query["plan"], receipt["plan"])
        self.assertEqual(len(fake.motions()), 1)

    async def test_status_says_when_the_running_controller_is_not_the_loaded_one(self):
        fake = Backend()
        runtime = RobotRuntime(request=fake.request, controller='custom')
        fake.state['control'] = {'available': True, 'controller': 'custom'}
        self.assertNotIn('controller_changed', (await runtime.call('robot_status', {}))[0])
        fake.state['control'] = {'available': True, 'controller': 'official',
                                 'official': {'walking': True, 'fsm_id': 500, 'fsm_mode': 0}}
        status, _ = await runtime.call('robot_status', {})
        self.assertEqual(status['controller_changed']['tools_loaded_for'], 'custom')
        self.assertEqual(status['controller_changed']['running'], 'official')
        self.assertEqual(status['state']['control']['official']['fsm_id'], 500)
        # An outlet that does not report its output is not second-guessed.
        fake.state['control'] = {'available': True, 'controller': 'unknown'}
        self.assertNotIn('controller_changed', (await runtime.call('robot_status', {}))[0])


if __name__ == '__main__':
    unittest.main()
