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


    def test_inspire_dfq_is_selected_from_environment_and_start_record(self):
        self.assertEqual(robot_controller.active_end_effector({'LONGAN_END_EFFECTOR': 'inspire_dfq'}),
                         'inspire_dfq')
        self.record(end_effector='inspire_dfq')
        selection = robot_controller.active_selection({'LONGAN_CONTROLLER_FILE': str(self.path)})
        self.assertEqual((selection['controller'], selection['end_effector']), ('official', 'inspire_dfq'))
        self.assertEqual(robot_controller.active_end_effector({}), 'rubber_hand')


class CalibrationTests(unittest.TestCase):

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


if __name__ == '__main__':
    unittest.main()
