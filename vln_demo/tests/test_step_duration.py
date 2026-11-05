import asyncio
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from agent_harness.autonomous import remaining_wait
from agent_harness.autonomous_prompt import NAV_INSTRUCTIONS
from agent_harness.navigation import NavigationSession, step_report_from_outputs
from agent_harness.ros_subscribers import RosSensorNode
from agent_harness.step_server import call_tool, list_tools
from agent_harness.vln_stick import (
    STEP_DURATION_MAX_S, StickGate, accept_step, clamp_command, command_json,
)


class StepBridge:
    """Exercise the real bridge method and gate without starting ROS or publishing."""
    apply_vln = RosSensorNode.apply_vln

    def __init__(self):
        self._gate = StickGate(lambda *_: None)
        self.phone_freshness_ms = 2500.0
        self.command_topic, self.stick_topic = '/test/command', '/test/stick'
        self.joystick = None

    def snapshot(self):
        return {'sensors': {'phone_image': {'age_ms': 10}, 'livox_cloud': {'age_ms': 10},
                            'joystick': self.joystick}}

    def _publish_command(self, lx, ly, rx, duration_s):
        self._gate.handle_text(command_json(1, lx, ly, rx, duration_s), now=100.0)


class StepDurationTests(unittest.TestCase):
    def test_intermediate_and_sixty_second_steps_are_accepted(self):
        for duration in (1.0, 1.8, 3.5, 5.0, 8.0, 10.0, 16.0, 20.0, 30.0, 59.999, 60.0):
            with self.subTest(duration=duration):
                result = accept_step(0.0, 0.8, 0.0, duration, None,
                                     {'age_ms': 10}, {'age_ms': 10})
                self.assertTrue(result['accepted'])
                self.assertEqual(result['duration_s'], duration)

    def test_duration_is_clamped_to_one_through_sixty_seconds(self):
        self.assertEqual(STEP_DURATION_MAX_S, 60.0)
        for duration in (60.0, 60.001, 61.0, 120.0):
            with self.subTest(duration=duration):
                self.assertEqual(clamp_command(0, 0.8, 0, duration)[3], 60.0)
                result = accept_step(0, 0.8, 0, duration, None,
                                     {'age_ms': 10}, {'age_ms': 10})
                self.assertTrue(result['accepted'])
                self.assertEqual(result['duration_s'], 60.0)
        self.assertEqual(clamp_command(0, 0.8, 0, 0.1)[3], 1.0)
        for duration in (float('inf'), float('nan')):
            with self.subTest(duration=duration):
                self.assertFalse(accept_step(0, 0.8, 0, duration, None,
                                             {'age_ms': 10}, {'age_ms': 10})['accepted'])

    def test_gate_expires_exactly_at_sixty_seconds_and_accepts_stop(self):
        gate = StickGate(lambda *_: None)
        self.assertTrue(gate.handle_text(command_json(1, 0, 0.8, 0, 60), now=10))
        self.assertTrue(gate.status(now=69.999)['active'])
        self.assertEqual(gate.status(now=11)['deadline_monotonic_s'], 70)
        self.assertFalse(gate.handle_text(command_json(1, 0, 0.8, 0, 60), now=30))
        self.assertEqual(gate.status(now=30)['deadline_monotonic_s'], 70)
        expired = gate.status(now=70)
        self.assertFalse(expired['active'])
        self.assertEqual((expired['lx'], expired['ly'], expired['rx']), (0, 0, 0))
        self.assertEqual(expired['deadline_monotonic_s'], 70)
        gate.handle_text(command_json(2, 0, 0.8, 0, 60), now=70)
        gate.handle_text(command_json(3, 0, 0, 0, 0), now=71)
        self.assertFalse(gate.status(now=71)['active'])
        self.assertEqual(gate.status(now=71)['deadline_monotonic_s'], 0)

    def test_gate_emits_held_axes_until_sixty_second_deadline_then_zeros(self):
        samples = []
        gate = StickGate(lambda lx, ly, rx: samples.append((lx, ly, rx)))
        # Exercise the actual sampling/publish callback with a fake clock. No
        # thread, ROS node, wall-clock wait or hardware publisher is started.
        with patch('agent_harness.vln_stick.time.monotonic', return_value=100.0) as clock:
            self.assertTrue(gate.handle_text(command_json(1, 0.2, 0.8, -0.3, 60)))
            for now in (100.0, 120.0, 159.999):
                clock.return_value = now
                gate._emit()
                self.assertEqual(samples[-1], (0.2, 0.8, -0.3))
                self.assertTrue(gate.status()['active'])
                self.assertEqual(gate.status()['deadline_monotonic_s'], 160.0)
            for now in (160.0, 160.001, 200.0):
                clock.return_value = now
                gate._emit()
                self.assertEqual(samples[-1], (0.0, 0.0, 0.0))
                self.assertFalse(gate.status()['active'])
                self.assertEqual(gate.status()['remaining_s'], 0.0)
        self.assertEqual(len(samples), 6)

    def test_estop_and_manual_override_still_reject_sixty_second_steps(self):
        for joystick, error in (({'buttons_mask': 0x20}, 'estop'),
                                ({'axes': {'ly': 0.5}}, 'remote_override')):
            with self.subTest(error=error):
                result = accept_step(0, 0.8, 0, 60, joystick,
                                     {'age_ms': 10}, {'age_ms': 10})
                self.assertFalse(result['accepted'])
                self.assertEqual(result['error'], error)

    def test_navigation_waits_for_the_accepted_sixty_second_step(self):
        report = step_report_from_outputs([('step', json.dumps({
            'ok': True, 'accepted': True, 'lx': 0, 'ly': 0.8, 'rx': 0, 'duration_s': 60,
        }))])
        action = NavigationSession(goal='走向前方').observe_cycle(
            {'verdict': 'step', 'place': 'center', 'range': 'far', 'reason': '前方可通行'}, report)
        self.assertEqual(action.kind, 'wait')
        self.assertAlmostEqual(action.seconds, 60.4)

    def test_active_navigation_wait_tracks_the_sixty_second_receipt_deadline(self):
        receipt = {'ok': True, 'accepted': True, 'duration_s': 60,
                   'deadline_monotonic_s': 160.0}
        for now, expected in ((100.0, 60.4), (130.0, 30.4), (160.401, 0.0)):
            with self.subTest(now=now):
                with patch('agent_harness.autonomous.time.monotonic', return_value=now):
                    self.assertAlmostEqual(remaining_wait(receipt), expected)
        with patch('agent_harness.autonomous.time.monotonic', return_value=130.0):
            self.assertAlmostEqual(remaining_wait({'duration_s': 60}), 60.4)

    def test_bridge_tool_and_navigation_wait_only_until_the_actual_deadline(self):
        # (requested duration, final-reply delay since gate start, accepted duration, wait)
        for duration, delay, accepted, expected_wait in [(2, 4.3, 2, 0), (2, 0.3, 2, 2.1),
                                                        (2, 2.2, 2, 0.2), (10, 3.8, 10, 6.6),
                                                        (20, 3.8, 20, 16.6), (30, 3.8, 30, 26.6),
                                                        (59.999, 3.8, 59.999, 56.599),
                                                        (60, 3.8, 60, 56.6), (60.001, 3.8, 60, 56.6),
                                                        (120, 3.8, 60, 56.6), (60, 60.2, 60, 0.2),
                                                        (60, 61.0, 60, 0)]:
            with self.subTest(duration=duration, final_reply_delay=delay):
                bridge = StepBridge()
                with patch('agent_harness.step_server.bridge_request', side_effect=bridge.apply_vln):
                    result = asyncio.run(call_tool(None, SimpleNamespace(name='step', arguments={
                        'lx': 0, 'ly': 0.8, 'rx': 0, 'duration_s': duration, 'reason': '测试时序'})))
                report = step_report_from_outputs([('step', result.content[0].text)])
                self.assertEqual(report.duration_s, accepted)
                self.assertEqual(report.deadline_monotonic_s, 100 + accepted)
                with patch('agent_harness.navigation.time.monotonic', return_value=100 + delay):
                    action = NavigationSession(goal='走向前方').observe_cycle(
                        {'verdict': 'step', 'place': 'center', 'range': 'far', 'reason': '向前'}, report)
                self.assertEqual(action.kind, 'wait')
                self.assertAlmostEqual(action.seconds, expected_wait)

    def test_invalid_or_missing_deadline_preserves_the_legacy_full_wait(self):
        for deadline in [None, 'invalid', float('nan'), float('inf'), -1]:
            with self.subTest(deadline=deadline):
                report = step_report_from_outputs([('step', json.dumps({
                    'ok': True, 'accepted': True, 'duration_s': 60,
                    'deadline_monotonic_s': deadline}))])
                self.assertIsNone(report.deadline_monotonic_s)
                action = NavigationSession(goal='走向前方').observe_cycle(
                    {'verdict': 'step', 'place': 'center', 'range': 'far', 'reason': '向前'}, report)
                self.assertAlmostEqual(action.seconds, 60.4)

    def test_rejected_step_does_not_publish_or_report_a_motion_deadline(self):
        bridge = StepBridge()
        bridge.joystick = {'axes': {'ly': 0.5}}
        result = bridge.apply_vln({'lx': 0, 'ly': 0.8, 'rx': 0, 'duration_s': 2})
        self.assertFalse(result['accepted'])
        self.assertNotIn('deadline_monotonic_s', result)
        self.assertEqual(bridge._gate.status()['seq'], 0)

    def test_active_prompt_advertises_sixty_seconds_and_nominal_speed(self):
        # The autonomous prompt is data-only: no agent import, credentials or network.
        self.assertIn('1.0 到 60.0 秒', NAV_INSTRUCTIONS)
        self.assertIn('60.0 秒是上限', NAV_INSTRUCTIONS)
        self.assertNotIn('20.0 秒是上限', NAV_INSTRUCTIONS)
        self.assertIn('不是固定时长', NAV_INSTRUCTIONS)
        self.assertIn('duration_s ≈ 距离 / 预计速度', NAV_INSTRUCTIONS)
        self.assertIn('0.5 米/秒', NAV_INSTRUCTIONS)
        self.assertIn('较长动作', NAV_INSTRUCTIONS)
        self.assertIn('16 秒', NAV_INSTRUCTIONS)
        self.assertNotIn('前向满杆约 1.0 m/s', NAV_INSTRUCTIONS)


class StepToolDurationTests(unittest.IsolatedAsyncioTestCase):
    async def test_tool_schema_and_description_match_execution_limit(self):
        tools = (await list_tools(None, None)).tools
        step = next(tool for tool in tools if tool.name == 'step')
        duration = step.model_dump(by_alias=True)['inputSchema']['properties']['duration_s']
        self.assertEqual(duration['minimum'], 1.0)
        self.assertEqual(duration['maximum'], 60.0)
        self.assertIn('60.0 seconds is the maximum', step.description)
        self.assertNotIn('20.0 seconds is the maximum', step.description)
        self.assertIn('distance / estimated_speed', step.description)
        self.assertIn('full-forward nominal speed of about 0.5 m/s', step.description)
        self.assertIn('longer continuous segments', step.description)
        self.assertNotIn('between 1.4 and 1.8', step.description)
        self.assertIn('ascend or cross steps', step.description)
        for removed in ('visible free space', 'near obstacles', 'gaps'):
            self.assertNotIn(removed, step.description)


if __name__ == '__main__':
    unittest.main()
