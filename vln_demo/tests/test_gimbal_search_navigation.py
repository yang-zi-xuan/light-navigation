import unittest
from unittest.mock import patch

from agent_harness.navigation import NavigationSession, StepReport


def verdict(place="unseen", kind="step", reason="继续寻找门口"):
    return {"verdict": kind, "place": place, "range": "unknown" if place == "unseen" else "near", "reason": reason}


def observation(pan=0, tilt=0, stamp=100, ok=True, **extra):
    return {
        "requested_position": {"pan_deg": pan, "tilt_deg": tilt},
        "reported_position": {"pan_deg": pan, "tilt_deg": tilt},
        "stamp_ns": stamp,
        "ok": ok,
        "resolution": "hd",
        **extra,
    }


def zero_step(**extra):
    return StepReport(ok=True, duration_s=1.0, **extra)


class GimbalSearchNavigationTests(unittest.TestCase):
    def test_zero_step_is_an_observation_without_forcing_a_body_command(self):
        session = NavigationSession(goal="走到门口")
        session.missed_steps = 2
        action = session.observe_cycle(verdict(), zero_step(), [observation()])
        self.assertEqual(action.kind, "wait")
        self.assertAlmostEqual(action.seconds, 1.4)
        self.assertEqual(session.steps, 0)
        self.assertEqual(session.search_observations, 1)
        self.assertEqual(session.missed_steps, 0)
        self.assertIn("机身保持静止", action.summary)
        self.assertIn("不计运动段", action.summary)
        self.assertNotIn("请观察后调用一次 step", action.summary)

    def test_different_views_do_not_hit_old_unseen_or_stuck_limits(self):
        session = NavigationSession(goal="走到门口")
        session.unseen = 3
        session.stuck = 2
        session.last_visual = ("unseen", "unknown")
        for cycle in range(6):
            action = session.observe_cycle(verdict(), zero_step(), [observation(pan=cycle * 10, stamp=100 + cycle)])
            self.assertEqual(action.kind, "wait")
        self.assertEqual(session.steps, 0)
        self.assertEqual(session.unseen, 0)
        self.assertEqual(session.stuck, 0)
        self.assertEqual(session.search_no_progress, 0)
        self.assertEqual(len(session.search_directions), 6)

    def test_new_frames_at_the_same_angle_exhaust_no_progress_budget(self):
        session = NavigationSession(goal="走到门口")
        self.assertEqual(session.observe_cycle(verdict(), zero_step(), [observation()]).kind, "wait")
        for cycle in range(1, 4):
            action = session.observe_cycle(verdict(), zero_step(), [observation(stamp=100 + cycle)])
            self.assertEqual(action.kind, "stop" if cycle == 3 else "wait")
        self.assertEqual(session.steps, 0)
        self.assertEqual(len(session.search_directions), 1)
        self.assertIn("连续 3 轮没有新方向新图", action.message)
        self.assertIn("保持机身静止", action.message)

    def test_readback_jitter_does_not_become_a_new_view(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), zero_step(), [observation()])
        session.observe_cycle(verdict(), zero_step(), [observation(pan=0.2, tilt=-0.3, stamp=101)])
        self.assertEqual(session.search_no_progress, 1)
        self.assertEqual(len(session.search_directions), 1)

    def test_changed_angle_with_same_image_is_not_progress(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), zero_step(), [observation()])
        for cycle in range(1, 4):
            action = session.observe_cycle(verdict(), zero_step(), [observation(pan=cycle * 10)])
        self.assertEqual(action.kind, "stop")
        self.assertEqual(len(session.search_directions), 1)
        self.assertIn("重复帧", session.history[-2])

    def test_failed_photographs_do_not_visit_the_requested_angles(self):
        session = NavigationSession(goal="走到门口")
        for cycle in range(3):
            action = session.observe_cycle(verdict(), zero_step(), [
                observation(pan=cycle * 10, stamp=100 + cycle, ok=False, error="camera unavailable"),
            ])
        self.assertEqual(action.kind, "stop")
        self.assertEqual(session.search_directions, [])
        self.assertIn("camera unavailable", session.history[-2])

    def test_missing_cloud_or_camera_records_cannot_create_infinite_zero_steps(self):
        session = NavigationSession(goal="走到门口")
        for cycle in range(3):
            action = session.observe_cycle(verdict(), zero_step())
            self.assertEqual(action.kind, "stop" if cycle == 2 else "wait")
        self.assertEqual(session.steps, 0)
        self.assertIn("没有有效的云台取图记录", session.history[-2])

    def test_eight_distinct_fresh_views_exhaust_the_total_search_budget(self):
        session = NavigationSession(goal="走到门口")
        for cycle in range(8):
            action = session.observe_cycle(verdict(), zero_step(), [observation(pan=cycle * 10, stamp=100 + cycle)])
            self.assertEqual(action.kind, "stop" if cycle == 7 else "wait")
        self.assertEqual(session.search_no_progress, 0)
        self.assertIn("静止搜索 8 轮上限", action.message)

    def test_a_new_valid_direction_resets_only_the_no_progress_counter(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), zero_step(), [observation()])
        session.observe_cycle(verdict(), zero_step(), [observation(stamp=101)])
        session.observe_cycle(verdict(), zero_step(), [observation(pan=20, stamp=102)])
        self.assertEqual(session.search_no_progress, 0)
        self.assertEqual(session.search_observations, 3)

    def test_any_valid_view_makes_one_zero_round_progress(self):
        session = NavigationSession(goal="走到门口")
        action = session.observe_cycle(verdict(), zero_step(), [
            observation(ok=False), observation(pan=20, stamp=101), observation(pan=20, stamp=102),
        ])
        self.assertEqual(action.kind, "wait")
        self.assertEqual(session.search_observations, 1)
        self.assertEqual(session.search_no_progress, 0)
        self.assertEqual(session.search_directions, [(20, 0)])

    def test_body_motion_resets_search_directions_but_not_frame_deduplication(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), zero_step(), [observation(pan=20)])
        moving = StepReport(ok=True, rx=0.8, duration_s=1)
        session.observe_cycle(verdict(place="center"), moving, [observation(pan=30, stamp=101)])
        self.assertEqual(session.steps, 1)
        self.assertEqual(session.search_observations, 0)
        self.assertEqual(session.search_no_progress, 0)
        self.assertEqual(session.search_directions, [])
        self.assertEqual(session.search_records, [])
        session.observe_cycle(verdict(), zero_step(), [observation(pan=30, stamp=101)])
        self.assertEqual(session.search_no_progress, 1)
        self.assertEqual(session.search_directions, [])
        session.observe_cycle(verdict(), zero_step(), [observation(pan=20, stamp=102)])
        self.assertEqual(session.search_no_progress, 0)
        self.assertEqual(session.search_directions, [(20, 0)])

    def test_nonzero_values_are_not_silently_promoted_to_observation(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), StepReport(ok=True, lx=0.01, duration_s=1))
        self.assertEqual(session.steps, 1)
        self.assertEqual(session.search_observations, 0)

    def test_zero_wait_uses_the_accepted_deadline_and_only_remaining_time(self):
        for now, expected in [(100.2, 1.2), (101.2, 0.2), (104.0, 0.0)]:
            with self.subTest(now=now):
                session = NavigationSession(goal="走到门口")
                with patch("agent_harness.navigation.time.monotonic", return_value=now):
                    action = session.observe_cycle(verdict(), zero_step(deadline_monotonic_s=101), [observation()])
                self.assertEqual(action.kind, "wait")
                self.assertAlmostEqual(action.seconds, expected)

    def test_wait_fallback_preserves_actual_accepted_duration(self):
        session = NavigationSession(goal="走到门口")
        action = session.observe_cycle(verdict(), StepReport(ok=True, duration_s=2), [observation()])
        self.assertAlmostEqual(action.seconds, 2.4)

    def test_arrival_still_needs_two_no_step_observations_after_search(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), zero_step(), [observation()])
        confirm = verdict(place="center", kind="confirm", reason="已到门口")
        self.assertEqual(session.observe_cycle(confirm, None).kind, "again")
        arrived = verdict(place="center", kind="arrived", reason="仍在门口")
        action = session.observe_cycle(arrived, None)
        self.assertEqual(action.kind, "stop")
        self.assertIn("导航成功", action.message)
        self.assertEqual(session.steps, 0)

    def test_rejected_zero_step_still_respects_remote_priority(self):
        for error in ("estop", "remote_override", "remote_buttons"):
            with self.subTest(error=error):
                session = NavigationSession(goal="走到门口")
                action = session.observe_cycle(verdict(), StepReport(ok=False, error=error), [observation()])
                self.assertEqual(action.kind, "stop")
                self.assertEqual(session.search_observations, 0)
                self.assertIn(error, action.message)

    def test_omitting_step_still_has_a_finite_limit_and_no_pressure_to_turn_body(self):
        session = NavigationSession(goal="走到门口")
        for cycle in range(3):
            action = session.observe_cycle(verdict(), None)
            self.assertEqual(action.kind, "stop" if cycle == 2 else "again")
            if cycle < 2:
                self.assertIn("全零 step 保持机身静止", action.summary)
                self.assertNotIn("请观察后调用一次 step", action.summary)

    def test_omitting_step_between_zero_rounds_does_not_erase_scan_budget(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), zero_step(), [observation()])
        session.observe_cycle(verdict(), None)
        session.observe_cycle(verdict(), zero_step(), [observation(stamp=101)])
        self.assertEqual(session.search_observations, 2)
        self.assertEqual(session.search_no_progress, 1)
        self.assertEqual(session.search_directions, [(0, 0)])

    def test_only_finite_reported_numbers_and_positive_integer_stamps_are_evidence(self):
        malformed = [
            {"reported_position": {"pan_deg": float("nan"), "tilt_deg": 0}},
            {"reported_position": {"pan_deg": float("inf"), "tilt_deg": 0}},
            {"reported_position": {"pan_deg": "20", "tilt_deg": 0}},
            {"reported_position": {"pan_deg": True, "tilt_deg": 0}},
            {"reported_position": {"pan_deg": 10**1000, "tilt_deg": 0}},
            {"reported_position": {"pan_deg": 20}},
            {"stamp_ns": True}, {"stamp_ns": 0}, {"stamp_ns": -1},
            {"stamp_ns": "100"}, {"stamp_ns": 100.0}, {"stamp_ns": 10**1000},
            {"stamp_ns": float("inf")}, {"ok": "true"},
        ]
        for extra in malformed:
            with self.subTest(extra_keys=tuple(extra)):
                session = NavigationSession(goal="走到门口")
                session.observe_cycle(verdict(), zero_step(), [observation(**extra)])
                self.assertEqual(session.search_directions, [])
                self.assertEqual(session.search_no_progress, 1)

    def test_requested_angle_is_not_a_substitute_for_successful_reported_position(self):
        session = NavigationSession(goal="走到门口")
        session.observe_cycle(verdict(), zero_step(), [observation(pan=30, reported_position=None)])
        self.assertEqual(session.search_directions, [])
        self.assertEqual(session.search_no_progress, 1)

    def test_malformed_containers_do_not_raise_or_count_as_progress(self):
        for records in (None, {}, "not tool records", [None, "x", 10]):
            with self.subTest(records_type=type(records).__name__):
                session = NavigationSession(goal="走到门口")
                action = session.observe_cycle(verdict(), zero_step(), records)
                self.assertEqual(action.kind, "wait")
                self.assertEqual(session.search_no_progress, 1)

    def test_log_and_prompt_keep_requested_readback_stamp_and_result_without_images(self):
        session = NavigationSession(goal="走到门口")
        action = session.observe_cycle(verdict(), zero_step(), [
            observation(pan=30, tilt=-10, reported_position={"pan_deg": 29.9, "tilt_deg": -9.8}),
        ])
        text = session.prompt()
        for expected in ("请求 pan=30° tilt=-10°", "回读 pan=29.9° tilt=-9.8°", "stamp_ns=100", "新方向新图"):
            self.assertIn(expected, action.summary)
            self.assertIn(expected, text)
        internal_context = session._search_context()
        self.assertIn("已看方向：pan=29.9° tilt=-9.8°", internal_context)
        self.assertIn("静止观察 1/8 轮", internal_context)
        self.assertIn("不是本轮实时状态", internal_context)
        self.assertNotIn("云台搜索记录", text)
        from agent_harness.navigation_manual import read_manual
        self.assertEqual(text.count(read_manual()), 1)
        self.assertNotIn("data:image", text)

    def test_failure_text_is_compact_and_logged(self):
        session = NavigationSession(goal="走到门口")
        action = session.observe_cycle(verdict(), zero_step(), [observation(ok=False, error="USB\n disconnected\t" + "x" * 200)])
        self.assertIn("取图失败", action.summary)
        self.assertIn("error=USB disconnected ", action.summary)
        self.assertNotIn("USB\n", action.summary)
        self.assertLess(len(session.search_records[0]), 250)

    def test_model_prompt_follows_the_pocket_switch_without_old_gimbal_guidance(self):
        # Pocket 4 text reaches the model only while Pocket 4 is enabled.
        with patch.dict('os.environ', {'LONGAN_POCKET_CAMERA': 'pocket4'}):
            enabled = NavigationSession(goal="走到门口").prompt()
        for present in ('Pocket 4', 'set_pocket4_view'):
            self.assertIn(present, enabled)
        with patch.dict('os.environ', {'LONGAN_POCKET_CAMERA': 'none'}):
            disabled = NavigationSession(goal="走到门口").prompt()
        for removed in ('Pocket', 'pocket4', 'set_pocket4_view', 'robot_camera', 'set_pocket3_control'):
            self.assertNotIn(removed, disabled)
        # The retired gimbal-search loop stays out of both.
        for prompt in (enabled, disabled):
            for removed in ('云台搜索记录', '独立云台', 'pan 看左右', 'tilt 抬头'):
                self.assertNotIn(removed, prompt)


if __name__ == "__main__":
    unittest.main()
