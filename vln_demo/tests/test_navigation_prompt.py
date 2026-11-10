import base64
import json
import tempfile
import unittest
from pathlib import Path
from agent_harness.autonomous_prompt import NAV_INSTRUCTIONS
from agent_harness.navigation_manual import read_manual, section, tool_description
from agent_harness.navigation import NavigationSession, StepReport, cycle_memory, is_navigation_goal, output_text, parse_verdict, phone_image_from_calls, read_phone_history, remembered_reason, save_phone_history, step_report_from_outputs


class NavigationPromptTests(unittest.TestCase):
    def test_stair_tasks_enter_navigation(self):
        for goal in ("请上台阶", "登上前面的木质平台", "跨越前面的台阶", "Climb the stairs"):
            with self.subTest(goal=goal):
                self.assertTrue(is_navigation_goal(goal))

    def test_model_prompts_plan_stair_tasks_without_gap_or_abort_rules(self):
        legacy = NavigationSession(goal="登上前面的木质平台").prompt()
        for prompt in (NAV_INSTRUCTIONS, legacy):
            with self.subTest(prompt=prompt[:30]):
                # Approach-and-align staging pushed the model into extra stops at doors.
                self.assertNotIn("先接近、对正", prompt)
                self.assertIn("一次走完到下一处能停的地方", prompt)
                self.assertIn("步态、平衡与落脚", prompt)
                for removed in ("abort", "间隙", "0.45", "不要向前", "可见通行空间", "防碰撞", "不要调用 observe_d435"):
                    self.assertNotIn(removed, prompt)
        # Proximity is valid map-legend information, not a motion-staging rule.
        for instructions in (section("行为准则"), tool_description("robot_move")):
            self.assertNotIn("靠近障碍", instructions)
        self.assertEqual(NAV_INSTRUCTIONS, read_manual())
        self.assertEqual(legacy.count(read_manual()), 1)

    def test_legacy_cycle_prompt_uses_the_user_goal(self):
        goal = "前往前面办公桌前方1米处"
        session = NavigationSession(goal=goal)
        text = session.prompt()
        self.assertIn(goal, text)
        self.assertNotIn("必须先调用 observe_phone_image", text)
        self.assertNotIn("不要调用 observe_d435", text)
        self.assertEqual(text.count(read_manual()), 1)
        self.assertTrue(text.startswith('用户任务：' + goal))
        self.assertIn('当前入口：旧循环 VLN 格式。', text)
        self.assertIn('锁定参照：尚未锁定', text)
        self.assertIn('到达状态：尚未判断到达', text)
        self.assertNotIn("木头箱", text)
        self.assertNotIn("箱子右侧", text)
        self.assertNotIn("绕行方向", text)
        self.assertNotIn("抵消", text)
        self.assertNotIn("observe_phone_history", text)

    def test_stale_sensor_does_not_end_navigation(self):
        session = NavigationSession(goal="前往前面办公桌前方1米处")
        refused = session.observe_cycle(
            {"verdict": "step", "place": "center", "range": "far", "reason": "点云过期"},
            step_report_from_outputs([("step", json.dumps({"ok": False, "accepted": False, "error": "livox_stale"}))]),
        )
        self.assertEqual(refused.kind, "again")
        self.assertIn("livox_stale", refused.summary)
        stopped = session.observe_cycle(
            {"verdict": "step", "place": "center", "range": "far", "reason": "急停"},
            step_report_from_outputs([("step", json.dumps({"ok": False, "accepted": False, "error": "estop"}))]),
        )
        self.assertEqual(stopped.kind, "stop")

    def test_memory_keeps_the_command_and_stores_only_the_phone_frame(self):
        phone = "data:image/jpeg;base64," + ("a" * 32)
        depth = "data:image/png;base64," + ("b" * 32)
        payload = b"phone-frame"
        later = "data:image/jpeg;base64," + base64.b64encode(payload).decode("ascii")
        kept = phone_image_from_calls([
            ("observe_phone_image", [
                {"type": "text", "text": "{\"ok\":true}"},
                {"type": "image", "image_url": phone},
            ]),
            ("observe_d435", {"type": "image", "image_url": depth}),
            ("observe_realsense_color", {"type": "image", "image_url": depth}),
            ("observe_phone_image", [{"type": "image", "image_url": later}]),
        ])
        self.assertEqual(kept, later)
        self.assertIsNone(phone_image_from_calls([("observe_d435", {"type": "image", "image_url": depth})]))
        with tempfile.TemporaryDirectory() as raw:
            directory = Path(raw)
            path = save_phone_history(directory, 4, later)
            self.assertEqual(path, directory / "4.jpg")
            self.assertEqual(read_phone_history(directory, 4), payload)
            self.assertIsNone(read_phone_history(directory, 5))
            self.assertIsNone(save_phone_history(directory, 4, "not-an-image"))
        goal = "前往前面办公桌前方1米处"
        first = cycle_memory(1, "lx=0.00 ly=0.80 rx=0.00，保持 1.4 秒", "{\"verdict\":\"step\"}", phone_saved=True)
        second = cycle_memory(2, "lx=0.90 ly=0.00 rx=0.00，保持 1.5 秒", "{\"verdict\":\"step\"}")
        prompt = NavigationSession(goal=goal).prompt()
        turn = [first, second, {"role": "user", "content": prompt}]
        prompts = [item["content"] for item in turn if isinstance(item["content"], str) and item["content"].startswith("用户任务")]
        self.assertEqual(prompts, [prompt])
        self.assertTrue(first["content"].startswith("第 1 圈"))
        self.assertIn("lx=0.00 ly=0.80 rx=0.00", first["content"])
        self.assertIn("observe_phone_history", first["content"])
        self.assertNotIn("input_image", first["content"])
        self.assertNotIn(goal, first["content"])
        self.assertNotIn("自己选择传感器", second["content"])

    def test_reason_before_step_is_kept_for_later_cycles(self):
        reason = remembered_reason([
            ("message", "画面右侧有可通行间隙，参照物仍在右前方。"),
            ("message", "这一步只向前，避免再向左横移。"),
            ("step", "向前接近右前方的参照物，不改变朝向。"),
            ("message", 'VLN {"verdict":"step","place":"right","range":"mid","reason":"向前"}'),
        ])
        record = cycle_memory(
            3,
            "lx=0.00 ly=0.85 rx=0.00，保持 1.5 秒",
            '{"verdict":"step","place":"right","range":"mid","reason":"向前"}',
            reason,
        )
        text = record["content"]
        self.assertIn("画面右侧有可通行间隙", text)
        self.assertIn("向前接近右前方的参照物", text)
        self.assertLess(text.index("原因："), text.index("已执行指令："))
        self.assertNotIn("VLN {", text)


class StepReportTests(unittest.TestCase):
    def test_terminal_summary_uses_the_accepted_command(self):
        payload = {"ok": True, "accepted": True, "lx": 0.0, "ly": 0.0, "rx": 0.18, "duration_s": 1.0,
                   "command_topic": "/vln/command", "stick_topic": "/vln/stick"}
        wrapped = {"type": "text", "text": json.dumps(payload)}
        report = step_report_from_outputs([("step", output_text(wrapped))])
        self.assertIsNotNone(report)
        self.assertTrue(report.ok)
        self.assertEqual((report.lx, report.ly, report.rx, report.duration_s), (0.0, 0.0, 0.18, 1.0))


class LegacyNavigationVerdictTests(unittest.TestCase):
    def test_only_progress_and_arrival_are_model_verdicts(self):
        for value in ("step", "confirm", "arrived"):
            result = parse_verdict(json.dumps({"verdict": value, "place": "center", "range": "near"}))
            self.assertEqual(result["verdict"], value)
        result = parse_verdict('{"verdict":"abort","place":"center","range":"near","reason":"前方是台阶"}')
        self.assertEqual(result["verdict"], "")
        action = NavigationSession(goal="登上台阶").observe_cycle(result, None)
        self.assertEqual(action.kind, "again")

    def test_near_stair_and_legacy_abort_do_not_cancel_an_accepted_step(self):
        for verdict in ("step", "abort"):
            with self.subTest(verdict=verdict):
                session = NavigationSession(goal="登上台阶")
                action = session.observe_cycle(
                    {"verdict": verdict, "place": "center", "range": "near", "reason": "向前登上台阶"},
                    StepReport(ok=True, ly=0.8, duration_s=5.0),
                )
                self.assertEqual(action.kind, "wait")
                self.assertAlmostEqual(action.seconds, 5.4)

    def test_remote_stops_take_precedence_over_model_verdict(self):
        for error in ("estop", "remote_override", "remote_buttons"):
            with self.subTest(error=error):
                action = NavigationSession(goal="登上台阶").observe_cycle(
                    {"verdict": "step", "place": "center", "range": "near", "reason": "向前"},
                    StepReport(ok=False, error=error),
                )
                self.assertEqual(action.kind, "stop")

    def test_program_can_end_a_session_without_a_model_abort(self):
        session = NavigationSession(goal="登上台阶")
        action = session.stop("超过总时长上限")
        self.assertEqual(action.kind, "stop")
        self.assertIn("超过总时长上限", action.message)

    def test_legacy_arrival_format_keeps_two_observations(self):
        session = NavigationSession(goal="登上台阶")
        verdict = {"verdict": "confirm", "place": "center", "range": "near", "reason": "已登上平台"}
        self.assertEqual(session.observe_cycle(verdict, None).kind, "again")
        verdict["verdict"] = "arrived"
        action = session.observe_cycle(verdict, None)
        self.assertEqual(action.kind, "stop")
        self.assertIn("导航成功", action.message)


if __name__ == "__main__":
    unittest.main()
