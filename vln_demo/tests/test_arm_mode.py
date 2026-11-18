import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from unittest.mock import Mock

from agent_harness.arm_mode import ArmModeBridge
from test_codex_bridge_resilience import bridge


def status(phase, mode=(501, 0), **fields):
    return {"boot": 11, "phase": phase, "mode": mode, "accepted": True, "error": "",
            "reserved": phase == 3, "inhibited": phase != 0, **fields}


class ArmModeTests(unittest.TestCase):
    def setUp(self):
        self.arm = Mock()
        self.mode = Mock()
        self.lidar = Mock()
        self.lidar.clear_for_arm.return_value = {"ok": True}
        self.service = ArmModeBridge(self.arm, self.lidar, self.mode)
        self.engage = {"op": "arm_engage", "owner": "arm_test"}
        self.release = {"op": "arm_release", "owner": "arm_test"}

    def configure(self, source, *, handback=True, restored=None):
        self.events = []
        self.lidar.clear_for_arm.side_effect = lambda _: self.events.append("clear") or {"ok": True}
        self.arm.request.side_effect = [
            {"arm": {"state": "released"}},
            {"arm": {"controller": {"arm_regular_reserved": True, "arm_sdk_available": True}}},
            {"ok": True, "accepted": True, "arm": {"state": "engaging"}},
            {"ok": True, "accepted": True, "arm": {"state": "released", "handback_confirmed": handback}},
        ]
        self.mode.request.side_effect = self.record_modes([
            status(1, source), status(2, source), status(3),
            status(4), restored or status(0, source),
        ])

    def record_modes(self, states):
        stream = iter(states)

        def respond(kind, *_):
            self.events.append(kind)
            return None if kind == 10 else next(stream)

        return respond

    def test_clear_precedes_entry_and_release_confirms_original_mode(self):
        for source in ((501, 0), (802, 0)):
            with self.subTest(source=source):
                self.configure(source)
                start = self.service.request(self.engage)
                self.assertTrue(start["accepted"])
                self.assertTrue(start["mode_transition"]["navigation_cleared"])
                self.assertEqual(self.events, [7, "clear", 8, 2])
                finish = self.service.request(self.release)
                self.assertTrue(finish["released"])
                self.assertTrue(finish["mode_restore_confirmed"])
                self.assertEqual(finish["restored_mode"], source)
                self.assertEqual(self.events, [7, "clear", 8, 2, 9, 2])

    def test_disabled_802_never_clears_queue(self):
        self.arm.request.return_value = {"arm": {"state": "released"}}
        self.mode.request.return_value = status(0, (802, 0), accepted=False, error="arm_mode_switch_disabled")
        self.assertEqual(self.service.request(self.engage)["error"], "arm_mode_switch_disabled")
        self.lidar.clear_for_arm.assert_not_called()

    def test_other_owner_cannot_move_or_release_the_reservation(self):
        self.configure((501, 0))
        self.assertTrue(self.service.request(self.engage)["accepted"])
        for op in ("arm_move", "arm_release"):
            reply = self.service.request({"op": op, "owner": "another_task"})
            self.assertEqual(reply["error"], "arm_reservation_owner_mismatch")
            self.assertFalse(reply["dispatched"])
        self.assertEqual(self.arm.request.call_count, 3)
        self.assertTrue(self.service.request(self.release)["mode_restore_confirmed"])

    def test_unconfirmed_tracker_clear_cannot_enter(self):
        self.configure((802, 0))
        self.lidar.clear_for_arm.side_effect = None
        self.lidar.clear_for_arm.return_value = {"error": "arm_tracker_clear_unconfirmed"}
        self.assertEqual(self.service.request(self.engage)["error"], "arm_tracker_clear_unconfirmed")
        self.assertEqual(self.events, [7, 10])
        self.assertEqual(self.arm.request.call_count, 1)

    def test_release_without_zero_weight_confirmation_never_finishes_reservation(self):
        self.configure((802, 0), handback=False)
        self.assertTrue(self.service.request(self.engage)["accepted"])
        finish = self.service.request(self.release)
        self.assertTrue(finish["released"])
        self.assertFalse(finish["mode_restore_confirmed"])
        self.assertEqual(self.events, [7, "clear", 8, 2, 10])

    def test_mode_restore_failure_reports_arm_already_released(self):
        self.configure((802, 0), restored=status(5, error="arm_mode_sdk_refused"))
        self.assertTrue(self.service.request(self.engage)["accepted"])
        finish = self.service.request(self.release)
        self.assertTrue(finish["released"])
        self.assertFalse(finish["mode_restore_confirmed"])
        self.assertEqual(finish["error"], "arm_mode_sdk_refused")

    def test_cancel_reaches_preparation_through_actual_bridge_dispatch(self):
        entered = threading.Event()
        self.events = []
        self.mode.request.side_effect = self.record_modes([status(1, (802, 0))])
        self.arm.request.side_effect = [{"arm": {"state": "released"}}, {"ok": True}]

        def clear(cancelled):
            entered.set()
            if cancelled.wait(2):
                return {"error": "arm_mode_aborted"}
            raise RuntimeError("cancel did not reach arm preparation")

        self.lidar.clear_for_arm.side_effect = clear
        with bridge(node=SimpleNamespace(arm_mode=self.service)) as request, ThreadPoolExecutor() as client:
            engage = client.submit(request, self.engage)
            self.assertTrue(entered.wait(1))
            self.assertTrue(request({"op": "arm_cancel", "owner": "arm_test"}, timeout_ms=1000)["cancelled"])
            self.assertEqual(engage.result()["error"], "arm_mode_aborted")
        self.assertEqual(self.events, [7, 10])


if __name__ == "__main__":
    unittest.main()
