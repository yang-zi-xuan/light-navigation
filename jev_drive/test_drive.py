"""Offline tests: no network, no bridge, no robot. Run with run_jev_drive.sh --test."""
import io
import json
import tempfile
import unittest
from pathlib import Path

import bridge
import drive
import policy
from jev_client import JevError

CONFIG = Path(__file__).resolve().parent / "config.toml"


def answers(action, confidence=0.9, stairs=0.05):
    probabilities = {name: 0.02 for name in policy.ACTIONS}
    probabilities[action] = 0.88
    return {"action": {"choice": action, "confidence": confidence, "probabilities": probabilities},
            "stairs": stairs}


class PolicyTest(unittest.TestCase):
    def test_request_names_every_action_and_the_state_fields(self):
        questions = policy.questions()
        self.assertEqual(tuple(questions["action"]["criteria"]), policy.ACTIONS)
        self.assertEqual(questions["stairs"]["type"], "noul")
        self.assertEqual(policy.context("go", ("a", "b")), {"task": "go", "rules": ["a", "b"]})

    def test_a_confident_choice_runs(self):
        decision = policy.decide(answers("turn_left"), 0.5, 0.5)
        self.assertEqual((decision.execute, decision.held), ("turn_left", None))

    def test_code_only_removes_movements(self):
        self.assertEqual(policy.decide(answers("forward", confidence=0.3), 0.5, 0.5).held, "low_confidence")
        self.assertEqual(policy.decide(answers("forward", stairs=0.9), 0.5, 0.5).held, "stairs_ahead")
        # Stairs only veto walking forward; turning away from them is allowed.
        self.assertEqual(policy.decide(answers("turn_right", stairs=0.9), 0.5, 0.5).execute, "turn_right")
        stop = policy.decide(answers("stop", confidence=0.1), 0.5, 0.5)
        self.assertEqual((stop.execute, stop.held), (None, "stop"))

    def test_an_unknown_action_is_an_error(self):
        with self.assertRaises(ValueError):
            policy.decide(answers("jump"), 0.5, 0.5)


class ConfigTest(unittest.TestCase):
    def test_shipped_config_plans_every_movement(self):
        settings = drive.load_settings(CONFIG)
        self.assertEqual(set(settings.moves), set(policy.ACTIONS) - {"stop"})
        forward, back = settings.moves["forward"], settings.moves["backward"]
        left, right = settings.moves["left"], settings.moves["right"]
        turn_left, turn_right = settings.moves["turn_left"], settings.moves["turn_right"]
        # Joystick axes: ly forward, lx and rx positive to the right.
        self.assertGreater(forward.wire[0]["ly"], 0)
        self.assertLess(back.wire[0]["ly"], 0)
        self.assertLess(left.wire[0]["lx"], 0)
        self.assertGreater(right.wire[0]["lx"], 0)
        self.assertLess(turn_left.wire[0]["rx"], 0)
        self.assertGreater(turn_right.wire[0]["rx"], 0)
        for move in settings.moves.values():
            self.assertEqual(len(move.wire), 1)
            # Held a little longer than asked, to cover the startup lag.
            self.assertGreater(move.hold_s, move.duration_s)
            self.assertLess(move.hold_s, move.duration_s + 0.5)
            self.assertEqual(sum(1 for axis in ("lx", "ly", "rx") if move.wire[0][axis]), 1)

    def test_speeds_the_controller_cannot_deliver_are_refused(self):
        for name, table in (("forward", {"speed_m_s": 0.1, "duration_s": 1.0}),      # too slow to respond
                            ("forward", {"speed_m_s": 1.5, "duration_s": 1.0}),      # above the limit
                            ("turn_left", {"speed_deg_s": 10.0, "duration_s": 1.0}),
                            ("left", {"speed_m_s": 0.25, "duration_s": 4.0}),        # too long to run blind
                            ("left", {"speed_m_s": -0.25, "duration_s": 1.0}),
                            ("backward", {"duration_s": 1.0}),
                            ("right", None)):
            with self.assertRaises(drive.ConfigError, msg=(name, table)):
                drive.plan_action(name, table)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def ns(self):
        return int(self.now * 1e9)

    def sleep(self, seconds):
        self.now += seconds


class Camera:
    """A new picture every second, like the phone camera."""

    def __init__(self, clock):
        self.clock, self.error = clock, None

    def frame(self):
        if self.error:
            return {"ok": False, "error": self.error}
        second = int(self.clock.now)
        return {"ok": True, "jpeg": b"frame-%d" % second, "received_ns": int(second * 1e9)}


class Jev:
    def __init__(self, clock, script):
        self.clock, self.script, self.asked = clock, list(script), []

    def ask(self, jpeg, questions, context):
        self.asked.append((jpeg, context))
        self.clock.now += 0.4
        outcome = self.script.pop(0) if self.script else answers("stop")
        if isinstance(outcome, Exception):
            raise outcome
        return {"answers": outcome, "model": "jev-1.14.0", "input_tokens": 1500, "latency_s": 0.4}


class Outlet:
    """The direct-move outlet: one step at a time, finished when its time is up."""

    owner = "jev_drive_test"

    def __init__(self, clock, refuse=None, interrupt=None):
        self.clock, self.refuse, self.interrupt = clock, refuse, interrupt
        self.steps, self.cancels, self.ends = [], [], {}

    def step(self, request_id, wire, plan, reason):
        if self.refuse == "silence":
            return {"ok": False, "error": "bridge_unavailable", "transport_unknown": True}
        if self.refuse:
            return {"ok": False, "accepted": False, "status": "rejected", "error": self.refuse}
        self.steps.append((request_id, wire, self.clock.now))
        self.ends[request_id] = self.clock.now + wire[0]["duration_s"]
        return {"ok": True, "accepted": True, "status": "executing", "duration_s": wire[0]["duration_s"]}

    def query(self, request_id):
        if self.interrupt:
            return {"found": True, "status": "interrupted", "reason": self.interrupt}
        done = self.clock.now >= self.ends[request_id]
        return {"found": True, "status": "finished" if done else "executing", "reason": "duration_elapsed"}

    def cancel(self, reason):
        self.cancels.append(reason)
        return {"ok": True}


class DriverTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.settings = drive.load_settings(CONFIG)
        self.recorder = drive.Recorder(Path(self.directory.name), out=io.StringIO())
        self.addCleanup(self.recorder.close)

    def driver(self, jev, outlet, camera=None, **options):
        return drive.Driver(camera or Camera(self.clock), jev, outlet, self.recorder, self.settings,
                            "walk down the corridor", ("no stairs",), clock=self.clock, clock_ns=self.clock.ns,
                            sleep=self.clock.sleep, **options)

    def steps(self):
        log = (Path(self.directory.name) / "steps.jsonl").read_text(encoding="utf-8").splitlines()
        return [row for row in map(json.loads, log) if row["event"] == "step"]

    def test_moves_step_by_step_and_ends_when_jev_stops(self):
        jev = Jev(self.clock, [answers("forward"), answers("turn_left"), answers("stop"), answers("stop")])
        outlet = Outlet(self.clock)
        driver = self.driver(jev, outlet)
        self.assertEqual(driver.run(), "jev_stop")
        self.assertEqual([wire for _, wire, _ in outlet.steps],
                         [self.settings.moves["forward"].wire, self.settings.moves["turn_left"].wire])
        self.assertEqual(jev.asked[0][1], {"task": "walk down the corridor", "rules": ["no stairs"]})
        self.assertEqual((driver.decisions, driver.executed), (4, 2))
        self.assertEqual([row["action"] for row in self.steps()], ["forward", "turn_left", "stop", "stop"])
        self.assertEqual(self.steps()[0]["outcome"], {"status": "finished", "reason": "duration_elapsed"})
        self.assertTrue((Path(self.directory.name) / "frames" / "000001.jpg").exists())
        self.assertEqual(outlet.cancels, ["jev_drive ended"])

    def test_the_next_decision_uses_a_picture_from_after_the_step(self):
        jev = Jev(self.clock, [answers("forward"), answers("forward")])
        outlet = Outlet(self.clock)
        self.driver(jev, outlet).run()
        first_end = outlet.ends[outlet.steps[0][0]]
        second_picture_s = int(jev.asked[1][0].split(b"-")[1])
        self.assertGreaterEqual(second_picture_s, first_end + self.settings.settle_s)

    def test_no_step_overlaps_another(self):
        jev = Jev(self.clock, [answers("forward")] * 5)
        outlet = Outlet(self.clock)
        self.driver(jev, outlet).run()
        starts = [started for _, _, started in outlet.steps]
        ends = [outlet.ends[request_id] for request_id, _, _ in outlet.steps]
        self.assertEqual(len(starts), 5)
        self.assertTrue(all(start >= end for start, end in zip(starts[1:], ends)))
        self.assertEqual(len({request_id for request_id, _, _ in outlet.steps}), 5)

    def test_unsure_or_stairs_means_standing_still(self):
        script = [answers("forward", confidence=0.2), answers("forward", stairs=0.95)] + [answers("left", 0.1)] * 5
        jev, outlet = Jev(self.clock, script), Outlet(self.clock)
        self.assertEqual(self.driver(jev, outlet).run(), "undecided")
        self.assertEqual(outlet.steps, [])
        self.assertEqual([row["held"] for row in self.steps()[:2]], ["low_confidence", "stairs_ahead"])
        self.assertEqual(len(self.steps()), self.settings.hold_limit)
        # Each held decision waited for a different picture.
        self.assertEqual(len({jpeg for jpeg, _ in jev.asked}), len(jev.asked))

    def test_takeover_or_pause_ends_the_run(self):
        for refusal in ("manual_takeover", "paused", "actuator_bridge_unavailable"):
            outlet = Outlet(self.clock, refuse=refusal)
            reason = self.driver(Jev(self.clock, [answers("forward")] * 3), outlet).run()
            self.assertEqual(reason, "step_rejected:" + refusal)
            self.assertEqual(outlet.steps, [])
        outlet = Outlet(self.clock, interrupt="manual_takeover")
        driver = self.driver(Jev(self.clock, [answers("forward")] * 3), outlet)
        self.assertEqual(driver.run(), "step_interrupted:manual_takeover")
        self.assertEqual((len(outlet.steps), driver.executed), (1, 0))

    def test_an_unanswered_step_is_cancelled_not_repeated(self):
        outlet = Outlet(self.clock, refuse="silence")
        reason = self.driver(Jev(self.clock, [answers("forward")] * 3), outlet).run()
        self.assertEqual(reason, "step_unknown:bridge_unavailable")
        self.assertEqual(outlet.cancels, ["jev_drive ended"])

    def test_a_failed_request_moves_nothing(self):
        busy = JevError("busy", "overloaded", 529)
        jev, outlet = Jev(self.clock, [busy, answers("forward"), busy] + [busy] * 5), Outlet(self.clock)
        self.assertEqual(self.driver(jev, outlet).run(), "api_unavailable")
        self.assertEqual(len(outlet.steps), 1)
        jev, outlet = Jev(self.clock, [JevError("auth", "bad key", 401)]), Outlet(self.clock)
        self.assertEqual(self.driver(jev, outlet).run(), "api_key_refused")
        self.assertEqual(outlet.steps, [])

    def test_limits_bound_real_motion(self):
        jev, outlet = Jev(self.clock, [answers("forward")] * 100), Outlet(self.clock)
        self.assertEqual(self.driver(jev, outlet).run(), "max_steps")
        self.assertEqual(len(outlet.steps), self.settings.max_steps)
        self.settings = drive.Settings(**{**self.settings.__dict__, "max_seconds": 10.0})
        jev, outlet = Jev(self.clock, [answers("forward")] * 100), Outlet(self.clock)
        self.assertEqual(self.driver(jev, outlet).run(), "max_seconds")
        self.assertLess(len(outlet.steps), 8)

    def test_a_dead_camera_ends_the_run(self):
        camera = Camera(self.clock)
        camera.error = "No color frame received"
        outlet = Outlet(self.clock)
        reason = self.driver(Jev(self.clock, []), outlet, camera).run()
        self.assertEqual(reason, "no_camera:No color frame received")
        self.assertEqual(outlet.steps, [])

    def test_operator_stop_cancels_the_running_step(self):
        outlet = Outlet(self.clock)
        stopped = lambda: bool(outlet.steps)  # the operator presses Ctrl+C once the robot moves
        reason = self.driver(Jev(self.clock, [answers("forward")] * 3), outlet, stopped=stopped).run()
        self.assertEqual(reason, "step_cancelled:operator_stop")
        self.assertEqual(outlet.cancels, ["operator stop", "jev_drive ended"])

    def test_decide_only_never_touches_the_outlet_and_keeps_watching(self):
        jev = Jev(self.clock, [answers("forward"), answers("stop"), answers("stop"), answers("stop"), answers("left")])
        ticks = iter(range(100))
        driver = self.driver(jev, None, stopped=lambda: next(ticks) > 40)
        self.assertEqual(driver.run(), "operator_stop")
        self.assertGreaterEqual(driver.decisions, 5)  # three stops in a row did not end it
        self.assertEqual(driver.executed, 0)
        self.assertNotIn("outcome", self.steps()[0])
        self.assertEqual(self.steps()[0]["move"]["text"], "0.4 m/s × 1 s")

    def test_replay_decides_on_each_recorded_frame_once(self):
        root = Path(self.directory.name) / "recorded"
        root.mkdir()
        for name in ("b.jpg", "a.jpg"):
            (root / name).write_bytes(name.encode())
        jev = Jev(self.clock, [answers("forward"), answers("turn_right")])
        frames = drive.ReplayFrames(sorted(root.glob("*.jpg")), clock_ns=self.clock.ns)
        self.assertEqual(self.driver(jev, None, frames).run(), "replay_finished")
        self.assertEqual([jpeg for jpeg, _ in jev.asked], [b"a.jpg", b"b.jpg"])
        self.assertTrue(self.steps()[1]["frame"].endswith("b.jpg"))


class BridgeTest(unittest.TestCase):
    def bridge_with(self, replies):
        instance = bridge.Bridge("ipc:///nowhere", owner="jev_drive_test")
        sent = []

        def rpc(request, timeout_ms=1500):
            sent.append(request)
            return replies.pop(0)

        instance.rpc = rpc
        return instance, sent

    def test_frame_keeps_the_picture_and_drops_the_lidar_pose(self):
        instance, _ = self.bridge_with([{"ok": True, "jpeg_base64": "anBlZw==", "receive_time_ns": 123,
                                         "robot_pose": {"available": True, "x": 1.0, "y": 2.0, "yaw": 0.1}}])
        self.assertEqual(instance.frame(), {"ok": True, "jpeg": b"jpeg", "received_ns": 123})
        instance, _ = self.bridge_with([{"ok": False, "error": "No color frame received"}])
        self.assertEqual(instance.frame(), {"ok": False, "error": "No color frame received"})

    def test_outlet_must_be_ready_and_free_of_a_lidar_route(self):
        ready = {"available": True}
        for state, expected in (
                ({"ok": False, "error": "navigation_not_received", "control": {"available": False, "reason": "actuator_bridge_not_seen"}},
                 (False, "actuator_bridge_not_seen")),
                ({"ok": False, "control": {"available": False, "reason": "manual_takeover"}}, (False, "manual_takeover")),
                ({"ok": False, "error": "bridge_unavailable", "transport_unknown": True}, (False, "bridge_unavailable")),
                # Lidar down, outlet up: the case this experiment is meant for.
                ({"ok": False, "error": "navigation_not_received", "control": ready}, (True, None)),
                ({"ok": True, "control": ready, "waypoint_queue": {"intermediates": [], "final_goal": None},
                  "active_goal": None}, (True, None)),
                ({"ok": True, "control": ready, "waypoint_queue": {"intermediates": [], "final_goal": {"id": "F"}}},
                 (False, "lidar_route_pending")),
                ({"ok": True, "control": ready, "active_goal": {"goal_id": "g"}}, (False, "lidar_route_pending"))):
            instance, _ = self.bridge_with([state])
            self.assertEqual(instance.outlet(), expected, state)

    def test_step_request_matches_the_direct_move_channel(self):
        instance, sent = self.bridge_with([{"ok": True, "accepted": True}, {"ok": True}])
        move = drive.load_settings(CONFIG).moves["forward"]
        instance.step("jev_drive_test_0001", move.wire, move.plan, "why")
        request = sent[0]
        self.assertEqual(request["op"], "manual_step")
        self.assertEqual((request["owner_id"], request["request_id"]), ("jev_drive_test", "jev_drive_test_0001"))
        self.assertEqual(request["segments"], move.wire)
        self.assertEqual(set(request["segments"][0]), {"lx", "ly", "rx", "duration_s"})
        instance.cancel("stop")
        self.assertEqual(sent[1], {"op": "cancel_manual_step", "goal_id": "", "owner_id": "jev_drive_test",
                                   "reason": "stop"})


if __name__ == "__main__":
    unittest.main()
