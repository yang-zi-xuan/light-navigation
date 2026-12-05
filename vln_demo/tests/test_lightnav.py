import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from agent_harness.lightnav import LightNavClient, LightNavNavigation, Pose2D, Prediction


PERIOD_NS = 100_000_000
FORWARD = Prediction(tuple(Pose2D(0.1 * i, 0.2, math.pi / 4) for i in range(1, 11)), 0.1, False)
STOP = Prediction(tuple(Pose2D(0, 0, 0) for _ in range(10)), 0.1, True)


class ClientTest(unittest.TestCase):
    def test_gateway_uses_mdns_by_default_and_allows_an_explicit_url(self):
        with patch.dict(os.environ):
            os.environ.pop("LIGHTNAV_BASE_URL", None)
            self.assertEqual(LightNavClient().url, "https://lightnav-renlab.local:8051/v1")

        with patch.dict(os.environ, {"LIGHTNAV_BASE_URL": "https://192.168.43.23:8051/v1/"}):
            self.assertEqual(LightNavClient().url, "https://192.168.43.23:8051/v1")

    def test_request_contains_ordered_frames_and_uses_https(self):
        class Response:
            def __enter__(self):
                from io import StringIO
                return StringIO(json.dumps({"choices": [{"message": {
                    "content": json.dumps({"waypoints": [[0.2, 0.1, 0.3]] * 10,
                                           "waypoint_dt_s": 0.12, "stop": False})
                }}]}))

            def __exit__(self, *_exc):
                return False

        class Opener:
            def open(self, request, timeout):
                self.request = request
                return Response()

        with tempfile.TemporaryDirectory() as root:
            key = Path(root) / "key"
            key.write_text("fixture-secret", encoding="utf-8")
            client = LightNavClient(url="https://fixture.invalid/v1", api_key_file=key)
            client._opener = opener = Opener()
            result = client.predict("璧板埌闂ㄥ彛", (b"a", b"b"))
        request = opener.request
        body = json.loads(request.data)
        self.assertFalse(body["stream"])
        self.assertEqual(body["model"], "lightnav-0.5")
        self.assertEqual(request.full_url, "https://fixture.invalid/v1/chat/completions")
        self.assertEqual(request.get_header("Authorization"), "Bearer fixture-secret")
        messages = body["messages"][0]["content"]
        self.assertEqual(messages[0]["text"], "璧板埌闂ㄥ彛")
        self.assertEqual([part["image_url"]["url"] for part in messages[1:]],
                         ["data:image/jpeg;base64,YQ==", "data:image/jpeg;base64,Yg=="])
        self.assertEqual(len(result.waypoints), 10)
        self.assertEqual(result.waypoint_dt_s, 0.12)

    def test_rejects_invalid_response(self):
        for waypoint in ([0, 1], [0, 1, float("nan")], [0, 1, True]):
            with self.subTest(waypoint=waypoint), self.assertRaises(ValueError):
                Prediction.from_response({"choices": [{"message": {"content": json.dumps({
                    "waypoints": [waypoint] * 10, "waypoint_dt_s": 0.1, "stop": False,
                })}}]})


class SchedulingTest(unittest.TestCase):
    def setUp(self):
        self.calls = Queue()
        self.answers = Queue()
        self.trajectories = Queue()
        self.stops = []
        self.cancel_ok = True
        self.navigator = LightNavNavigation(
            predict=self.predict, publish=self.publish, cancel_tracker=self.cancel)
        self.addCleanup(self.navigator.close)

    def publish(self, trajectory):
        self.navigator.update_tracker_status({
            "request_id": trajectory.request_id, "trajectory_sequence": trajectory.sequence, "has_path": True,
        })
        self.trajectories.put(trajectory)

    def predict(self, instruction, frames):
        self.calls.put((instruction, frames))
        answer = self.answers.get(timeout=3)
        if isinstance(answer, Exception):
            raise answer
        return answer

    def cancel(self):
        self.stops.append(True)
        return {"stopped": self.cancel_ok, "reason": "stopped" if self.cancel_ok else "tracker_unavailable"}

    def frames(self, first, last):
        for index in range(first, last + 1):
            stamp = index * PERIOD_NS
            self.navigator.add_odometry(stamp - 1, 10, 20, math.pi / 2)
            self.navigator.add_frame(stamp, str(index).encode())
            self.navigator.add_odometry(stamp + 1, 10, 20, math.pi / 2)

    def bound(self, token, last):
        self.assertTrue(self.navigator.bind_observation(token, last * PERIOD_NS))
        return token

    def waiter(self, check):
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            value = check()
            if value:
                return value
            threading.Event().wait(0.005)
        self.fail("timed out waiting for expected result")

    def test_frame_updates_coalesce_while_active_result_can_commit(self):
        self.frames(1, 9)
        request = self.navigator.navigate("door", self.bound("obs", 8))
        text, first = self.calls.get(timeout=2)
        self.assertEqual((text, first), ("door", tuple(str(i).encode() for i in range(1, 9))))
        self.frames(10, 13)
        self.answers.put(FORWARD)
        first_path = self.trajectories.get(timeout=2)
        self.assertEqual(first_path.request_id, request["request_id"])
        self.assertEqual(first_path.stamp_ns, 8 * PERIOD_NS)
        self.assertAlmostEqual(first_path.waypoints[0].x, 9.8)
        self.assertAlmostEqual(first_path.waypoints[0].y, 20.1)
        self.assertAlmostEqual(first_path.waypoints[0].yaw, 3 * math.pi / 4)
        _, latest = self.calls.get(timeout=2)
        self.assertEqual(latest, tuple(str(i).encode() for i in range(6, 14)))
        self.answers.put(FORWARD)
        replacement = self.trajectories.get(timeout=2)
        self.assertEqual(replacement.stamp_ns, 13 * PERIOD_NS)
        self.assertGreater(replacement.sequence, first_path.sequence)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)

    def test_latest_instruction_and_explicit_stop_fence_late_results(self):
        self.frames(1, 8)
        old = self.navigator.navigate("first", self.bound("obs-a", 8))
        self.assertEqual(self.calls.get(timeout=2)[0], "first")
        self.answers.put(FORWARD)
        self.trajectories.get(timeout=2)
        self.frames(9, 9)
        self.assertEqual(self.calls.get(timeout=2)[0], "first")
        mid = self.navigator.navigate("second", self.bound("obs-b", 9))
        latest = self.navigator.navigate("third", self.bound("obs-c", 9))
        self.assertEqual(self.navigator.query(mid["request_id"])["state"], "superseded")
        self.assertEqual(self.navigator.status()["tracking_request_id"], old["request_id"])
        self.answers.put(FORWARD)
        self.assertEqual(self.calls.get(timeout=2)[0], "third")
        with self.assertRaises(Empty):
            self.trajectories.get(timeout=0.08)
        self.assertTrue(self.navigator.stop("operator")["stopped"])
        self.answers.put(FORWARD)
        self.waiter(lambda: self.navigator.status()["inference_request_id"] is None)
        self.assertEqual(self.navigator.query(latest["request_id"])["state"], "stopped")
        self.assertIsNone(self.navigator.status()["tracking_request_id"])
        self.assertTrue(self.trajectories.empty())

    def test_failed_prediction_leaves_path_until_model_stop(self):
        self.frames(1, 8)
        request = self.navigator.navigate("door", self.bound("obs", 8))
        self.calls.get(timeout=2)
        self.answers.put(FORWARD)
        tracked = self.trajectories.get(timeout=2)
        self.frames(9, 9)
        self.calls.get(timeout=2)
        self.answers.put(RuntimeError("service timeout"))
        self.waiter(lambda: self.navigator.status()["inference_error"])
        self.assertEqual(self.navigator.status()["tracking_request_id"], request["request_id"])
        self.navigator.update_tracker_status({
            "request_id": request["request_id"], "trajectory_sequence": tracked.sequence,
            "reason": "goal_reached",
        })
        self.assertEqual(self.navigator.query(request["request_id"])["state"], "reached")
        self.frames(10, 10)
        self.calls.get(timeout=2)
        self.answers.put(STOP)
        self.waiter(lambda: self.navigator.query(request["request_id"])["state"] == "stopped")
        self.assertEqual(self.navigator.query(request["request_id"])["reason"], "model_stop")
        self.assertTrue(self.stops)

    def test_late_status_does_not_overwrite_unconfirmed_stop(self):
        self.frames(1, 8)
        request = self.navigator.navigate("door", self.bound("obs", 8))
        self.calls.get(timeout=2)
        self.answers.put(FORWARD)
        tracked = self.trajectories.get(timeout=2)
        self.cancel_ok = False
        self.assertFalse(self.navigator.stop("operator")["stopped"])
        self.navigator.update_tracker_status({
            "request_id": request["request_id"], "trajectory_sequence": tracked.sequence,
            "reason": "goal_reached",
        })
        self.assertEqual(self.navigator.query(request["request_id"])["state"], "stop_unconfirmed")

    def test_motion_waits_for_camera_time_pose_and_complete_frame_window(self):
        self.frames(1, 5)
        self.assertFalse(self.navigator.bind_observation("incomplete", 5 * PERIOD_NS))
        self.frames(12, 18)
        self.assertFalse(self.navigator.bind_observation("gap", 18 * PERIOD_NS))
        stamp = 19 * PERIOD_NS
        self.navigator.add_frame(stamp, b"19")
        self.navigator.navigate("door", self.bound("after-gap", 19))
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)
        self.navigator.add_odometry(stamp + PERIOD_NS, 10, 20, math.pi / 2)
        self.assertEqual(self.calls.get(timeout=2)[1][0], b"12")
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, stamp)


if __name__ == "__main__":
    unittest.main()
