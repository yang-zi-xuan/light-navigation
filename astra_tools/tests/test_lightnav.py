import gzip
import hashlib
from http.client import RemoteDisconnected
from io import BytesIO
import json
import math
import os
from pathlib import Path
from queue import Empty, Queue
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError

from agent_harness.decision_journal import DecisionJournal, task_directory
from agent_harness.lightnav import LightNavClient, LightNavNavigation, Pose2D, Prediction


PERIOD_NS = 100_000_000
FORWARD = Prediction(tuple(Pose2D(0.1 * i, 0.2, math.pi / 4) for i in range(1, 11)), 0.1, False)
TURN_THEN_FORWARD = Prediction(tuple(Pose2D(0, 0.1 * i, math.pi / 2) for i in range(1, 11)), 0.1, False)
STOP = Prediction(tuple(Pose2D(0, 0, 0) for _ in range(10)), 0.1, True)


class ClientTest(unittest.TestCase):
    def test_gateway_uses_mdns_by_default_and_allows_an_explicit_url(self):
        with patch.dict(os.environ):
            os.environ.pop("LIGHTNAV_BASE_URL", None)
            self.assertEqual(LightNavClient().url, "https://lightnav-renlab.local:8051/v1")

        with patch.dict(os.environ, {"LIGHTNAV_BASE_URL": "https://192.168.43.23:8051/v1/"}):
            self.assertEqual(LightNavClient().url, "https://192.168.43.23:8051/v1")

    def client(self, *, gzip_requests="0"):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        key = Path(temp.name) / "key"
        key.write_text("fixture-secret", encoding="utf-8")
        ca = Path(temp.name) / "ca.pem"
        tls = self.enter_patch("agent_harness.lightnav.ssl.create_default_context")
        factory = self.enter_patch("agent_harness.lightnav.HTTPSConnection")
        with patch.dict(os.environ, {"LIGHTNAV_GZIP_REQUESTS": gzip_requests}):
            client = LightNavClient(url="https://fixture.invalid:8051/v1", api_key_file=key, ca_file=ca)
        self.addCleanup(client.close)
        return client, factory, tls

    def enter_patch(self, target):
        patcher = patch(target)
        self.addCleanup(patcher.stop)
        return patcher.start()

    def response(self, status=200):
        response = BytesIO(json.dumps({"id": "reply1", "usage": {"total_tokens": 42}, "choices": [{
            "finish_reason": "stop", "message": {"reasoning_content": "hidden", "content": json.dumps({
                "waypoints": [[0.2, 0.1, 0.3]] * 10, "waypoint_dt_s": 0.12, "stop": False,
            })},
        }]}).encode("utf-8"))
        response.status = status
        response.reason = "fixture status"
        response.headers = {"Location": "https://other.invalid/"} if status == 302 else {}
        return response

    def connection(self, *responses):
        connection = Mock(host="fixture.invalid", port=8051, sock=None)

        def connect(*_args, **_kwargs):
            connection.sock = object()

        connection.request.side_effect = connect
        connection.getresponse.side_effect = responses
        return connection

    def test_requests_reuse_one_verified_https_connection_and_preserve_order(self):
        client, factory, tls = self.client()
        connection = factory.return_value = self.connection(self.response(), self.response())
        result = client.predict("走到门口", (b"a", b"b"))
        client.predict("Next", (b"c",))
        tls.assert_called_once_with(cafile=str(client.ca_file))
        factory.assert_called_once_with("fixture.invalid", 8051, timeout=6.0, context=tls.return_value)
        params, options = connection.request.call_args_list[0]
        self.assertEqual(params, ("POST", "/v1/chat/completions"))
        self.assertEqual(options["headers"], {"Authorization": "Bearer fixture-secret",
                                              "Content-Type": "application/json"})
        body = json.loads(options["body"])
        self.assertFalse(body["stream"])
        self.assertEqual(body["model"], "lightnav-0.5")
        self.assertEqual(body["response_format"], {"type": "json_object"})
        messages = body["messages"][0]["content"]
        self.assertEqual(messages[0]["text"], "走到门口")
        self.assertEqual([part["image_url"]["url"] for part in messages[1:]],
                         ["data:image/jpeg;base64,YQ==", "data:image/jpeg;base64,Yg=="])
        self.assertEqual(len(result.waypoints), 10)
        self.assertEqual(result.waypoint_dt_s, 0.12)
        self.assertEqual(result.response_metadata,
                         {"id": "reply1", "finish_reason": "stop", "usage": {"total_tokens": 42}})
        client.close()
        connection.close.assert_called_once()

    def test_gzip_is_opt_in_and_body_limit_applies_before_compressing(self):
        client, factory, _ = self.client(gzip_requests="1")
        connection = factory.return_value = self.connection(self.response())
        client.predict("Go", (b"a" * 300,))
        request = connection.request.call_args.kwargs
        self.assertEqual(request["headers"]["Content-Encoding"], "gzip")
        content = json.loads(gzip.decompress(request["body"]))["messages"][0]["content"]
        self.assertEqual(content[1]["image_url"]["url"], "data:image/jpeg;base64," + "YWFh" * 100)
        with patch("agent_harness.lightnav.MAX_REQUEST_BYTES", len(request["body"]) + 1):
            with self.assertRaisesRegex(ValueError, "request exceeds 64 MiB"):
                client.predict("Go", (b"a" * 300,))
        self.assertEqual(connection.request.call_count, 1)

    def test_retries_closed_reused_socket_once(self):
        client, factory, _ = self.client()
        old = self.connection(self.response(), RemoteDisconnected("idle socket closed"))
        replacement = self.connection(self.response())
        factory.side_effect = [old, replacement]
        client.predict("First", (b"a",))
        client.predict("Go", (b"b",))
        self.assertEqual(factory.call_count, 2)
        old.close.assert_called_once()
        self.assertEqual(replacement.request.call_args, old.request.call_args)

    def test_netnav_does_not_replay_a_post_after_a_lost_response(self):
        client, factory, _ = self.client()
        connection = factory.return_value = self.connection(self.response(), RemoteDisconnected("lost reply"))
        client.predict("first", (b"a",))
        with self.assertRaisesRegex(RuntimeError, "LightNav connection failed"):
            client.predict("pinned", (b"b",), retry_reused=False)
        self.assertEqual(connection.request.call_count, 2)
        factory.assert_called_once()

    def test_does_not_retry_fresh_disconnect_or_timeout(self):
        for responses in ((RemoteDisconnected("fresh socket closed"),),
                          (self.response(), TimeoutError("prediction took too long"))):
            with self.subTest(responses=responses):
                client, factory, _ = self.client()
                factory.return_value = self.connection(*responses)
                if len(responses) > 1:
                    client.predict("First", (b"a",))
                with self.assertRaisesRegex(RuntimeError, "LightNav connection failed"):
                    client.predict("Go", (b"b",))
                self.assertEqual(factory.call_count, 1)
                self.assertEqual(factory.return_value.request.call_count, len(responses))

    def test_http_error_is_reported_without_following_redirect(self):
        client, factory, _ = self.client()
        connection = factory.return_value = self.connection(self.response(302))
        with self.assertRaisesRegex(RuntimeError, "LightNav HTTP 302") as error:
            client.predict("Go", (b"a",))
        self.assertIsInstance(error.exception.__cause__, HTTPError)
        self.assertEqual(error.exception.__cause__.code, 302)
        connection.request.assert_called_once()
        connection.close.assert_called_once()

    def test_rejects_invalid_response(self):
        for waypoint in ([0, 1], [0, 1, float("nan")], [0, 1, True]):
            with self.subTest(waypoint=waypoint), self.assertRaises(ValueError):
                Prediction.from_response({"choices": [{"message": {"content": json.dumps({
                    "waypoints": [waypoint] * 10, "waypoint_dt_s": 0.1, "stop": False,
                })}}]})

    def test_action_validation_accepts_waypoint_tuples_and_rejects_invalid_timing(self):
        waypoints = tuple((point.x, point.y, point.yaw) for point in FORWARD.waypoints)
        self.assertEqual(Prediction.from_actions(waypoints, 0.1, False), FORWARD)
        for dt, stop in ((0, False), (float("inf"), False), (0.1, 1)):
            with self.subTest(dt=dt, stop=stop), self.assertRaises(ValueError):
                Prediction.from_actions(waypoints, dt, stop)


class SchedulingTest(unittest.TestCase):
    def setUp(self):
        self.calls = Queue()
        self.answers = Queue()
        self.trajectories = Queue()
        self.stops = []
        self.cancel_ok = True
        self.events = []
        self.navigator = self.make_navigator()

    def make_navigator(self, multiview=None):
        navigator = LightNavNavigation(
            predict=self.predict, publish=self.publish, cancel_tracker=self.cancel, journal=self,
            multiview=multiview)
        self.addCleanup(navigator.close)
        return navigator

    def enable_multiview(self):
        self.navigator.close()
        backend = SimpleNamespace(sources=("color", "phone"), max_sync_skew_ns=5,
                                  predict=Mock(side_effect=self.predict))
        self.navigator = self.make_navigator(multiview=backend)
        return backend

    def emit(self, event, **fields):
        self.events.append({"event": event, **fields})
        return True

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

    def frames(self, first, last, source="phone"):
        for index in range(first, last + 1):
            stamp = index * PERIOD_NS
            self.navigator.add_frame(source, stamp, str(index).encode())

    def bound(self, token, index, source="phone"):
        self.assertTrue(self.navigator.bind_observation(token, source, index * PERIOD_NS, str(index).encode()))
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
        request = self.navigator.navigate("door", [self.bound("obs", 8)])
        text, first = self.calls.get(timeout=2)
        self.assertEqual((text, first), ("door", (b"8",)))
        self.frames(10, 13)
        self.answers.put(FORWARD)
        first_path = self.trajectories.get(timeout=2)
        self.assertEqual(first_path.request_id, request["request_id"])
        self.assertEqual(first_path.stamp_ns, 8 * PERIOD_NS)
        self.assertEqual(first_path.waypoints, FORWARD.waypoints)
        self.assertEqual(first_path.waypoint_dt_s, FORWARD.waypoint_dt_s)
        _, latest = self.calls.get(timeout=2)
        self.assertEqual(latest, (b"13",))
        self.answers.put(FORWARD)
        replacement = self.trajectories.get(timeout=2)
        self.assertEqual(replacement.stamp_ns, 13 * PERIOD_NS)
        self.assertGreater(replacement.sequence, first_path.sequence)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)

    def test_netnav_uses_only_the_selected_image_through_receipt(self):
        image = b"selected"
        self.navigator.add_frame("phone", 200, b"newer", 2_000)
        request_id = self.navigator.navigate_selected("door", "picked", "phone", image, 1_000,
                                                      call_id="tool-call")["request_id"]
        self.assertEqual(self.calls.get(timeout=2), ("door", (image,)))
        self.navigator.add_frame("phone", 300, b"latest", 3_000)
        self.answers.put(FORWARD)
        curve = self.trajectories.get(timeout=2)
        self.assertTrue(curve.one_shot)
        self.assertEqual(curve.observation_capture_stamp_ns, 1_000)
        self.navigator.update_tracker_status({"request_id": request_id, "trajectory_sequence": curve.sequence,
                                              "reason": "trajectory_elapsed", "has_path": False})
        self.assertEqual(self.navigator.query(request_id)["state"], "completed")
        self.assertIsNone(self.navigator.active_source())
        finished = next(event for event in self.events if event["event"] == "lightnav.inference.finished")
        self.assertEqual((finished["frame_id"], finished["image_sha256"], finished["call_id"]),
                         ("picked", hashlib.sha256(image).hexdigest(), "tool-call"))
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)

    def test_netnav_turn_completion_requires_a_new_selection(self):
        request_id = self.navigator.navigate_selected("turn", "picked", "phone", b"selected", 1_000)["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(TURN_THEN_FORWARD)
        curve = self.trajectories.get(timeout=2)
        status = {"request_id": request_id, "trajectory_sequence": curve.sequence}
        self.navigator.update_tracker_status({**status, "has_path": True, "phase": "turning"})
        self.assertEqual(self.navigator.query(request_id)["state"], "turning")
        self.navigator.update_tracker_status({**status, "has_path": False, "reason": "turn_completed",
                                              "turn_completed_stamp_ns": 2_000})
        result = self.navigator.query(request_id)
        self.assertEqual((result["state"], result["turn_completed_stamp_ns"]), ("turn_completed", 2_000))
        self.navigator.add_frame("phone", 300, b"new", 2_001)
        rejected = self.navigator.navigate_selected("walk", "before-turn", "phone", b"too old", 2_000)
        self.assertEqual(rejected["reason"], "awaiting_post_turn_frame")
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)

        standalone = self.navigator.turn(-45)
        turn = self.trajectories.get(timeout=2)
        self.assertEqual(turn.waypoints, ())
        self.assertAlmostEqual(turn.turn_angle_rad, -math.pi / 4)
        self.assertEqual(self.navigator.turn(30)["reason"], "turn_in_progress")
        self.assertTrue(self.navigator.manual_takeover()["ok"])
        self.navigator.update_tracker_status({"request_id": standalone["request_id"],
                                              "trajectory_sequence": turn.sequence, "has_path": False,
                                              "reason": "turn_completed", "turn_completed_stamp_ns": 3_000})
        self.assertEqual(self.navigator.query(standalone["request_id"])["state"], "stopped")
        self.assertTrue(self.calls.empty())

    def test_netnav_queued_during_walking_discards_pre_turn_inference(self):
        first = self.navigator.navigate_selected("first", "frame1", "phone", b"first", 1_000)["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(TURN_THEN_FORWARD)
        curve = self.trajectories.get(timeout=2)
        status = {"request_id": first, "trajectory_sequence": curve.sequence}
        self.navigator.update_tracker_status({**status, "has_path": True, "phase": "walking"})
        queued = self.navigator.navigate_selected("next", "frame2", "phone", b"queued", 1_500)["request_id"]
        self.calls.get(timeout=2)
        self.navigator.update_tracker_status({**status, "has_path": True, "phase": "turning"})
        self.navigator.update_tracker_status({**status, "has_path": False, "reason": "turn_completed",
                                              "turn_completed_stamp_ns": 2_000})
        self.answers.put(FORWARD)
        self.waiter(lambda: self.navigator.status()["inference_request_id"] is None)
        self.assertEqual(self.navigator.query(first)["state"], "turn_completed")
        self.assertEqual(self.navigator.query(queued)["state"], "awaiting_post_turn_frame")
        self.assertTrue(self.trajectories.empty())

    def test_turn_waits_for_a_frame_captured_after_completion(self):
        self.assertTrue(self.navigator.bind_observation("obs", "phone", 100, b"start", 1_000))
        request_id = self.navigator.navigate("door", ["obs"])["request_id"]
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"start",)))
        self.answers.put(TURN_THEN_FORWARD)
        turn = self.trajectories.get(timeout=2)
        turn_status = {"request_id": request_id, "trajectory_sequence": turn.sequence}

        # A frame may already be in flight by the time the tracker acks the turn.
        self.navigator.add_frame("phone", 200, b"in-flight", 1_600)
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"in-flight",)))
        self.navigator.update_tracker_status({**turn_status, "has_path": True, "phase": "turning"})
        self.navigator.add_frame("phone", 300, b"mid-turn", 1_900)
        self.answers.put(FORWARD)
        self.waiter(lambda: any(event.get("outdated") for event in self.events
                                if event.get("event") == "lightnav.inference.finished"))
        self.assertTrue(self.trajectories.empty())
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)

        self.navigator.update_tracker_status({**turn_status, "has_path": False, "reason": "turn_completed",
                                              "turn_completed_stamp_ns": 2_000})
        self.assertIsNone(self.navigator.status()["tracking_request_id"])
        for ingress, image, capture in ((400, b"late-before-turn-end", 1_950),
                                       (500, b"exact-boundary", 2_000), (600, b"unknown-capture", None)):
            self.navigator.add_frame("phone", ingress, image, capture)
            with self.subTest(image=image), self.assertRaises(Empty):
                self.calls.get(timeout=0.08)

        self.navigator.add_frame("color", 700, b"unselected-camera", 2_002)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)
        self.navigator.add_frame("phone", 800, b"after-turn", 2_003)
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"after-turn",)))
        self.answers.put(FORWARD)
        next_path = self.trajectories.get(timeout=2)
        self.assertEqual(next_path.request_id, request_id)
        self.assertEqual(next_path.stamp_ns, 800)
        self.assertGreater(next_path.sequence, turn.sequence)

    def test_mid_turn_result_cannot_publish_after_turn_completion(self):
        self.assertTrue(self.navigator.bind_observation("obs", "phone", 100, b"start", 1_000))
        request_id = self.navigator.navigate("door", ["obs"])["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(TURN_THEN_FORWARD)
        turn = self.trajectories.get(timeout=2)
        turn_status = {"request_id": request_id, "trajectory_sequence": turn.sequence}
        self.navigator.add_frame("phone", 200, b"delayed", 1_500)
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"delayed",)))
        self.navigator.update_tracker_status({**turn_status, "has_path": True, "phase": "turning"})
        # The post-turn camera frame can reach Python before the DDS status does.
        self.navigator.add_frame("phone", 300, b"post-turn", 2_500)
        self.navigator.update_tracker_status({**turn_status, "has_path": False, "reason": "turn_completed",
                                              "turn_completed_stamp_ns": 2_000})
        self.answers.put(FORWARD)
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"post-turn",)))
        self.assertTrue(self.trajectories.empty())
        self.assertTrue(any(event.get("outdated") for event in self.events
                            if event.get("event") == "lightnav.inference.finished"))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, 300)

    def test_multiview_resumes_only_when_all_cameras_captured_after_the_turn(self):
        self.enable_multiview()
        self.assertTrue(self.navigator.bind_observation("color", "color", 10, b"start-color", 1_000))
        self.assertTrue(self.navigator.bind_observation("phone", "phone", 11, b"start-phone", 1_001))
        request_id = self.navigator.navigate("door", ["color", "phone"])["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(TURN_THEN_FORWARD)
        turn = self.trajectories.get(timeout=2)
        turn_status = {"request_id": request_id, "trajectory_sequence": turn.sequence}
        self.navigator.update_tracker_status({**turn_status, "has_path": True, "phase": "turning"})
        self.navigator.update_tracker_status({**turn_status, "has_path": False, "reason": "turn_completed",
                                              "turn_completed_stamp_ns": 2_000})
        self.navigator.add_frame("color", 20, b"after-color", 2_001)
        self.navigator.add_frame("phone", 21, b"before-phone", 1_999)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)
        self.navigator.add_frame("phone", 22, b"after-phone", 2_003)
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"after-color", b"after-phone")))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).request_id, request_id)

    def test_new_instruction_during_turn_waits_for_a_fresh_frame_on_its_selected_camera(self):
        self.assertTrue(self.navigator.bind_observation("phone", "phone", 100, b"old-task", 1_000))
        old_request = self.navigator.navigate("door", ["phone"])["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(TURN_THEN_FORWARD)
        turn = self.trajectories.get(timeout=2)
        turn_status = {"request_id": old_request, "trajectory_sequence": turn.sequence}
        self.navigator.update_tracker_status({**turn_status, "has_path": True, "phase": "turning"})

        self.assertTrue(self.navigator.bind_observation("color", "color", 200, b"new-task-mid-turn", 1_500))
        new_request = self.navigator.navigate("exit", ["color"])["request_id"]
        self.assertEqual(self.navigator.status()["tracking_request_id"], old_request)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)
        self.navigator.update_tracker_status({**turn_status, "has_path": False, "reason": "turn_completed",
                                              "turn_completed_stamp_ns": 2_000})
        self.assertEqual(self.navigator.query(old_request)["state"], "superseded")
        self.navigator.add_frame("phone", 300, b"old-camera", 2_100)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)
        self.navigator.add_frame("color", 400, b"new-task-after-turn", 2_200)
        self.assertEqual(self.calls.get(timeout=2), ("exit", (b"new-task-after-turn",)))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).request_id, new_request)

    def test_stop_can_cancel_a_running_turn(self):
        stop_actions = ((lambda: self.navigator.stop("operator"), "operator"),
                        (self.navigator.manual_takeover, "manual_takeover"))
        for attempt, (stop_method, stop_reason) in enumerate(stop_actions, start=1):
            with self.subTest(reason=stop_reason):
                self.assertTrue(self.navigator.bind_observation("turn", "phone", 100 * attempt, b"turn",
                                                               1_000 * attempt))
                request_id = self.navigator.navigate("door", ["turn"])["request_id"]
                self.calls.get(timeout=2)
                self.answers.put(TURN_THEN_FORWARD)
                turn = self.trajectories.get(timeout=2)
                turn_status = {"request_id": request_id, "trajectory_sequence": turn.sequence}
                self.navigator.update_tracker_status({**turn_status, "has_path": True, "phase": "turning"})
                self.assertTrue(stop_method()["stopped"])
                self.navigator.update_tracker_status({**turn_status, "has_path": False,
                                                      "reason": "turn_completed",
                                                      "turn_completed_stamp_ns": 1_000 * attempt + 100})
                self.navigator.add_frame("phone", 100 * attempt + 50, b"after-cancel", 1_000 * attempt + 200)
                with self.assertRaises(Empty):
                    self.calls.get(timeout=0.08)
                receipt = self.navigator.query(request_id)
                self.assertEqual((receipt["state"], receipt["reason"]), ("stopped", stop_reason))
                self.assertIsNone(self.navigator.status()["tracking_request_id"])
                self.assertTrue(self.trajectories.empty())

    def test_turn_completion_releases_hold_after_an_unconfirmed_stop(self):
        self.assertTrue(self.navigator.bind_observation("turn", "phone", 100, b"turn", 1_000))
        request = self.navigator.navigate("door", ["turn"])["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(TURN_THEN_FORWARD)
        turn = self.trajectories.get(timeout=2)
        status = {"request_id": request, "trajectory_sequence": turn.sequence}
        self.navigator.update_tracker_status({**status, "has_path": True, "phase": "turning"})
        self.cancel_ok = False
        self.assertFalse(self.navigator.stop("operator")["stopped"])
        self.navigator.update_tracker_status({**status, "has_path": False, "reason": "turn_completed",
                                              "turn_completed_stamp_ns": 2_000})
        self.assertFalse(self.navigator.status()["turning"])
        self.assertEqual(self.navigator.query(request)["state"], "stop_unconfirmed")
        self.assertTrue(self.navigator.bind_observation("fresh", "phone", 200, b"fresh", 2_001))
        self.navigator.navigate("new goal", ["fresh"])
        self.assertEqual(self.calls.get(timeout=2), ("new goal", (b"fresh",)))
        self.answers.put(FORWARD)
        self.trajectories.get(timeout=2)
        self.cancel_ok = True

    def test_binding_an_older_observation_preserves_the_newer_live_frame(self):
        self.navigator.add_frame("phone", 2 * PERIOD_NS, b"newer")
        self.assertTrue(self.navigator.bind_observation("obs", "phone", PERIOD_NS, b"snapshot"))
        self.navigator.navigate("door", ["obs"])
        self.assertEqual(self.calls.get(timeout=2)[1], (b"snapshot",))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, PERIOD_NS)
        self.assertEqual(self.calls.get(timeout=2)[1], (b"newer",))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, 2 * PERIOD_NS)

    def test_latest_instruction_and_explicit_stop_fence_late_results(self):
        self.frames(1, 8)
        old = self.navigator.navigate("first", [self.bound("obs-a", 8)])
        self.assertEqual(self.calls.get(timeout=2)[0], "first")
        self.answers.put(FORWARD)
        self.trajectories.get(timeout=2)
        self.frames(9, 9)
        self.assertEqual(self.calls.get(timeout=2)[0], "first")
        mid = self.navigator.navigate("second", [self.bound("obs-b", 9)])
        latest = self.navigator.navigate("third", [self.bound("obs-c", 9, source="color")])
        self.assertEqual(self.navigator.query(mid["request_id"])["state"], "superseded")
        self.assertEqual(self.navigator.status()["tracking_request_id"], old["request_id"])
        self.assertEqual(self.navigator.active_source(), "color")
        self.answers.put(FORWARD)
        self.assertEqual(self.calls.get(timeout=2)[0], "third")
        with self.assertRaises(Empty):
            self.trajectories.get(timeout=0.08)
        self.assertTrue(self.navigator.stop("operator")["stopped"])
        self.answers.put(FORWARD)
        self.waiter(lambda: self.navigator.status()["inference_request_id"] is None)
        self.assertEqual(self.navigator.query(latest["request_id"])["state"], "stopped")
        self.assertIsNone(self.navigator.status()["tracking_request_id"])
        self.assertIsNone(self.navigator.active_source())
        self.assertTrue(self.trajectories.empty())
        outdated = self.waiter(lambda: [event for event in self.events
                                       if event.get("outdated") and event["request_id"] == latest["request_id"]])
        self.assertEqual(outdated[0]["outcome"], "success")
        self.assertEqual(len(outdated[0]["waypoints"]), 10)
        self.assertTrue(any(event.get("outdated") and event["request_id"] == old["request_id"]
                            for event in self.events))
        self.assertTrue(any(event.get("state") == "superseded" and event["request_id"] == mid["request_id"]
                            for event in self.events))

    def test_handheld_takeover_clears_tracking_and_discards_the_inflight_replacement(self):
        tracked = self.navigator.navigate("door", [self.bound("obs-track", 1)])
        tracked_id = tracked["request_id"]
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"1",)))
        self.answers.put(FORWARD)
        old_trajectory = self.trajectories.get(timeout=2)
        self.assertEqual(self.navigator.query(tracked_id)["state"], "tracking")

        replacing = self.navigator.navigate("corridor", [self.bound("obs-replace", 2)])
        replacing_id = replacing["request_id"]
        self.assertEqual(self.calls.get(timeout=2), ("corridor", (b"2",)))

        self.navigator.manual_takeover()
        self.assertEqual(self.stops, [True])
        for request_id in (tracked_id, replacing_id):
            with self.subTest(request_id=request_id):
                receipt = self.navigator.query(request_id)
                self.assertEqual((receipt["state"], receipt["reason"]), ("stopped", "manual_takeover"))
        status = self.navigator.status()
        for field in ("active_request_id", "tracking_request_id", "submitted_request_id"):
            self.assertIsNone(status[field])

        self.navigator.update_tracker_status({"request_id": tracked_id, "trajectory_sequence": old_trajectory.sequence,
                                              "reason": "trajectory_elapsed"})
        self.frames(3, 5)
        self.answers.put(FORWARD)
        self.waiter(lambda: any(event.get("request_id") == replacing_id and event.get("outdated")
                                for event in self.events))
        self.assertEqual(self.navigator.query(tracked_id)["reason"], "manual_takeover")
        self.assertEqual(self.navigator.query(replacing_id)["reason"], "manual_takeover")
        self.assertTrue(self.trajectories.empty())
        self.assertTrue(self.calls.empty())

        fresh = self.navigator.navigate("new route", [self.bound("obs-fresh", 5)])
        self.assertEqual(self.calls.get(timeout=2), ("new route", (b"5",)))
        self.answers.put(FORWARD)
        new_trajectory = self.trajectories.get(timeout=2)
        self.assertEqual(new_trajectory.request_id, fresh["request_id"])
        self.assertGreater(new_trajectory.sequence, old_trajectory.sequence)

    def test_handheld_takeover_discards_a_request_waiting_for_the_inflight_prediction(self):
        old = self.navigator.navigate("first", [self.bound("obs-first", 1)])
        self.assertEqual(self.calls.get(timeout=2), ("first", (b"1",)))
        waiting = self.navigator.navigate("waiting", [self.bound("obs-waiting", 2)])

        self.navigator.manual_takeover()
        self.answers.put(FORWARD)
        self.waiter(lambda: any(event.get("request_id") == old["request_id"] and event.get("outdated")
                                for event in self.events))
        self.assertTrue(self.calls.empty())
        self.assertTrue(self.trajectories.empty())
        self.assertIsNone(self.navigator.status()["active_request_id"])
        receipt = self.navigator.query(waiting["request_id"])
        self.assertEqual((receipt["state"], receipt["reason"]), ("stopped", "manual_takeover"))
        self.assertEqual(self.navigator.query(old["request_id"])["state"], "superseded")

    def test_handheld_takeover_retries_unconfirmed_tracker_cancellation(self):
        request = self.navigator.navigate("door", [self.bound("obs-track", 1)])
        request_id = request["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(FORWARD)
        tracked = self.trajectories.get(timeout=2)

        self.navigator.set_manual_blocked(True)
        self.cancel_ok = False
        self.assertFalse(self.navigator.manual_takeover()["stopped"])
        self.navigator.update_tracker_status({"request_id": request_id, "trajectory_sequence": tracked.sequence,
                                              "reason": "trajectory_elapsed"})
        self.assertEqual(self.navigator.query(request_id)["state"], "stop_unconfirmed")
        self.assertIsNone(self.navigator.status()["active_request_id"])
        self.assertIsNone(self.navigator.status()["tracking_request_id"])
        new_observation = self.bound("obs-new", 2)
        self.assertEqual(self.navigator.navigate("new route", [new_observation]),
                         {"ok": False, "reason": "manual_control_active"})
        self.assertTrue(self.calls.empty())

        self.cancel_ok = True
        self.assertTrue(self.navigator.manual_takeover()["stopped"])
        receipt = self.navigator.query(request_id)
        self.assertEqual((receipt["state"], receipt["reason"]), ("stopped", "manual_takeover"))
        self.assertEqual(self.stops, [True, True])

    def test_failed_prediction_leaves_path_until_model_stop(self):
        self.frames(1, 8)
        request = self.navigator.navigate("door", [self.bound("obs", 8)])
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
            "reason": "trajectory_elapsed",
        })
        completed = self.navigator.query(request["request_id"])
        self.assertEqual(completed["state"], "completed")
        self.assertEqual(completed["reason"], "trajectory_elapsed")
        self.assertIsNone(self.navigator.status()["tracking_request_id"])
        self.assertEqual(self.navigator.status()["active_request_id"], request["request_id"])
        self.frames(10, 10)
        self.calls.get(timeout=2)
        self.answers.put(STOP)
        self.waiter(lambda: self.navigator.query(request["request_id"])["state"] == "stopped")
        self.assertEqual(self.navigator.query(request["request_id"])["reason"], "model_stop")
        self.assertTrue(self.stops)

    def test_late_status_does_not_overwrite_unconfirmed_stop(self):
        self.frames(1, 8)
        request = self.navigator.navigate("door", [self.bound("obs", 8)])
        self.calls.get(timeout=2)
        self.answers.put(FORWARD)
        tracked = self.trajectories.get(timeout=2)
        self.cancel_ok = False
        self.assertFalse(self.navigator.stop("operator")["stopped"])
        self.navigator.update_tracker_status({
            "request_id": request["request_id"], "trajectory_sequence": tracked.sequence,
            "reason": "trajectory_elapsed",
        })
        self.assertEqual(self.navigator.query(request["request_id"])["state"], "stop_unconfirmed")
        event = next(event for event in self.events if event.get("state") == "stop_unconfirmed")
        self.assertEqual((event["generation"], event["reason"]), (tracked.sequence, "tracker_unavailable"))

    def test_only_new_frames_from_the_selected_source_trigger_inference(self):
        self.assertFalse(self.navigator.bind_observation("invalid", "color", 0, b"first"))
        self.assertFalse(self.navigator.bind_observation("invalid", "color", PERIOD_NS, b""))
        self.assertEqual(self.navigator.navigate("door", ["invalid"]),
                         {"ok": False, "reason": "camera_observation_unavailable"})
        self.assertEqual(self.navigator.status()["camera_frames"], 0)

        self.navigator.navigate("door", [self.bound("obs", 12, source="color")])
        self.assertEqual(self.calls.get(timeout=2)[1], (b"12",))
        self.assertEqual(self.navigator.active_source(), "color")
        status = self.navigator.status()
        self.assertEqual((status["camera_frames"], status["camera_window_size"], status["camera_source"]),
                         (1, 1, "color"))
        self.frames(13, 14, source="phone")
        self.frames(11, 12, source="color")
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, 12 * PERIOD_NS)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)

        self.frames(30, 30, source="color")
        self.assertEqual(self.calls.get(timeout=2)[1], (b"30",))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, 30 * PERIOD_NS)

    def test_rejected_multiview_submission_leaves_the_active_request_unchanged(self):
        phone = self.bound("phone", 12)
        other_phone = self.bound("other-phone", 12)
        color = self.bound("color", 12, source="color")
        request = self.navigator.navigate("door", [phone])
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"12",)))
        self.answers.put(FORWARD)
        path = self.trajectories.get(timeout=2)

        for tokens, reason in (([phone, color], "multiview_backend_unavailable"),
                               ([phone, other_phone], "duplicate_camera_source"),
                               ([phone, "unknown"], "camera_observation_unavailable"),
                               ([], "invalid_observation_tokens")):
            with self.subTest(tokens=tokens):
                self.assertEqual(self.navigator.navigate("new route", tokens), {"ok": False, "reason": reason})
                self.assertEqual(self.navigator.status()["active_request_id"], request["request_id"])
                self.assertEqual(self.navigator.query(request["request_id"])["state"], "tracking")
        self.assertEqual(path.request_id, request["request_id"])
        self.assertEqual(self.navigator.active_source(), "phone")
        self.assertTrue(self.calls.empty())
        self.assertEqual(self.stops, [])

    def test_multiview_uses_exact_observations_and_rolls_only_an_aligned_new_group(self):
        multiview = self.enable_multiview()
        self.navigator.add_frame("phone", 2, b"newer phone", 200)
        self.assertTrue(self.navigator.bind_observation("phone", "phone", 1, b"phone snapshot", 100))
        self.assertTrue(self.navigator.bind_observation("color", "color", 1, b"color snapshot", 104))
        request = self.navigator.navigate("door", ["phone", "color"])
        self.assertTrue(request["ok"])
        self.assertEqual(self.navigator.active_sources(), ("color", "phone"))
        self.assertIsNone(self.navigator.active_source())
        status = self.navigator.status()
        self.assertEqual(status["camera_sources"], ["color", "phone"])
        self.assertTrue(status["multiview_available"])
        self.assertEqual(status["multiview_sources"], ["color", "phone"])
        self.assertEqual(status["multiview_max_sync_skew_ns"], 5)
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"color snapshot", b"phone snapshot")))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, 1)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)

        self.navigator.add_frame("color", 2, b"new color", 400)
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)
        self.navigator.add_frame("phone", 3, b"no capture time")
        with self.assertRaises(Empty):
            self.calls.get(timeout=0.08)
        self.navigator.add_frame("phone", 4, b"matched phone", 405)
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"new color", b"matched phone")))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).stamp_ns, 4)
        self.assertEqual(multiview.predict.call_count, 2)

    def test_multiview_validation_preserves_single_camera_request(self):
        multiview = self.enable_multiview()
        self.assertTrue(self.navigator.bind_observation("phone", "phone", 1, b"phone", 100))
        self.assertTrue(self.navigator.bind_observation("color-missing", "color", 1, b"no capture time"))
        self.assertTrue(self.navigator.bind_observation("color-skewed", "color", 2, b"skewed", 106))
        self.assertTrue(self.navigator.bind_observation("phone-hd", "phone_hd", 1, b"hd", 100))
        request = self.navigator.navigate("door", ["phone"])
        self.assertEqual(self.calls.get(timeout=2), ("door", (b"phone",)))
        self.answers.put(FORWARD)
        self.assertEqual(self.trajectories.get(timeout=2).request_id, request["request_id"])

        for other, reason in (("phone-hd", "multiview_source_set_mismatch"),
                              ("color-missing", "multiview_capture_timestamp_unavailable"),
                              ("color-skewed", "multiview_capture_skew_exceeded")):
            with self.subTest(other=other):
                self.assertEqual(self.navigator.navigate("new route", ["phone", other]),
                                 {"ok": False, "reason": reason})
                self.assertEqual(self.navigator.status()["active_request_id"], request["request_id"])
        multiview.predict.assert_not_called()

    def test_inference_trace_links_single_frames_waypoints_and_tracker_state(self):
        self.frames(1, 8)
        request_id = self.navigator.navigate("sensitive instruction", [self.bound("sensitive-token", 8)])["request_id"]
        self.calls.get(timeout=2)
        self.answers.put(FORWARD)
        trajectory = self.trajectories.get(timeout=2)
        self.navigator.update_tracker_status({
            "request_id": request_id, "trajectory_sequence": trajectory.sequence, "reason": "trajectory_elapsed",
        })
        self.frames(9, 9)
        self.calls.get(timeout=2)
        self.answers.put(STOP)
        self.waiter(lambda: self.navigator.query(request_id)["state"] == "stopped")

        started, replan = [event for event in self.events if event["event"] == "lightnav.inference.started"]
        finished, final = [event for event in self.events if event["event"] == "lightnav.inference.finished"]
        self.assertEqual(finished["request_id"], request_id)
        self.assertEqual(finished["attempt_id"], started["attempt_id"])
        self.assertEqual(final["attempt_id"], replan["attempt_id"])
        self.assertNotEqual(started["attempt_id"], replan["attempt_id"])
        self.assertEqual(started["model"], "lightnav-0.5")
        self.assertEqual(started["camera_source"], "phone")
        self.assertEqual(started["frame_count"], 1)
        self.assertEqual(started["frame_stamps_ns"], [8 * PERIOD_NS])
        self.assertEqual(replan["frame_stamps_ns"], [9 * PERIOD_NS])
        self.assertGreaterEqual(finished["elapsed_ms"], 0)
        self.assertEqual(finished["waypoints"], [[point.x, point.y, point.yaw] for point in FORWARD.waypoints])
        self.assertEqual(finished["waypoint_dt_s"], FORWARD.waypoint_dt_s)
        self.assertFalse(finished["outdated"])
        self.assertFalse(finished["stop"])
        self.assertTrue(final["stop"])
        states = [event for event in self.events if event["event"] == "lightnav.request.state"]
        self.assertEqual([event["state"] for event in states],
                         ["pending", "predicting", "submitted", "tracking", "completed", "predicting", "stopped"])
        for event in states[2:5]:
            self.assertEqual(event["generation"], trajectory.sequence)
        self.assertEqual(states[4]["reason"], "trajectory_elapsed")
        self.assertEqual(states[-1]["reason"], "model_stop")
        serialized = json.dumps(self.events)
        self.assertNotIn("sensitive", serialized)
        self.assertNotIn("jpeg", serialized)

    def test_inference_archive_links_exact_multiview_frames_in_backend_order(self):
        self.enable_multiview()
        calibrated_frames = (b"color snapshot", b"phone snapshot")
        rolling_frames = (b"live color", b"live phone")
        context = {"task_id": "session", "task_started_at_ns": time.time_ns()}
        with tempfile.TemporaryDirectory() as root:
            journal = DecisionJournal("test_multiview", root=root)
            try:
                with patch.object(self.navigator, "_journal", journal):
                    self.assertTrue(self.navigator.bind_observation("phone", "phone", 10, calibrated_frames[1], 103))
                    self.assertTrue(self.navigator.bind_observation("color", "color", 11, calibrated_frames[0], 100))
                    request_id = self.navigator.navigate("door", ["phone", "color"], **context,
                                                         source="astra_mcp", call_id="call1")["request_id"]
                    self.assertEqual(self.calls.get(timeout=2)[1], calibrated_frames)
                    self.answers.put(FORWARD)
                    self.assertEqual(self.trajectories.get(timeout=2).request_id, request_id)

                    self.navigator.add_frame("phone", 20, rolling_frames[1], 200)
                    self.navigator.add_frame("color", 21, rolling_frames[0], 201)
                    self.assertEqual(self.calls.get(timeout=2)[1], rolling_frames)
                    self.answers.put(TimeoutError("prediction did not complete"))
                    self.waiter(lambda: self.navigator.status()["inference_error"])
                    # Serialize with the in-progress worker decision before flushing the journal.
                    self.assertTrue(self.navigator.stop("operator")["stopped"])
            finally:
                self.assertTrue(journal.close())

            model_root = task_directory(root, "lightnav", **context)
            bridge_root = task_directory(root, "ros_bridge", **context)
            self.assertEqual(model_root.name, bridge_root.name)
            records = [json.loads(line) for path in model_root.glob("*.jsonl")
                       for line in path.read_text(encoding="utf-8").splitlines()]
            bridge_records = [json.loads(line) for path in bridge_root.glob("*.jsonl")
                              for line in path.read_text(encoding="utf-8").splitlines()]
            started = [event for event in records if event["event"] == "lightnav.inference.started"]
            finished = [event for event in records if event["event"] == "lightnav.inference.finished"]
            self.assertEqual(len(finished), 2)
            self.assertEqual([row["attempt_id"] for row in finished], [row["attempt_id"] for row in started])
            self.assertEqual([row["outcome"] for row in finished], ["success", "error"])
            self.assertEqual(finished[0]["waypoints"], [[point.x, point.y, point.yaw] for point in FORWARD.waypoints])
            self.assertEqual(finished[0]["position_kind"], "model_prediction")
            self.assertNotIn("waypoints", finished[1])
            feedback = next(row for row in bridge_records if row["event"] == "ros_bridge.tracker.feedback")
            self.assertEqual(feedback["attempt_id"], finished[0]["attempt_id"])
            self.assertEqual(feedback["position_kind"], "open_loop_reference")
            self.assertIsNone(feedback["measured_position"])
            for row, images, stamps in zip(finished, (calibrated_frames, rolling_frames), ([100, 103], [201, 200])):
                self.assertEqual(row["request_id"], request_id)
                self.assertEqual(row["camera_sources"], ["color", "phone"])
                self.assertEqual(row["image_sources"], row["camera_sources"])
                self.assertEqual(row["frame_capture_stamps_ns"], stamps)
                self.assertEqual((row["source"], row["call_id"], row["instruction"]), ("astra_mcp", "call1", "door"))
                self.assertEqual(row["image_archive_status"], "saved")
                self.assertEqual(tuple((model_root / path).read_bytes() for path in row["image_paths"]), images)

    def test_inference_failure_is_sanitized_without_changing_ui_error(self):
        self.frames(1, 8)
        request_id = self.navigator.navigate("door", [self.bound("obs", 8)])["request_id"]
        self.calls.get(timeout=2)
        public_reason = "request rejected by https://private.invalid/key"
        error = RuntimeError(public_reason)
        error.__cause__ = HTTPError("https://private.invalid/key", 403, "Bearer private", {}, None)
        self.answers.put(error)
        self.waiter(lambda: self.navigator.query(request_id)["state"] == "prediction_failed")
        self.assertEqual(self.navigator.query(request_id)["reason"], public_reason)
        finished = next(event for event in self.events if event["event"] == "lightnav.inference.finished")
        self.assertEqual((finished["outcome"], finished["error_type"], finished["http_status"]),
                         ("error", "HTTPError", 403))
        self.assertFalse(finished["outdated"])
        self.assertNotIn("waypoints", finished)
        self.assertNotIn("private", json.dumps(self.events))

    def test_journal_exceptions_do_not_interrupt_prediction_publish_or_stop(self):
        with patch.object(self, "emit", side_effect=OSError("journal unavailable")) as emit:
            self.frames(1, 8)
            request_id = self.navigator.navigate("door", [self.bound("obs", 8)])["request_id"]
            self.calls.get(timeout=2)
            self.answers.put(FORWARD)
            self.trajectories.get(timeout=2)
            self.assertEqual(self.navigator.query(request_id)["state"], "tracking")
            self.assertTrue(self.navigator.stop("operator")["stopped"])
            self.assertEqual(self.navigator.query(request_id)["state"], "stopped")
            self.assertIn("lightnav.inference.finished", [call.args[0] for call in emit.call_args_list])

    def test_blocked_disk_writer_does_not_delay_prediction_publishing_or_stop(self):
        entered, release = threading.Event(), threading.Event()
        with tempfile.TemporaryDirectory() as root:
            journal = DecisionJournal("test_lightnav", root=root)
            append = journal._append_line

            def blocked_append(line):
                entered.set()
                release.wait(5)
                append(line)

            with patch.object(journal, "_append_line", side_effect=blocked_append):
                try:
                    with patch.object(self.navigator, "_journal", journal):
                        self.frames(1, 8)
                        self.navigator.navigate("door", [self.bound("obs", 8)])
                        self.assertTrue(entered.wait(1))
                        self.calls.get(timeout=1)
                        self.answers.put(FORWARD)
                        self.trajectories.get(timeout=1)
                        self.assertTrue(self.navigator.stop("operator")["stopped"])
                    self.assertFalse(any(Path(root).rglob("*.jsonl")))
                finally:
                    release.set()
                    self.assertTrue(journal.close())
            records = [json.loads(line) for path in Path(root).rglob("*.jsonl")
                       for line in path.read_text(encoding="utf-8").splitlines()]
            self.assertTrue(any(event.get("state") == "stopped" for event in records))
            finished = next(event for event in records if event["event"] == "lightnav.inference.finished")
            self.assertEqual(finished["image_archive_status"], "saved")
            model_root = Path(root) / "lightnav" / "_service"
            self.assertEqual([(model_root / path).read_bytes() for path in finished["image_paths"]], [b"8"])

    def test_publish_failure_logs_generation_and_preserves_public_error(self):
        public_reason = "private transport diagnostics"
        with patch.object(self.navigator, "_publish", side_effect=RuntimeError(public_reason)):
            self.frames(1, 8)
            request_id = self.navigator.navigate("door", [self.bound("obs", 8)])["request_id"]
            self.calls.get(timeout=2)
            self.answers.put(FORWARD)
            self.waiter(lambda: self.navigator.query(request_id)["state"] == "publish_failed")
        self.assertEqual(self.navigator.query(request_id)["reason"], public_reason)
        failed = [event for event in self.events if event.get("state") == "publish_failed"]
        self.assertEqual(len(failed), 1)
        self.assertEqual((failed[0]["generation"], failed[0]["reason"]), (1, "publish_failed"))
        self.assertNotIn(public_reason, json.dumps(self.events))


if __name__ == "__main__":
    unittest.main()
