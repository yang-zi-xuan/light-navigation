"""Exercise the native episode, frame coalescing and cancellation races without ROS."""
import base64
import json
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agent_harness.lightnav import (LightNavNavigation, LightNavSession, ModelReplyError,
                                    Pose2D, Prediction)


def wait_for(predicate):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        value = predicate()
        if value:
            return value
        time.sleep(.005)
    raise AssertionError("timed out waiting for inference")


class NativeTests(unittest.TestCase):
    def test_one_login_and_reset_then_distinct_next_with_exact_jpeg(self):
        connection = Mock()
        requests = []
        connection.send.side_effect = lambda text: requests.append(json.loads(text))
        def recv(**_kwargs):
            action, data = requests[-1]["action"], requests[-1]["data"]
            result = {"rc": 0}
            if action == "login":
                result.update(horizon=10, waypoint_dt_s=.1, task="vlnce")
            if action == "next":
                result.update(seq=data["seq"], actions={"actions": [[.1, .2, .3]] * 10, "step": data["seq"]},
                              waypoint_dt_s=.1, stop=False, visible=True, pointing={"opos_px":[3,4]})
            return json.dumps({"action":action,"data":result})
        connection.recv.side_effect = recv
        with patch("socket.create_connection") as open_socket:
            open_socket.return_value.getpeername.return_value=("127.0.0.1",18050)
            with LightNavSession(connector=Mock(return_value=connection)) as client:
                for seq in (1,2,3):
                    result=client.predict("full route", seq, bytes([seq]))
                    self.assertEqual(result.response_metadata["step"],seq)
                    self.assertEqual(result.response_metadata["pointing"], {"opos_px":[3,4]})
                    self.assertEqual(result.waypoints[0],Pose2D(.1,.2,.3))
        self.assertEqual([r["action"] for r in requests],["login","reset","next","next","next"])
        self.assertEqual(requests[1]["data"], {"camera":"pinhole"})
        self.assertEqual([base64.b64decode(r["data"]["image"]) for r in requests[2:]], [b"\1",b"\2",b"\3"])
        self.assertTrue(all(r["data"]["instruction"] == "full route" for r in requests[2:]))
        connection.close.assert_called_once()

    def test_mismatched_sequence_is_a_session_failure(self):
        session=LightNavSession()
        session._exchange=Mock(return_value={"seq":99})
        with self.assertRaisesRegex(RuntimeError,"sequence"):
            session.predict("route",1,b"x")


class PhoneFrameJoinTests(unittest.TestCase):
    def test_bounded_out_of_order_and_exact_mapping(self):
        from agent_harness.lightnav_ros import PhoneFrameJoin
        join = PhoneFrameJoin()

        def proof(stamp):
            return {"header_stamp_ns": stamp, "capture_unix_ns": stamp, "state": "mapped"}

        self.assertIsNone(join.image(1, 0, b"unmapped"))
        for stamp in range(1, 42):
            self.assertIsNone(join.image(stamp, stamp, b"jpeg"))
        self.assertEqual(len(join.images), 12)
        self.assertIsNone(join.timing(proof(1)))
        self.assertIsNone(join.timing(dict(proof(40), capture_unix_ns=39)))
        self.assertIsNone(join.timing(dict(proof(40), state="invalid")))
        self.assertEqual(join.timing(proof(40)), (40, b"jpeg", 40, proof(40)))
        self.assertIsNone(join.image(43, 40, b"duplicate"))
        self.assertIsNone(join.timing(proof(40)))
        for stamp in range(42, 89):
            self.assertIsNone(join.timing(proof(stamp)))
        self.assertEqual(len(join.timings), 32)
        self.assertEqual(join.image(91, 88, b"second"), (91, b"second", 88, proof(88)))
        self.assertEqual(join.status(), dict(last_mapped_capture_ns=88, pending_images=0,
                                             dropped_unmatched=41, invalid_timing=2))


class SchedulerTests(unittest.TestCase):
    def setUp(self):
        self.entered=threading.Event()
        self.release=threading.Event()
        self.calls=[]
        self.curves=[]
        self.rounds=[]
        self.sessions=[]
        self.stop_calls=[]
        owner=self
        class Session:
            waypoint_dt_s=.01
            def __init__(self, *, camera):
                self.camera = camera
            def __enter__(self):
                owner.sessions.append(self)
                return self
            def __exit__(self,*_args):
                pass
            def predict(self, instruction, seq, jpeg):
                owner.calls.append((instruction,seq,jpeg))
                if jpeg.endswith(b"hold"):
                    owner.entered.set()
                    if not owner.release.wait(3):
                        raise RuntimeError("test gate timed out")
                if jpeg.endswith(b"invalid"):
                    raise ModelReplyError("invalid")
                if jpeg.endswith(b"disconnect"):
                    raise ConnectionError("lost socket")
                return Prediction((Pose2D(.3,0.,0.),)*10,.01,jpeg.endswith(b"stop"),
                                  {"step":seq,"pointing":None,"visible":None})
        def cancel():
            self.stop_calls.append(True)
            return {"stopped":True}
        self.nav=LightNavNavigation(self.curves.append,cancel,session_factory=Session,
                                    round_sink=lambda r,j:self.rounds.append((r,j)))
        self.addCleanup(self.nav.close)
        self.addCleanup(self.release.set)

    def frame(self,stamp,description,source="phone"):
        return self.nav.add_frame(source,stamp,b"\xff\xd8"+description,stamp)

    def test_freshest_pending_and_inflight_both_execute_in_one_episode(self):
        reply=self.nav.navigate("walk then turn")
        self.assertTrue(self.frame(1,b"hold"))
        self.assertTrue(self.entered.wait(2))
        self.assertFalse(self.frame(2,b"pocket","pocket3"))
        self.frame(2,b"middle");self.frame(3,b"new")
        self.assertFalse(self.frame(3,b"duplicate"))
        self.release.set()
        wait_for(lambda:len(self.curves)==2)
        self.assertEqual(len(self.sessions),1)
        self.assertEqual([c.observation_capture_stamp_ns for c in self.curves],[1,3])
        self.assertEqual([x[0] for x in self.calls],["walk then turn"]*2)
        self.frame(4,b"stop")
        wait_for(lambda:self.nav.query(reply["request_id"])["state"]=="completed")
        self.assertEqual(len(self.stop_calls),1)
        wait_for(lambda:len(self.rounds)==3)
        self.assertEqual([r[0]["seq"] for r in self.rounds],[1,2,3])
        self.assertEqual(len({r[0]["task_started_at_ns"] for r in self.rounds}),1)

    def test_replacement_fences_old_reply_and_starts_new_episode(self):
        previous=self.nav.navigate("one")["request_id"]
        self.frame(1,b"hold");self.assertTrue(self.entered.wait(2))
        current=self.nav.navigate("two")["request_id"]
        self.frame(2,b"next")
        self.release.set()
        wait_for(lambda:self.curves)
        self.assertEqual(self.nav.query(previous)["state"],"superseded")
        self.assertEqual([(p.request_id,p.inference_sequence) for p in self.curves],[(current,1)])
        self.assertEqual(len(self.sessions),2)

    def test_switch_camera_starts_new_model_episode_and_filters_frames(self):
        old = self.nav.navigate("first")["request_id"]
        self.frame(30, b"hold")
        self.assertTrue(self.entered.wait(2))
        self.assertFalse(self.nav.navigate("invalid", camera_source="insta360_video")["ok"])
        new = self.nav.navigate("second", camera_source="insta360")["request_id"]
        self.assertFalse(self.frame(31, b"phone"))
        self.assertTrue(self.frame(20, b"panorama", "insta360"))
        self.release.set()
        wait_for(lambda: len(self.rounds) == 2)
        self.assertEqual(self.nav.query(old)["state"], "superseded")
        self.assertEqual([s.camera for s in self.sessions], ["pinhole", "panorama"])
        self.assertEqual([c.request_id for c in self.curves], [new])
        self.assertEqual(self.rounds[1][0]["camera_source"], "insta360")
        self.assertEqual(self.nav.status()["latest_capture_stamp_ns"], 20)
        self.assertTrue(self.frame(21, b"next", "insta360"))
        wait_for(lambda: len(self.curves) == 2)
        self.assertEqual([c.inference_sequence for c in self.curves], [1, 2])
        self.nav.navigate("third")
        self.assertFalse(self.frame(22, b"previous source", "insta360"))
        self.assertTrue(self.frame(32, b"phone"))
        wait_for(lambda: len(self.rounds) == 4)
        self.assertEqual(self.sessions[-1].camera, "pinhole")
        self.assertEqual(self.rounds[-1][0]["camera_source"], "phone")

    def test_tracker_history_and_camera_header_bind_first_round_and_archive(self):
        from agent_harness.lightnav_ros import LightNavRosBridge, PhoneFrameJoin
        from agent_harness.lightnav_round import RoundArchive
        with patch.dict(sys.modules, {"agent_harness.realsense_color": Mock()}):
            from agent_harness import ros_subscribers

        ros = object.__new__(LightNavRosBridge)
        ros.navigation = self.nav
        ros.publish_lock = threading.Lock()
        ros.session_id = "new-owner"
        ros.frame_join = PhoneFrameJoin()
        ros.shadow = None
        def report(start):
            # The tracker has no owner until its first valid trajectory is accepted.
            message = SimpleNamespace(data=json.dumps({"session_id": "", "odom_history_start_ns": start}))
            LightNavRosBridge.on_tracker_status(ros, message)

        camera = SimpleNamespace(_lock=threading.Lock(), _sensors={}, color_max_width=640,
                                 color_jpeg_quality=80, lightnav_frame=ros.add_frame)
        def capture(nsec, jpeg):
            msg = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=17, nanosec=nsec),
                                                         frame_id="phone_camera_optical_frame"),
                                  width=10, height=10, encoding="rgb8", step=30, data=b"pixels")
            with patch.object(ros_subscribers, "jpeg_from_ros_image", return_value=(jpeg, 10, 10)):
                ros_subscribers.RosSensorNode._store_image(
                    camera, "phone_image", "/sensors/phone/image_raw", "_phone_jpeg", msg)

        def timing(nsec, state="mapped", capture_nsec=None):
            capture_nsec = nsec if capture_nsec is None else capture_nsec
            message = {"header_stamp_ns": 17_000_000_000 + nsec, "state": state,
                       "capture_unix_ns": 17_000_000_000 + capture_nsec}
            ros.on_frame_timing(SimpleNamespace(data=json.dumps(message)))

        self.nav.navigate("one task")
        report(0)
        timing(10)
        capture(10, b"\xff\xd8old")
        wait_for(lambda: self.sessions)
        self.assertFalse(self.calls)
        report(17_000_000_020)
        wait_for(lambda: self.nav.frame is None)
        self.assertFalse(self.calls)
        source = b"\xff\xd8matched"
        capture(20, source)
        timing(20, "clock_unavailable")
        timing(20, capture_nsec=21)
        timing(19)
        self.assertIsNone(self.nav.frame)
        self.assertFalse(self.calls)
        timing(20)
        wait_for(lambda: self.rounds)
        self.assertEqual(self.calls, [("one task", 1, source)])
        self.assertEqual(self.curves[0].observation_capture_stamp_ns, 17_000_000_020)
        archive = object.__new__(RoundArchive)
        archive.emit_with_images = Mock()
        ros.archive = archive
        for nsec in range(20, 100):
            timing(nsec)
        record, jpeg = self.rounds[0]
        LightNavRosBridge.archive_round(ros, record, jpeg)
        self.assertEqual(archive.emit_with_images.call_args.args, ("lightnav.round", (source,)))
        saved = archive.emit_with_images.call_args.kwargs
        self.assertEqual(saved["capture_stamp_ns"], 17_000_000_020)
        self.assertEqual(saved["frame_timing"]["capture_unix_ns"], saved["capture_stamp_ns"])
        self.assertEqual(saved["clock_source"], "mapped")

    def test_manual_takeover_invalidates_inflight_prediction(self):
        request=self.nav.navigate("route")["request_id"]
        self.frame(1,b"hold");self.assertTrue(self.entered.wait(2))
        self.nav.set_manual_blocked(True)
        self.assertTrue(self.nav.manual_takeover()["stopped"])
        self.release.set()
        wait_for(lambda:self.rounds)
        self.assertEqual(self.rounds[0][0]["outcome"],"discarded")
        self.assertEqual(self.nav.query(request)["reason"],"manual_takeover")
        self.assertFalse(self.curves)
        self.assertFalse(self.nav.navigate("another")["ok"])

    def test_single_rejection_leaves_reference_and_disconnect_ends_episode(self):
        req=self.nav.navigate("go")["request_id"]
        self.frame(1,b"first");wait_for(lambda:self.curves)
        self.frame(2,b"invalid");wait_for(lambda:self.nav.query(req)["state"]=="waiting_trajectory")
        self.assertEqual(len(self.curves),1)
        self.assertFalse(self.stop_calls)
        self.frame(3,b"valid");wait_for(lambda:len(self.curves)==2)
        self.frame(4,b"disconnect");wait_for(lambda:self.nav.query(req)["state"]=="interrupted")
        self.assertEqual(len(self.stop_calls),1)


if __name__ == "__main__":
    unittest.main()
