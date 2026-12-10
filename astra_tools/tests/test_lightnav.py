"""Exercise the native episode, frame coalescing and cancellation races without ROS."""
import base64
import json
from pathlib import Path
import ssl
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from agent_harness.lightnav import (NOTICE_HISTORY_LIMIT, LightNavNavigation, LightNavSession, ModelReplyError,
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
    def test_site_wss_presents_bearer_and_verifies_private_certificate(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "gateway token"
            path.write_text("test-token\n")
            url = "wss://example.test:19000/navigation"
            env = dict(LIGHTNAV_WS_URL=url, LIGHTNAV_WS_TOKEN_FILE="$AUTH_DIR/gateway token",
                       LIGHTNAV_WS_CA_FILE="$AUTH_DIR/gateway.pem", AUTH_DIR=tmp)
            with patch.dict("os.environ", env), \
                    patch.object(ssl.SSLContext, "load_verify_locations") as load_ca, \
                    patch("socket.create_connection") as open_socket:
                connector = Mock()
                connector.return_value.recv.side_effect = [
                    json.dumps({"action":"login","data":{"rc":0,"horizon":10,"waypoint_dt_s":.1,"task":"vlnce"}}),
                    json.dumps({"action":"reset","data":{"rc":0}})]
                with LightNavSession(connector=connector) as session:
                    session.interrupt()
                cancellation_socket = open_socket.return_value.dup.return_value
                cancellation_socket.shutdown.assert_called_once()
                cancellation_socket.close.assert_called_once()
                options = connector.call_args.kwargs
                self.assertEqual(options["additional_headers"], {"Authorization": "Bearer test-token"})
                context = options["ssl_context"]
                self.assertTrue(context.check_hostname)
                self.assertEqual(context.verify_mode, ssl.CERT_REQUIRED)
                self.assertTrue(context.verify_flags & 0x80000)
                self.assertEqual(context.cert_store_stats()["x509"], 0)  # No system CAs in this context.
                load_ca.assert_called_once_with(cafile=str(Path(tmp) / "gateway.pem"))
                self.assertEqual(LightNavSession(url="wss://other.test/navigation")._tls_options(), {})
                self.assertEqual(LightNavSession(url="wss://example.test:19000/another")._tls_options(), {})

    def test_loopback_does_not_load_wss_credentials(self):
        with patch.dict("os.environ", {"LIGHTNAV_WS_URL":"ws://127.0.0.1:18050",
                                       "LIGHTNAV_WS_CA_FILE":"missing", "LIGHTNAV_WS_TOKEN_FILE":"missing"}):
            self.assertEqual(LightNavSession()._tls_options(), {})

    def test_multiline_bearer_is_rejected(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "token"
            path.write_text("a\nb")
            with patch.dict("os.environ", {"LIGHTNAV_WS_URL":"wss://example.test",
                                           "LIGHTNAV_WS_TOKEN_FILE":str(path)}, clear=True):
                with self.assertRaisesRegex(ValueError, "token file"):
                    LightNavSession()._tls_options()

    def test_one_login_and_reset_then_distinct_next_with_exact_jpeg(self):
        connection = Mock()
        requests = []
        sent_at_receive = []
        connection.send.side_effect = lambda text: requests.append(json.loads(text))
        def recv(**_kwargs):
            request = requests[len(sent_at_receive)]
            sent_at_receive.append(len(requests))
            action, data = request["action"], request["data"]
            result = {"rc": 0}
            if action == "login":
                result.update(horizon=10, waypoint_dt_s=.1, task="vlnce")
            if action == "next":
                result.update(seq=data["seq"], actions={"actions": [[.1, .2, .3]] * 10, "step": data["seq"]},
                              waypoint_dt_s=.1, stop=False, visible=True, pointing={"opos_px":[3,4]},
                              timings_ms={"queue_wait_ms": .25, "llm_ms": 280, "vit_ms": -1})
            return json.dumps({"action":action,"data":result})
        connection.recv.side_effect = recv
        with patch("socket.create_connection") as open_socket:
            open_socket.return_value.getpeername.return_value=("127.0.0.1",18050)
            with LightNavSession(connector=Mock(return_value=connection)) as client:
                open_socket.return_value.settimeout.assert_called_once_with(None)
                for seq in (1,2,3):
                    result=client.predict("full route", seq, bytes([seq]))
                    self.assertEqual(result.response_metadata["step"],seq)
                    self.assertEqual(result.response_metadata["server_queue_wait_ms"], .25)
                    self.assertEqual(result.response_metadata["server_llm_ms"], 280)
                    self.assertNotIn("server_vit_ms", result.response_metadata)
                    self.assertGreaterEqual(result.response_metadata["client_send_ms"], 0)
                    self.assertGreaterEqual(result.response_metadata["client_reply_wait_ms"], 0)
                    self.assertEqual(result.response_metadata["pointing"], {"opos_px":[3,4]})
                    self.assertEqual(result.waypoints[0],Pose2D(.1,.2,.3))
        self.assertEqual([r["action"] for r in requests],["login","reset","next","next","next"])
        self.assertEqual(sent_at_receive, [2, 2, 3, 4, 5])
        self.assertEqual(requests[1]["data"], {"camera":"pinhole"})
        self.assertEqual([base64.b64decode(r["data"]["image"]) for r in requests[2:]], [b"\1",b"\2",b"\3"])
        self.assertTrue(all(r["data"]["instruction"] == "full route" for r in requests[2:]))
        connection.close.assert_called_once()

    def test_negotiated_binary_frame_preserves_unicode_and_jpeg(self):
        ws = Mock()
        ws.recv.side_effect = [json.dumps({"action": a, "data": d}) for a, d in (
            ("login", {"rc": 0, "horizon": 10, "waypoint_dt_s": .1, "task": "vlnce",
                       "image_transport": "binary_jpeg_v1"}),
            ("reset", {"rc": 0}),
            ("next", {"rc": 0, "seq": 1, "actions": {"actions": [[0, 0, 0]] * 10},
                      "waypoint_dt_s": .1, "stop": False}))]
        jpeg = bytes(range(256))
        with patch("socket.create_connection") as open_socket:
            open_socket.return_value.getpeername.return_value = ("127.0.0.1", 18150)
            with LightNavSession(connector=Mock(return_value=ws)) as session:
                result = session.predict("沿步道前行", 1, jpeg)
        packet = ws.send.call_args.args[0]
        header_end = 4 + int.from_bytes(packet[:4], "big")
        self.assertEqual(json.loads(packet[4:header_end]), {
            "action": "next", "data": {"seq": 1, "instruction": "沿步道前行"}})
        self.assertEqual(packet[header_end:], jpeg)
        self.assertEqual(result.response_metadata["image_transport"], "binary_jpeg_v1")
        self.assertEqual(result.response_metadata["request_bytes"], len(packet))

    def test_transport_retries_network_closure_but_leaves_protocol_errors_terminal(self):
        from websockets.exceptions import ConnectionClosedError, InvalidMessage
        from websockets.frames import Close
        from agent_harness.lightnav import _retry_reason
        self.assertEqual(_retry_reason(ConnectionClosedError(None, None)), "inference_disconnected")
        self.assertIsNone(_retry_reason(ConnectionClosedError(None, Close(1002, "protocol error"))))
        broken_handshake = InvalidMessage("connection closed before HTTP handshake")
        broken_handshake.__cause__ = EOFError("EOF")
        self.assertEqual(_retry_reason(broken_handshake), "inference_disconnected")
        self.assertIsNone(_retry_reason(InvalidMessage("bad handshake")))
        self.assertIsNone(_retry_reason(ssl.SSLCertVerificationError("bad certificate")))

    def test_setup_rejects_bad_login_or_reset_and_closes_the_connection(self):
        login = {"action": "login", "data": {"rc": 0, "task": "vlnce", "horizon": 10, "waypoint_dt_s": .1}}
        reset = {"action": "reset", "data": {"rc": 0}}
        cases = (
            ([reset, login], RuntimeError, "envelope"),
            ([dict(login, data=dict(login["data"], horizon=8)), reset], ValueError, "episode parameters"),
            ([dict(login, data={"rc": 3}), reset], RuntimeError, "login returned rc=3"),
            ([login, login], RuntimeError, "envelope"),
            ([login, dict(reset, data={"rc": 2})], RuntimeError, "reset returned rc=2"),
            ([login, TimeoutError("reset timed out")], TimeoutError, "reset timed out"),
        )
        for replies, error, message in cases:
            with self.subTest(message=message), patch("socket.create_connection") as open_socket:
                open_socket.return_value.getpeername.return_value = ("127.0.0.1", 18050)
                ws = Mock()
                ws.recv.side_effect = [json.dumps(r) if isinstance(r, dict) else r for r in replies]
                session = LightNavSession(url="ws://127.0.0.1:18050", connector=Mock(return_value=ws))
                with self.assertRaisesRegex(error, message):
                    with session:
                        self.fail("an invalid episode became ready")
                self.assertEqual([json.loads(c.args[0])["action"] for c in ws.send.call_args_list], ["login", "reset"])
                ws.close.assert_called_once()
                self.assertIsNone(session.connection)

    def test_cancellation_during_reset_rejects_its_buffered_ack(self):
        with patch("socket.create_connection") as open_socket:
            open_socket.return_value.getpeername.return_value = ("127.0.0.1", 18050)
            ws = Mock()
            session = LightNavSession(url="ws://127.0.0.1:18050", connector=Mock(return_value=ws))

            def reply(**kwargs):
                if ws.recv.call_count == 1:
                    return json.dumps({"action": "login", "data": {"rc": 0, "task": "vlnce", "horizon": 10,
                                                                   "waypoint_dt_s": .1}})
                session.interrupt()
                return json.dumps({"action": "reset", "data": {"rc": 0}})

            ws.recv.side_effect = reply
            with self.assertRaises(InterruptedError):
                with session:
                    self.fail("a cancelled episode became ready")
            self.assertEqual(ws.send.call_count, 2)
            open_socket.return_value.shutdown.assert_called_once()
            ws.close.assert_called_once()

    def test_mismatched_sequence_is_a_session_failure(self):
        session=LightNavSession()
        session.connection=Mock()
        session.connection.recv.return_value=json.dumps({"action":"next","data":{"rc":0,"seq":99}})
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
                self.interrupted = threading.Event()
            def interrupt(self):
                self.interrupted.set()
            def __enter__(self):
                owner.sessions.append(self)
                return self
            def __exit__(self,*_args):
                pass
            def predict(self, instruction, seq, jpeg):
                owner.calls.append((instruction,seq,jpeg))
                if jpeg.endswith(b"interruptible"):
                    owner.entered.set()
                    if not self.interrupted.wait(3):
                        raise RuntimeError("the retired model connection was left blocked")
                    raise ConnectionError("retired connection")
                if b"hold" in jpeg:
                    owner.entered.set()
                    if not owner.release.wait(3):
                        raise RuntimeError("test gate timed out")
                if jpeg.endswith(b"invalid"):
                    raise ModelReplyError("invalid")
                if jpeg.endswith(b"disconnect"):
                    raise ConnectionError("lost socket")
                if jpeg.endswith(b"timeout"):
                    raise TimeoutError("timed out waiting for the model")
                return Prediction((Pose2D(.3,0.,0.),)*10,.01,jpeg.endswith(b"stop"),
                                  {"seq":seq,"step":seq,"pointing":None,"visible":None})
        self.cancel_reply = {"stopped":True}
        def cancel(revision=0, capture=0):
            self.stop_calls.append((revision, capture))
            return self.cancel_reply
        self.nav=LightNavNavigation(self.curves.append,cancel,session_factory=Session,
                                    round_sink=lambda r,j:self.rounds.append((r,j)))
        self.addCleanup(self.nav.close)
        self.addCleanup(self.release.set)
        self.heartbeat(1, True)

    def heartbeat(self, revision, ready, begin=1, end=2**62):
        self.nav.update_localization(dict(accepted=True, localization_revision_ns=revision,
                                          localization_ready=ready, odom_history_start_ns=begin,
                                          odom_history_end_ns=end, reason="localization_reset"))

    def frame(self,stamp,description,source="phone"):
        return self.nav.add_frame(source,stamp,b"\xff\xd8"+description,stamp)

    def test_body_source_status_and_trackerless_preview(self):
        with patch.dict("os.environ", {"ASTRA_ODOMETRY_SOURCE": "body"}):
            for required, mode, source in ((True, "body_closed_loop", "body"), (False, "inference_only", None)):
                nav = LightNavNavigation(Mock(), Mock(), require_localization=required)
                self.addCleanup(nav.close)
                status = nav.status()
                self.assertEqual((status["execution_mode"], status["odometry_source"]), (mode, source))
                self.assertFalse(status["localization_ready"])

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

    def test_amap_changes_apply_to_next_frame_in_same_episode_and_archive_exact_instruction(self):
        def step(index, text):
            return dict(source="amap_web_walking", state="navigating", fresh=True, navigable=True,
                        navigation=dict(step_index=index, instruction=text, distance_to_next_turn_m=15))
        route = Mock(return_value=step(0, "左转"))
        self.nav.phone_navigation = route
        goal = "走到门口"
        with patch("agent_harness.lightnav.amap_switch.enabled", return_value=True) as switch:
            self.nav.navigate(goal)
            self.frame(1, b"hold")
            self.assertTrue(self.entered.wait(2))
            route.return_value = step(1, "右转")
            self.frame(2, b"next")
            self.release.set()
            wait_for(lambda: len(self.rounds) == 2)
            switch.return_value = False
            self.frame(3, b"final")
            wait_for(lambda: len(self.rounds) == 3)
        expected = [goal + "\n高德步行导航当前路段：" + turn + "（距本路段终点约 15 米）" for turn in ("左转", "右转")] + [goal]
        self.assertEqual([call[0] for call in self.calls], expected)
        records = [record for record, _ in self.rounds]
        self.assertEqual([r["instruction"] for r in records], expected)
        self.assertEqual([r["task_instruction"] for r in records], [goal] * 3)
        self.assertEqual([r["amap_guidance"]["applied"] for r in records], [True, True, False])
        self.assertEqual(route.call_count, 2)
        self.assertEqual(len(self.sessions), 1)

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

    def test_bound_route_waits_resumes_and_completes_only_on_confirmed_arrival(self):
        route = {"target_request_id": "library", "state": "waiting_location", "navigable": False,
                 "ok": False, "fresh": False, "source": "amap_web_walking"}
        self.nav.phone_navigation = lambda: route.copy()
        with patch("agent_harness.lightnav.amap_switch.enabled", return_value=True):
            request = self.nav.navigate("去图书馆", amap_target_request_id="library")["request_id"]
            self.frame(1, b"no current route")
            wait_for(lambda: self.nav.query(request)["state"] == "waiting_amap")
            self.assertFalse(self.calls)
            self.assertEqual(self.sessions, [])
            route.update(state="navigating", navigable=True, ok=True, fresh=True,
                         navigation={"step_index": 0, "instruction": "沿步道前进", "remaining_distance_m": 250,
                                     "distance_to_next_turn_m": 50})
            self.frame(2, b"moving")
            wait_for(lambda: len(self.curves) == 1)
            self.frame(3, b"premature-stop")
            wait_for(lambda: self.nav.query(request).get("reason") == "amap_model_stop")
            self.assertIsNone(self.nav.curve)
            self.assertEqual(self.nav.status()["active_request_id"], request)
            self.assertTrue(self.nav.query(request)["cancel_reply"]["stopped"])
            route.update(state="arrived", navigable=False, ok=True, target_request_id="another")
            self.frame(4, b"wrong arrival")
            wait_for(lambda: self.nav.query(request).get("reason") == "target_mismatch")
            self.assertEqual(len(self.calls), 2)
            route.update(state="navigating", navigable=True, target_request_id="library")
            route["navigation"]["instruction"] = "到路口右转"
            self.frame(5, b"valid again")
            wait_for(lambda: len(self.curves) == 2)
            self.assertIn("到路口右转", self.calls[-1][0])
            route.update(state="arrived", navigable=False)
            self.frame(6, b"arrived")
            wait_for(lambda: self.nav.query(request)["state"] == "completed")
        self.assertEqual(self.nav.query(request)["reason"], "amap_arrived")
        self.assertIsNone(self.nav.status()["active_request_id"])
        self.assertEqual(len(self.calls), 3)
        self.assertEqual(len(self.stop_calls), 3)
        self.assertEqual([local_seq for _, local_seq, _ in self.calls], [1, 2, 1])
        self.assertIn("去图书馆", self.calls[0][0])
        for resumed_instruction, _, _ in self.calls[1:]:
            self.assertNotIn("去图书馆", resumed_instruction)
            self.assertNotIn("总任务", resumed_instruction)

    def test_bound_route_sends_goal_once_per_task_across_transport_reconnect(self):
        step = "在当前路口左转"
        phone = {"state": "navigating", "target_request_id": "library", "source": "amap_web_walking",
                 "navigable": True, "fresh": True, "navigation": {
                     "step_index": 1, "instruction": step, "distance_to_next_turn_m": None}}
        self.nav.phone_navigation = lambda: phone
        with patch("agent_harness.lightnav.amap_switch.enabled", return_value=True):
            request = self.nav.navigate("去图书馆", amap_target_request_id="library")["request_id"]
            self.frame(1, b"start")
            wait_for(lambda: len(self.rounds) == 1)
            self.frame(2, b"disconnect")
            wait_for(lambda: self.nav.query(request).get("reason") == "inference_disconnected")
            self.frame(3, b"resume")
            wait_for(lambda: len(self.rounds) == 3)
            self.nav.navigate("去北门", amap_target_request_id="library")
            self.frame(4, b"new task")
            wait_for(lambda: len(self.rounds) == 4)
        expected = [step + "\n总任务：去图书馆", step, step, step + "\n总任务：去北门"]
        self.assertEqual([text for text, _, _ in self.calls], expected)
        self.assertEqual([r["instruction"] for r, _ in self.rounds], expected)
        self.assertEqual([r["task_instruction"] for r, _ in self.rounds], ["去图书馆"] * 3 + ["去北门"])
        self.assertEqual([r["model_sequence"] for r, _ in self.rounds], [1, 2, 1, 1])

    def test_bound_route_passes_model_waypoints_even_when_opposite_to_guidance(self):
        phone = {"state": "navigating", "target_request_id": "library", "source": "amap_web_walking",
                 "navigable": True, "fresh": True,
                 "navigation": {"step_index": 0, "instruction": "向西步行68米右转", "distance_to_next_turn_m": 55},
                 "compass": {"axis": "rear_camera", "heading_deg": 90, "reference": "true_north", "age_seconds": .3}}
        self.nav.phone_navigation = lambda: phone
        with patch("agent_harness.lightnav.amap_switch.enabled", return_value=True):
            request = self.nav.navigate("跟随高德", amap_target_request_id="library")["request_id"]
            self.frame(1, b"model predicts forward while target is behind")
            wait_for(lambda: len(self.curves) == 1)
            self.assertEqual(self.curves[0].waypoints, (Pose2D(.3, 0., 0.),) * 10)
            self.assertEqual(self.stop_calls, [])
            self.assertEqual(self.nav.status()["active_request_id"], request)

    def test_operator_can_leave_map_mode_or_take_over_while_waiting(self):
        self.nav.phone_navigation = lambda: {"state": "waiting_location", "navigable": False,
                                             "target_request_id": "library"}
        with patch("agent_harness.lightnav.amap_switch.enabled", return_value=True) as switch:
            request = self.nav.navigate("沿路前进", amap_target_request_id="library")["request_id"]
            self.frame(1, b"waiting")
            wait_for(lambda: self.nav.query(request)["state"] == "waiting_amap")
            switch.return_value = False
            self.frame(2, b"visual only")
            wait_for(lambda: len(self.curves) == 1)
            self.assertEqual(self.calls[0][0], "沿路前进")
            switch.return_value = True
            self.frame(3, b"waiting again")
            wait_for(lambda: self.nav.query(request)["state"] == "waiting_amap")
            self.assertIsNone(self.nav.curve)
            self.assertTrue(self.nav.manual_takeover()["ok"])
            self.assertEqual(self.nav.query(request)["reason"], "manual_takeover")
            self.assertFalse(self.frame(4, b"late"))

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
            message = SimpleNamespace(data=json.dumps({"accepted": True, "session_id": "", "odom_history_start_ns": start,
                                  "odometry_source": self.nav.odometry_source,
                                  "odom_history_end_ns": 17_000_000_100 if start else 0,
                                  "localization_revision_ns": 2, "localization_ready": bool(start)}))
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
        self.assertFalse(self.calls)
        report(17_000_000_020)
        self.assertIsNone(self.nav.pending_frame)
        self.assertFalse(self.calls)
        source = b"\xff\xd8matched"
        capture(20, source)
        timing(20, "clock_unavailable")
        timing(20, capture_nsec=21)
        timing(19)
        self.assertIsNone(self.nav.pending_frame)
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

    def test_single_rejection_leaves_reference_and_disconnect_restarts_episode(self):
        req=self.nav.navigate("go")["request_id"]
        self.frame(1,b"first");wait_for(lambda:self.curves)
        self.frame(2,b"invalid");wait_for(lambda:self.nav.query(req)["state"]=="waiting_trajectory")
        self.nav.update_tracker_status(dict(request_id=req, trajectory_sequence=self.curves[0].sequence,
                                            localization_revision_ns=1, reason="trajectory_accepted"))
        self.assertEqual(self.nav.query(req)["reason"], "invalid")
        self.assertEqual(len(self.curves),1)
        self.assertFalse(self.stop_calls)
        self.frame(3,b"valid");wait_for(lambda:len(self.curves)==2)
        self.frame(4, b"disconnect")
        wait_for(lambda: self.nav.query(req).get("reason") == "inference_disconnected")
        self.assertEqual(self.rounds[-1][0]["outcome"], "inference_disconnected")
        self.assertFalse(self.stop_calls)
        self.frame(5, b"new")
        wait_for(lambda: len(self.curves) == 3)
        self.assertEqual(self.calls[-1], ("go", 1, b"\xff\xd8new"))
        self.assertEqual(self.nav.query(req)["state"], "submitted")

    def test_manual_takeover_while_reconnecting_discards_queued_frame(self):
        req = self.nav.navigate("route")["request_id"]
        self.frame(1, b"disconnect")
        wait_for(lambda: self.nav.query(req).get("reason") == "inference_disconnected")
        self.frame(2, b"queued")
        self.nav.set_manual_blocked(True)
        self.assertTrue(self.nav.manual_takeover()["stopped"])
        self.assertEqual(self.nav.query(req)["reason"], "manual_takeover")
        self.assertFalse(self.nav.add_frame("phone", 3, b"\xff\xd8late", 3))
        self.assertFalse(self.curves)
        self.assertEqual(len(self.sessions), 1)

    def test_quiet_query_replays_recovered_localization_even_after_replacement(self):
        self.nav.journal = Mock()
        request = self.nav.navigate("go")["request_id"]
        self.frame(1, b"first")
        wait_for(lambda: self.nav.query(request).get("prediction"))
        self.heartbeat(2, False, 0, 0)
        self.heartbeat(2, False, 0, 0)
        self.heartbeat(2, True, 2, 20)
        self.frame(5, b"new")
        wait_for(lambda: self.nav.query(request).get("prediction"))
        curve = self.curves[-1]
        for reason in ("trajectory_accepted", "trajectory_replaced"):
            self.nav.update_tracker_status(dict(request_id=request, trajectory_sequence=curve.sequence,
                                                localization_revision_ns=2, reason=reason))

        status = self.nav.query(request)
        self.assertEqual(status["state"], "tracking")
        self.assertIn("prediction", status)
        self.assertNotIn("notice_events", status)
        self.assertEqual(self.nav.query(request, quiet=True)["prediction"], status["prediction"])
        new_request = self.nav.navigate("another")["request_id"]
        old = self.nav.query(request, quiet=True)
        self.assertEqual(old["state"], "superseded")
        self.assertEqual(old["notice_events"], [
            {"id": 1, "state": "waiting_localization", "reason": "localization_reset", "odometry_source": "lidar"},
            {"id": 2, "state": "tracking", "reason": "trajectory_accepted", "odometry_source": "lidar"},
        ])
        self.assertEqual(self.nav.query(new_request, quiet=True)["notice_events"], [])
        self.assertNotIn("notice_events", self.nav.query("unknown", quiet=True))
        self.assertTrue(self.nav.journal.emit.called)
        for call in self.nav.journal.emit.call_args_list:
            self.assertNotIn("notice_events", call.kwargs)

    def test_quiet_query_history_is_bounded_and_ids_survive_rollover(self):
        request = self.nav.navigate("go")["request_id"]
        self.frame(1, b"first")
        wait_for(lambda: self.nav.query(request).get("prediction"))
        status = dict(request_id=request, trajectory_sequence=self.curves[0].sequence, localization_revision_ns=1)
        self.nav.update_tracker_status(dict(status, reason="trajectory_accepted"))
        self.assertEqual(self.nav.query(request, quiet=True)["notice_events"], [])
        for _ in range(NOTICE_HISTORY_LIMIT):
            self.nav.update_tracker_status(dict(status, reason="capture_outside_history"))
            self.nav.update_tracker_status(dict(status, reason="trajectory_replaced"))
        events = self.nav.query(request, quiet=True)["notice_events"]
        self.assertEqual([event["id"] for event in events],
                         list(range(NOTICE_HISTORY_LIMIT + 1, NOTICE_HISTORY_LIMIT * 2 + 1)))
        self.assertEqual(events[-2]["reason"], "capture_outside_history")
        self.assertEqual(events[-1]["state"], "tracking")

    def test_pose_reset_discards_delayed_stop_and_replans_while_pose_catches_up(self):
        request = self.nav.navigate("through the door", camera_source="insta360")["request_id"]
        self.frame(20, b"first", "insta360")
        wait_for(lambda: self.curves)
        self.frame(30, b"hold-stop", "insta360")
        self.assertTrue(self.entered.wait(2))
        self.heartbeat(2, False, 0, 0)
        self.heartbeat(2, False, 0, 0)
        self.assertIsNone(self.nav.curve)
        self.assertFalse(self.nav.query(request).get("prediction"))
        self.assertFalse(self.frame(40, b"while-unlocalized", "insta360"))
        self.release.set()
        wait_for(lambda: len(self.rounds) == 2)
        self.assertEqual(self.rounds[-1][0]["outcome"], "discarded_localization")
        self.assertEqual(self.nav.query(request)["state"], "waiting_localization")
        self.assertFalse(self.stop_calls)
        self.heartbeat(2, True, 50, 55)
        self.assertFalse(self.frame(45, b"old", "insta360"))
        with self.nav.ready:
            self.frame(60, b"covered", "insta360")
            self.frame(70, b"latest", "insta360")
            self.heartbeat(2, True, 50, 65)
        wait_for(lambda: self.nav.status()["inference_phase"] == "waiting_capture_pose")
        self.assertEqual(self.calls[-1][2], b"\xff\xd8latest")
        self.assertEqual(len(self.curves), 1)
        self.heartbeat(2, True, 50, 70)
        wait_for(lambda: len(self.curves) == 2)
        self.assertEqual([(c.request_id, c.inference_sequence, c.localization_revision_ns, c.observation_capture_stamp_ns)
                          for c in self.curves], [(request, 1, 1, 20), (request, 3, 2, 70)])
        self.assertEqual([c[1] for c in self.calls], [1, 2, 1])
        self.assertEqual([r[0]["seq"] for r in self.rounds], [1, 2, 3])
        self.assertEqual([r[0]["outcome"] for r in self.rounds], ["published", "discarded_localization", "published"])
        self.assertEqual(self.nav.query(request)["state"], "submitted")
        self.nav.update_tracker_status(dict(request_id=request, trajectory_sequence=self.curves[-1].sequence,
                                            localization_revision_ns=2, reason="trajectory_accepted"))
        self.assertEqual(self.nav.query(request)["state"], "tracking")

    def test_unbracketed_stop_expires_then_next_covered_frame_can_execute(self):
        self.heartbeat(2, True, 10, 20)
        request = self.nav.navigate("walk")["request_id"]
        self.frame(25, b"stop")
        wait_for(lambda: self.rounds)
        self.assertEqual(self.rounds[0][0]["outcome"], "discarded_unbracketed_capture")
        self.assertEqual(self.nav.query(request, quiet=True)["notice_events"][0]["reason"], "capture_pose_unavailable")
        self.assertFalse(self.stop_calls)
        self.heartbeat(2, True, 10, 30)
        self.frame(29, b"valid")
        wait_for(lambda: self.curves)
        self.assertEqual(self.curves[0].observation_capture_stamp_ns, 29)

    def test_stop_while_reply_waits_for_pose_cannot_publish(self):
        self.heartbeat(2, True, 10, 20)
        self.nav.navigate("walk")
        self.frame(25, b"new")
        wait_for(lambda: self.nav.status()["inference_phase"] == "waiting_capture_pose")
        self.assertTrue(self.nav.stop("operator")["stopped"])
        self.heartbeat(2, True, 10, 30)
        wait_for(lambda: self.rounds)
        self.assertEqual(self.rounds[0][0]["outcome"], "discarded")
        self.assertFalse(self.curves)

    def test_new_odometry_epoch_cannot_supply_pose_for_a_pending_reply(self):
        self.heartbeat(2, True, 10, 20)
        self.nav.navigate("walk")
        self.frame(25, b"stop")
        wait_for(lambda: self.nav.status()["inference_phase"] == "waiting_capture_pose")
        self.heartbeat(3, True, 20, 30)
        wait_for(lambda: self.rounds)
        self.assertEqual(self.rounds[0][0]["outcome"], "discarded_localization")
        self.assertFalse(self.stop_calls)
        self.frame(28, b"new")
        wait_for(lambda: self.curves)
        self.assertEqual(self.curves[0].localization_revision_ns, 3)

    def test_timed_out_episode_reuses_intent_monotone_rounds_and_fresh_model(self):
        request = self.nav.navigate("full route")["request_id"]
        self.frame(1, b"hold-timeout")
        self.assertTrue(self.entered.wait(2))
        self.heartbeat(2, False, 0, 0)
        self.heartbeat(2, True, 10, 30)
        self.frame(12, b"new")
        self.release.set()
        wait_for(lambda: self.curves)
        self.frame(13, b"timeout")
        wait_for(lambda: len(self.rounds) == 3)
        self.frame(14, b"stop")
        wait_for(lambda: self.nav.query(request)["state"] == "completed")
        self.assertEqual(self.stop_calls, [(2, 14)])
        self.assertEqual([c[1] for c in self.calls], [1, 1, 2, 1])
        self.assertEqual([r[0]["seq"] for r in self.rounds], [1, 2, 3, 4])

    def test_tracker_rejects_model_stop_before_reset_heartbeat_arrives(self):
        request = self.nav.navigate("route")["request_id"]
        self.cancel_reply = {"stopped": False, "reason": "localization_changed"}
        self.frame(15, b"stop")
        wait_for(lambda: self.rounds)
        self.assertEqual(self.rounds[0][0]["outcome"], "discarded_localization")
        self.assertEqual(self.nav.status()["active_request_id"], request)
        self.heartbeat(2, True, 20, 40)
        self.cancel_reply = {"stopped": True}
        self.frame(22, b"new")
        wait_for(lambda: self.curves)
        self.frame(23, b"stop")
        wait_for(lambda: self.nav.query(request)["state"] == "completed")
        self.assertEqual(self.stop_calls, [(1, 15), (2, 23)])

    def test_tracker_restart_wakes_blocked_model_and_old_heartbeat_cannot_rewind(self):
        request = self.nav.navigate("route")["request_id"]
        self.frame(10, b"interruptible")
        self.assertTrue(self.entered.wait(2))
        # The tracker process restarted; its first delivered heartbeat is already healthy.
        self.heartbeat(2, True, 20, 40)
        self.heartbeat(1, False, 0, 0)
        self.heartbeat(2, False, 0, 0)
        self.assertTrue(self.frame(28, b"new"))
        wait_for(lambda: len(self.rounds) == 2)
        self.assertEqual([r[0]["outcome"] for r in self.rounds], ["discarded_localization", "published"])
        self.assertEqual([c.request_id for c in self.curves], [request])
        self.assertEqual(self.nav.status()["localization_revision_ns"], 2)
        self.assertFalse(self.stop_calls)

    def test_cancel_and_replacement_during_pause(self):
        old = self.nav.navigate("first")["request_id"]
        self.frame(1, b"hold-stop")
        self.assertTrue(self.entered.wait(2))
        self.heartbeat(2, False, 0, 0)
        middle = self.nav.navigate("second")["request_id"]
        self.assertEqual(self.nav.query(old)["state"], "superseded")
        self.assertEqual(self.nav.query(middle)["state"], "waiting_localization")
        self.assertTrue(self.nav.manual_takeover()["stopped"])
        self.release.set()
        wait_for(lambda: self.rounds)
        self.heartbeat(2, True, 20, 40)
        self.assertFalse(self.frame(25, b"orphan"))
        self.assertEqual(self.nav.query(middle)["state"], "stopped")
        self.assertEqual(self.nav.query(middle)["reason"], "manual_takeover")
        self.assertEqual(self.stop_calls, [(0, 0)])
        self.assertIsNone(self.nav.status()["active_request_id"])


if __name__ == "__main__":
    unittest.main()
