import base64
import math
from queue import Queue
import threading
import unittest
from unittest.mock import Mock

from agent_harness.lightnav import LightNavFrame, LightNavNavigation, Prediction, ViewPose
from agent_harness.lightnav_ros import LightNavRosBridge


FORWARD = Prediction.from_actions([[1, 0, 0]] * 10, 0.1, False)
STOP = Prediction.from_actions([[0, 0, 0]] * 10, 0.1, True)


def frame(source, stamp=100, *, yaw=None, calibrated=False):
    pose = None if yaw is None else ViewPose(stamp, yaw, 0.0, calibrated, "host_receive")
    return LightNavFrame(source, stamp, source.encode(), stamp, source + "-frame", pose)


class SelectedFramesTests(unittest.TestCase):
    def navigator(self, *, prediction=FORWARD, rig=None):
        self.publish = Mock()
        self.cancel = Mock(return_value={"stopped": True})
        self.predict = Mock(return_value=prediction)
        nav = LightNavNavigation(publish=self.publish, cancel_tracker=self.cancel, predict=self.predict,
                                 multiview=rig)
        self.addCleanup(nav.close)
        return nav

    def test_two_incompatible_sources_return_independent_passive_predictions(self):
        nav = self.navigator()
        phone, pocket = frame("phone"), frame("pocket3", yaw=90)
        result = nav.preview_selected("door", (pocket, phone))
        self.assertEqual((result["state"], result["mode"], result["motion_issued"]),
                         ("preview_completed", "independent", False))
        self.assertEqual(result["warning"], "multiview_backend_unavailable")
        left, forward = result["candidates"]
        self.assertEqual(left["frame_ids"], ["pocket3-frame"])
        self.assertEqual(left["raw_waypoints"][0], [1, 0, 0])
        self.assertAlmostEqual(left["body_waypoints"][0][0], 0)
        self.assertAlmostEqual(left["body_waypoints"][0][1], 1)
        self.assertAlmostEqual(left["body_waypoints"][0][2], math.pi / 2)
        self.assertEqual(left["warning"], "pocket_navigation_pose_uncalibrated")
        self.assertEqual(forward["raw_waypoints"], forward["body_waypoints"])
        self.assertEqual([call.args for call in self.predict.call_args_list],
                         [("door", (b"pocket3",)), ("door", (b"phone",))])
        self.assertIsNone(nav.status()["active_request_id"])
        self.publish.assert_not_called()
        self.cancel.assert_not_called()

    def test_preview_does_not_replace_an_inflight_navigation_request(self):
        nav = self.navigator()
        motion_started = threading.Event()
        release_motion = threading.Event()
        self.addCleanup(release_motion.set)

        def predict(instruction, frames):
            if instruction == "active motion":
                motion_started.set()
                release_motion.wait(2)
            return FORWARD

        self.predict.side_effect = predict
        active = nav.navigate_selected_frames("active motion", (frame("phone"),))
        self.assertTrue(motion_started.wait(1))
        result = nav.preview_selected("preview", (frame("pocket3", yaw=30),))
        self.assertTrue(result["ok"])
        self.assertEqual(nav.status()["active_request_id"], active["request_id"])
        self.assertEqual(nav.status()["inference_request_id"], active["request_id"])
        self.publish.assert_not_called()
        self.cancel.assert_not_called()

    def test_unavailable_pose_preserves_raw_preview_and_rejects_motion(self):
        nav = self.navigator()
        pocket = frame("pocket3")
        result = nav.preview_selected("door", (pocket,))
        candidate, = result["candidates"]
        self.assertEqual(candidate["raw_waypoints"][0], [1, 0, 0])
        self.assertIsNone(candidate["body_waypoints"])
        self.assertEqual(candidate["warning"], "pocket_capture_pose_unavailable")
        motion = nav.navigate_selected_frames("door", (pocket,))
        self.assertEqual(motion["reason"], "pocket_navigation_pose_uncalibrated")
        uncertified = nav.navigate_selected_frames("door", (frame("pocket3", yaw=90),))
        self.assertEqual(uncertified["reason"], "pocket_navigation_pose_uncalibrated")
        self.publish.assert_not_called()
        self.cancel.assert_not_called()

    def test_calibrated_pocket_route_rotates_once_before_publish(self):
        nav = self.navigator()
        curves = Queue()
        self.publish.side_effect = curves.put
        result = nav.navigate_selected_frames("door", (frame("pocket3", yaw=-90, calibrated=True),))
        curve = curves.get(timeout=2)
        self.assertEqual(curve.request_id, result["request_id"])
        self.assertAlmostEqual(curve.waypoints[0].x, 0)
        self.assertAlmostEqual(curve.waypoints[0].y, -1)
        self.assertAlmostEqual(curve.waypoints[0].yaw, -math.pi / 2)
        self.assertTrue(curve.one_shot)

    def test_stop_prediction_after_pan_has_zero_waypoints_and_no_preview_cancel(self):
        nav = self.navigator(prediction=STOP)
        result = nav.preview_selected("door", (frame("pocket3", yaw=90, calibrated=True),))
        candidate, = result["candidates"]
        self.assertTrue(candidate["stop"])
        self.assertEqual(candidate["body_waypoints"], [[0, 0, 0]] * 10)
        self.cancel.assert_not_called()

    def test_native_rig_uses_its_own_order_and_rejects_mismatched_frames_for_motion(self):
        rig = Mock(sources=("color", "phone"), max_sync_skew_ns=5)
        rig.predict.return_value = FORWARD
        nav = self.navigator(rig=rig)
        phone = frame("phone", 104)
        result = nav.preview_selected("door", (phone, frame("color", 100)))
        self.assertEqual(result["mode"], "multiview")
        self.assertEqual(result["candidates"][0]["frame_ids"], ["color-frame", "phone-frame"])
        rig.predict.assert_called_once_with("door", (b"color", b"phone"))
        self.predict.assert_not_called()
        motion = nav.navigate_selected_frames("door", (phone, frame("color", 90)))
        self.assertEqual(motion["reason"], "multiview_capture_skew_exceeded")
        self.publish.assert_not_called()


class SelectedFrameRpcTests(unittest.TestCase):
    def setUp(self):
        self.bridge = LightNavRosBridge.__new__(LightNavRosBridge)
        self.bridge.navigation = Mock()
        self.bridge.cancel = Mock()
        self.bridge.cancel.service_is_ready.return_value = False
        self.bridge.motion_owner = "active_owner"
        self.bridge.request_owners = {"active_request": self.bridge.motion_owner}
        self.payload = {
            "op": "netnav_preview", "instruction": "door", "frames": [{
                "frame_id": "selected", "camera_source": "pocket3", "capture_stamp_ns": 123,
                "jpeg_base64": base64.b64encode(b"\xff\xd8test-image").decode("ascii"),
                "view_pose": {"capture_stamp_ns": 123, "body_yaw_deg": 40, "body_pitch_deg": 0,
                              "calibrated": False, "stamp_basis": "host_receive"},
            }],
        }

    def test_preview_bypasses_motion_owner_and_executor(self):
        self.bridge.navigation.preview_selected.return_value = {"ok": True, "state": "preview_completed"}
        self.assertEqual(self.bridge.request(self.payload)["state"], "preview_completed")
        _, frames = self.bridge.navigation.preview_selected.call_args.args
        self.assertEqual(frames[0].view_pose.body_yaw_deg, 40)
        self.assertEqual(self.bridge.motion_owner, "active_owner")
        self.assertEqual(self.bridge.request_owners, {"active_request": "active_owner"})
        self.bridge.cancel.service_is_ready.assert_not_called()
        self.bridge.navigation.stop.assert_not_called()
        self.bridge.navigation.navigate_selected_frames.assert_not_called()

    def test_preview_rejects_mismatched_pose_and_duplicate_ids(self):
        item, = self.payload["frames"]
        reply = self.bridge.request({**self.payload, "frames": [item, item]})
        self.assertEqual((reply["state"], reply["reason"]), ("failed", "duplicate_selected_frame"))
        item["view_pose"]["capture_stamp_ns"] = 321
        reply = self.bridge.request(self.payload)
        self.assertEqual((reply["state"], reply["reason"]), ("failed", "invalid_view_pose"))
        self.bridge.navigation.preview_selected.assert_not_called()


if __name__ == "__main__":
    unittest.main()
