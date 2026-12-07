"""Exercise the released tracker over isolated, preview-only ROS topics."""
import json
import math
import os
import subprocess
import time
import unittest

TRACKER = os.environ.get("LIGHTNAV_REPLAY_TRACKER")


@unittest.skipUnless(TRACKER, "requires the built tracker and ROS Foxy")
class LightNavFoxyReplay(unittest.TestCase):
    def test_lidar_only_tracking(self):
        self.replay("lidar", "118")

    def test_body_only_tracking(self):
        self.replay("body", "119")

    def replay(self, source, domain):
        os.environ.update(ROS_DOMAIN_ID=domain, ROS_LOCALHOST_ONLY="0",
                          CYCLONEDDS_URI=('<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>'
                          '<AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer address="127.0.0.1"/>'
                          '</Peers><ParticipantIndex>auto</ParticipantIndex></Discovery></Domain></CycloneDDS>'))
        import rclpy
        from geometry_msgs.msg import Pose2D
        from nav_msgs.msg import Odometry
        from plan_interfaces.msg import BodyTrackingSample, LightNavTrajectory
        from std_msgs.msg import String

        rclpy.init()
        node = rclpy.create_node("lightnav_preview_replay")
        feedback = []
        node.create_subscription(String, "/lightnav/preview/status",
                                 lambda msg: feedback.append(json.loads(msg.data)), 50)
        odom = node.create_publisher(Odometry, "/Odometry_to_base_link", 10)
        health = node.create_publisher(String, "/g1/localization/status", 5)
        body = node.create_publisher(BodyTrackingSample, "/g1/body_odom/tracking", 10)
        epoch = node.get_clock().now().nanoseconds
        paths = node.create_publisher(LightNavTrajectory, "/lightnav/preview/trajectory", 10)
        tracker = subprocess.Popen([TRACKER, "--ros-args", "-p", "preview:=true", "-p", "odometry_source:=" + source])
        selected_enabled = False
        def tick():
            stamp = node.get_clock().now()
            # The unselected source resets every sample and disagrees about the world pose.
            if selected_enabled or source != "lidar":
                sample = Odometry()
                sample.header.stamp = stamp.to_msg()
                sample.header.frame_id = "map"
                sample.child_frame_id = "g1_base_link"
                sample.pose.pose.position.x = 1.
                sample.pose.pose.orientation.w = 1.
                odom.publish(sample)
                health.publish(String(data=json.dumps({"epoch_ns": epoch if source == "lidar" else stamp.nanoseconds,
                                                       "stamp_s": stamp.nanoseconds * 1e-9, "tracking": True})))
            if selected_enabled or source != "body":
                sample = BodyTrackingSample()
                sample.header.stamp = stamp.to_msg()
                sample.header.frame_id = "body_odom"
                sample.epoch_ns = epoch if source == "body" else stamp.nanoseconds
                sample.valid = True
                sample.pose.position.x = 4.
                sample.pose.orientation.w = 1.
                body.publish(sample)
            rclpy.spin_once(node, timeout_sec=.024)
            time.sleep(.005)
        def wait(predicate):
            deadline = time.monotonic() + 7
            while time.monotonic() < deadline:
                tick()
                if predicate():
                    return
            self.fail("missing tracker event; recent feedback: " + str(feedback[-3:]))
        try:
            counts = (1, 1, 0) if source == "lidar" else (0, 0, 1)
            wait(lambda: feedback and paths.get_subscription_count() == 1 and
                 tuple(pub.get_subscription_count() for pub in (odom, health, body)) == counts)
            self.assertFalse(any(v["localization_ready"] for v in feedback))
            selected_enabled = True
            start = time.monotonic()
            wait(lambda: time.monotonic() - start > .4 and feedback and feedback[-1].get("localization_ready"))
            first_revision = feedback[-1]["localization_revision_ns"]
            for seq, expected in [(1,"trajectory_accepted"),(2,"trajectory_replaced")]:
                msg = LightNavTrajectory()
                current = node.get_clock().now()
                msg.header.stamp = current.to_msg()
                msg.header.frame_id = "g1_base_link"
                msg.navigation_session = "replay"
                msg.navigation_generation = seq
                msg.inference_sequence = seq
                msg.goal_id = "synthetic-route"
                msg.observation_capture_stamp_ns = current.nanoseconds - 60_000_000
                msg.localization_revision_ns = first_revision
                msg.waypoint_dt_s = .1
                # The second curve requests a sidestep with unchanged body heading.
                msg.waypoints = [Pose2D(x=.1*i if seq == 1 else 0., y=.1*i if seq == 2 else 0., theta=0.)
                                 for i in range(1, 11)]
                paths.publish(msg)
                wait(lambda: any(v.get("reason") == expected and v.get("generation")==seq for v in feedback))
                receipt = next(v for v in feedback if v.get("reason") == expected and v.get("generation") == seq)
                self.assertLessEqual(abs(receipt["steering_yaw_rad"]), math.pi)
                self.assertAlmostEqual(receipt["lateral_intent"], 0. if seq == 1 else 1.)
                self.assertEqual(receipt["odometry_source"], source)
                self.assertAlmostEqual(receipt["capture_pose"][0], 1. if source == "lidar" else 4.)
            epoch += 1
            wait(lambda: any(v.get("reason") == "localization_reset" for v in feedback))
            reset = next(v for v in feedback if v.get("reason") == "localization_reset")
            self.assertFalse(reset["has_path"])
            self.assertFalse(reset["localization_ready"])
            self.assertEqual([reset[key] for key in ("command_vx_m_s","command_vy_m_s","command_yaw_rad_s")],[0,0,0])
            new_revision = reset["localization_revision_ns"]
            self.assertGreater(new_revision, first_revision)
            wait(lambda: feedback[-1].get("localization_ready") and
                 feedback[-1]["odom_history_end_ns"] - feedback[-1]["odom_history_start_ns"] > 60_000_000)
            msg.navigation_generation = 3
            msg.inference_sequence = 3
            msg.header.stamp = node.get_clock().now().to_msg()
            paths.publish(msg)  # A late result from the previous map.
            wait(lambda: any(v.get("generation") == 3 and v.get("reason") == "localization_changed"
                             for v in feedback))
            ready = next(v for v in reversed(feedback) if v.get("localization_ready"))
            msg.localization_revision_ns = new_revision
            msg.observation_capture_stamp_ns = ready["odom_history_end_ns"]
            msg.navigation_generation = 4
            msg.inference_sequence = 4
            msg.header.stamp = node.get_clock().now().to_msg()
            paths.publish(msg)  # A fresh frame resumes the same request.
            wait(lambda: any(v.get("generation") == 4 and v.get("reason") == "trajectory_accepted" and
                             v.get("request_id") == "synthetic-route" for v in feedback))
            self.assertEqual(node.count_publishers("/g1/cmd_vel_ori"),0)
        finally:
            tracker.terminate()
            tracker.wait(timeout=5)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
