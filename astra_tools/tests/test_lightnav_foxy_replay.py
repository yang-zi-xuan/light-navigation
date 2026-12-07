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
    def test_capture_pose_replacement_and_no_motion_publisher(self):
        os.environ.update(ROS_DOMAIN_ID="118", ROS_LOCALHOST_ONLY="0",
                          CYCLONEDDS_URI=('<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>'
                          '<AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer address="127.0.0.1"/>'
                          '</Peers><ParticipantIndex>auto</ParticipantIndex></Discovery></Domain></CycloneDDS>'))
        import rclpy
        from geometry_msgs.msg import Pose2D
        from nav_msgs.msg import Odometry
        from plan_interfaces.msg import LightNavTrajectory
        from std_msgs.msg import String

        rclpy.init()
        node = rclpy.create_node("lightnav_preview_replay")
        feedback = []
        node.create_subscription(String, "/lightnav/preview/status",
                                 lambda msg: feedback.append(json.loads(msg.data)), 50)
        odom = node.create_publisher(Odometry, "/Odometry_to_base_link", 10)
        health = node.create_publisher(String, "/g1/localization/status", 5)
        epoch = node.get_clock().now().nanoseconds
        paths = node.create_publisher(LightNavTrajectory, "/lightnav/preview/trajectory", 10)
        tracker = subprocess.Popen([TRACKER, "--ros-args", "-p", "preview:=true"])
        def tick():
            sample = Odometry()
            stamp = node.get_clock().now()
            sample.header.stamp = stamp.to_msg()
            sample.header.frame_id = "map"
            sample.child_frame_id = "g1_base_link"
            sample.pose.pose.position.x = 1.0
            sample.pose.pose.orientation.w = 1.0
            odom.publish(sample)
            health.publish(String(data=json.dumps({"epoch_ns": epoch, "stamp_s": stamp.nanoseconds * 1e-9,
                                                   "tracking": True})))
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
            wait(lambda: paths.get_subscription_count() == 1 and odom.get_subscription_count() == 1 and
                 health.get_subscription_count() == 1)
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
