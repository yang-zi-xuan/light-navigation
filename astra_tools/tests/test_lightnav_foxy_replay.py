"""Replay the Python scheduling and native tracker together on isolated ROS Foxy."""

import math
import os
import subprocess
import threading
import time
import unittest
from unittest.mock import patch
import uuid


TRACKER = os.environ.get("LIGHTNAV_REPLAY_TRACKER")


@unittest.skipUnless(TRACKER, "requires an isolated ROS Foxy tracker build (LIGHTNAV_REPLAY_TRACKER)")
class LightNavFoxyReplay(unittest.TestCase):
    def test_single_images_replace_a_live_path_and_stop(self):
        # Use synthetic camera samples in a separate, loopback-only ROS domain.
        # The replay never starts the SDK bridge or an actuator.
        os.environ["ROS_DOMAIN_ID"] = "118"
        # Foxy may force a CycloneDDS interface named localhost for this flag.
        os.environ["ROS_LOCALHOST_ONLY"] = "0"
        os.environ["CYCLONEDDS_URI"] = (
            "<CycloneDDS><Domain><General><NetworkInterfaceAddress>lo</NetworkInterfaceAddress>"
            "<AllowMulticast>false</AllowMulticast></General><Discovery>"
            '<Peers><Peer address="127.0.0.1"/></Peers><ParticipantIndex>auto</ParticipantIndex>'
            "</Discovery></Domain></CycloneDDS>"
        )
        import rclpy
        from plan_interfaces.msg import CmdVelOri
        from rclpy.executors import SingleThreadedExecutor

        from agent_harness.lightnav import Pose2D, Prediction
        from agent_harness.lightnav_ros import LightNavRosBridge

        waiting = threading.Event()
        release = threading.Event()
        frames_seen = []

        def predict(_client, instruction, frames):
            frames_seen.append(frames)
            lateral = instruction == "left"
            if lateral:
                waiting.set()
                if not release.wait(4):
                    raise RuntimeError("replay did not release model response")
            return Prediction(tuple(
                Pose2D(0.0, i * 0.10, 0.0) if lateral else Pose2D(i * 0.10, 0.0, 0.0)
                for i in range(1, 11)
            ), 0.10, False)

        def wait_for(check):
            deadline = time.monotonic() + 6
            while time.monotonic() < deadline:
                if check():
                    return
                time.sleep(0.02)
            self.fail("replay did not receive the expected state")

        rclpy.init()
        node = rclpy.create_node("lightnav_offline_replay")
        tracker = subprocess.Popen([TRACKER], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        thread = None
        bridge = None
        commands = []
        enabled = threading.Event()
        sample_lock = threading.Lock()
        latest_frame = {}
        frame_sequence = [0]
        owner = uuid.uuid4().hex
        try:
            with patch("agent_harness.lightnav.LightNavClient.predict", predict):
                bridge = LightNavRosBridge(node)
            command_subscription = node.create_subscription(CmdVelOri, "/g1/cmd_vel_ori", commands.append, 10)

            def sample():
                with sample_lock:
                    if enabled.is_set():
                        stamp = node.get_clock().now().nanoseconds
                        frame_sequence[0] += 1
                        for source in ("phone", "color"):
                            jpeg = source.encode() + frame_sequence[0].to_bytes(4, 'little')
                            latest_frame[source] = (stamp, jpeg)
                            bridge.add_frame(source, stamp, jpeg)

            timer = node.create_timer(0.10, sample)
            thread = threading.Thread(target=executor.spin, daemon=True)
            thread.start()
            wait_for(lambda: bridge.trajectory.get_subscription_count() and bridge.cancel.service_is_ready())
            enabled.set()
            wait_for(lambda: "color" in latest_frame)
            with sample_lock:
                enabled.clear()
            token = "recorded-chest-frame"
            self.assertTrue(bridge.navigation.bind_observation(token, "phone", *latest_frame["phone"]))
            first = bridge.request({
                "op": "lightnav_navigate", "owner_id": owner, "instruction": "forward",
                "observation_tokens": [token],
            })
            self.assertTrue(first["ok"])
            wait_for(lambda: any(command.generation == 1 and command.v_x > 0.02 for command in commands))
            self.assertEqual(frames_seen[0], (latest_frame["phone"][1],))

            second_token = "recorded-other-frame"
            self.assertTrue(bridge.navigation.bind_observation(second_token, "color", *latest_frame["color"]))
            second = bridge.request({
                "op": "lightnav_navigate", "owner_id": owner, "instruction": "left",
                "observation_tokens": [second_token],
            })
            self.assertTrue(second["ok"])
            self.assertTrue(waiting.wait(3))
            self.assertEqual(frames_seen[1], (latest_frame["color"][1],))
            during_prediction = len(commands)
            wait_for(lambda: any(command.generation == 1 and command.v_x > 0.02
                                 for command in commands[during_prediction:]))
            self.assertFalse(any(command.generation >= 2 for command in commands[during_prediction:]))
            release.set()
            wait_for(lambda: any(command.generation == 2 and command.v_y > 0.02 for command in commands))
            speeds = [math.hypot(command.v_x, command.v_y) for command in commands if command.v_x or command.v_y]
            self.assertTrue(all(math.isclose(speed, 1.2, abs_tol=1e-6) for speed in speeds))
            stopped = bridge.request({"op": "lightnav_stop", "owner_id": owner, "reason": "offline replay"})
            self.assertTrue(stopped["stopped"], stopped)
            wait_for(lambda: bool(commands and commands[-1].v_x == commands[-1].v_y == commands[-1].v_yaw == 0.0))
            self.assertEqual(bridge.navigation.query(second["request_id"])["state"], "stopped")

            third = bridge.request({
                "op": "lightnav_navigate", "owner_id": owner, "instruction": "forward",
                "observation_tokens": [token],
            })
            wait_for(lambda: any(command.generation == 3 and command.v_x > 0.02 for command in commands))
            wait_for(lambda: bridge.navigation.query(third["request_id"])["state"] == "completed")
            self.assertEqual(bridge.navigation.query(third["request_id"])["reason"], "trajectory_elapsed")
            self.assertIsNone(bridge.navigation.status()["tracking_request_id"])
            self.assertTrue(command_subscription)
            self.assertTrue(timer)
        finally:
            release.set()
            if bridge is not None:
                bridge.close()
            executor.shutdown()
            if thread is not None:
                thread.join(timeout=2)
            node.destroy_node()
            rclpy.shutdown()
            tracker.terminate()
            try:
                tracker.wait(timeout=3)
            except subprocess.TimeoutExpired:
                tracker.kill()
                tracker.wait()


if __name__ == "__main__":
    unittest.main()
