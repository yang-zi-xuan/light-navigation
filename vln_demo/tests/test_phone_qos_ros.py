"""Phone ROS QoS regression using synthetic images in an isolated ROS domain.

Run with the Foxy bridge interpreter after sourcing the local ROS environment,
RUN_ROS_PHONE_QOS_TESTS=1, ROS_LOCALHOST_ONLY=1 and ROS_DOMAIN_ID in 181..190.
On aarch64 use the launcher's libgomp LD_PRELOAD for OpenCV as well.
No camera driver or robot command publisher is started.
"""
import base64
import os
import time
import unittest
from unittest.mock import Mock, patch


@unittest.skipUnless(os.getenv("RUN_ROS_PHONE_QOS_TESTS") == "1",
                     "requires explicit isolated ROS/Foxy image-test opt-in")
class PhoneImageQosRosTests(unittest.TestCase):
    def test_phone_and_hd_receive_both_publisher_policies_after_reconnect(self):
        self.assertEqual(os.getenv("ROS_LOCALHOST_ONLY"), "1")
        self.assertIn(int(os.getenv("ROS_DOMAIN_ID", "-1")), range(181, 191))
        from agent_harness.ros_subscribers import RosSensorNode
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import Image

        rclpy.init()
        publisher_node = Node("phone_qos_test_publisher")
        executor = SingleThreadedExecutor()
        reader = None
        publishers = []
        try:
            with patch.dict(os.environ, {"VLN_MOTION_BACKEND": "lidar"}), \
                    patch("agent_harness.ros_subscribers.RgbZmqSubscriber", return_value=Mock()):
                reader = RosSensorNode(
                    "/phone_qos_test/cloud", "/phone_qos_test/imu", "/phone_qos_test/remote",
                    phone_topic="/phone_qos_test/ordinary",
                    phone_image_hd_topic="/phone_qos_test/hd")
            self.assertIsNone(reader._gate)
            executor.add_node(publisher_node)
            executor.add_node(reader)
            # The reader stays alive while publishers disconnect and reconnect
            # with the other deployment's policy, then switch back again.
            for generation, reliability in enumerate((ReliabilityPolicy.BEST_EFFORT,
                                                       ReliabilityPolicy.RELIABLE,
                                                       ReliabilityPolicy.BEST_EFFORT)):
                with self.subTest(reliability=reliability, generation=generation):
                    for publisher in publishers:
                        publisher_node.destroy_publisher(publisher)
                    publishers = []
                    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                                     reliability=reliability)
                    publishers = [publisher_node.create_publisher(Image, topic, qos)
                                  for topic in (reader.phone_topic, reader.phone_image_hd_topic)]
                    message = Image()
                    message.header.frame_id = "phone_qos_generation_" + str(generation)
                    message.width, message.height = 8, 4
                    message.encoding, message.step = "rgb8", 24
                    message.data = bytes([30 + generation, 80, 160] * 32)
                    deadline = time.monotonic() + 6
                    while True:
                        message.header.stamp = publisher_node.get_clock().now().to_msg()
                        for publisher in publishers:
                            publisher.publish(message)
                        executor.spin_once(timeout_sec=.05)
                        frames = (reader.phone_frame(), reader.phone_hd_frame())
                        if all(frame.get("ok") and frame.get("frame_id") == message.header.frame_id
                               for frame in frames):
                            break
                        self.assertLess(time.monotonic(), deadline, frames)
                    for frame in frames:
                        self.assertEqual((frame["jpeg_width"], frame["jpeg_height"]), (8, 4))
                        self.assertTrue(base64.b64decode(frame["jpeg_base64"]).startswith(b"\xff\xd8"))
                        self.assertGreater(frame["stamp_ns"], 0)
        finally:
            executor.shutdown()
            for publisher in publishers:
                publisher_node.destroy_publisher(publisher)
            publisher_node.destroy_node()
            if reader is not None:
                reader.shutdown_gate()
                reader.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
