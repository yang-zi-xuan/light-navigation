"""Camera image archive dispatch through the LightNav observation bridge."""
import json
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from agent_harness.ros_sensor_bridge import dispatch_request


class InformationBridgeTests(unittest.TestCase):
    def test_camera_record_is_forwarded_without_another_read(self):
        payload = {"op": "archive_information", "observation_id": "image-one",
                   "images": [{"source": "phone", "data": "YWJj", "mime_type": "image/jpeg"}]}
        enqueue = Mock(return_value={"status": "queued"})
        node = SimpleNamespace(information_archive=SimpleNamespace(enqueue=enqueue),
                               phone_frame=Mock())
        self.assertTrue(dispatch_request(json.dumps(payload), node, None, None, None)["ok"])
        enqueue.assert_called_once_with(payload)
        node.phone_frame.assert_not_called()

    def test_archive_failure_preserves_capability_and_no_fake_success(self):
        payload = '{"op":"archive_information","observation_id":"image-one"}'
        node = SimpleNamespace(information_archive=SimpleNamespace(enqueue=Mock(side_effect=OSError)))
        self.assertTrue(dispatch_request('{"op":"capabilities"}', node, None, None, None)["information_archive"])
        reply = dispatch_request(payload, node, None, None, None)
        self.assertFalse(reply["ok"])
        self.assertEqual(reply["information_archive"]["error"], "information_archive_enqueue_failed")


if __name__ == "__main__":
    unittest.main()
