import json
import unittest
import numpy as np
from agent_harness.realsense_color import parse_rgb_packet


class RgbPacketTests(unittest.TestCase):
    def test_header_and_rgb8_payload_round_trip(self):
        image = np.arange(2 * 3 * 3, dtype=np.uint8).reshape(2, 3, 3)
        header = {
            "version": 1, "frame_id": 7, "capture_time_ns": 123, "width": 3, "height": 2,
            "dtype": "uint8", "channels": 3, "encoding": "rgb8",
        }
        meta, rgb = parse_rgb_packet([
            json.dumps(header).encode("utf-8"),
            image.tobytes(order="C"),
        ])
        self.assertEqual(meta["frame_id"], 7)
        self.assertEqual(meta["encoding"], "rgb8")
        self.assertTrue(np.array_equal(rgb, image))

    def test_depth_packet_is_rejected(self):
        header = {"version": 1, "dtype": "uint16", "encoding": "z16", "width": 1, "height": 1, "channels": 1}
        with self.assertRaises(ValueError):
            parse_rgb_packet([json.dumps(header).encode("utf-8"), b"\x00\x00"])


if __name__ == "__main__":
    unittest.main()
