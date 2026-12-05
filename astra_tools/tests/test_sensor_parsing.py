import unittest
import numpy as np
from agent_harness.ros_subscribers import BUTTONS, downsample_rgb, rgb_array_from_image

class SensorParsingTests(unittest.TestCase):
    def test_unitree_button_masks_match_deployment(self):
        expected = {"R1": 1, "L1": 2, "start": 4, "select": 8, "R2": 16, "L2": 32,
                    "F1": 64, "F2": 128, "A": 256, "B": 512, "X": 1024, "Y": 2048,
                    "up": 4096, "right": 8192, "down": 16384, "left": 32768}
        self.assertEqual(BUTTONS, expected)

    def test_rgb8_bgr8_and_row_padding(self):
        rgb = bytes([10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120])
        parsed = rgb_array_from_image(2, 2, "rgb8", 6, rgb)
        self.assertEqual(parsed.shape, (2, 2, 3))
        self.assertEqual(parsed[0, 0].tolist(), [10, 20, 30])
        bgr = bytes([30, 20, 10, 60, 50, 40, 90, 80, 70, 120, 110, 100])
        parsed = rgb_array_from_image(2, 2, "bgr8", 6, bgr)
        self.assertEqual(parsed[0, 1].tolist(), [40, 50, 60])
        padded = bytes([1, 2, 3, 255, 4, 5, 6, 255])
        parsed = rgb_array_from_image(1, 2, "rgb8", 4, padded)
        self.assertEqual(parsed[:, 0].tolist(), [[1, 2, 3], [4, 5, 6]])
        with self.assertRaises(ValueError):
            rgb_array_from_image(1, 1, "yuv422", 2, bytes(2))

    def test_phone_resolution_downsamples_by_stride(self):
        image = np.arange(8 * 4 * 3, dtype=np.uint8).reshape(4, 8, 3)
        small, width, height = downsample_rgb(image, 4)
        self.assertEqual((height, width), (2, 4))
        self.assertEqual(small[0, 0].tolist(), image[0, 0].tolist())
        self.assertEqual(small[1, 3].tolist(), image[2, 6].tolist())

if __name__ == "__main__":
    unittest.main()
