import base64
import array
import io
import math
import struct
import threading
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import Mock

from PIL import Image

from agent_harness.lidar_grid import InvalidGrid, grid_picture, read_grid


def grid_message(width=3, height=2, cells=None, stamp=None, x=10.0, y=-4.0):
    stamp = time.time_ns() if stamp is None else stamp
    return NS(header=NS(frame_id="map", stamp=NS(sec=stamp // 1000000000, nanosec=stamp % 1000000000)),
              info=NS(width=width, height=height, resolution=.1,
                      origin=NS(position=NS(x=x, y=y, z=0.0),
                                orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
              data=list(cells if cells is not None else [-1, 1, 91, 91, 1, -1]))


def cloud_message(points=(), stamp=None, frame_id="map"):
    stamp = time.time_ns() if stamp is None else stamp
    return NS(header=NS(frame_id=frame_id, stamp=NS(sec=stamp // 1000000000,
                    nanosec=stamp % 1000000000)), width=len(points), height=1,
              fields=[NS(name="x", offset=0, datatype=7, count=1),
                      NS(name="y", offset=4, datatype=7, count=1),
                      NS(name="z", offset=8, datatype=7, count=1)],
              is_bigendian=False, point_step=12, row_step=len(points) * 12,
              data=b"".join(struct.pack("<fff", x, y, 0.2) for x, y in points), is_dense=True)


def bridge_fixture():
    bridge = object.__new__(LidarRosBridge)
    bridge.lock = threading.Lock()
    bridge.service_call_lock = threading.Lock()
    bridge.state_cache = {"map_session_id": "map-one", "observation_stamp_ns": time.time_ns(),
                          "pose": {"x": 10.05, "y": -3.85, "yaw": 0.0}, "control_epoch": 7}
    bridge.snapshot_cache = None
    bridge.layers = {}
    bridge.layer_errors = {}
    bridge.session_floor_ns = 0
    bridge.received = {"state": time.monotonic()}
    bridge.archive = Mock()
    return bridge


class GridPictureTests(unittest.TestCase):
    def test_whole_grid_preserves_every_cell_and_flips_only_y(self):
        message = grid_message()
        grid = read_grid(message)
        encoded, geometry = grid_picture(grid)
        with Image.open(io.BytesIO(base64.b64decode(encoded))) as image:
            self.assertEqual(image.size, (3, 2))
            self.assertEqual(list(image.getdata()), [23, 252, 127, 127, 252, 23])
        self.assertEqual(geometry["plot_rect"], [0, 0, 2, 1])
        self.assertEqual(geometry["pixel_reference"], "cell_center")
        self.assertFalse(geometry["crop_applied"])
        self.assertAlmostEqual(geometry["grid_bounds_m"]["xmax"] - geometry["grid_bounds_m"]["xmin"], .3)
        # Every original cell center lands exactly on its corresponding pixel.
        for row in range(2):
            for column in range(3):
                x, y = 10.0 + (column + .5) * .1, -4.0 + (row + .5) * .1
                self.assertAlmostEqual((x - geometry["xmin"]) * geometry["pixels_per_metre"], column)
                self.assertAlmostEqual((geometry["ymax"] - y) * geometry["pixels_per_metre"], 1 - row)
        message.data[0] = 100
        self.assertEqual(grid["cells"][0], 0, "cached grid must not retain mutable ROS array")

    def test_full_rolling_map_keeps_publisher_dimensions(self):
        message = grid_message(505, 505, [0] * (505 * 505), x=-25.25, y=-25.25)
        message.data = array.array("b", message.data)
        encoded, geometry = grid_picture(read_grid(message))
        with Image.open(io.BytesIO(base64.b64decode(encoded))) as image:
            self.assertEqual(image.size, (505, 505))
        bounds = geometry["grid_bounds_m"]
        self.assertAlmostEqual(bounds["xmax"] - bounds["xmin"], 50.5)
        self.assertAlmostEqual(bounds["ymax"] - bounds["ymin"], 50.5)

    def test_ros_signed_byte_buffer_validation_matches_general_cells(self):
        message = grid_message()
        expected = read_grid(message)["cells"]
        message.data = array.array("b", message.data)
        self.assertEqual(read_grid(message)["cells"], expected)
        message.data[0] = -2
        with self.assertRaises(InvalidGrid):
            read_grid(message)

    def test_bad_message_or_unsupported_coordinates_are_rejected(self):
        cases = [
            (lambda m: setattr(m.header, "frame_id", "odom"), "unsupported_grid_frame"),
            (lambda m: setattr(m.info.origin.orientation, "z", .1), "unsupported_grid_rotation"),
            (lambda m: setattr(m.info.origin.orientation, "w", 0.0), "unsupported_grid_rotation"),
            (lambda m: setattr(m.info.origin.position, "x", math.nan), "invalid_grid_origin"),
            (lambda m: setattr(m.info, "resolution", 0.0), "invalid_grid_resolution"),
            (lambda m: setattr(m.info, "width", 50000000), "invalid_grid_dimensions"),
            (lambda m: setattr(m, "data", [0]), "invalid_grid_data_length"),
            (lambda m: m.data.__setitem__(0, -2), "invalid_grid_occupancy"),
            (lambda m: m.data.__setitem__(0, 101), "invalid_grid_occupancy"),
            (lambda m: setattr(m.header.stamp, "nanosec", 1000000000), "invalid_grid_stamp"),
        ]
        for change, code in cases:
            with self.subTest(code=code):
                message = grid_message()
                change(message)
                with self.assertRaises(InvalidGrid) as raised:
                    read_grid(message)
                self.assertEqual(raised.exception.code, code)




if __name__ == "__main__":
    unittest.main()
