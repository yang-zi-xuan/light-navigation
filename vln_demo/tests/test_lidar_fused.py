import array
import base64
import io
import math
import struct
import time
import unittest
from types import SimpleNamespace as NS

from PIL import Image

from agent_harness.lidar_fused import (
    ESDF_TOPIC, OBSTACLES_TOPIC, OBSTACLE_RGB, SELECTION_GUIDANCE, InvalidFusedMap,
    fused_picture, read_esdf, read_obstacles,
)


def esdf_message(width=3, height=2, cells=None, stamp=None, x=10.0, y=-4.0, resolution=.1):
    stamp = time.time_ns() if stamp is None else stamp
    return NS(header=NS(frame_id="map", stamp=NS(sec=stamp // 1000000000, nanosec=stamp % 1000000000)),
              info=NS(width=width, height=height, resolution=resolution,
                      origin=NS(position=NS(x=x, y=y, z=0.0),
                                orientation=NS(x=0.0, y=0.0, z=0.0, w=1.0))),
              data=array.array("b", cells if cells is not None else [-1, 1, 91, 91, 1, -1]))


def obstacles_message(points=(), stamp=None, datatype=7, bigendian=False, width=None,
                      row_padding=0, point_padding=4, field_padding=0):
    points = list(points)
    stamp = time.time_ns() if stamp is None else stamp
    width = len(points) if width is None else width
    height = len(points) // width if width else 1
    size, char = (4, "f") if datatype == 7 else (8, "d")
    point_step = field_padding + 2 * size + point_padding
    row_step = width * point_step + row_padding if width else 0
    data = bytearray(row_step * height)
    endian = ">" if bigendian else "<"
    for index, (x, y) in enumerate(points):
        start = (index // width) * row_step + (index % width) * point_step + field_padding
        struct.pack_into(endian + char, data, start, x)
        struct.pack_into(endian + char, data, start + size, y)
    return NS(header=NS(frame_id="map", stamp=NS(sec=stamp // 1000000000, nanosec=stamp % 1000000000)),
              width=width, height=height, point_step=point_step, row_step=row_step,
              is_bigendian=bigendian,
              fields=[NS(name="x", datatype=datatype, count=1, offset=field_padding),
                      NS(name="y", datatype=datatype, count=1, offset=field_padding + size)],
              data=data)


def pixels(encoded):
    with Image.open(io.BytesIO(base64.b64decode(encoded))) as image:
        return image.mode, image.size, list(image.getdata())


class FusedPictureTests(unittest.TestCase):
    def test_esdf_encoding_and_full_extent_with_exact_obstacle_cell(self):
        grid = read_esdf(esdf_message(stamp=1000000001))
        # Obstacle belongs to bottom-left ROS cell, which is bottom-left image
        # pixel after flipping rows. It replaces only that one pixel.
        cloud = read_obstacles(obstacles_message([(10.05, -3.95)], stamp=2000000002))
        encoded, geometry = fused_picture(grid, cloud)
        mode, size, values = pixels(encoded)
        self.assertEqual(mode, "RGB")
        self.assertEqual(size, (3, 2))
        self.assertEqual(values, [(0, 0, 0), (255, 255, 255), (127, 127, 127),
                                  OBSTACLE_RGB, (255, 255, 255), (0, 0, 0)])
        self.assertEqual(geometry["source_topics"], [ESDF_TOPIC, OBSTACLES_TOPIC])
        self.assertEqual(geometry["source_esdf_stamp_ns"], 1000000001)
        self.assertEqual(geometry["source_obstacles_stamp_ns"], 2000000002)
        self.assertEqual(geometry["obstacles_drawn_cells"], 1)
        self.assertEqual(geometry["plot_rect"], [0, 0, 2, 1])
        self.assertFalse(geometry["crop_applied"])
        self.assertFalse(geometry["resampling_applied"])
        self.assertEqual(geometry["legend"]["selection_guidance"], SELECTION_GUIDANCE)
        # Convert all cell centers to pixels, not cell corners or browser size.
        for row in range(2):
            for column in range(3):
                x, y = 10 + (column + .5) * .1, -4 + (row + .5) * .1
                self.assertAlmostEqual((x - geometry["xmin"]) * geometry["pixels_per_metre"], column)
                self.assertAlmostEqual((geometry["ymax"] - y) * geometry["pixels_per_metre"], 1 - row)

    def test_full_150_metre_window_preserves_resolution_and_dimensions(self):
        message = esdf_message(1500, 1500, [1] * (1500 * 1500), x=-75, y=-75)
        encoded, geometry = fused_picture(read_esdf(message), read_obstacles(obstacles_message()))
        with Image.open(io.BytesIO(base64.b64decode(encoded))) as image:
            self.assertEqual((image.mode, image.size), ("RGB", (1500, 1500)))
        self.assertAlmostEqual(geometry["grid_bounds_m"]["xmax"] - geometry["grid_bounds_m"]["xmin"], 150)
        self.assertEqual(geometry["pixels_per_metre"], 10)

    def test_rolling_origin_moves_overlay_and_never_clamps_outside_points(self):
        cloud = read_obstacles(obstacles_message([(10.05, -3.95), (10.05, -3.95),
                                                  (10.45, -3.95), (9, -4),
                                                  (float("nan"), 0)], datatype=8))
        first, before = fused_picture(read_esdf(esdf_message(cells=[1] * 6)), cloud)
        second, after = fused_picture(read_esdf(esdf_message(cells=[1] * 6, x=10.3)), cloud)
        self.assertEqual(before["obstacles_drawn_cells"], 1)
        self.assertEqual(before["obstacles_outside_grid"], 2)
        self.assertEqual(before["obstacles_nonfinite_points"], 1)
        self.assertEqual(pixels(first)[2][3], OBSTACLE_RGB)
        self.assertEqual(after["obstacles_drawn_cells"], 1)
        self.assertEqual(after["obstacles_outside_grid"], 3)
        self.assertEqual(pixels(second)[2][4], OBSTACLE_RGB)
        self.assertEqual(pixels(second)[2][3], (255, 255, 255))
        self.assertEqual(after["grid_origin"]["x"], 10.3)

    def test_empty_cloud_clears_overlay_without_changing_esdf(self):
        grid = read_esdf(esdf_message(cells=[1] * 6))
        nonempty, _ = fused_picture(grid, read_obstacles(obstacles_message([(10.05, -3.95)])))
        empty, geometry = fused_picture(grid, read_obstacles(obstacles_message()))
        self.assertEqual(pixels(nonempty)[2].count(OBSTACLE_RGB), 1)
        self.assertEqual(pixels(empty)[2], [(255, 255, 255)] * 6)
        self.assertEqual(geometry["obstacles_input_points"], 0)
        self.assertEqual(geometry["obstacles_drawn_cells"], 0)

    def test_frozen_inputs_are_not_changed_by_mutating_ros_messages(self):
        message = esdf_message(cells=[1] * 6)
        cloud = obstacles_message([(10.05, -3.95)])
        grid, obstacles = read_esdf(message), read_obstacles(cloud)
        first = fused_picture(grid, obstacles)
        message.data[0] = 91
        cloud.data[:] = bytes(len(cloud.data))
        self.assertEqual(first, fused_picture(grid, obstacles))
        self.assertIsInstance(obstacles["points"], tuple)

    def test_esdf_rejects_probability_encoding_and_invalid_geometry(self):
        for value in (0, 92, 100):
            message = esdf_message(cells=[value] * 6)
            with self.subTest(value=value), self.assertRaises(InvalidFusedMap) as raised:
                read_esdf(message)
            self.assertEqual(raised.exception.code, "invalid_esdf_encoding")
        for modify, error in ((lambda m: setattr(m.header, "frame_id", "odom"), "unsupported_esdf_frame"),
                              (lambda m: setattr(m.info.origin.orientation, "z", .1), "unsupported_esdf_rotation"),
                              (lambda m: setattr(m.info, "resolution", 0), "invalid_esdf_resolution"),
                              (lambda m: setattr(m.info, "width", 50000000), "invalid_esdf_dimensions")):
            message = esdf_message()
            modify(message)
            with self.subTest(error=error), self.assertRaises(InvalidFusedMap) as raised:
                read_esdf(message)
            self.assertEqual(raised.exception.code, error)


class ObstacleDecodingTests(unittest.TestCase):
    def test_both_float_types_endian_and_organized_row_padding(self):
        expected = ((-2.5, .25), (0., 2.), (12.125, -8.5), (50., 75.))
        for datatype in (7, 8):
            for bigendian in (False, True):
                with self.subTest(datatype=datatype, bigendian=bigendian):
                    message = obstacles_message(expected, datatype=datatype, bigendian=bigendian,
                                                width=2, row_padding=7, point_padding=5, field_padding=3)
                    cloud = read_obstacles(message)
                    self.assertEqual(cloud["points"], expected)
                    self.assertEqual(cloud["point_count"], 4)
                    self.assertEqual(cloud["nonfinite_points"], 0)

    def test_xy_may_have_different_scalar_types_and_reordered_fields(self):
        cloud = obstacles_message([(0, 0)], datatype=8)
        cloud.fields = [NS(name="y", offset=0, count=1, datatype=8),
                        NS(name="x", offset=12, count=1, datatype=7)]
        struct.pack_into("<d", cloud.data, 0, -3.25)
        struct.pack_into("<f", cloud.data, 12, 4.5)
        self.assertEqual(read_obstacles(cloud)["points"], ((4.5, -3.25),))

    def test_nonfinite_points_are_counted_and_skipped(self):
        cloud = read_obstacles(obstacles_message([(math.nan, 1), (1, math.inf), (2, 3)]))
        self.assertEqual(cloud["points"], ((2., 3.),))
        self.assertEqual(cloud["point_count"], 3)
        self.assertEqual(cloud["nonfinite_points"], 2)

    def test_explicit_empty_cloud_allows_default_empty_layout(self):
        message = obstacles_message()
        message.height = message.width = message.point_step = message.row_step = 0
        message.fields = []
        result = read_obstacles(message)
        self.assertEqual(result["points"], ())
        self.assertEqual(result["point_count"], 0)

    def test_invalid_coordinate_and_binary_layout_are_rejected(self):
        cases = [
            (lambda m: setattr(m.header, "frame_id", "odom"), "unsupported_obstacles_frame"),
            (lambda m: setattr(m.header.stamp, "nanosec", 1000000000), "invalid_obstacles_stamp"),
            (lambda m: setattr(m, "width", 500001), "invalid_obstacles_dimensions"),
            (lambda m: setattr(m, "height", -1), "invalid_obstacles_dimensions"),
            (lambda m: setattr(m, "row_step", m.row_step - 1), "invalid_obstacles_data_length"),
            (lambda m: setattr(m, "data", m.data[:-1]), "invalid_obstacles_data_length"),
            (lambda m: setattr(m.fields[0], "datatype", 6), "invalid_obstacles_fields"),
            (lambda m: setattr(m.fields[0], "count", 2), "invalid_obstacles_fields"),
            (lambda m: setattr(m.fields[0], "offset", -1), "invalid_obstacles_fields"),
            (lambda m: setattr(m.fields[0], "offset", m.point_step), "invalid_obstacles_fields"),
            (lambda m: setattr(m.fields[1], "offset", 0), "overlapping_obstacles_fields"),
            (lambda m: m.fields.append(m.fields[0]), "invalid_obstacles_fields"),
            (lambda m: setattr(m, "is_bigendian", "false"), "invalid_obstacles_layout"),
        ]
        for change, code in cases:
            with self.subTest(code=code):
                message = obstacles_message([(1, 2)])
                change(message)
                with self.assertRaises(InvalidFusedMap) as raised:
                    read_obstacles(message)
                self.assertEqual(raised.exception.code, code)


if __name__ == "__main__":
    unittest.main()
