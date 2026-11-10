import array
import base64
import copy
import io
import math
import struct
import time
import unittest
from types import SimpleNamespace as NS

from PIL import Image

from agent_harness.navigation_manual import section
from agent_harness.lidar_fused import (
    ESDF_TOPIC, LOCAL_GRID_TOPIC, OBSTACLES_TOPIC, OBSTACLE_RGB, SELECTION_GUIDANCE,
    InvalidFusedMap, _grow_step, fused_picture, read_esdf, read_local_grid, read_obstacles,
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
        # Zero-distance cells and the cell holding the current obstacle are all the
        # one obstacle orange; the cells between them are joined for display.
        self.assertEqual([values[i] for i in (0, 3, 5)], [OBSTACLE_RGB] * 3)
        self.assertEqual(geometry["source_topics"], [ESDF_TOPIC, OBSTACLES_TOPIC])
        self.assertEqual(geometry["source_esdf_stamp_ns"], 1000000001)
        self.assertEqual(geometry["source_obstacles_stamp_ns"], 2000000002)
        self.assertEqual(geometry["obstacles_drawn_cells"], 1)
        self.assertEqual(geometry["plot_rect"], [0, 0, 2, 1])
        self.assertFalse(geometry["crop_applied"])
        self.assertFalse(geometry["resampling_applied"])
        self.assertEqual(geometry["legend"]["selection_guidance"], SELECTION_GUIDANCE)
        self.assertEqual(SELECTION_GUIDANCE, section("雷达图说明"))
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
        self.assertNotEqual(pixels(second)[2][3], OBSTACLE_RGB)  # the old cell is no longer an obstacle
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


def distance_cells(size, centre, resolution=.1):
    """ESDF cells for one obstacle at `centre` (column, row): 91 at 0 m down to 1 at 1 m."""
    cells = []
    for row in range(size):
        for column in range(size):
            distance = math.hypot(column - centre[0], row - centre[1]) * resolution
            cells.append(max(1, round(91 - 90 * min(distance, 1.0))))
    return cells


def free_cells(width, height, free_boxes=(), occupied=()):
    """Free-space grid values: -1 unknown, 0 free. Boxes are (left, bottom, right, top), inclusive."""
    cells = [-1] * (width * height)
    for left, bottom, right, top in free_boxes:
        for row in range(bottom, top + 1):
            for column in range(left, right + 1):
                cells[row * width + column] = 0
    for column, row in occupied:
        cells[row * width + column] = 100
    return cells


class AppearanceTests(unittest.TestCase):
    def test_plus_growth_has_no_diagonals_or_edge_wraparound(self):
        for center, expected in (
            ((3, 3), {(3, 3), (2, 3), (4, 3), (3, 2), (3, 4)}),
            ((0, 3), {(0, 3), (1, 3), (0, 2), (0, 4)}),
        ):
            with self.subTest(center=center):
                mask = Image.new("L", (7, 7), 0)
                mask.putpixel(center, 255)
                grown = _grow_step(mask, plus=True)
                occupied = {(x, y) for y in range(7) for x in range(7)
                            if grown.getpixel((x, y))}
                self.assertEqual(occupied, expected)

    def render(self, grid, points=(), **kwargs):
        cloud = read_obstacles(obstacles_message(points))
        encoded, geometry = fused_picture(grid, cloud, **kwargs)
        with Image.open(io.BytesIO(base64.b64decode(encoded))) as image:
            return image.convert("RGB"), geometry

    def test_halo_is_between_the_old_ramp_and_a_faint_one_and_ends_early(self):
        size = 31
        grid = read_esdf(esdf_message(size, size, distance_cells(size, (15, 15)), x=0, y=0))
        image, _ = self.render(grid)
        tone = [image.getpixel((15 + step, 15))[0] for step in range(0, 12)]
        self.assertEqual(image.getpixel((15, 15)), OBSTACLE_RGB)
        # The old ramp was 26 at 0.1 m and 77 at 0.3 m; this halo ends 25 percent sooner
        # than the 0.7 m one, so it is fully white from 0.8 m on.
        self.assertTrue(60 <= tone[1] <= 150, tone)
        self.assertTrue(110 <= tone[3] <= 215, tone)
        self.assertEqual(tone[1:], sorted(tone[1:]))
        self.assertTrue(all(value == 255 for value in tone[8:]), tone)

    def test_short_gaps_are_joined_in_the_obstacle_colour_and_not_counted_as_cells(self):
        grid = read_esdf(esdf_message(12, 5, [1] * 60, x=0, y=0))
        points = [(.15, .25), (.35, .25), (.95, .25)]  # a gap of one cell, then a gap of five
        image, geometry = self.render(grid, points)
        row = 5 - 1 - 2
        self.assertEqual([image.getpixel((column, row)) for column in (1, 3, 9)], [OBSTACLE_RGB] * 3)
        self.assertEqual(image.getpixel((2, row)), OBSTACLE_RGB)
        for column in (4, 5, 6, 7, 8):
            self.assertNotEqual(image.getpixel((column, row)), OBSTACLE_RGB)
        self.assertEqual(geometry["obstacles_drawn_cells"], 3)  # only real current cells are counted

    def test_ground_is_one_solid_colour_without_a_local_grid(self):
        image, geometry = self.render(read_esdf(esdf_message(6, 6, [1] * 36, x=0, y=0)))
        self.assertEqual(set(image.getdata()), {(255, 255, 255)})
        self.assertEqual(geometry["local_grid"], {"reason": "not_provided", "used": False})
        self.assertIn("ground", geometry["legend"])

    def test_local_grid_adds_continuous_orange_walls_and_leaves_free_and_unknown_ground_alike(self):
        grid = read_esdf(esdf_message(40, 40, [1] * 1600, x=0, y=0))
        # A free block, a wall of two six cell lines with a one cell gap, and a two cell speck.
        cells = free_cells(30, 20, [(2, 2, 13, 13)], occupied=[(5 + k, 16) for k in range(6)]
                           + [(12 + k, 16) for k in range(6)] + [(25, 3), (26, 3)])
        # Origin is half a cell off the ESDF grid, as in the real rolling grids.
        local = read_local_grid(esdf_message(30, 20, cells, x=.05, y=.05))
        image, geometry = self.render(grid, local=local)
        flip = lambda column, row: image.getpixel((column, 39 - row))
        self.assertEqual(flip(8, 4), (255, 255, 255))  # free ground is plain white
        self.assertEqual(flip(30, 30), (255, 255, 255))  # so is unknown ground
        self.assertEqual([flip(column, 16) for column in (5, 10, 11, 17)], [OBSTACLE_RGB] * 4)  # gap joined
        self.assertNotEqual(flip(25, 3), OBSTACLE_RGB)  # the speck is noise
        info = geometry["local_grid"]
        self.assertTrue(info["used"])
        self.assertEqual(info["source_topic"], LOCAL_GRID_TOPIC)
        self.assertEqual(info["occupied_cells_drawn"], 12)
        self.assertLessEqual(info["alignment_error_m"], .0500001)
        self.assertEqual(geometry["source_topics"], [ESDF_TOPIC, OBSTACLES_TOPIC])

    def test_current_obstacles_on_and_off_a_wall_share_one_colour(self):
        grid = read_esdf(esdf_message(40, 40, [1] * 1600, x=0, y=0))
        cells = free_cells(30, 20, occupied=[(5 + k, 16) for k in range(8)])
        local = read_local_grid(esdf_message(30, 20, cells, x=0, y=0))
        image, geometry = self.render(grid, [(.75, 1.65), (2.05, .45)], local=local)
        self.assertEqual(image.getpixel((7, 39 - 16)), OBSTACLE_RGB)
        self.assertEqual(image.getpixel((20, 39 - 4)), OBSTACLE_RGB)
        self.assertEqual(image.getpixel((9, 39 - 16)), OBSTACLE_RGB)
        self.assertNotIn((52, 54, 60), set(image.getdata()))  # no separate dark obstacle colour
        self.assertEqual(geometry["obstacles_drawn_cells"], 2)

    def test_halo_follows_local_grid_walls_too(self):
        grid = read_esdf(esdf_message(40, 40, [1] * 1600, x=0, y=0))
        cells = free_cells(30, 20, occupied=[(5 + k, 16) for k in range(8)])
        local = read_local_grid(esdf_message(30, 20, cells, x=0, y=0))
        plain, _ = self.render(grid)
        walled, _ = self.render(grid, local=local)
        self.assertEqual(plain.getpixel((8, 39 - 18)), (255, 255, 255))
        self.assertLess(walled.getpixel((8, 39 - 18))[0], 200)  # two cells above the wall
        self.assertEqual(walled.getpixel((8, 39 - 30)), (255, 255, 255))

    def test_incompatible_local_grid_is_ignored_with_a_reason(self):
        grid = read_esdf(esdf_message(6, 6, [1] * 36, x=0, y=0))
        local = read_local_grid(esdf_message(6, 6, [100] * 36, x=0, y=0, resolution=.2))
        image, geometry = self.render(grid, local=local)
        self.assertEqual(set(image.getdata()), {(255, 255, 255)})
        self.assertEqual(geometry["local_grid"], {"reason": "resolution_mismatch", "used": False})

    def test_local_grid_is_validated_like_other_grids(self):
        message = esdf_message(cells=[0] * 6)
        message.header.frame_id = "odom"
        with self.assertRaises(InvalidFusedMap) as raised:
            read_local_grid(message)
        self.assertEqual(raised.exception.code, "unsupported_local_grid_frame")


class RobotMarkerTests(unittest.TestCase):
    COLOR = (68, 156, 255)

    def setUp(self):
        # Cell centers span [-8,8] m, giving enough room to inspect the
        # direction arrow without depending on its exact pixel length.
        self.grid = read_esdf(esdf_message(161, 161, [1] * (161 * 161),
                                           x=-8.05, y=-8.05, stamp=1_000_000_001))
        self.obstacles = read_obstacles(obstacles_message([(-6.05, -5.95)],
                                                          stamp=2_000_000_002))

    def decode(self, encoded):
        with Image.open(io.BytesIO(base64.b64decode(encoded))) as image:
            return image.copy()

    def test_model_image_has_robot_at_map_position_and_preserves_pose_time(self):
        encoded, geometry = fused_picture(self.grid, self.obstacles,
                                         pose={"x": 2.0, "y": -1.0, "yaw": 0.0},
                                         pose_stamp_ns=3_000_000_003)
        marker = geometry["robot_marker"]
        self.assertTrue(marker["drawn"])
        self.assertEqual(marker["label"], "ROBOT")
        self.assertEqual(marker["position"], {"x": 2.0, "y": -1.0})
        self.assertAlmostEqual(marker["pixel"][0], 100.0)
        self.assertAlmostEqual(marker["pixel"][1], 90.0)
        self.assertEqual(marker["yaw_rad"], 0.0)
        self.assertTrue(marker["heading_drawn"])
        self.assertEqual(marker["pose_stamp_ns"], 3_000_000_003)
        self.assertEqual(self.decode(encoded).getpixel((100, 90)), self.COLOR)

    def test_yaw_zero_points_right_and_positive_quarter_turn_points_up(self):
        for yaw, axis in ((0.0, 'right'), (math.pi / 2, 'up')):
            with self.subTest(yaw=yaw):
                encoded, geometry = fused_picture(self.grid, self.obstacles,
                                                 pose={"x": 0.0, "y": 0.0, "yaw": yaw})
                marker = geometry["robot_marker"]
                self.assertTrue(marker["heading_drawn"])
                self.assertAlmostEqual(marker["yaw_rad"], yaw)
                self.assertAlmostEqual(marker["pixel"][0], 80.0)
                self.assertAlmostEqual(marker["pixel"][1], 80.0)
                image = self.decode(encoded)
                # Inspect the center axis beyond the position ring, so only
                # an arrow with the correct map orientation can satisfy it.
                locations = ([(x, 80) for x in range(91, 125)] if axis == 'right'
                             else [(80, y) for y in range(36, 70)])
                self.assertTrue(any(image.getpixel(point) == self.COLOR for point in locations))

    def test_missing_or_invalid_pose_keeps_basemap_and_never_guesses_center(self):
        original, _ = fused_picture(self.grid, self.obstacles)
        for pose in (None, {}, {"x": math.nan, "y": 0}, {"x": 0, "y": math.inf},
                     {"x": True, "y": 0}):
            with self.subTest(pose=pose):
                encoded, geometry = fused_picture(self.grid, self.obstacles, pose=pose)
                marker = geometry["robot_marker"]
                self.assertFalse(marker["drawn"])
                self.assertTrue(marker["reason"])
                self.assertIsNone(marker["pixel"])
                self.assertFalse(marker["heading_drawn"])
                self.assertEqual(encoded, original)

    def test_position_without_yaw_is_marked_without_inventing_heading_or_time(self):
        encoded, geometry = fused_picture(self.grid, self.obstacles, pose={"x": 0, "y": 0})
        marker = geometry["robot_marker"]
        self.assertTrue(marker["drawn"])
        self.assertFalse(marker["heading_drawn"])
        self.assertIsNone(marker["yaw_rad"])
        self.assertIsNone(marker["pose_stamp_ns"])
        self.assertEqual(self.decode(encoded).getpixel((80, 80)), self.COLOR)

    def test_offscreen_robot_is_reported_without_clamping_or_rescaling(self):
        original, before = fused_picture(self.grid, self.obstacles)
        encoded, after = fused_picture(self.grid, self.obstacles,
                                       pose={"x": 20.0, "y": 0.0, "yaw": 0.0})
        marker = after["robot_marker"]
        self.assertFalse(marker["drawn"])
        self.assertTrue(marker["reason"])
        self.assertEqual(marker["position"], {"x": 20.0, "y": 0.0})
        self.assertAlmostEqual(marker["pixel"][0], 280.0)
        self.assertAlmostEqual(marker["pixel"][1], 80.0)
        self.assertFalse(marker["heading_drawn"])
        self.assertEqual(encoded, original)
        for key in ("grid_bounds_m", "grid_origin", "plot_rect", "resolution_m", "width", "height"):
            self.assertEqual(after[key], before[key])

    def test_marker_keeps_layer_metadata_and_uncovered_pixels_without_mutation(self):
        grid, obstacles = copy.deepcopy(self.grid), copy.deepcopy(self.obstacles)
        pose = {"x": 0.0, "y": 0.0, "yaw": 0.0}
        original_pose = copy.deepcopy(pose)
        original, before = fused_picture(self.grid, self.obstacles)
        encoded, after = fused_picture(self.grid, self.obstacles, pose=pose,
                                       pose_stamp_ns=3_000_000_003)
        image, raw = self.decode(encoded), self.decode(original)
        self.assertEqual(image.size, raw.size)
        for rectangle in ((0, 0, 40, 40), (0, 120, 161, 161), (0, 0, 40, 161)):
            self.assertEqual(image.crop(rectangle).tobytes(), raw.crop(rectangle).tobytes())
        for key in ("xmin", "xmax", "ymin", "ymax", "plot_rect", "grid_bounds_m",
                    "source_stamps_ns", "source_esdf_stamp_ns", "source_obstacles_stamp_ns"):
            if key in before:
                self.assertEqual(after[key], before[key])
        self.assertEqual(self.grid, grid)
        self.assertEqual(self.obstacles, obstacles)
        self.assertEqual(pose, original_pose)

    def test_small_hollow_marker_keeps_nearby_obstacles_visible(self):
        # Obstacles inside the position ring, beside the heading line, and
        # where the former opaque ROBOT label covered the map must survive.
        obstacles = read_obstacles(obstacles_message([(.1, -.1), (.7, -.2), (1.5, -1.7)]))
        original, _ = fused_picture(self.grid, obstacles)
        encoded, _ = fused_picture(self.grid, obstacles, pose={"x": 0., "y": 0., "yaw": 0.})
        image, raw = self.decode(encoded), self.decode(original)
        for point in ((81, 81), (87, 82), (95, 97)):
            with self.subTest(point=point):
                self.assertEqual(raw.getpixel(point), OBSTACLE_RGB)
                self.assertEqual(image.getpixel(point), raw.getpixel(point))
        # Count actual occlusion instead of accepting another large glyph.
        changed = sum(a != b for a, b in zip(image.getdata(), raw.getdata()))
        self.assertLess(changed, 60)
        self.assertEqual(image.getpixel((80, 80)), self.COLOR)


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
