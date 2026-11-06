"""A smaller view must retain map details and its exact metre projection."""
import base64
import copy
import io
import math
import unittest

from PIL import Image, ImageChops

from agent_harness.lidar_viewport import adaptive_view


WHITE = (255, 255, 255)
UNKNOWN = (127, 127, 127)
ORANGE = (230, 81, 0)


def geometry(width=1000, height=900, resolution=.1):
    origin = {"x": -width * resolution / 2, "y": -height * resolution / 2, "z": 0.0}
    bounds = {"xmin": origin["x"], "xmax": origin["x"] + width * resolution,
              "ymin": origin["y"], "ymax": origin["y"] + height * resolution}
    return {"width": width, "height": height,
            "xmin": bounds["xmin"] + resolution / 2,
            "xmax": bounds["xmax"] - resolution / 2,
            "ymin": bounds["ymin"] + resolution / 2,
            "ymax": bounds["ymax"] - resolution / 2,
            "plot_rect": [0, 0, width - 1, height - 1],
            "pixels_per_metre": 1 / resolution, "resolution_m": resolution,
            "grid_bounds_m": bounds, "grid_origin": origin,
            "pixel_reference": "cell_center", "x_right": True, "y_up": True,
            "view_shape": "rectangle", "crop_applied": False,
            "resampling_applied": False}


def pose_at(u, v, source):
    return {"x": source["xmin"] + u / source["pixels_per_metre"],
            "y": source["ymax"] - v / source["pixels_per_metre"], "yaw": 0.0}


class AdaptiveViewportTests(unittest.TestCase):
    def setUp(self):
        self.source = geometry()
        self.image = Image.new("RGB", (1000, 900), WHITE)

    def assert_exact_crop(self, original, cropped, result):
        transform = result["view_transform"]
        box = transform["crop_rect_px"]
        left, top, right, bottom = box
        self.assertEqual(cropped.size, (right-left, bottom-top))
        self.assertEqual(cropped.tobytes(), original.crop(box).tobytes())
        self.assertEqual(transform["source_size_px"], list(original.size))
        self.assertEqual(transform["output_size_px"], list(cropped.size))
        self.assertEqual(transform["scale_x"], 1.0)
        self.assertEqual(transform["scale_y"], 1.0)
        self.assertFalse(result["resampling_applied"])
        self.assertEqual(result["plot_rect"], [0, 0, cropped.width-1, cropped.height-1])

    def test_central_details_fill_smaller_view_without_resampling_or_source_mutation(self):
        # One-pixel marks cannot survive ordinary whole-image reduction reliably.
        points = {(440, 390): ORANGE, (505, 430): (0, 0, 0),
                  (540, 455): UNKNOWN, (500, 400): (128, 128, 128)}
        for point, color in points.items():
            self.image.putpixel(point, color)
        original_bytes = self.image.tobytes()
        original_geometry = copy.deepcopy(self.source)
        cropped, result = adaptive_view(self.image, self.source, pose_at(570, 450, self.source))
        self.assertTrue(result["crop_applied"])
        self.assertEqual(result["view_transform"]["mode"], "uniform_border_crop")
        self.assertLess(cropped.width * cropped.height, self.image.width * self.image.height / 2)
        self.assertGreaterEqual(cropped.width, 300)
        self.assertGreaterEqual(cropped.height, 300)
        self.assert_exact_crop(self.image, cropped, result)
        left, top, _, _ = result["view_transform"]["crop_rect_px"]
        for (u, v), color in points.items():
            self.assertEqual(cropped.getpixel((u-left, v-top)), color)
        self.assertEqual(self.image.tobytes(), original_bytes)
        self.assertEqual(self.source, original_geometry)

    def test_crop_is_reconstructible_from_uniform_margin_and_original_geometry(self):
        self.image.putpixel((510, 420), ORANGE)
        cropped, result = adaptive_view(self.image, self.source, pose_at(500, 450, self.source))
        transform = result["view_transform"]
        self.assertTrue(transform["removed_pixels_uniform"])
        self.assertEqual(tuple(transform["background_rgb"]), WHITE)
        reconstructed = Image.new("RGB", self.image.size, tuple(transform["background_rgb"]))
        reconstructed.paste(cropped, tuple(transform["crop_rect_px"][:2]))
        self.assertIsNone(ImageChops.difference(self.image, reconstructed).getbbox())
        for key in ("width", "height", "xmin", "xmax", "ymin", "ymax", "resolution_m"):
            self.assertEqual(result["source_geometry"][key], self.source[key])

    def test_metres_and_pixels_round_trip_using_current_view_not_full_image_bounds(self):
        self.image.putpixel((660, 530), ORANGE)
        cropped, result = adaptive_view(self.image, self.source, pose_at(620, 470, self.source))
        self.assert_exact_crop(self.image, cropped, result)
        left, top, right, bottom = result["view_transform"]["crop_rect_px"]
        self.assertGreater(left, 0)
        self.assertGreater(top, 0)
        self.assertAlmostEqual(result["xmin"], self.source["xmin"] + left / 10)
        self.assertAlmostEqual(result["xmax"], self.source["xmin"] + (right-1) / 10)
        self.assertAlmostEqual(result["ymax"], self.source["ymax"] - top / 10)
        self.assertAlmostEqual(result["ymin"], self.source["ymax"] - (bottom-1) / 10)
        self.assertEqual(result["pixels_per_metre"], 10)
        self.assertEqual(result["resolution_m"], .1)
        self.assertEqual(result["view_transform"]["source_resolution_m"], .1)
        self.assertEqual(result["view_transform"]["resolution_m"], .1)
        for u, v in ((0, 0), (cropped.width-1, cropped.height-1), (12.25, 38.75)):
            x = result["xmin"] + u / result["pixels_per_metre"]
            y = result["ymax"] - v / result["pixels_per_metre"]
            full_u = (x - self.source["xmin"]) * self.source["pixels_per_metre"]
            full_v = (self.source["ymax"] - y) * self.source["pixels_per_metre"]
            self.assertAlmostEqual(full_u, u+left)
            self.assertAlmostEqual(full_v, v+top)

    def test_noncentral_robot_and_distant_single_pixel_remain_inside_with_context(self):
        self.image.putpixel((110, 180), (0, 0, 0))
        # A distant outlier is still information; do not silently discard it.
        self.image.putpixel((910, 790), ORANGE)
        pose = pose_at(720, 340, self.source)
        cropped, result = adaptive_view(self.image, self.source, pose)
        self.assert_exact_crop(self.image, cropped, result)
        left, top, right, bottom = result["view_transform"]["crop_rect_px"]
        for u, v in ((110, 180), (910, 790)):
            self.assertTrue(left <= u < right and top <= v < bottom)
            self.assertEqual(cropped.getpixel((u-left, v-top)), self.image.getpixel((u, v)))
            self.assertGreaterEqual(u-left, 30)
            self.assertGreaterEqual(v-top, 30)
        self.assertGreaterEqual(720-left, 50)
        self.assertGreaterEqual(right-1-720, 50)
        self.assertGreaterEqual(340-top, 50)
        self.assertGreaterEqual(bottom-1-340, 50)

    def test_gray_unknown_border_can_be_cropped_but_unknown_content_in_white_is_retained(self):
        gray = Image.new("RGB", self.image.size, UNKNOWN)
        gray.putpixel((470, 430), WHITE)
        gray.putpixel((550, 470), ORANGE)
        cropped, result = adaptive_view(gray, self.source, pose_at(500, 450, self.source))
        self.assertTrue(result["crop_applied"])
        self.assertEqual(tuple(result["view_transform"]["background_rgb"]), UNKNOWN)
        self.assert_exact_crop(gray, cropped, result)
        self.image.putpixel((800, 650), UNKNOWN)
        cropped, result = adaptive_view(self.image, self.source, pose_at(500, 450, self.source))
        left, top, right, bottom = result["view_transform"]["crop_rect_px"]
        self.assertTrue(left <= 800 < right and top <= 650 < bottom)
        self.assertEqual(cropped.getpixel((800-left, 650-top)), UNKNOWN)

    def test_bad_or_outside_pose_preserves_full_extent_instead_of_guessing_center(self):
        self.image.putpixel((500, 450), ORANGE)
        poses = (None, {}, {"x": math.nan, "y": 0}, {"x": 0, "y": math.inf},
                 {"x": True, "y": 0}, pose_at(-1, 450, self.source),
                 pose_at(1000, 450, self.source))
        for pose in poses:
            with self.subTest(pose=pose):
                cropped, result = adaptive_view(self.image, self.source, pose)
                self.assertFalse(result["crop_applied"])
                self.assertEqual(cropped.size, self.image.size)
                self.assertEqual(cropped.tobytes(), self.image.tobytes())
                self.assert_exact_crop(self.image, cropped, result)

    def test_edge_information_and_nonuniform_background_are_never_erased(self):
        # Opposite corner information forces retention of the full extent.
        self.image.putpixel((999, 899), ORANGE)
        self.image.putpixel((0, 300), UNKNOWN)
        self.image.putpixel((500, 0), (0, 0, 0))
        cropped, result = adaptive_view(self.image, self.source, pose_at(500, 450, self.source))
        self.assertFalse(result["crop_applied"])
        self.assertEqual(cropped.tobytes(), self.image.tobytes())
        # A non-background corner is not interpreted as blank/free space.
        self.image.putpixel((0, 0), (0, 0, 0))
        cropped, result = adaptive_view(self.image, self.source, pose_at(500, 450, self.source))
        self.assertFalse(result["crop_applied"])
        self.assertEqual(cropped.size, self.image.size)

    def test_uniform_map_uses_robot_context_and_small_source_is_not_upsampled(self):
        cropped, result = adaptive_view(self.image, self.source, pose_at(700, 300, self.source))
        self.assertTrue(result["crop_applied"])
        self.assertGreaterEqual(cropped.width, 300)
        self.assertGreaterEqual(cropped.height, 300)
        self.assertLess(cropped.width, self.image.width)
        self.assertLess(cropped.height, self.image.height)
        small_geometry = geometry(100, 80)
        small = Image.new("RGB", (100, 80), WHITE)
        output, details = adaptive_view(small, small_geometry, pose_at(50, 40, small_geometry))
        self.assertEqual(output.size, small.size)
        self.assertFalse(details["crop_applied"])
        self.assertFalse(details["resampling_applied"])

    def test_valid_robot_near_source_edge_keeps_real_pixel_instead_of_recentering(self):
        self.image.putpixel((5, 9), ORANGE)
        pose = pose_at(1, 3, self.source)
        cropped, result = adaptive_view(self.image, self.source, pose)
        self.assertTrue(result["crop_applied"])
        self.assert_exact_crop(self.image, cropped, result)
        self.assertEqual(result["view_transform"]["crop_rect_px"][:2], [0, 0])
        self.assertAlmostEqual(result["robot_pixel"]["u"], 1.0)
        self.assertAlmostEqual(result["robot_pixel"]["v"], 3.0)
        self.assertEqual(result["xmin"], self.source["xmin"])
        self.assertEqual(result["ymax"], self.source["ymax"])
        self.assertEqual(cropped.getpixel((5, 9)), ORANGE)

    def test_each_frame_has_its_own_offset_and_does_not_reuse_previous_view(self):
        first = self.image.copy()
        first.putpixel((180, 220), ORANGE)
        second = self.image.copy()
        second.putpixel((820, 700), ORANGE)
        _, first_geometry = adaptive_view(first, self.source, pose_at(180, 220, self.source))
        first_before = copy.deepcopy(first_geometry)
        _, second_geometry = adaptive_view(second, self.source, pose_at(820, 700, self.source))
        self.assertNotEqual(first_geometry["view_transform"]["crop_rect_px"],
                            second_geometry["view_transform"]["crop_rect_px"])
        self.assertEqual(first_geometry, first_before)
        self.assertEqual(first_geometry["source_geometry"], second_geometry["source_geometry"])


class FusedAdaptiveImageTests(unittest.TestCase):
    def test_model_crop_and_full_archive_both_have_actual_robot_position(self):
        from agent_harness.lidar_fused import fused_observation, read_esdf, read_obstacles
        from test_lidar_fused import esdf_message, obstacles_message

        grid = read_esdf(esdf_message(1000, 900, [1] * 900000,
                                     x=-50, y=-45, stamp=1_000_000_001))
        obstacles = read_obstacles(obstacles_message([(7.05, -4.95)], stamp=2_000_000_002))
        pose = {"x": 0.05, "y": -0.05, "yaw": math.pi/2}
        encoded, view, full_encoded, full = fused_observation(
            grid, obstacles, pose=pose, pose_stamp_ns=3_000_000_003)
        with Image.open(io.BytesIO(base64.b64decode(encoded))) as source:
            image = source.copy()
        with Image.open(io.BytesIO(base64.b64decode(full_encoded))) as source:
            full_image = source.copy()
        self.assertTrue(view["crop_applied"])
        self.assertLess(image.width * image.height, full_image.width * full_image.height)
        self.assertEqual(full_image.size, (1000, 900))
        for picture, details in ((image, view), (full_image, full)):
            marker = details["robot_marker"]
            self.assertTrue(marker["drawn"])
            self.assertTrue(marker["heading_drawn"])
            self.assertEqual(marker["pose_stamp_ns"], 3_000_000_003)
            u = (pose["x"] - details["xmin"]) * details["pixels_per_metre"]
            v = (details["ymax"] - pose["y"]) * details["pixels_per_metre"]
            self.assertAlmostEqual(marker["pixel"][0], u)
            self.assertAlmostEqual(marker["pixel"][1], v)
            self.assertEqual(picture.getpixel((round(u), round(v))), (68, 156, 255))
        left, top, _, _ = view["view_transform"]["crop_rect_px"]
        self.assertAlmostEqual(full["robot_marker"]["pixel"][0], view["robot_marker"]["pixel"][0]+left)
        self.assertAlmostEqual(full["robot_marker"]["pixel"][1], view["robot_marker"]["pixel"][1]+top)


if __name__ == "__main__":
    unittest.main()
