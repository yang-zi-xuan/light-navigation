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
from agent_harness.lidar_ros import LidarRosBridge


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


class FusedBridgeTests(unittest.TestCase):
    def populated(self):
        bridge = bridge_fixture()
        bridge.update_esdf(grid_message())
        bridge.update_obstacles(cloud_message([(10.15, -3.95)]))
        return bridge

    def test_new_esdf_window_and_empty_cloud_replace_previous_layers(self):
        bridge = self.populated()
        first = bridge.observe(True)
        bridge.update_esdf(grid_message(cells=[-1] * 6, x=20.0))
        bridge.update_obstacles(cloud_message())
        second = bridge.observe(True)
        self.assertNotEqual(first["snapshot_id"], second["snapshot_id"])
        self.assertEqual(second["views"]["fused"]["grid_origin"]["x"], 20.0)
        with Image.open(io.BytesIO(base64.b64decode(second["image_base64"]))) as image:
            self.assertEqual(list(image.getdata()), [(127, 127, 127)] * 6)

    def test_actual_read_and_archive_share_identical_fused_frame_and_sources(self):
        bridge = self.populated()
        bridge.archive.update_snapshot.assert_not_called()
        result = bridge.observe(True, "fused")
        snapshot = bridge.archive.update_snapshot.call_args[0][0]
        self.assertEqual(result["image_base64"], snapshot["images"]["fused"])
        self.assertEqual(result["views"], snapshot["views"])
        self.assertEqual(result["snapshot_id"], snapshot["snapshot_id"])
        self.assertEqual(result["source_stamps_ns"], snapshot["source_stamps_ns"])
        self.assertEqual(result["source_topics"], ["/esdf_map", "/dynamic_obstacles"])
        self.assertAlmostEqual(result["views"]["fused"]["robot_pixel"]["u"], 0)
        self.assertAlmostEqual(result["views"]["fused"]["robot_pixel"]["v"], 0)
        self.assertNotIn("images", result)
        self.assertTrue(result["fresh"])
        bridge.archive.update_snapshot.side_effect = RuntimeError("disk failure")
        self.assertTrue(bridge.observe(True)["ok"])

    def test_local_grid_is_optional_and_never_changes_whether_the_map_is_usable(self):
        bridge = self.populated()
        without = bridge.observe(True)
        self.assertFalse(without["views"]["fused"]["local_grid"]["used"])
        bridge.update_local_grid(grid_message(cells=[0] * 6))
        with_free = bridge.observe(True)
        self.assertTrue(with_free["ok"] and with_free["fresh"])
        self.assertTrue(with_free["views"]["fused"]["local_grid"]["used"])
        self.assertEqual(with_free["source_topics"], ["/esdf_map", "/dynamic_obstacles"])
        # A stale layer is left out of the picture without failing the observation.
        old = self.populated()
        old.update_local_grid(grid_message(cells=[0] * 6, stamp=time.time_ns() - 60000000000))
        stale = old.observe(True)
        self.assertTrue(stale["ok"])
        self.assertFalse(stale["views"]["fused"]["local_grid"]["used"])
        # A malformed message removes only that layer and records its reason.
        broken = grid_message(cells=[0] * 6)
        broken.header.frame_id = "odom"
        bridge.update_local_grid(broken)
        self.assertTrue(bridge.observe(True)["ok"])
        self.assertEqual(bridge.layer_errors["local_grid"], "unsupported_local_grid_frame")

    def test_local_grid_from_another_session_is_not_used(self):
        bridge = self.populated()
        bridge.update_local_grid(grid_message(cells=[0] * 6))
        bridge.layers["local_grid"]["map_session_id"] = "map-old"
        result = bridge.observe(True)
        self.assertTrue(result["ok"])
        self.assertFalse(result["views"]["fused"]["local_grid"]["used"])

    def test_esdf_can_be_reused_but_its_true_age_is_preserved(self):
        bridge = bridge_fixture()
        old = time.time_ns() - 60000000000
        bridge.update_esdf(grid_message(stamp=old))
        bridge.update_obstacles(cloud_message())
        result = bridge.observe(True)
        self.assertTrue(result["ok"])
        self.assertTrue(result["fresh"])
        self.assertTrue(result["esdf_snapshot_reused"])
        self.assertGreater(result["source_ages_s"]["/esdf_map"], 59)
        self.assertEqual(result["source_stamps_ns"]["/esdf_map"], old)
        self.assertFalse(result["synchronized"])

    def test_missing_old_or_future_dynamic_data_never_yields_image(self):
        for offset in (None, -10000000000, 10000000000):
            with self.subTest(offset=offset):
                bridge = bridge_fixture()
                bridge.update_esdf(grid_message())
                if offset is not None:
                    bridge.update_obstacles(cloud_message(stamp=time.time_ns() + offset))
                result = bridge.observe(True)
                self.assertFalse(result["ok"])
                self.assertFalse(result["fresh"])
                self.assertNotIn("image_base64", result)
                bridge.archive.update_snapshot.assert_not_called()
        bridge = self.populated()
        bridge.received["obstacles"] -= 10
        self.assertEqual(bridge.observe(True)["error"], "dynamic_obstacles_stale")

    def test_bad_layer_invalidates_previous_good_frame(self):
        for key in ("esdf", "obstacles"):
            bridge = self.populated()
            bad = grid_message() if key == "esdf" else cloud_message()
            bad.header.frame_id = "odom"
            getattr(bridge, "update_" + key)(bad)
            result = bridge.observe(True)
            self.assertFalse(result["ok"])
            self.assertNotIn("image_base64", result)

    def test_late_old_message_cannot_roll_current_layer_back(self):
        bridge = self.populated()
        old = time.time_ns() - 1000000000
        saved = bridge.layers["esdf"]
        bridge.update_esdf(grid_message(stamp=old, x=99))
        self.assertIs(bridge.layers["esdf"], saved)

    def test_map_session_reset_clears_both_layers_and_rejects_late_old_data(self):
        import json
        bridge = self.populated()
        old = time.time_ns() - 1000000000
        self.assertTrue(bridge.observe(True)["ok"])
        bridge.update("state", NS(data=json.dumps({"map_session_id": "map-two",
                      "observation_stamp_ns": time.time_ns()})))
        self.assertIsNone(bridge.snapshot_cache)
        self.assertFalse(bridge.observe(True)["ok"])
        bridge.update_esdf(grid_message(stamp=old))
        bridge.update_obstacles(cloud_message(stamp=old))
        self.assertFalse(bridge.layers)
        bridge.update_esdf(grid_message())
        self.assertFalse(bridge.observe(True)["ok"])
        bridge.update_obstacles(cloud_message())
        result = bridge.observe(True)
        self.assertTrue(result["ok"])
        self.assertEqual(result["map_session_id"], "map-two")

    def test_startup_latched_esdf_before_state_is_bound_once(self):
        import json
        bridge = bridge_fixture()
        bridge.state_cache = None
        bridge.update_esdf(grid_message())
        bridge.update_obstacles(cloud_message())
        bridge.update("state", NS(data=json.dumps({"map_session_id": "initial",
                      "observation_stamp_ns": time.time_ns()})))
        self.assertTrue(bridge.observe(True)["ok"])
        self.assertEqual(bridge.layers["esdf"]["map_session_id"], "initial")

    def test_stale_state_and_dead_esdf_publisher_do_not_yield_images(self):
        bridge = self.populated()
        bridge.received["state"] -= 10
        self.assertEqual(bridge.observe(True)["error"], "navigation_state_stale")
        bridge = self.populated()
        bridge.node = Mock()
        bridge.node.count_publishers.return_value = 0
        self.assertEqual(bridge.observe(True)["error"], "esdf_publisher_unavailable")

    def test_old_grid_view_is_explicitly_disabled(self):
        bridge = self.populated()
        result = bridge.request({"op": "observe_lidar", "include_image": True, "view": "grid"})
        self.assertEqual(result["error"], "source_temporarily_unavailable")
        self.assertEqual(result["replacement"], "map_fused")
        self.assertNotIn("image_base64", result)
        for view in ("local", "overview"):
            self.assertEqual(bridge.observe(True, view)["error"], "invalid_lidar_view")


if __name__ == "__main__":
    unittest.main()
