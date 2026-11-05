"""Native XYZ history is counted for state; points are decoded by fusion_map_renderer."""
from types import SimpleNamespace
import unittest

from lidar_fusion.cloud import history_count
from lidar_fusion.core import FusionState


def field(name, offset, datatype=7, count=1):
    return SimpleNamespace(name=name, offset=offset, datatype=datatype, count=count)


def cloud(width=1, height=1, point_step=12, row_step=None, fields=None, data=None):
    row_step = width * point_step if row_step is None else row_step
    return SimpleNamespace(width=width, height=height, point_step=point_step, row_step=row_step,
                           fields=[field('x', 0), field('y', 4), field('z', 8)] if fields is None else fields,
                           data=bytes(row_step * height) if data is None else data)


class UpstreamHistoryTests(unittest.TestCase):
    def test_snapshot_replaces_old_projection_and_equal_stamp_can_move_window(self):
        state = FusionState()
        self.assertTrue(state.update_history(2, 30))
        self.assertTrue(state.update_history(1, 30))
        self.assertEqual(state.history_count, 1)
        self.assertTrue(state.update_history(0, 31))
        self.assertEqual((state.history_count, state.history_stamp_ns), (0, 31))

    def test_upstream_startup_empty_snapshot_clears_previous_history(self):
        state = FusionState()
        state.update_history(1, 30)
        self.assertTrue(state.update_history(0, 0))
        self.assertEqual((state.history_count, state.history_stamp_ns), (0, 0))

    def test_rejected_history_never_partially_replaces_snapshot(self):
        state = FusionState()
        state.update_history(1, 30)
        for count, stamp in [(1, 29), (1000001, 31), (-1, 31), (True, 31), (1, 0)]:
            with self.subTest(count=count, stamp=stamp):
                self.assertFalse(state.update_history(count, stamp))
                self.assertEqual((state.history_count, state.history_stamp_ns), (1, 30))

    def test_history_source_age_does_not_refresh_grid_health(self):
        class Clock:
            now = 10.
            def __call__(self):
                return self.now
        clock = Clock()
        state = FusionState(clock)
        state.update_grid(1, 1, .1, 0, 0, [-1], 10000000000)
        clock.now = 15.
        state.update_history(1, 9000000000)
        ages = state.observation_ages(15000000000)
        self.assertEqual(ages['history_received_s'], 0.)
        self.assertEqual(ages['history_source_s'], 6.)
        self.assertFalse(state.health(15000000000)['map'])

    def test_history_is_never_known_free_evidence(self):
        state = FusionState()
        state.update_pose(0, 0, 0, 20)
        state.update_planning_bounds(1000, 1000, .1, -50, -50, 21)
        state.update_history(3, 22)
        self.assertEqual(state.planning_bounds, dict(xmin=-50, xmax=50, ymin=-50, ymax=50))
        self.assertIsNone(state.resolution)
        self.assertEqual(state.observation_stamp_ns, 0)

    def test_layout_counts_points_and_accepts_row_padding(self):
        self.assertEqual(history_count(cloud(2, 2, 12, 28)), 4)
        self.assertEqual(history_count(cloud(fields=[field('x', 0, 8), field('y', 8, 8)], point_step=16)), 1)

    def test_empty_cloud_does_not_require_fields(self):
        self.assertEqual(history_count(cloud(0, 0, 0, 0, fields=[], data=b'')), 0)

    def test_invalid_layout_or_fields_are_rejected(self):
        for message in [cloud(1, 1, 12, 11), cloud(1, 1, 12, 12, data=b'x'),
                        cloud(1000001, 1, 0, 0, data=b''),
                        cloud(fields=[field('x', 0), field('x', 4), field('y', 8)]),
                        cloud(fields=[field('x', 0), field('y', 4, 5)]),
                        cloud(fields=[field('x', 0, count=2), field('y', 4)]),
                        cloud(fields=[field('x', 0), field('y', 10)]),
                        cloud(fields=[field('x', 0)])]:
            with self.subTest(message=message):
                with self.assertRaises(ValueError):
                    history_count(message)


if __name__ == '__main__':
    unittest.main()
