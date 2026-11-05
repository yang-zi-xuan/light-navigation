"""Exercise the PNG node with synthetic upstream snapshots on isolated DDS.

RUN_ROS_RENDERER_TESTS=1 ROS_DOMAIN_ID=198 ROS_LOCALHOST_ONLY=1
CYCLONEDDS_URI must select loopback with multicast disabled. No SDK, sensor,
planner or controller is started. FUSION_MAP_RENDERER_BINARY can select a build.
"""
import base64
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
import unittest
import zlib


ENABLED = os.environ.get('RUN_ROS_RENDERER_TESTS') == '1'
if ENABLED:
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import String


def png_pixel(encoded, x, y):
    """Read RGB from this node's unfiltered RGB8 PNG without image dependencies."""
    png = base64.b64decode(encoded)
    if png[:8] != b'\x89PNG\r\n\x1a\n':
        raise AssertionError('renderer did not publish PNG')
    pos, data, width = 8, bytearray(), None
    while pos < len(png):
        size, tag = struct.unpack_from('>I4s', png, pos)
        body = png[pos + 8:pos + 8 + size]
        if tag == b'IHDR':
            width, _, depth, color = struct.unpack_from('>IIBB', body)
            if (depth, color) != (8, 2):
                raise AssertionError('expected RGB8 PNG')
        elif tag == b'IDAT':
            data.extend(body)
        pos += size + 12
    pixels = zlib.decompress(data)
    stride = 1 + 3 * width
    if pixels[y * stride] != 0:
        raise AssertionError('expected unfiltered renderer PNG')
    offset = y * stride + 1 + x * 3
    return tuple(pixels[offset:offset + 3])


@unittest.skipUnless(ENABLED, 'requires explicit isolated ROS opt-in')
class DynamicObstacleImages(unittest.TestCase):
    def setUp(self):
        self.assertEqual(os.environ.get('ROS_DOMAIN_ID'), '198')
        self.assertEqual(os.environ.get('ROS_LOCALHOST_ONLY'), '1')
        self.assertIn('lo', os.environ.get('CYCLONEDDS_URI', ''))
        self.assertIn('<AllowMulticast>false</AllowMulticast>',
                      os.environ.get('CYCLONEDDS_URI', ''))
        self.temp = tempfile.TemporaryDirectory(prefix='renderer-obstacles-')
        self.log = open(Path(self.temp.name) / 'renderer.log', 'w+')
        self.process = None
        self.addCleanup(self.cleanup)
        rclpy.init()
        self.node = rclpy.create_node('renderer_obstacle_fixture')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.views = []
        self.node.create_subscription(String, '/g1/navigation/map/views',
                                      lambda msg: self.views.append(json.loads(msg.data)), latched)
        self.state = self.node.create_publisher(String, '/g1/navigation/state', latched)
        self.esdf = self.node.create_publisher(OccupancyGrid, '/esdf_map', latched)
        self.history = self.node.create_publisher(PointCloud2, '/static_history_obstacles', latched)
        self.dynamic = self.node.create_publisher(PointCloud2, '/dynamic_obstacles', qos_profile_sensor_data)
        self.state.publish(String(data=json.dumps({
            'map_session_id': 'renderer-test', 'pose': {'x': 0, 'y': 0, 'yaw': 0},
            'planning_bounds_m': {'xmin': -12, 'xmax': 12, 'ymin': -12, 'ymax': 12}})))
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.header.stamp = self.node.get_clock().now().to_msg()
        grid.info.width = grid.info.height = 24
        grid.info.resolution = 1.0
        grid.info.origin.position.x = grid.info.origin.position.y = -12.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [1] * 576
        self.esdf.publish(grid)
        binary = os.environ.get('FUSION_MAP_RENDERER_BINARY') or str(
            Path(get_package_prefix('fusion_map_renderer')) / 'lib/fusion_map_renderer/fusion_map_renderer')
        self.assertTrue(Path(binary).is_file(), binary)
        self.process = subprocess.Popen([binary, '--ros-args', '-p', 'snapshot_hz:=5.0'],
                                        stdout=self.log, stderr=subprocess.STDOUT, cwd=self.temp.name)
        self.until(lambda: bool(self.views and self.views[-1].get('local', {}).get('display_grid_available')))
        self.until(lambda: self.dynamic.get_subscription_count() == 1)

    def cleanup(self):
        if self.process is not None and self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.process.kill()
                self.process.wait(timeout=5)
        if hasattr(self, 'node'):
            self.node.destroy_node()
        if ENABLED and rclpy.ok():
            rclpy.shutdown()
        self.log.close()
        self.temp.cleanup()

    def until(self, condition, timeout=8):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if condition():
                return
            if self.process is not None and self.process.poll() is not None:
                break
        self.log.flush()
        self.log.seek(0)
        self.fail('renderer did not satisfy condition: ' + self.log.read()[-3000:])

    def cloud(self, points, stamp=None, frame='map'):
        msg = PointCloud2()
        stamp = self.node.get_clock().now().nanoseconds if stamp is None else stamp
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 1000000000)
        msg.header.frame_id = frame
        msg.height, msg.width = 1, len(points)
        msg.fields = [PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
                      for name, offset in [('x', 0), ('y', 4), ('z', 8)]]
        msg.point_step, msg.row_step = 12, 12 * len(points)
        msg.data = b''.join(struct.pack('<fff', x, y, 0) for x, y in points)
        return msg, stamp

    def publish_dynamic(self, points, **kwargs):
        msg, stamp = self.cloud(points, **kwargs)
        self.dynamic.publish(msg)
        self.until(lambda: self.views[-1]['local'].get('dynamic_stamp_ns') == stamp)
        return stamp

    def color(self, x, y):
        view = self.views[-1]
        geometry = view['local']
        left, top, _, _ = geometry['plot_rect']
        scale = geometry['pixels_per_metre']
        px = int(left + (x - geometry['xmin']) * scale)
        py = int(top + (geometry['ymax'] - y) * scale)
        return png_pixel(view['images']['local'], px, py)

    def reject_dynamic(self, msg, expected_stamp):
        sequence = self.views[-1]['sequence']
        self.dynamic.publish(msg)
        self.until(lambda: self.views[-1]['sequence'] >= sequence + 2)
        self.assertEqual(self.views[-1]['local']['dynamic_stamp_ns'], expected_stamp)
        self.assertEqual(self.views[-1]['local']['dynamic_point_count'], 1)

    def test_upstream_qos_snapshots_colors_and_independent_ages(self):
        local = self.views[-1]['local']
        self.assertFalse(local['dynamic_available'])
        self.assertEqual(local['view_shape'], 'rectangle')
        self.assertEqual(local['viewport_radius_m'], 8.0)
        history, history_stamp = self.cloud([(2, 2)], self.node.get_clock().now().nanoseconds - 2000000000)
        self.history.publish(history)
        self.until(lambda: self.views[-1]['local']['history_stamp_ns'] == history_stamp)
        self.assertEqual(self.color(2, 2), (106, 27, 154))
        stamp = self.publish_dynamic([(-2, 2)])
        local = self.views[-1]['local']
        self.assertTrue(local['dynamic_available'])
        self.assertEqual(local['dynamic_point_count'], 1)
        self.assertEqual(self.color(-2, 2), (230, 81, 0))
        self.assertGreater(local['history_source_age_s'], local['dynamic_source_age_s'] + 1.5)
        self.assertIsInstance(local['dynamic_received_age_s'], (float, int))

        # Full replacement: the previous current obstacle must disappear.
        stamp = self.publish_dynamic([(-2, -2)])
        self.assertNotEqual(self.color(-2, 2), (230, 81, 0))
        self.assertEqual(self.color(-2, -2), (230, 81, 0))
        self.assertEqual(self.views[-1]['local']['history_stamp_ns'], history_stamp)
        self.assertEqual(self.color(2, 2), (106, 27, 154))

        for points, kwargs in [([(float('nan'), 0)], {}), ([(3, 3)], {'frame': 'odom'}),
                               ([(3, 3)], {'stamp': stamp - 1000000000})]:
            msg, _ = self.cloud(points, **kwargs)
            self.reject_dynamic(msg, stamp)

        # Empty is a received, valid clear snapshot, never a missing layer.
        self.publish_dynamic([])
        self.assertTrue(self.views[-1]['local']['dynamic_available'])
        self.assertEqual(self.views[-1]['local']['dynamic_point_count'], 0)
        self.assertNotEqual(self.color(-2, -2), (230, 81, 0))
        self.assertEqual(self.color(2, 2), (106, 27, 154))
        self.publish_dynamic([], stamp=0)
        self.assertTrue(self.views[-1]['local']['dynamic_available'])
        self.assertIsNone(self.views[-1]['local']['dynamic_source_age_s'])


if __name__ == '__main__':
    unittest.main()
