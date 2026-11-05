"""Coordinate-contract regression against the frozen pre-console Python renderer.

usage: python3 test_render_golden.py <path-to-render_cli> [cases]
The reference is test/reference/render_reference.py, an unmodified copy of
lidar_fusion/render.py taken before rendering moved to C++. Appearance intentionally
differs now: test_json_and_render.cpp checks the upstream console's layer colours,
point sizes, blank snapshots and viewport. This checks legacy bounds and projection
without updating the reference to mirror the new raster implementation.
"""
import json
import math
import os
import random
import struct
import subprocess
import sys
import tempfile
import time
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent / 'reference'))
import render_reference as reference  # noqa: E402

CLI = sys.argv[1]
CASES = int(sys.argv[2]) if len(sys.argv) > 2 else 24


class State:
    """Attributes read by reference.render_map."""

    def __init__(self):
        self.session_id = 'a1b2c3d4e5f60718'
        self.pose = None
        self.start = None
        self.records = {}
        self.pending_id = self.active_id = self.latest_goal_id = None
        self.current_grid = self.display_grid = None
        self.planning_bounds = None
        self.planning_resolution = None
        self.planning_map_stamp_ns = 0
        self.path, self.planned_path = [], []
        self.history_points = ()
        self.history_stamp_ns = 0
        self.cells = {}
        self.resolution = .1
        self.cell_offset_x = self.cell_offset_y = None


def grid(width, height, res, ox, oy, stamp, values):
    return dict(width=width, height=height, resolution=res, origin_x=ox, origin_y=oy, data=tuple(values), stamp_ns=stamp)


def blob_values(rng, width, height, esdf):
    """Smooth-ish data with long equal runs, like a real clearance field."""
    centres = [(rng.uniform(0, width), rng.uniform(0, height), rng.uniform(3, 20)) for _ in range(rng.randint(2, 6))]
    out = []
    for y in range(height):
        for x in range(width):
            d = min(math.hypot(x - cx, y - cy) - r for cx, cy, r in centres)
            if esdf:
                out.append(-1 if d > 40 and rng.random() < .02 else max(1, min(91, int(91 - d * 3))) if d < 30 else 1)
            else:
                out.append(100 if d < 0 else (-1 if d > 12 else 0))
    return out


def decode_png(data):
    assert data[:8] == b'\x89PNG\r\n\x1a\n'
    pos, idat, size = 8, b'', None
    while pos < len(data):
        length, = struct.unpack('!I', data[pos:pos + 4])
        tag = data[pos + 4:pos + 8]
        body = data[pos + 8:pos + 8 + length]
        if tag == b'IHDR':
            size = struct.unpack('!2I', body[:8])
        elif tag == b'IDAT':
            idat += body
        pos += 12 + length
    return size, zlib.decompress(idat)


def build(rng, index):
    s = State()
    pose = (rng.uniform(-8, 8), rng.uniform(-8, 8), rng.uniform(-math.pi, math.pi))
    if index % 7 != 0:
        s.pose = dict(x=pose[0], y=pose[1], yaw=pose[2])
    w = rng.choice((120, 160, 200))
    h = rng.choice((100, 160, 200))
    res = rng.choice((.1, .1, .05))
    ox, oy = pose[0] - w * res / 2 + rng.uniform(-1, 1), pose[1] - h * res / 2 + rng.uniform(-1, 1)
    if index % 5 != 4:
        s.current_grid = grid(w, h, res, ox, oy, 10 ** 12 + index, blob_values(rng, w, h, False))
        s.resolution = res
    if index % 3 != 0:
        dw, dh = rng.choice((300, 400)), rng.choice((300, 400))
        s.display_grid = grid(dw, dh, .1, pose[0] - 20, pose[1] - 20, 10 ** 12 + 5 + index, blob_values(rng, dw, dh, True))
    if index % 4 != 1:
        s.planning_bounds = dict(xmin=pose[0] - 20, xmax=pose[0] + 20, ymin=pose[1] - 20, ymax=pose[1] + 20)
        s.planning_resolution = .1
        s.planning_map_stamp_ns = 10 ** 12 + 7
    s.history_points = tuple((pose[0] + rng.uniform(-25, 25), pose[1] + rng.uniform(-25, 25)) for _ in range(rng.choice((0, 50, 600))))
    s.history_stamp_ns = 10 ** 12 + 9 if s.history_points else 0
    length = rng.choice((0, 2, 60, 400))
    x, y = pose[0] - 5, pose[1] - 3
    for _ in range(length):
        x += rng.uniform(-.8, 1.2) * (.02 if rng.random() < .3 else 1)
        y += rng.uniform(-.8, 1.2) * (.02 if rng.random() < .3 else 1)
        s.path.append((x, y, 0.0, 1))
    for _ in range(rng.choice((0, 5, 80))):
        s.planned_path.append((pose[0] + rng.uniform(-30, 30), pose[1] + rng.uniform(-30, 30)))
    if index % 2 == 0:
        s.start = dict(x=pose[0] - 4, y=pose[1] - 3)
    if index % 3 != 2:
        s.records['g'] = dict(x=pose[0] + rng.uniform(-12, 12), y=pose[1] + rng.uniform(-12, 12))
        s.latest_goal_id = 'g'
        if index % 2:
            s.pending_id = 'g'
    return s


def spec_for(s, view, width, height, radius):
    def grid_json(g):
        return None if g is None else dict(g, data=list(g['data']))
    target = s.records.get(s.pending_id or s.active_id or s.latest_goal_id)
    return {'view': view, 'width': width, 'height': height, 'radius': radius,
            'circular_local': radius is not None, 'state': {
        'session_id': s.session_id, 'pose': s.pose, 'start': s.start,
        'target': None if not target else dict(x=target['x'], y=target['y']),
        'path': [[p[0], p[1]] for p in s.path], 'planned_path': [[p[0], p[1]] for p in s.planned_path],
        'observation_grid': grid_json(s.current_grid), 'display_grid': grid_json(s.display_grid),
        'planning_bounds': s.planning_bounds, 'planning_resolution': s.planning_resolution or 0,
        'planning_map_stamp_ns': s.planning_map_stamp_ns, 'history': [list(p) for p in s.history_points],
        'history_stamp_ns': s.history_stamp_ns, 'resolution': s.resolution}}


def close(a, b):
    if isinstance(a, dict):
        return isinstance(b, dict) and a.keys() == b.keys() and all(close(a[k], b[k]) for k in a)
    if isinstance(a, list):
        return isinstance(b, list) and len(a) == len(b) and all(close(x, y) for x, y in zip(a, b))
    if isinstance(a, float) or isinstance(b, float):
        return abs(a - b) <= 1e-9 * max(1, abs(a), abs(b))
    return a == b


def main():
    rng = random.Random(20261104)
    views = [('overview', None, None, None), ('local', None, 640, 25.0), ('local', None, None, None)]
    failures, checked, py_time, cpp_time = 0, 0, 0.0, 0.0
    with tempfile.TemporaryDirectory() as tmp:
        for index in range(CASES):
            state = build(rng, index)
            for view, width, height, radius in views:
                t = time.perf_counter()
                png, bounds = reference.render_map(state, view, width=width, height=height, local_radius_m=radius)
                py_time += time.perf_counter() - t
                spec = Path(tmp, 'spec.json')
                spec.write_text(json.dumps(spec_for(state, view, width, height, radius)))
                out = Path(tmp, 'out.png')
                t = time.perf_counter()
                run = subprocess.run([CLI, str(spec), str(out)], capture_output=True, text=True)
                cpp_time += time.perf_counter() - t
                label = 'case %d %s%s' % (index, view, ' circle' if radius else '')
                if run.returncode:
                    print('FAIL', label, run.stderr.strip())
                    failures += 1
                    continue
                checked += 1
                (size_a, raw_a), (size_b, raw_b) = decode_png(png), decode_png(out.read_bytes())
                if size_a != size_b:
                    print('FAIL canvas dimensions', label, size_a, size_b)
                    failures += 1
                cpp_bounds = json.loads(Path(str(out) + '.json').read_text())
                keys = [k for k in bounds if not close(json.loads(json.dumps(bounds))[k], cpp_bounds.get(k))]
                if keys:
                    print('FAIL bounds', label, keys)
                    failures += 1
    print('%d view geometries compared, %d failures; Python %.2f s total, C++ incl. process start %.2f s total' % (checked, failures, py_time, cpp_time))
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
