"""Convert an atomically published native ROI capture to stable_surface.py input on the workstation.

The first line is a versioned JSON header. Each little-endian scan has a signed 64-bit source
stamp, original cloud width, ROI count (uint32), seven doubles for its paired pose, and records
of original float32 XYZ and uint32 source row. Frame rows are stored in acquisition order.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import tempfile

import numpy as np

SCAN = struct.Struct('<qII7d')
POINT = np.dtype([('xyz', '<f4', 3), ('index', '<u4')])
TOPICS = ['/cloud_registered', '/Odometry_to_base_link', '/point_lio_enhance/lio_info',
          '/spatial_memory/pose']


def read_capture(source):
    stamps, widths, poses, rows = [], [], [], []
    total = 0
    digest = hashlib.sha256()
    with source.open('rb') as stream:
        def read(n):
            data = stream.read(n)
            if len(data) != n:
                raise ValueError('truncated capture')
            digest.update(data)
            return data

        line = stream.readline(4096)
        if not line.endswith(b'\n'):
            raise ValueError('missing or oversized capture header')
        digest.update(line)
        header = json.loads(line)
        session = header['session']
        box = np.asarray(header['box_m'], dtype=float)
        limit = header['max_points']
        pubs = header['publishers']
        if (header['format'] != 'G1ROI1' or header['frame'] != 'map'
                or not isinstance(session, str) or not session.isdecimal() or not 0 < int(session) < 2**64
                or box.shape != (6,) or not np.isfinite(box).all() or (box[:3] >= box[3:]).any()
                or type(limit) is not int or not 1 <= limit <= 400000
                or type(header['frames']) is not int or not 9 <= header['frames'] <= 1200
                or not 3 <= header['seconds'] <= 45 or [p['topic'] for p in pubs] != TOPICS):
            raise ValueError('invalid capture header')
        for p in pubs:
            gid = bytes.fromhex(p['gid'])
            writer = bytes.fromhex(p['message_writer'])
            if (len(gid) not in (16, 24) or not any(gid) or not p['node'] or not p['namespace']
                    or len(writer) != len(gid) or not any(writer)):
                raise ValueError('invalid source endpoint')
        if len({(p['namespace'], p['node']) for p in pubs[:3]}) != 1:
            raise ValueError('inconsistent LIO source')
        for _ in range(header['frames']):
            stamp, width, count, *pose = SCAN.unpack(read(SCAN.size))
            total += count
            if (stamp <= 0 or (stamps and not 0 < stamp-stamps[-1] <= 10**9)
                    or count > width or width > 90000 or total > limit or not np.isfinite(pose).all()
                    or abs(np.linalg.norm(pose[3:])-1) > .01):
                raise ValueError('invalid scan timing, dimensions or pose')
            points = np.frombuffer(read(count * POINT.itemsize), dtype=POINT)
            indices = points['index']
            xyz = points['xyz']
            if (count and (indices[-1] >= width or np.any(indices[:-1] >= indices[1:])
                           or not np.isfinite(xyz).all() or np.any(xyz < box[:3]) or np.any(xyz > box[3:]))):
                raise ValueError('invalid source rows or coordinates')
            stamps.append(stamp)
            widths.append(width)
            poses.append(pose)
            rows.append(points)
        if stream.read(1):
            raise ValueError('unexpected trailing capture data')
    packed = np.concatenate(rows)
    poses = np.asarray(poses, dtype='<f8')
    header['source_sha256'] = digest.hexdigest()
    return dict(xyz=packed['xyz'], scan_index=packed['index'], offsets=np.r_[0, np.cumsum([len(r) for r in rows])],
                stamp_ns=np.array(stamps, dtype='<i8'), base_xyz=poses[:, :3], quat_xyzw=poses[:, 3:],
                session=np.asarray(session), box_m=box, source_cloud_width=np.array(widths, dtype='<u4'),
                capture_metadata_json=np.asarray(json.dumps(header, separators=(',', ':'))))


def convert(source, destination):
    data = read_capture(source)
    # The new link appears only after NPZ writing and closing are complete. A previous result is immutable.
    with tempfile.NamedTemporaryFile(dir=destination.parent, prefix='.' + destination.name,
                                     delete=False) as work:
        temp = Path(work.name)
    try:
        with temp.open('wb') as stream:
            np.savez_compressed(stream, **data)
        os.link(temp, destination)
    finally:
        temp.unlink()
    print(f"{len(data['stamp_ns'])} frames, {len(data['xyz'])} points, session {data['session']}")


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('destination', type=Path)
    opts = parser.parse_args()
    convert(opts.source, opts.destination)
