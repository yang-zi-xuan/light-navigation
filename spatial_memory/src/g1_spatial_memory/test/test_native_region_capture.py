"""Checks on the portable reader, including exact source identity and failed publication."""
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from convert_region_capture import convert, read_capture, POINT, SCAN, TOPICS


def fixture():
    header = dict(format='G1ROI1', frame='map', session=str(2**63+7), box_m=[-1]*3+[1]*3,
                  frames=10, seconds=3, max_points=20, publishers=[])
    for i, topic in enumerate(TOPICS):
        header['publishers'].append(dict(topic=topic, node='lio' if i < 3 else 'memory',
                                         namespace='/', gid='0a'*24, message_writer='0b'*24))
    parts = [(json.dumps(header)+'\n').encode()]
    for i in range(10):
        count = i % 2
        parts.append(SCAN.pack(1796210010123456789+i*200000000, 777, count, 0,0,0,0,0,0,1))
        if count:
            row = np.array([(([.01*i, .4, -.2]), 700+i)], dtype=POINT)
            parts.append(row.tobytes())
    return b''.join(parts)


class NativeRegionReader(unittest.TestCase):
    def test_roundtrip_and_exclusive_output(self):
        with tempfile.TemporaryDirectory() as d:
            src = Path(d)/'session.roi'
            dst = Path(d)/'capture.npz'
            src.write_bytes(fixture())
            convert(src, dst)
            with np.load(dst, allow_pickle=False) as data:
                np.testing.assert_array_equal(data['scan_index'], [701,703,705,707,709])
                np.testing.assert_array_equal(data['offsets'], [0,0,1,1,2,2,3,3,4,4,5])
                np.testing.assert_array_equal(data['xyz'][:,0], np.array([.01,.03,.05,.07,.09],dtype='<f4'))
                self.assertEqual(str(data['session']), str(2**63+7))
            saved = dst.read_bytes()
            with self.assertRaises(FileExistsError):
                convert(src, dst)
            self.assertEqual(saved, dst.read_bytes())

    def test_malformed_files(self):
        original = fixture()
        header, rows = original.split(b'\n', 1)
        with tempfile.TemporaryDirectory() as d:
            src = Path(d)/'bad.roi'
            for content in (original[:-1], original+b'X', header+b'\n'+rows[:72]+rows,
                            original.replace(b'"format": "G1ROI1"', b'"format": "invalid"')):
                src.write_bytes(content)
                with self.subTest(length=len(content)), self.assertRaises(ValueError):
                    read_capture(src)

if __name__ == '__main__':
    unittest.main()
