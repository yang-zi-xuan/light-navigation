import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from audit_static_repeatability import audit


class FrameEvidenceTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.root = Path(self.directory.name)
        rng = np.random.default_rng(234)
        yz = rng.uniform(-.1, .1, (1600, 2))
        self.samples = np.tile(np.column_stack((np.ones(len(yz)), yz)), (12, 1))

    def recording(self, start, session=None):
        path = self.root / f'{start}.npz'
        fields = {} if session is None else dict(session=session)
        np.savez(path, stamp_ns=start+np.arange(12), xyz=self.samples,
                 offsets=np.arange(13)*1600, **fields)
        return path

    def test_identical_geometry_in_other_session_cannot_validate_precision(self):
        first, second = self.recording(100, '1'), self.recording(200, '2')
        with self.assertRaisesRegex(ValueError, 'shared map session'):
            audit(first, second, None, None)
        valid = audit(first, self.recording(300, '1'), None, None)
        self.assertEqual(valid['comparison_basis'], 'recorded_session_match')
        self.assertGreater(valid['counts']['measured'], 0)
        self.assertEqual(valid['abs_normal_offset_mm'][-1], 0)

    def test_legacy_reports_require_hash_and_match_known_session_and_publisher(self):
        first, second = self.recording(100), self.recording(200)
        with self.assertRaisesRegex(ValueError, 'shared map session'):
            audit(first, second, None, None)
        def metadata(path, gid, session=None, sha=None):
            report = dict(sources={'/cloud_registered': ['lio', gid]},
                          sha256=sha or hashlib.sha256(path.read_bytes()).hexdigest())
            if session is not None:
                report['body_series'] = [dict(frame='map', status='ok', pose_ns=path.stem, session=session)]
            path.with_suffix('.json').write_text(json.dumps(report))
        metadata(first, 'ab'*16, session='1')
        metadata(second, 'ab'*16, session='2')
        with self.assertRaisesRegex(ValueError, 'shared map session'):
            audit(first, second, None, None)
        metadata(second, 'cd'*16)
        with self.assertRaisesRegex(ValueError, 'shared map session'):
            audit(first, second, None, None)
        metadata(second, 'ab'*16, sha='0'*64)
        with self.assertRaisesRegex(ValueError, 'metadata'):
            audit(first, second, None, None)
        metadata(second, 'ab'*16)
        self.assertEqual(audit(first, second, None, None)['comparison_basis'], 'publisher_match_only')


if __name__ == '__main__':
    unittest.main()
