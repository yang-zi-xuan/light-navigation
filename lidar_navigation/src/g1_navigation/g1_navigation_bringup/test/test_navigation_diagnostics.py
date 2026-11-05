import importlib.util
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

path = Path(__file__).resolve().parents[1] / 'scripts/navigation_diagnostics.py'
spec = importlib.util.spec_from_file_location('navigation_diagnostics', path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class DiagnosticLoggingTest(unittest.TestCase):
    def test_active_rate_and_idle_transition_heartbeat(self):
        schedule = module.SnapshotSchedule(1.0, 60.0)
        self.assertTrue(schedule.due(0, False))
        self.assertFalse(schedule.due(1, False))
        self.assertTrue(schedule.due(2, True))
        self.assertFalse(schedule.due(2.9, True))
        self.assertTrue(schedule.due(3, True))
        self.assertTrue(schedule.due(4, False))
        self.assertFalse(schedule.due(63, False))
        self.assertTrue(schedule.due(64, False))

    def test_rotation_is_bounded_in_utf8_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = module.BoundedJournal(directory, 1024, 3, 0)
            for i in range(80):
                self.assertEqual(writer.write(dict(i=i, reason='诊断' * 20)), 'written')
            writer.close()
            files = list(Path(directory).glob('*'))
            self.assertEqual(len(files), 3)
            self.assertLessEqual(sum(p.stat().st_size for p in files), 3072)
            for p in files:
                self.assertLess(p.stat().st_size, 1024)
                for line in p.read_text(encoding='utf-8').splitlines():
                    json.loads(line)

    def test_low_disk_space_does_not_write(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = module.BoundedJournal(directory, 1024, 3, 100)
            with patch.object(module.shutil, 'disk_usage', return_value=type('Usage', (), {'free': 99})()):
                self.assertEqual(writer.write(dict(x=1)), 'low_disk_space')
            writer.close()
            self.assertFalse(list(Path(directory).glob('*')))

    def test_oversized_record_does_not_break_file_cap(self):
        with tempfile.TemporaryDirectory() as directory:
            writer = module.BoundedJournal(directory, 1024, 3, 0)
            self.assertEqual(writer.write(dict(x='a' * 1100)), 'record_too_large')
            writer.close()
            self.assertFalse(list(Path(directory).glob('*')))

    def test_navigation_excludes_images_and_trajectories(self):
        output = module.navigation_summary(dict(status='stopped', reason='path_deviation',
                                                images='secret', trajectory_samples=list(range(100)),
                                                active_goal=dict(x=2, images='secret')))
        self.assertEqual(output['status'], 'stopped')
        self.assertEqual(output['active_goal'], dict(x=2))
        self.assertNotIn('images', output)
        self.assertNotIn('trajectory_samples', output)

    def test_nonfinite_numbers_remain_explicit_json_values(self):
        output = module.finite_json(dict(values=[float('nan'), float('inf'), 1]))
        self.assertEqual(output['values'], ['nan', 'inf', 1])
        json.dumps(output, allow_nan=False)

    def test_foxy_diagnostic_byte_level_is_serializable(self):
        output = module.finite_json(dict(level=b'\x02'))
        self.assertEqual(output, dict(level=2))
        json.dumps(output, allow_nan=False)

    def test_tracking_reason_and_limits_are_retained_between_snapshots(self):
        def message(state, reason):
            values = dict(state=state, reason=reason, max_speed_m_s='4.0', recovery_count='1')
            return SimpleNamespace(status=[SimpleNamespace(
                name='g1_lio_tracking', level=b'\x01', message=reason,
                values=[SimpleNamespace(key=k, value=v) for k, v in values.items()])])
        history = module.TrackingTransitions()
        for stamp, state, reason in [(1, 'Healthy', 'valid'), (2, 'Suspect', 'speed_exceeded'),
                                      (3, 'Recovering', 'reseed'), (4, 'Healthy', 'valid')]:
            entries = module.diagnostic_entries(message(state, reason), 'g1_lio_tracking')
            result = history.observe(stamp, entries)
        self.assertEqual([e['values']['state'] for e in result],
                         ['Healthy', 'Suspect', 'Recovering', 'Healthy'])
        self.assertEqual(result[1]['values']['reason'], 'speed_exceeded')
        self.assertEqual(result[1]['values']['max_speed_m_s'], '4.0')
        self.assertEqual(len(history.observe(5, entries)), 4)
        json.dumps(module.finite_json(dict(entries=entries, recent_transitions=result)))

    def test_tracking_transition_memory_is_bounded(self):
        history = module.TrackingTransitions()
        for index in range(30):
            result = history.observe(index, [dict(message='changed', values=dict(
                state='Suspect', reason=str(index)))])
        self.assertEqual(len(result), 8)
        self.assertEqual(result[0]['source_stamp_ns'], 22)


if __name__ == '__main__':
    unittest.main()
