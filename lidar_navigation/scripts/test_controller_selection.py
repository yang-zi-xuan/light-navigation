"""Controller selection uses a fake /proc and temporary files only."""
import importlib.util
import json
import os
from pathlib import Path
import tempfile
import unittest

spec = importlib.util.spec_from_file_location(
    'controller_selection', Path(__file__).with_name('controller_selection.py'))
selection = importlib.util.module_from_spec(spec)
spec.loader.exec_module(selection)


class ControllerSelectionTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='controller_selection_test_')
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name) / 'lidar_navigation'
        self.root.mkdir()
        self.proc = Path(self.temporary.name) / 'proc'
        self.proc.mkdir()

    def process(self, pid, argv, start_time=1000):
        entry = self.proc / str(pid)
        entry.mkdir()
        (entry / 'cmdline').write_bytes(b'\0'.join(item.encode() for item in argv) + b'\0')
        fields = ['S'] + ['0'] * 18 + [str(start_time)] + ['0'] * 10
        (entry / 'stat').write_text('{} (name with ) paren) {}\n'.format(pid, ' '.join(fields)))

    def test_only_a_custom_controller_with_real_motor_output_conflicts(self):
        self.process(10, ['/ws/hiking_deploy_g1/instinct_onboard/cpp/build/g1_four_policies', '--root', '/ws',
                          '--interface', 'eth0', '--nodryrun'])
        self.process(11, ['/ws/build/g1_four_policies', '--root', '/ws'])          # dry run: no motor output
        self.process(12, ['/usr/bin/python3', '/ws/scripts/g1_multi_policy.py', '--nodryrun'])
        self.process(13, ['grep', 'g1_four_policies', '--nodryrun'])                # a search for it is not it
        self.process(14, ['bash', '/ws/run_d435_cpp.sh', '--interface', 'eth0', '--nodryrun'])
        self.process(15, ['/ws/lib/navigation_bridge/navigation_bridge_sdk_node', '--sink', 'loco'])
        (self.proc / 'self').mkdir()
        self.assertEqual(selection.custom_controller_pids(self.proc, self_pid=0), [10, 12])
        self.assertEqual(selection.check('custom', self.proc), [])
        problems = selection.check('official', self.proc)
        self.assertEqual(len(problems), 1)
        self.assertIn('10,12', problems[0])
        self.assertIn('自研运控仍在运行', problems[0])

    def test_official_selection_passes_when_no_custom_controller_runs(self):
        self.process(11, ['/ws/build/g1_four_policies', '--root', '/ws'])
        self.assertEqual(selection.check('official', self.proc), [])

    def test_selection_is_tied_to_its_owner_process(self):
        self.process(77, ['/usr/bin/python3', 'g1_process_lifecycle.py', '--run-owned', '/ws'], start_time=4242)
        original = selection.process_start_time
        selection.process_start_time = lambda pid, proc=self.proc: original(pid, self.proc)
        self.addCleanup(setattr, selection, 'process_start_time', original)
        written = selection.write(self.root, 'official', 'dex3', True, owner_pid=77)
        self.assertEqual((written['controller'], written['end_effector'], written['actuate']),
                         ('official', 'dex3', True))
        self.assertEqual((written['owner_pid'], written['owner_start_time']), (77, 4242))
        stored = json.loads(selection.selection_path(self.root).read_text(encoding='utf-8'))
        self.assertEqual(stored, written)
        self.assertEqual(selection.read(self.root, self.proc), written)
        self.assertFalse(selection.selection_path(self.root).with_suffix('.json.tmp').exists())

        # The owner was killed and its PID reused by another process.
        (self.proc / '77' / 'stat').write_text('77 (other) ' + ' '.join(['S'] + ['0'] * 18 + ['9999'] + ['0'] * 10))
        self.assertIsNone(selection.read(self.root, self.proc), 'a reused PID kept an old selection alive')
        # The owner is gone altogether (reboot).
        for item in (self.proc / '77').iterdir():
            item.unlink()
        (self.proc / '77').rmdir()
        self.assertIsNone(selection.read(self.root, self.proc))

    def test_clear_respects_the_owner_and_missing_or_damaged_files(self):
        selection.clear(self.root)                       # nothing to remove
        self.assertIsNone(selection.read(self.root, self.proc))
        selection.write(self.root, 'custom', 'rubber_hand', True, owner_pid=os.getpid())
        selection.clear(self.root, owner_pid=os.getpid() + 1)
        self.assertTrue(selection.selection_path(self.root).exists(), 'another owner removed this selection')
        selection.clear(self.root, owner_pid=os.getpid())
        self.assertFalse(selection.selection_path(self.root).exists())
        selection.selection_path(self.root).write_text('{not json')
        self.assertIsNone(selection.read(self.root))
        selection.clear(self.root, owner_pid=os.getpid())
        self.assertTrue(selection.selection_path(self.root).exists())
        selection.clear(self.root)
        self.assertFalse(selection.selection_path(self.root).exists())

    def test_command_line_actions(self):
        root = ['--root', str(self.root)]
        self.assertEqual(selection.main(['write', *root, '--controller', 'official', '--end-effector', 'dex3']), 0)
        stored = json.loads(selection.selection_path(self.root).read_text(encoding='utf-8'))
        self.assertEqual((stored['controller'], stored['end_effector'], stored['owner_pid']),
                         ('official', 'dex3', os.getppid()))
        self.assertEqual(selection.main(['clear', *root]), 0)
        self.assertFalse(selection.selection_path(self.root).exists())
        with self.assertRaises(SystemExit):
            selection.main(['write', *root, '--controller', 'vendor'])

    def test_inspire_dfq_selection_is_preserved_without_changing_the_default(self):
        root = ['--root', str(self.root)]
        self.assertEqual(selection.main(['write', *root, '--controller', 'official',
                                        '--end-effector', 'inspire_dfq']), 0)
        self.assertEqual(selection.read(self.root)['end_effector'], 'inspire_dfq')
        self.assertEqual(selection.main(['write', *root]), 0)
        self.assertEqual(selection.read(self.root)['end_effector'], 'rubber_hand')


if __name__ == '__main__':
    unittest.main()
