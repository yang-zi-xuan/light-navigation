"""Offline policy/launch tests; fake files do not emulate kernel CPU scheduling."""

import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import select
import signal
import stat
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock


PROGRAM = Path(__file__).resolve().with_name('scheduler.py')
SPEC = importlib.util.spec_from_file_location('astra_cpu_scheduler_tested', PROGRAM)
scheduler = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(scheduler)


def config(**changes):
    values = {'version': 1, 'uid': os.getuid() or 1000, 'gid': os.getgid() or 1000}
    values.update(changes)
    return scheduler.parse_config(values)


def metrics(**changes):
    values = {'control_active': True, 'cpu_fraction': 0.9, 'control_wait_fraction': 0.01,
              'control_wait_delta_ns': 20_000_000, 'sample_seconds': 1.0}
    values.update(changes)
    return values


class FakeTree(unittest.TestCase):
    """A file fixture for parsing/error handling only, never a mounted cgroup."""

    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.directory = Path(self.temporary.name)
        self.proc = self.directory / 'proc'
        self.mount = self.directory / 'cpu'
        self.state = self.directory / 'state'
        for path in (self.proc, self.mount, self.state):
            path.mkdir()
        self.config = config(cgroup_mount=str(self.mount), state_dir=str(self.state))
        self.groups = scheduler.Groups(self.config, self.proc)
        self.proc.joinpath('mounts').write_text('none {} cgroup rw,cpu,cpuacct 0 0\n'.format(self.mount))
        self.proc.joinpath('stat').write_text('cpu 100 0 0 100 0 0 0 0 0 0\n')
        boot = self.proc / 'sys/kernel/random/boot_id'
        boot.parent.mkdir(parents=True)
        boot.write_text('fixture-boot\n')
        self.make_group(self.mount, 1024)
        self.make_group(self.groups.root, 1024)
        for role, shares in scheduler.NORMAL.items():
            self.make_group(self.groups.root / role, shares)

    def make_group(self, path, shares):
        path.mkdir(exist_ok=True)
        for name, value in {'cpu.shares': shares, 'cpu.cfs_quota_us': -1,
                            'cpu.cfs_period_us': 100000, 'cpuacct.usage': 0,
                            'cgroup.procs': '', 'tasks': ''}.items():
            (path / name).write_text(str(value) + '\n')

    def write_stat(self, directory, pid, start):
        # /proc stat field 22; process names may themselves contain ')'.
        (directory / 'stat').write_text('{} (test ) process) S {} {} 0\n'.format(pid, ' '.join(['0'] * 18), start))

    def make_process(self, pid, start=100, role='control', tids=()):
        directory = self.proc / str(pid)
        directory.mkdir(exist_ok=True)
        self.write_stat(directory, pid, start)
        (directory / 'cgroup').write_text('3:cpu,cpuacct:/{}/{}\n'.format(self.groups.name, role))
        (directory / 'comm').write_text('fixture-worker\n')
        (directory / 'status').write_text('Name:\tfixture-worker\nCpus_allowed_list:\t0-7\n')
        (directory / 'task').mkdir(exist_ok=True)
        for tid in tids:
            self.make_thread(pid, tid)
        return directory

    def make_thread(self, pid, tid, start=200, runtime=100_000_000, wait=20_000_000):
        directory = self.proc / str(pid) / 'task' / str(tid)
        directory.mkdir(parents=True, exist_ok=True)
        self.write_stat(directory, tid, start)
        (directory / 'schedstat').write_text('{} {} 10\n'.format(runtime, wait))
        return directory


class ConfigTests(unittest.TestCase):
    def test_invalid_configuration_rejected_before_launch(self):
        for changes in ({'uid': 0}, {'version': True}, {'interval_seconds': 0.01},
                        {'interval_seconds': float('nan')}, {'enter_samples': True},
                        {'pressure_cpu_fraction': 0.6, 'recovery_cpu_fraction': 0.7},
                        {'state_dir': '/run/../tmp'}, {'unknown': 1}):
            with self.subTest(changes=changes), self.assertRaises(scheduler.SchedulerError):
                config(**changes)

    def test_missing_file_is_distinct_from_untrusted_file(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'config.json'
            self.assertIsNone(scheduler.load_config(path))
            path.write_text('{}')
            info = SimpleNamespace(st_mode=stat.S_IFREG | 0o644, st_uid=1000)
            with mock.patch.object(Path, 'lstat', return_value=info):
                with self.assertRaises(scheduler.SchedulerError):
                    scheduler.load_config(path)

    def test_symlink_configuration_is_not_treated_as_uninstalled(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'config.json'
            path.symlink_to(Path(directory) / 'missing')
            with self.assertRaises(scheduler.SchedulerError):
                scheduler.load_config(path)


class PolicyTests(unittest.TestCase):
    def enter_pressure(self, policy):
        self.assertFalse(policy.update(metrics(), 10))
        self.assertFalse(policy.update(metrics(), 11))
        self.assertTrue(policy.update(metrics(), 12))
        self.assertEqual(policy.profile, 'pressure')

    def test_pressure_requires_sustained_samples_and_initial_dwell(self):
        policy = scheduler.Policy(config(), 0)
        for now in (1, 2, 3, 9):
            self.assertFalse(policy.update(metrics(), now))
            self.assertEqual(policy.profile, 'normal')
        self.assertTrue(policy.update(metrics(), 10))
        self.assertEqual(policy.profile, 'pressure')

    def test_transient_pressure_does_not_accumulate_across_healthy_samples(self):
        policy = scheduler.Policy(config(), 0)
        for now, cpu in ((10, 0.9), (11, 0.9), (12, 0.7), (13, 0.9), (14, 0.9)):
            self.assertFalse(policy.update(metrics(cpu_fraction=cpu), now))
        self.assertTrue(policy.update(metrics(), 15))

    def test_recovery_requires_ten_samples_and_dwell(self):
        policy = scheduler.Policy(config(), 0)
        self.enter_pressure(policy)
        healthy = metrics(cpu_fraction=0.4)
        for now in range(13, 22):
            self.assertFalse(policy.update(healthy, now))
        self.assertTrue(policy.update(healthy, 22))
        self.assertEqual(policy.profile, 'normal')

    def test_midband_and_missing_wait_measurement_do_not_claim_recovery(self):
        policy = scheduler.Policy(config(), 0)
        self.enter_pressure(policy)
        for now in range(13, 30):
            self.assertFalse(policy.update(metrics(cpu_fraction=0.7), now))
        for now in range(30, 50):
            self.assertFalse(policy.update(metrics(cpu_fraction=0.2, control_wait_fraction=None), now))
        self.assertEqual(policy.profile, 'pressure')

    def test_control_exit_restores_normal_without_waiting_for_dwell(self):
        policy = scheduler.Policy(config(), 0)
        self.enter_pressure(policy)
        self.assertTrue(policy.update(metrics(control_active=False), 12.1))
        for now in range(13, 30):
            self.assertFalse(policy.update(metrics(control_active=False), now))
        self.assertEqual(policy.profile, 'normal')

    def test_tiny_wait_time_is_not_pressure_despite_large_ratio(self):
        policy = scheduler.Policy(config(), 0)
        small = metrics(cpu_fraction=0.2, control_wait_fraction=0.9, control_wait_delta_ns=500_000)
        for now in range(10, 20):
            self.assertFalse(policy.update(small, now))
        substantive = metrics(cpu_fraction=0.2, control_wait_fraction=0.4,
                              control_wait_delta_ns=50_000_000, sample_seconds=2.0)
        for now in (20, 21):
            self.assertFalse(policy.update(substantive, now))
        self.assertTrue(policy.update(substantive, 22))


class FallbackTests(FakeTree):
    def test_background_lowers_priority_of_current_process_or_parent(self):
        for pid, parent in ((os.getpid(), False), (os.getppid(), True)):
            self.make_process(pid)
            with self.subTest(parent=parent), \
                    mock.patch.object(scheduler.os, 'getpriority', side_effect=[0, 8]) as get, \
                    mock.patch.object(scheduler.os, 'setpriority') as set_priority:
                self.assertEqual(scheduler.apply_nice_fallback('background', pid, parent, self.proc), 8)
            set_priority.assert_called_once_with(os.PRIO_PROCESS, pid, 8)
            self.assertEqual(get.call_args_list, [mock.call(os.PRIO_PROCESS, pid)] * 2)

    def test_unrestricted_fallback_roles_do_not_raise_priority(self):
        pid = os.getpid()
        self.make_process(pid)
        for role, inherited in (('background', 12), ('control', -5), ('control', 8), ('critical-sensors', 8),
                                ('navigation', 0), ('phone', 0), ('realtime-audio', 0), ('realtime-video', 8)):
            with self.subTest(role=role), \
                    mock.patch.object(scheduler.os, 'getpriority', return_value=inherited), \
                    mock.patch.object(scheduler.os, 'setpriority') as set_priority:
                self.assertEqual(scheduler.apply_nice_fallback(role, pid, proc_root=self.proc), inherited)
            set_priority.assert_not_called()

    def test_wrong_targets_are_rejected_before_any_priority_operation(self):
        pid = os.getpid()
        self.make_process(pid)
        with mock.patch.object(scheduler.os, 'getpriority') as get, \
                mock.patch.object(scheduler.os, 'setpriority') as set_priority:
            with self.assertRaises(scheduler.SchedulerError):
                scheduler.apply_nice_fallback('background', pid + 123456, proc_root=self.proc)
            with self.assertRaises(scheduler.SchedulerError):
                scheduler.apply_nice_fallback('background', pid, parent=True, proc_root=self.proc)
            with mock.patch.object(scheduler.os, 'getuid', return_value=os.getuid() + 1):
                with self.assertRaises(scheduler.SchedulerError):
                    scheduler.apply_nice_fallback('background', pid, proc_root=self.proc)
        get.assert_not_called()
        set_priority.assert_not_called()

    def test_nice_adjustment_requires_successful_readback(self):
        pid = os.getpid()
        self.make_process(pid)
        with mock.patch.object(scheduler.os, 'getpriority', return_value=0), \
                mock.patch.object(scheduler.os, 'setpriority'):
            with self.assertRaisesRegex(scheduler.SchedulerError, '回读'):
                scheduler.apply_nice_fallback('background', pid, proc_root=self.proc)


class GroupTests(FakeTree):
    def test_requires_both_v1_cpu_controllers(self):
        self.groups.validate()
        for filesystem, options in (('cgroup2', 'rw,cpu,cpuacct'), ('cgroup', 'rw,cpu')):
            self.proc.joinpath('mounts').write_text('none {} {} {} 0 0\n'.format(self.mount, filesystem, options))
            with self.subTest(filesystem=filesystem, options=options), self.assertRaises(scheduler.SchedulerError):
                self.groups.validate()

    def test_quota_and_unexpected_shares_prevent_enrollment(self):
        for path, value in ((self.groups.root / 'cpu.cfs_quota_us', 10000),
                            (self.groups.root / 'control/cpu.cfs_quota_us', 10000),
                            (self.groups.root / 'phone/cpu.shares', 1)):
            original = path.read_text()
            path.write_text(str(value))
            with self.subTest(path=path), self.assertRaises(scheduler.SchedulerError):
                self.groups.validate()
            path.write_text(original)

    def test_unwritable_delegated_file_prevents_enrollment(self):
        with mock.patch.object(scheduler.os, 'access', return_value=False):
            with self.assertRaises(scheduler.SchedulerError):
                self.groups.validate()

    def test_prepare_delegates_processes_and_shares_plus_background_log_threads(self):
        with mock.patch.object(scheduler.os, 'geteuid', return_value=0), mock.patch.object(scheduler.os, 'chown') as chown:
            self.groups.prepare()
        delegated = [Path(call.args[0]).name for call in chown.call_args_list
                     if call.args[1] == self.config['uid']]
        self.assertEqual(delegated.count('cpu.shares'), len(scheduler.NORMAL))
        self.assertEqual(delegated.count('cgroup.procs'), len(scheduler.NORMAL))
        user_paths = [Path(call.args[0]) for call in chown.call_args_list if call.args[1] == self.config['uid']]
        self.assertEqual([path for path in user_paths if path.name == 'tasks'], [self.groups.root / 'background/tasks'])
        self.assertEqual(set(delegated), {'cpu.shares', 'cgroup.procs', 'tasks'})

    def test_profile_preserves_sensor_and_control_weights_and_unlimited_quotas(self):
        normal = {'control': 8192, 'localization': 4096, 'critical-sensors': 4096, 'realtime-audio': 4096,
                  'navigation': 2048, 'phone': 2048, 'realtime-video': 1024, 'background': 512}
        self.assertEqual(scheduler.NORMAL, normal)
        self.groups.set_profile('pressure')
        for role, shares in dict(normal, background=128).items():
            self.assertEqual(scheduler.read_int(self.groups.root / role / 'cpu.shares'), shares)
            self.assertEqual(scheduler.read_int(self.groups.root / role / 'cpu.cfs_quota_us'), -1)
        self.groups.set_profile('normal')
        for role, shares in normal.items():
            self.assertEqual(scheduler.read_int(self.groups.root / role / 'cpu.shares'), shares)

    def test_profile_write_is_verified(self):
        with mock.patch.object(scheduler, 'write_int'):
            with self.assertRaises(scheduler.SchedulerError):
                self.groups.set_profile('pressure')

    def test_join_accepts_only_self_or_direct_parent_and_matching_user(self):
        pid = os.getpid()
        self.make_process(pid)
        self.make_process(os.getppid())
        self.groups.join('control', pid)
        self.groups.join('control', os.getppid(), parent=True)
        with self.assertRaises(scheduler.SchedulerError):
            self.groups.join('control', pid + 123456)
        with self.assertRaises(scheduler.SchedulerError):
            self.groups.join('control', pid, parent=True)
        with mock.patch.object(scheduler.os, 'getuid', return_value=self.config['uid'] + 1):
            with self.assertRaises(scheduler.SchedulerError):
                self.groups.join('control', pid)

    def test_join_must_read_back_new_membership(self):
        pid = os.getpid()
        process = self.make_process(pid, role='phone')
        with self.assertRaisesRegex(scheduler.SchedulerError, '回读'):
            self.groups.join('control', pid)
        self.assertEqual(scheduler.read_int(self.groups.root / 'control/cgroup.procs'), pid)
        original_write = scheduler.write_int

        def emulate_attach(path, value):
            original_write(path, value)
            process.joinpath('cgroup').write_text('3:cpu,cpuacct:/{}/control\n'.format(self.groups.name))

        with mock.patch.object(scheduler, 'write_int', side_effect=emulate_attach):
            self.groups.join('control', pid)
        self.assertEqual(scheduler.cpu_membership(pid, self.proc), '/' + self.groups.name + '/control')

    def test_status_shows_actual_membership_and_affinity_and_tolerates_exit(self):
        self.make_process(50)
        (self.groups.root / 'control/cgroup.procs').write_text('50\n51\n')
        details = self.groups.details()['control']
        self.assertEqual(len(details['members']), 1)
        self.assertEqual(details['members'][0]['pid'], 50)
        self.assertEqual(details['members'][0]['cpus_allowed_list'], '0-7')
        self.assertEqual(details['quota_us'], -1)
        self.assertNotIn('cmdline', details['members'][0])


class SamplerTests(FakeTree):
    def setUp(self):
        super().setUp()
        self.make_process(70, tids=(71,))
        (self.groups.root / 'control/cgroup.procs').write_text('70\n')
        self.sampler = scheduler.Sampler(self.groups)

    def sample(self, now):
        with mock.patch.object(scheduler.time, 'monotonic', return_value=now):
            return self.sampler.sample()

    def test_elapsed_interval_and_cumulative_wait_are_reported_without_robot_age_claim(self):
        initial = self.sample(100)
        self.assertIsNone(initial['sample_seconds'])
        self.assertIsNone(initial['control_wait_fraction'])
        self.proc.joinpath('stat').write_text('cpu 175 0 0 125 0 0 0 0 0 0\n')
        self.make_thread(70, 71, runtime=200_000_000, wait=40_000_000)
        measured = self.sample(102.5)
        self.assertEqual(measured['sample_seconds'], 2.5)
        self.assertEqual(measured['cpu_fraction'], 0.75)
        self.assertEqual(measured['control_wait_delta_ns'], 20_000_000)
        self.assertAlmostEqual(measured['control_wait_fraction'], 1 / 6)
        self.assertFalse(measured['robot_freshness_telemetry_available'])

    def test_busy_fraction_per_core_and_system_excludes_guest_and_idle_io_wait(self):
        stat_file = self.proc / 'stat'
        stat_file.write_text('cpu 100 0 0 100 15 0 0 0 2 0\n'
                             'cpu0 60 0 0 40 10 0 0 0 1 0\n'
                             'cpu3 40 0 0 60 5 0 0 0 1 0\n'
                             'intr 123 456\n')
        self.assertEqual(self.sample(100)['per_core_cpu_fraction'], {'cpu0': None, 'cpu3': None})
        stat_file.write_text('cpu 150 0 0 120 25 0 0 0 102 0\n'
                             'cpu0 90 0 0 60 20 0 0 0 101 0\n'
                             'cpu3 60 0 0 60 5 0 0 0 1 0\n')
        measured = self.sample(101)
        self.assertEqual(measured['cpu_fraction'], 0.625)
        self.assertEqual(measured['per_core_cpu_fraction'], {'cpu0': 0.5, 'cpu3': 1.0})

    def test_resets_and_new_or_missing_cores_do_not_produce_false_fractions(self):
        stat_file = self.proc / 'stat'
        stat_file.write_text('cpu 100 0 0 100 0 0 0 0\n'
                             'cpu0 40 0 0 40 0 0 0 0\n'
                             'cpu1 30 0 0 30 0 0 0 0\n'
                             'cpu2 30 0 0 30 0 0 0 0\n')
        self.sample(100)
        reset = ('cpu 99 0 0 110 0 0 0 0\n'
                 'cpu0 38 0 0 44 0 0 0 0\n'
                 'cpu1 30 0 0 30 0 0 0 0\n'
                 'cpu3 31 0 0 36 0 0 0 0\n')
        stat_file.write_text(reset)
        measured = self.sample(101)
        self.assertIsNone(measured['cpu_fraction'])
        self.assertEqual(measured['per_core_cpu_fraction'], {'cpu0': None, 'cpu1': None, 'cpu3': None})
        stat_file.write_text('cpu 104 0 0 115 0 0 0 0\n'
                             'cpu0 43 0 0 49 0 0 0 0\n'
                             'cpu1 30 0 0 30 0 0 0 0\n'
                             'cpu3 31 0 0 36 0 0 0 0\n')
        recovered = self.sample(102)
        self.assertEqual(recovered['cpu_fraction'], 0.5)
        self.assertEqual(recovered['per_core_cpu_fraction'], {'cpu0': 0.5, 'cpu1': None, 'cpu3': None})

    def test_read_only_sample_reports_measured_duration_and_busy_fraction(self):
        def update_counts(_seconds):
            self.proc.joinpath('stat').write_text('cpu 160 0 0 140 0 0 0 0\n')

        with mock.patch.object(scheduler.time, 'sleep', side_effect=update_counts) as sleep, \
                mock.patch.object(scheduler.time, 'monotonic', side_effect=[10.0, 10.4]):
            sample = scheduler.sample_cpu_usage(0.3, self.proc)
        sleep.assert_called_once_with(0.3)
        self.assertAlmostEqual(sample['sample_seconds'], 0.4)
        self.assertEqual(sample['cpu_fraction'], 0.6)

    def test_reused_tid_is_not_a_continuation_of_previous_thread(self):
        self.sample(100)
        self.make_thread(70, 71, start=201, runtime=900_000_000, wait=800_000_000)
        measured = self.sample(101)
        self.assertEqual(measured['control_threads_observed'], 0)
        self.assertIsNone(measured['control_wait_fraction'])
        self.assertEqual(measured['control_wait_delta_ns'], 0)

    def test_reused_pid_is_not_a_continuation_of_previous_process(self):
        self.sample(100)
        self.make_process(70, start=101)
        self.make_thread(70, 71, runtime=900_000_000, wait=800_000_000)
        self.assertEqual(self.sample(101)['control_threads_observed'], 0)

    def test_missing_thread_measurement_is_not_reported_as_healthy(self):
        self.sample(100)
        (self.proc / '70/task/71/schedstat').unlink()
        measured = self.sample(101)
        self.assertTrue(measured['control_active'])
        self.assertIsNone(measured['control_wait_fraction'])


class DaemonTests(FakeTree):
    def test_freshness_rejects_old_boot_reused_pid_and_stopped_daemon(self):
        self.make_process(80, start=987)
        state = {'daemon_pid': 80, 'daemon_start_ticks': '987', 'boot_id': 'fixture-boot',
                 'updated_monotonic': 100, 'running': True}

        def check(changes, now=102):
            self.state.joinpath('status.json').write_text(json.dumps(dict(state, **changes)))
            with mock.patch.object(scheduler.time, 'monotonic', return_value=now):
                return scheduler.daemon_state(self.config, self.proc)['fresh']

        self.assertTrue(check({}))
        for changes in ({'boot_id': 'previous-boot'}, {'daemon_start_ticks': '986'}, {'running': False}):
            with self.subTest(changes=changes):
                self.assertFalse(check(changes))
        self.assertFalse(check({}, now=110))
        self.assertFalse(check({}, now=99))
        self.state.joinpath('status.json').write_text('{broken')
        self.assertFalse(scheduler.daemon_state(self.config, self.proc)['fresh'])

    def test_sampler_failure_restores_normal_profile_and_marks_state_stopped(self):
        fake_groups = mock.Mock()
        fake_policy = mock.Mock(profile='pressure')
        fake_policy.update.return_value = True
        fake_sampler = mock.Mock()
        fake_sampler.sample.side_effect = [metrics(), RuntimeError('sample failed')]
        with contextlib.ExitStack() as stack:
            stack.enter_context(mock.patch.object(scheduler, 'Groups', return_value=fake_groups))
            stack.enter_context(mock.patch.object(scheduler, 'Policy', return_value=fake_policy))
            stack.enter_context(mock.patch.object(scheduler, 'Sampler', return_value=fake_sampler))
            stack.enter_context(mock.patch.object(scheduler.signal, 'signal'))
            stack.enter_context(mock.patch.object(scheduler.time, 'sleep'))
            stack.enter_context(mock.patch.object(scheduler, 'process_start', return_value='100'))
            stack.enter_context(mock.patch.object(scheduler, 'boot_id', return_value='fixture-boot'))
            stack.enter_context(mock.patch.object(scheduler, 'emit'))
            save = stack.enter_context(mock.patch.object(scheduler, 'save_state'))
            with self.assertRaisesRegex(RuntimeError, 'sample failed'):
                scheduler._run_daemon_locked(self.config)
        fake_groups.join.assert_called_once_with('background', os.getpid())
        self.assertIn(mock.call('pressure'), fake_groups.set_profile.call_args_list)
        self.assertEqual(fake_groups.set_profile.call_args_list[-1], mock.call('normal'))
        self.assertFalse(save.call_args.args[1]['running'])
        self.assertEqual(save.call_args.args[1]['profile'], 'normal')

    def test_status_does_not_claim_ready_when_installed_groups_are_missing(self):
        with mock.patch.object(scheduler, 'Groups', return_value=self.groups):
            (self.groups.root / 'phone/cpu.shares').unlink()
            result = scheduler.snapshot(self.config)
        self.assertTrue(result['installed'])
        self.assertEqual(result['policy'], 'cgroup_v1')
        self.assertFalse(result['enrollment_ready'])
        self.assertFalse(result['daemon_fresh'])

    def test_signal_shutdown_does_not_hide_failure_to_restore_weights(self):
        fake_groups = mock.Mock()
        fake_groups.set_profile.side_effect = [None, None, OSError('restore denied')]
        handlers = {}

        def sample_and_stop():
            handlers[signal.SIGTERM](signal.SIGTERM, None)
            return metrics()

        fake_sampler = mock.Mock()
        fake_sampler.sample.side_effect = sample_and_stop
        with contextlib.ExitStack() as stack:
            stack.enter_context(mock.patch.object(scheduler, 'Groups', return_value=fake_groups))
            stack.enter_context(mock.patch.object(scheduler, 'Sampler', return_value=fake_sampler))
            stack.enter_context(mock.patch.object(scheduler.signal, 'signal', side_effect=lambda number, handler: handlers.update({number: handler})))
            stack.enter_context(mock.patch.object(scheduler.time, 'sleep'))
            stack.enter_context(mock.patch.object(scheduler, 'process_start', return_value='100'))
            stack.enter_context(mock.patch.object(scheduler, 'boot_id', return_value='fixture-boot'))
            stack.enter_context(mock.patch.object(scheduler, 'emit'))
            stack.enter_context(mock.patch.object(scheduler, 'save_state'))
            with self.assertRaises(scheduler.SchedulerError):
                scheduler._run_daemon_locked(self.config)
        self.assertEqual(fake_groups.set_profile.call_args_list[-1], mock.call('normal'))

    def test_second_daemon_cannot_adjust_weights_concurrently(self):
        with mock.patch.object(scheduler.fcntl, 'flock', side_effect=BlockingIOError), \
                mock.patch.object(scheduler, '_run_daemon_locked') as worker:
            with self.assertRaises(scheduler.SchedulerError):
                scheduler.run_daemon(self.config)
        worker.assert_not_called()


class CommandTests(unittest.TestCase):
    def test_join_radar_uses_localization_group(self):
        parent = os.getppid()
        with mock.patch.object(scheduler, 'load_config', return_value=None), \
                mock.patch.object(scheduler, 'enroll') as enroll:
            self.assertEqual(scheduler.main(['join', 'radar', '--pid', str(parent)]), 0)
        enroll.assert_called_once_with(None, 'localization', parent, parent=True)

    def test_run_radar_uses_localization_group_and_preserves_arguments(self):
        command = ['harmless-command', '--flag']
        with mock.patch.object(scheduler, 'load_config', return_value=None), \
                mock.patch.object(scheduler, 'enroll') as enroll, \
                mock.patch.object(scheduler.os, 'execvp') as execute:
            self.assertEqual(scheduler.main(['run', 'radar', '--', *command]), 0)
        enroll.assert_called_once_with(None, 'localization', os.getpid())
        execute.assert_called_once_with(command[0], command)

    def test_status_with_no_admin_reports_fallback_and_optional_cpu_sample(self):
        output = io.StringIO()
        sample = {'sample_seconds': 0.4, 'cpu_fraction': 0.5, 'per_core_cpu_fraction': {'cpu0': 0.5}}
        with mock.patch.object(scheduler, 'load_config', return_value=None), \
                mock.patch.object(scheduler, 'sample_cpu_usage', return_value=sample) as measure, \
                contextlib.redirect_stdout(output):
            self.assertEqual(scheduler.main(['status', '--json', '--sample-seconds', '0.4']), 0)
        result = json.loads(output.getvalue())
        self.assertFalse(result['installed'])
        self.assertFalse(result['enrollment_ready'])
        self.assertFalse(result['daemon_fresh'])
        self.assertEqual(result['policy'], 'nice_fallback')
        self.assertEqual(result['nice_minimums'], {'control': 0, 'localization': 0, 'critical-sensors': 0,
                                                 'navigation': 0, 'phone': 0, 'realtime-audio': 0,
                                                 'realtime-video': 4, 'background': 8})
        self.assertEqual(result['cpu_sample'], sample)
        measure.assert_called_once_with(0.4)

    def test_invalid_status_sampling_intervals_are_rejected_before_sampling(self):
        with mock.patch.object(scheduler, 'sample_cpu_usage') as measure, \
                contextlib.redirect_stderr(io.StringIO()):
            for interval in ('0.1', '10.1', 'inf', 'nan'):
                with self.subTest(interval=interval), self.assertRaises(SystemExit) as error:
                    scheduler.main(['status', '--sample-seconds', interval])
                self.assertEqual(error.exception.code, 2)
        measure.assert_not_called()

    def test_invalid_installed_groups_prevent_exec(self):
        with mock.patch.object(scheduler, 'load_config', return_value=config()), \
                mock.patch.object(scheduler.Groups, 'join', side_effect=scheduler.SchedulerError('groups unavailable')), \
                mock.patch.object(scheduler.os, 'execvp') as execute, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(scheduler.main(['run', 'phone', '--', 'harmless-command']), 1)
            execute.assert_not_called()

    def test_invalid_installed_configuration_prevents_exec(self):
        with mock.patch.object(scheduler, 'load_config', side_effect=scheduler.SchedulerError('untrusted config')), \
                mock.patch.object(scheduler.os, 'execvp') as execute, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(scheduler.main(['run', 'phone', '--', 'harmless-command']), 1)
            execute.assert_not_called()

    def test_missing_config_warns_and_exec_preserves_pid_arguments_environment_and_fd(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / 'inherited-fd'
            fd = os.open(str(output), os.O_CREAT | os.O_WRONLY, 0o600)
            self.addCleanup(os.close, fd)
            script = ('import json,os,sys; os.write(int(sys.argv[1]),b"fd survived"); '
                      'print(json.dumps({"pid":os.getpid(),"argument":sys.argv[2],'
                      '"environment":os.environ["ASTRA_TEST_MARKER"]}))')
            command = [sys.executable, str(PROGRAM), '--config', str(Path(directory) / 'absent.json'),
                       'run', 'phone', '--', sys.executable, '-c', script, str(fd), 'literal space --argument']
            process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                                       pass_fds=(fd,), env=dict(os.environ, ASTRA_TEST_MARKER='preserved'))
            try:
                stdout, stderr = process.communicate(timeout=5)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()
            self.assertEqual(process.returncode, 0, stderr)
            self.assertIn('未启用', stderr)
            observed = json.loads(stdout)
            self.assertEqual(observed['pid'], process.pid)
            self.assertEqual(observed['argument'], 'literal space --argument')
            self.assertEqual(observed['environment'], 'preserved')
            self.assertEqual(output.read_bytes(), b'fd survived')

    def test_exec_target_receives_signal_directly(self):
        with tempfile.TemporaryDirectory() as directory:
            script = ('import os,signal,sys; signal.signal(signal.SIGTERM, lambda s,f: sys.exit(73)); '
                      'print(os.getpid(),flush=True); signal.pause()')
            process = subprocess.Popen(
                [sys.executable, str(PROGRAM), '--config', str(Path(directory) / 'absent.json'),
                 'run', 'phone', '--', sys.executable, '-c', script],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                self.assertTrue(select.select([process.stdout], [], [], 5)[0], 'exec target did not become ready')
                self.assertEqual(int(process.stdout.readline()), process.pid)
                process.send_signal(signal.SIGTERM)
                _, stderr = process.communicate(timeout=5)
                self.assertEqual(process.returncode, 73, stderr)
            finally:
                if process.poll() is None:
                    process.kill()
                    process.communicate()

    def test_no_admin_background_exec_sets_nice_only_for_its_child(self):
        inherited = os.getpriority(os.PRIO_PROCESS, 0)
        with tempfile.TemporaryDirectory() as directory:
            command = [sys.executable, str(PROGRAM), '--config', str(Path(directory) / 'absent.json'),
                       'run', 'background', '--', sys.executable, '-c',
                       'import os; print(os.getpriority(os.PRIO_PROCESS, 0))']
            result = subprocess.run(command, capture_output=True, text=True, timeout=5, check=True)
        self.assertEqual(int(result.stdout), max(8, inherited))
        self.assertEqual(os.getpriority(os.PRIO_PROCESS, 0), inherited)

    def test_join_cli_rejects_unrelated_pid_even_when_uninstalled(self):
        with mock.patch.object(scheduler, 'load_config', return_value=None), \
                mock.patch.object(scheduler, 'enroll') as enroll, contextlib.redirect_stderr(io.StringIO()):
            self.assertEqual(scheduler.main(['join', 'phone', '--pid', str(os.getppid() + 123456)]), 1)
            enroll.assert_not_called()


if __name__ == '__main__':
    unittest.main()
