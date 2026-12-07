"""Deployment checks in temporary directories; no root or real systemctl calls."""

import contextlib
import importlib.util
import io
import json
import os
from pathlib import Path
import stat
import tempfile
from types import SimpleNamespace
import unittest
from unittest import mock


MODULE_PATH = Path(__file__).with_name('install.py')
SPEC = importlib.util.spec_from_file_location('astra_cpu_install', MODULE_PATH)
installer = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(installer)


def account(uid=1000, gid=1000, name='unitree'):
    return SimpleNamespace(pw_uid=uid, pw_gid=gid, pw_name=name)


class InstallTests(unittest.TestCase):
    def test_units_use_system_copy_and_only_supervisor_is_unprivileged(self):
        config, units = installer.render(account())
        self.assertEqual(config['uid'], 1000)
        self.assertEqual(config['gid'], 1000)
        for body in units.values():
            self.assertIn('/usr/local/lib/astra-cpu-scheduler/scheduler.py', body)
            self.assertNotIn('/home/', body)
            self.assertNotIn(str(MODULE_PATH.parent), body)
            self.assertNotIn('CPUQuota=', body)
            self.assertNotIn('CPUAffinity=', body)
            self.assertNotIn('ProtectControlGroups=yes', body)
        self.assertIn('User=1000\n', units[installer.SERVICE])
        self.assertIn('Group=1000\n', units[installer.SERVICE])
        self.assertIn('Requires=' + installer.PREPARE, units[installer.SERVICE])
        self.assertNotIn('User=', units[installer.PREPARE])

    def test_root_and_invalid_service_user_are_rejected(self):
        for entry in (account(uid=0, name='root'), account(name='unitree\nExecStart=/bin/false')):
            with self.subTest(account=entry), self.assertRaises(ValueError):
                installer.render(entry)

    def test_atomic_write_sets_readable_non_writable_permissions(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'scheduler.py'
            target.write_text('old')
            target.chmod(0o666)
            installer.atomic_write(target, b'new\n')
            self.assertEqual(target.read_bytes(), b'new\n')
            self.assertEqual(stat.S_IMODE(target.stat().st_mode), 0o644)
            self.assertEqual(list(Path(directory).iterdir()), [target])

    def test_atomic_write_rejects_symlink_without_changing_target(self):
        with tempfile.TemporaryDirectory() as directory:
            original = Path(directory) / 'original'
            original.write_text('keep')
            link = Path(directory) / 'config.json'
            link.symlink_to(original)
            with self.assertRaises(RuntimeError):
                installer.atomic_write(link, b'replaced')
            self.assertEqual(original.read_text(), 'keep')
            self.assertTrue(link.is_symlink())

    def test_failed_replacement_preserves_original_and_removes_tempfile(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'config.json'
            target.write_text('keep')
            with mock.patch.object(installer.os, 'replace', side_effect=PermissionError('simulated failure')):
                with self.assertRaises(PermissionError):
                    installer.atomic_write(target, b'new')
            self.assertEqual(target.read_text(), 'keep')
            self.assertEqual(list(Path(directory).iterdir()), [target])

    def test_unprivileged_install_stops_before_writes_or_service_commands(self):
        with mock.patch.object(installer.os, 'geteuid', return_value=1000), \
                mock.patch.object(installer, 'atomic_write') as write, \
                mock.patch.object(installer.subprocess, 'run') as run:
            with self.assertRaisesRegex(RuntimeError, '管理员权限'):
                installer.install(MODULE_PATH, {}, {})
            write.assert_not_called()
            run.assert_not_called()

    def test_install_touches_only_scheduler_services_and_system_copy(self):
        """Mock privilege checks/commands, but exercise actual copied files/modes."""
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            library = root / 'lib'
            units_dir = root / 'units'
            config_path = root / 'config.json'
            source = root / 'source.py'
            source.write_text('print("scheduler copy")\n')
            for path in (library, units_dir):
                path.mkdir(mode=0o755)
            config, units = installer.render(account())
            original_stat = Path.stat

            def pretend_root_owned(path, *args, **kwargs):
                result = original_stat(path, *args, **kwargs)
                if path in (library, units_dir):
                    values = list(result)
                    values[4] = 0
                    return os.stat_result(values)
                return result

            with mock.patch.object(installer, 'LIB', library), \
                    mock.patch.object(installer, 'UNITS', units_dir), \
                    mock.patch.object(installer, 'CONFIG', config_path), \
                    mock.patch.object(installer.os, 'geteuid', return_value=0), \
                    mock.patch.object(Path, 'stat', new=pretend_root_owned), \
                    mock.patch.object(installer.subprocess, 'run', return_value=SimpleNamespace(
                        returncode=0, stdout=json.dumps({
                            'installed': True, 'enrollment_ready': True, 'daemon_fresh': True}))) as run, \
                    contextlib.redirect_stdout(io.StringIO()):
                installer.install(source, config, units)

            self.assertEqual((library / 'scheduler.py').read_bytes(), source.read_bytes())
            self.assertEqual(json.loads(config_path.read_text()), config)
            expected_files = [library / 'scheduler.py', config_path]
            expected_files += [units_dir / name for name in units]
            for path in expected_files:
                self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o644)

            commands = [call.args[0] for call in run.call_args_list]
            touched = []
            for command in commands:
                if command[0] != 'systemctl':
                    self.assertEqual(command[0], '/usr/bin/python3')
                    self.assertEqual(command[1], str(library / 'scheduler.py'))
                    self.assertIn('status', command)
                    continue
                if command[1] == 'daemon-reload':
                    continue
                touched.append(command[-1])
                self.assertIn(command[-1], {installer.SERVICE, installer.PREPARE})
            self.assertEqual(set(touched), {installer.SERVICE, installer.PREPARE})
            enable = ['systemctl', 'enable', '--no-reload', installer.SERVICE]
            reload = ['systemctl', 'daemon-reload']
            self.assertLess(commands.index(enable), commands.index(reload))
            self.assertLess(commands.index(reload), commands.index(['systemctl', 'restart', installer.PREPARE]))

    def test_reinstall_only_writes_changed_units_and_reloads_when_needed(self):
        _, units = installer.render(account())
        cases = ((None, 'no\n\nno\n'), (None, 'no\n\nyes\n'), (installer.SERVICE, 'no\n\nno\n'))
        for modified, need_reload in cases:
            with self.subTest(modified=modified, need_reload=need_reload), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                for name, content in units.items():
                    path = root / name
                    path.write_bytes(b'old' if name == modified else content.encode())
                    path.chmod(0o644)

                def root_file(path):
                    return SimpleNamespace(st_uid=0, st_mode=os.lstat(path).st_mode)

                with mock.patch.object(installer, 'UNITS', root), mock.patch.object(Path, 'lstat', root_file), \
                        mock.patch.object(installer, 'atomic_write', wraps=installer.atomic_write) as write, \
                        mock.patch.object(installer.subprocess, 'run', return_value=SimpleNamespace(stdout=need_reload)) as run:
                    installer.install_units(units)
                commands = [call.args[0] for call in run.call_args_list]
                self.assertEqual(commands[0], ['systemctl', 'enable', '--no-reload', installer.SERVICE])
                self.assertEqual(commands.count(['systemctl', 'daemon-reload']), int(bool(modified) or 'yes' in need_reload))
                if modified:
                    write.assert_called_once_with(root / modified, units[modified].encode())
                else:
                    write.assert_not_called()
                    self.assertIn(['systemctl', 'show', '--property=NeedDaemonReload', '--value', *units], commands)

    def test_equal_unit_via_symlink_is_rejected_before_enable(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            original = root / 'original'
            original.write_bytes(b'valid')
            (root / installer.SERVICE).symlink_to(original)
            with mock.patch.object(installer, 'UNITS', root), mock.patch.object(installer.subprocess, 'run') as run:
                with self.assertRaisesRegex(RuntimeError, '符号链接'):
                    installer.install_units({installer.SERVICE: 'valid'})
                run.assert_not_called()

    def test_readiness_waits_for_all_three_facts_and_active_service(self):
        ready = {'installed': True, 'enrollment_ready': True, 'daemon_fresh': True}
        pending = dict(ready, daemon_fresh=False)
        responses = [SimpleNamespace(returncode=0, stdout=json.dumps(pending)),
                     SimpleNamespace(returncode=0, stdout=json.dumps(ready)),
                     SimpleNamespace(returncode=0)]
        with mock.patch.object(installer.subprocess, 'run', side_effect=responses) as run, \
                mock.patch.object(installer.time, 'monotonic', side_effect=[100.0, 100.1]), \
                mock.patch.object(installer.time, 'sleep') as sleep, \
                contextlib.redirect_stdout(io.StringIO()) as output:
            installer.wait_ready()
        self.assertEqual(json.loads(output.getvalue()), ready)
        sleep.assert_called_once_with(0.25)
        self.assertEqual(run.call_args_list[-1].args[0],
                         ['systemctl', 'is-active', '--quiet', installer.SERVICE])

    def test_readiness_timeout_rejects_missing_or_stale_evidence(self):
        ready = {'installed': True, 'enrollment_ready': True, 'daemon_fresh': True}
        bad_statuses = [dict(ready, **{key: False}) for key in ready]
        bad_statuses += [dict(ready, daemon_fresh=1), {}, [], 'invalid JSON']
        for value in bad_statuses:
            with self.subTest(value=value):
                payload = value if isinstance(value, str) else json.dumps(value)
                with mock.patch.object(installer.subprocess, 'run', return_value=SimpleNamespace(
                        returncode=0, stdout=payload)) as run, \
                        mock.patch.object(installer.time, 'sleep') as sleep:
                    with self.assertRaisesRegex(RuntimeError, '未就绪'):
                        installer.wait_ready(timeout=0)
                    self.assertEqual(run.call_count, 1)
                    sleep.assert_not_called()

    def test_readiness_rejects_failed_service_despite_fresh_snapshot(self):
        ready = {'installed': True, 'enrollment_ready': True, 'daemon_fresh': True}
        with mock.patch.object(installer.subprocess, 'run', side_effect=[
                SimpleNamespace(returncode=0, stdout=json.dumps(ready)),
                SimpleNamespace(returncode=3)]), \
                mock.patch.object(installer.time, 'sleep') as sleep:
            with self.assertRaisesRegex(RuntimeError, '未就绪'):
                installer.wait_ready(timeout=0)
            sleep.assert_not_called()

    def test_reinstall_preserves_tuning_but_rejects_account_change(self):
        requested, _ = installer.render(account())
        previous = dict(requested, pressure_cpu_fraction=0.90, enter_samples=5)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'config.json'
            path.write_text(json.dumps(previous))
            root_config = mock.Mock(wraps=path)
            root_config.lstat.return_value = SimpleNamespace(st_mode=stat.S_IFREG | 0o644, st_uid=0)
            with mock.patch.object(installer, 'CONFIG', root_config):
                self.assertEqual(installer.existing_config(requested), previous)
                with self.assertRaisesRegex(RuntimeError, '其他用户'):
                    installer.existing_config(dict(requested, uid=1001))
                with self.assertRaisesRegex(RuntimeError, '其他用户'):
                    installer.existing_config(dict(requested, gid=1001))
            self.assertEqual(json.loads(path.read_text()), previous)

    def test_reinstall_rejects_unsafe_configuration_before_reading(self):
        requested, _ = installer.render(account())
        for mode, uid in ((stat.S_IFREG | 0o664, 0), (stat.S_IFREG | 0o644, 1000),
                          (stat.S_IFLNK | 0o777, 0)):
            with self.subTest(mode=mode, uid=uid), mock.patch.object(installer, 'CONFIG') as config:
                config.lstat.return_value = SimpleNamespace(st_mode=mode, st_uid=uid)
                with self.assertRaisesRegex(RuntimeError, '权限不安全'):
                    installer.existing_config(requested)
                config.read_text.assert_not_called()


if __name__ == '__main__':
    unittest.main()
