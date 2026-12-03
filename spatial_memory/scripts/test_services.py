"""Isolated ownership tests; mocks prevent any ROS or systemd operation."""
from pathlib import Path
import importlib.util
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

spec = importlib.util.spec_from_file_location('services', Path(__file__).with_name('services.py'))
services = importlib.util.module_from_spec(spec)
spec.loader.exec_module(services)


class ServicesTest(unittest.TestCase):
    def test_existing_units_keep_map_and_body(self):
        with patch.object(services, 'preflight') as check, patch.object(services, 'ensure_unit', return_value=False) as start, patch.object(services, 'stop_unit') as stop:
            services.ensure()
        self.assertEqual([c.args[0] for c in check.call_args_list], ['body', 'memory'])
        self.assertEqual(start.call_count, 2)
        stop.assert_not_called()

    def test_preflight_failure_changes_nothing(self):
        with patch.object(services, 'preflight', side_effect=RuntimeError('conflict')), patch.object(services, 'ensure_unit') as start, patch.object(services, 'stop_unit') as stop:
            with self.assertRaises(RuntimeError):
                services.ensure()
        start.assert_not_called()
        stop.assert_not_called()

    def test_failed_map_creation_rolls_back_only_new_body(self):
        for new_body in (True, False):
            with patch.object(services, 'preflight'), patch.object(services, 'ensure_unit', side_effect=[new_body, RuntimeError('failed')]), patch.object(services, 'stop_unit') as stop:
                with self.assertRaises(RuntimeError):
                    services.ensure()
                self.assertEqual(stop.call_count, int(new_body))
                if new_body:
                    stop.assert_called_once_with('body')

    def test_foreign_unit_is_never_started_or_stopped(self):
        props = {'ExecStart': '/different/checkout/program', 'ActiveState': 'active'}
        with patch.object(services, 'unit_properties', return_value=props), patch.object(services, 'call') as call:
            for action in (services.ensure_unit, services.stop_unit):
                with self.assertRaises(RuntimeError):
                    action('memory')
            call.assert_not_called()

    def test_loaded_owned_unit_uses_current_systemd_definition(self):
        props = {'ExecStart': str(services.ROOT) + '/spatial_memory/scripts/services.py run-memory',
                 'ActiveState': 'inactive', 'LoadState': 'loaded'}
        with patch.object(services, 'unit_properties', return_value=props), patch.object(services, 'call') as call:
            self.assertTrue(services.ensure_unit('memory'))
            call.assert_called_once_with('systemctl', '--user', 'start', 'astra-spatial-memory')

    def test_different_board_fails(self):
        with patch.object(Path, 'read_bytes', return_value=b'1424325092443\0'):
            with self.assertRaises(RuntimeError):
                services.board_check()

    def test_mcp_command_preserves_stdio_without_starting_perception(self):
        with patch.object(services.os, 'execv') as execute:
            services.run_role('mcp')
        command = execute.call_args.args[1][-1]
        self.assertIn('spatial_memory_mcp', command)
        self.assertNotIn('systemd', command)
        self.assertNotIn('echo', command)

    def test_observer_reuse_requires_same_owned_lio_domain(self):
        lio = SimpleNamespace(uid=services.os.getuid(), domain='0', argv=['/lio/point_lio_enhance_node'])
        guard = Mock()
        guard.scan_processes.return_value = {123: lio}
        guard.select_targets.return_value = {}
        guard.plan_managed_services.return_value = []
        props = dict(ActiveState='active', MainPID='123', ExecStart=str(services.ROOT) + '/spatial_memory/scripts/services.py run-lio')
        spec = SimpleNamespace(name='fake_spatial_guard', loader=Mock())
        with patch.object(services, 'unit_properties', return_value=props), patch.object(services.importlib.util, 'spec_from_file_location', return_value=spec), patch.object(services.importlib.util, 'module_from_spec', return_value=guard), patch.dict(services.os.environ, ROS_DOMAIN_ID='0'), patch.object(services, 'call') as operation:
            services.check_observer_reuse()
            self.assertIn(123, guard.select_targets.call_args.args[2])
            lio.domain = '9'
            with self.assertRaises(RuntimeError):
                services.check_observer_reuse()
            lio.domain = '0'
            guard.select_targets.return_value = {456: 'another_navigation_owner'}
            with self.assertRaises(RuntimeError):
                services.check_observer_reuse()
            operation.assert_not_called()


if __name__ == '__main__':
    unittest.main()
