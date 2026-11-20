"""The active driver selects Pocket 3, Pocket 4 or no model-facing camera."""
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from agent_harness.codex_tools import catalogue
from agent_harness.navigation_manual import read_manual
from agent_harness.pocket_camera import active_pocket_camera, camera_from_sensor_config, drivers_enabled


class PocketCameraTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.config_path = Path(directory.name) / 'sensors.yaml'

    def write_config(self, text):
        self.config_path.write_text(text, encoding='utf-8')
        return self.config_path

    def test_driver_selection_prefers_enabled_pocket4(self):
        for pocket3, pocket4, expected in (
            ('true', 'false', 'pocket3'),
            ('true', 'true', 'pocket4'),
            ('false', 'true', 'pocket4'),
            ('false', 'false', 'none'),
        ):
            with self.subTest(pocket3=pocket3, pocket4=pocket4):
                path = self.write_config(
                    'drivers:\n'
                    '  pocket3:\n'
                    f'    enabled: {pocket3}\n'
                    '  pocket4:\n'
                    f'    enabled: {pocket4}\n')
                self.assertEqual(camera_from_sensor_config(path), expected)

    def test_only_pocket4_config_selects_pocket4(self):
        path = self.write_config('drivers:\n  pocket4:\n    enabled: true\n')
        self.assertEqual(camera_from_sensor_config(path), 'pocket4')

    def test_missing_config_or_pocket_driver_is_unspecified(self):
        self.assertIsNone(camera_from_sensor_config(self.config_path))
        for text in ('', 'drivers:\n  phone:\n    enabled: true\n',
                     'pocket3:\n  enabled: true\n'):
            with self.subTest(text=text):
                self.assertIsNone(camera_from_sensor_config(self.write_config(text)))

    def test_driver_parser_ignores_comments_and_non_driver_settings(self):
        text = ('# Config comment\ndrivers:\n'
                '  pocket3:\n    enabled: false # Explicitly disabled\n'
                '  pocket4:\n    enabled: false\n'
                'pocket3:\n  enabled: true\n'
                'streams:\n  pocket3_image:\n    enabled: true\n')
        self.assertEqual(drivers_enabled(text), {'pocket3': False, 'pocket4': False})
        self.assertEqual(camera_from_sensor_config(self.write_config(text)), 'none')

    def test_both_default_g1_profiles_enable_only_pocket4(self):
        config_dir = Path(__file__).resolve().parents[2] / 'zixuan.yang-dev/sensor_hub/config'
        for name in ('sensors_g1_15.yaml', 'sensors_g1_15_navigation.yaml'):
            with self.subTest(profile=name):
                path = config_dir / name
                flags = drivers_enabled(path.read_text(encoding='utf-8'))
                self.assertFalse(flags['pocket3'])
                self.assertTrue(flags['pocket4'])
                self.assertEqual(camera_from_sensor_config(path), 'pocket4')

    def test_default_camera_comes_from_navigation_profile(self):
        with patch.dict(os.environ, {}, clear=True):
            self.assertEqual(active_pocket_camera(), 'pocket4')

    def test_explicit_none_disables_pocket3_profile(self):
        with patch.dict(os.environ, {'LONGAN_POCKET_CAMERA': 'none'}, clear=True):
            self.assertEqual(active_pocket_camera(), 'none')

    def test_pocket3_only_profile_selects_model_camera(self):
        path = self.write_config('drivers:\n  pocket3:\n    enabled: true\n')
        with patch.dict(os.environ, {'G1_SENSOR_CONFIG': str(path)}, clear=True):
            self.assertEqual(active_pocket_camera(), 'pocket3')

    def test_invalid_overrides_are_rejected(self):
        for override in ('other', 'pocket5'):
            with self.subTest(override=override), patch.dict(
                    os.environ, {'LONGAN_POCKET_CAMERA': override}, clear=True):
                with self.assertRaises(ValueError):
                    active_pocket_camera()

    def test_pocket4_only_profile_does_not_fall_back_to_pocket3(self):
        path = self.write_config('drivers:\n  pocket4:\n    enabled: true\n')
        with patch.dict(os.environ, {'G1_SENSOR_CONFIG': str(path)}, clear=True):
            self.assertEqual(active_pocket_camera(), 'pocket4')

    def test_none_catalogue_contains_no_pocket_sources_or_controls(self):
        sources, tools = catalogue('none')
        self.assertFalse({'pocket3', 'pocket3_hd', 'camera_state', 'pocket4', 'pocket4_hd'} & set(sources))
        self.assertFalse({'robot_camera', 'set_pocket3_control', 'set_pocket4_view'} & set(tools))
        self.assertEqual(tools['robot_observe']['inputSchema']['properties']['sources']['items']['enum'], sources)
        self.assertIn('phone', sources)
        self.assertIn('map_fused', sources)
        self.assertIn('robot_set_final', tools)

    def test_pocket4_catalogue_has_only_selected_camera(self):
        sources, tools = catalogue('pocket4')
        self.assertTrue({'pocket4', 'pocket4_hd', 'camera_state'} <= set(sources))
        self.assertFalse({'pocket3', 'pocket3_hd'} & set(sources))
        self.assertIn('set_pocket4_view', tools)
        self.assertFalse({'robot_camera', 'set_pocket3_control'} & set(tools))
        manual = read_manual('pocket4')
        self.assertIn('Pocket 4', manual)
        self.assertIn('正值向左', manual)
        self.assertNotIn('Pocket 3', manual)
        self.assertNotIn('pocket3', manual)

    def test_pocket3_catalogue_and_manual_have_only_selected_camera(self):
        sources, tools = catalogue('pocket3')
        self.assertTrue({'pocket3', 'pocket3_hd', 'camera_state'} <= set(sources))
        self.assertFalse({'pocket4', 'pocket4_hd'} & set(sources))
        self.assertTrue({'robot_camera', 'set_pocket3_control'} <= set(tools))
        self.assertNotIn('set_pocket4_view', tools)
        self.assertEqual(tools['robot_observe']['inputSchema']['properties']['sources']['items']['enum'], sources)
        manual = read_manual('pocket3')
        self.assertIn('Pocket 3', manual)
        self.assertIn('正值向右', manual)
        self.assertNotIn('Pocket 4', manual)
        self.assertNotIn('pocket4', manual)

    def test_pocket3_override_wins_over_pocket4_profile(self):
        path = self.write_config('drivers:\n  pocket4:\n    enabled: true\n')
        for value in ('pocket3', 'POCKET3'):
            with self.subTest(value=value), patch.dict(os.environ, {
                    'LONGAN_POCKET_CAMERA': value, 'G1_SENSOR_CONFIG': str(path)}, clear=True):
                self.assertEqual(active_pocket_camera(), 'pocket3')

    def test_pocket4_override_selects_camera(self):
        with patch.dict(os.environ, {'LONGAN_POCKET_CAMERA': 'POCKET4'}, clear=True):
            self.assertEqual(active_pocket_camera(), 'pocket4')

    def test_none_manual_hides_pocket_sources_controls_and_section(self):
        manual = read_manual('none')
        for text in ('Pocket 3', 'pocket3', 'camera_state', 'robot_camera',
                     'set_pocket3_control', 'Pocket 4', 'pocket4', 'set_pocket4_view'):
            with self.subTest(text=text):
                self.assertNotIn(text, manual)
        self.assertIn('## 雷达图说明', manual)
        self.assertIn('`robot_observe`', manual)
        with self.assertRaises(ValueError):
            read_manual('pocket5')


if __name__ == '__main__':
    unittest.main()
