import ast
import hashlib
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

from legacy_agent import skip_module_without_agents

skip_module_without_agents()
from agents import ModelSettings
from openai.types.shared import Reasoning

ROOT = Path(__file__).parents[1]


class ApiProfilesTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.profiles = self.root / '.api_profiles'
        self.profiles.mkdir()
        for name in ['switch_api.sh', 'run_harness.sh']:
            shutil.copyfile(ROOT / name, self.root / name)
        (self.profiles / 'legacy.env').write_text('OPENAI_API_KEY=old-test-secret\nOPENAI_BASE_URL=https://legacy.invalid/v1\nOPENAI_MODEL=gpt-6-astra\nOPENAI_SERVICE_TIER=\n')
        (self.profiles / 'legacy-plus.env').write_text('OPENAI_API_KEY=old-test-secret\nOPENAI_BASE_URL=https://legacy.invalid/v1\nOPENAI_MODEL=gpt-6-astra-plus\nOPENAI_SERVICE_TIER=ultrafast\nOPENAI_REASONING_EFFORT=max\n')
        (self.profiles / 'openai-ultrafast.env').write_text('OPENAI_API_KEY=new-test-secret\nOPENAI_BASE_URL=https://api.openai.com/v1\nOPENAI_MODEL=gpt-6-astra\nOPENAI_SERVICE_TIER=ultrafast\n')
        (self.profiles / 'openai-medium-fast.env').write_text('OPENAI_API_KEY=new-test-secret\nOPENAI_BASE_URL=https://api.openai.com/v1\nOPENAI_MODEL=gpt-6-astra\nOPENAI_SERVICE_TIER=priority\nOPENAI_REASONING_EFFORT=medium\n')
        (self.profiles / 'deepseek-flash.env').write_text('OPENAI_API_KEY=deepseek-test-secret\nOPENAI_BASE_URL=https://api.deepseek.com\nOPENAI_MODEL=deepseek-flash\nOPENAI_SERVICE_TIER=\nOPENAI_REASONING_EFFORT=max\n')
        (self.profiles / 'lmu-max-fast.env').write_text('OPENAI_API_KEY=lmu-test-secret\nOPENAI_BASE_URL=https://api.lmuai.ai/v1\nOPENAI_MODEL=gpt-6-astra\nOPENAI_SERVICE_TIER=fast\nOPENAI_REASONING_EFFORT=max\n')
        (self.profiles / 'lmu-max-fast-expensive.env').write_text("OPENAI_API_KEY=expensive-test-secret\nOPENAI_BASE_URL=https://api.lmuai.ai/v1\nOPENAI_MODEL=gpt-6-astra\nOPENAI_SERVICE_TIER=fast\nOPENAI_REASONING_EFFORT=max\nVLN_API_PROFILE_LABEL='更贵'\n")
        (self.profiles / 'lmu-fast.env').write_text('OPENAI_API_KEY=screenshot-test-secret\nOPENAI_BASE_URL=https://api.lmuai.ai/v1\nOPENAI_MODEL=gpt-6-astra\nOPENAI_SERVICE_TIER=priority\nOPENAI_REASONING_EFFORT=\n')
        (self.profiles / 'lmu-fable-max.env').write_text('OPENAI_API_KEY=fable-test-secret\nOPENAI_BASE_URL=https://api.lmuai.com/v1\nOPENAI_MODEL=claude-fable-5-1\nOPENAI_SERVICE_TIER=\nOPENAI_REASONING_EFFORT=max\n')

    def switch(self, value):
        return subprocess.run(['bash', str(self.root / 'switch_api.sh'), value], capture_output=True, text=True)

    def test_new_and_old_profiles_are_preserved_and_switchable(self):
        originals = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in self.profiles.glob('*.env')}
        for command, expected in [('new', 'openai-ultrafast'), ('old', 'legacy'), ('medium-fast', 'openai-medium-fast'),
                                  ('deepseek', 'deepseek-flash'), ('deepseek-flash', 'deepseek-flash'),
                                  ('plus', 'legacy-plus'), ('legacy-plus', 'legacy-plus'),
                                  ('max-fast', 'lmu-max-fast'), ('lmu', 'lmu-max-fast'), ('lmu-max-fast', 'lmu-max-fast'),
                                  ('expensive', 'lmu-max-fast-expensive'),
                                  ('max-fast-expensive', 'lmu-max-fast-expensive'),
                                  ('lmu-max-fast-expensive', 'lmu-max-fast-expensive'),
                                  ('fast', 'lmu-fast'), ('lmu-fast', 'lmu-fast'),
                                  ('fable', 'lmu-fable-max'), ('fable-max', 'lmu-fable-max'),
                                  ('lmu-fable-max', 'lmu-fable-max'), ('old', 'legacy')]:
            result = self.switch(command)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual((self.profiles / 'active').read_text().strip(), expected)
            self.assertNotIn('test-secret', result.stdout + result.stderr)
            if expected == 'lmu-max-fast-expensive':
                self.assertIn('API profile label: 更贵', result.stdout)
            else:
                self.assertNotIn('更贵', result.stdout + result.stderr)
        self.assertEqual(originals, {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in self.profiles.glob('*.env')})

    def test_missing_profile_keeps_the_active_selection(self):
        self.assertEqual(self.switch('old').returncode, 0)
        (self.profiles / 'openai-ultrafast.env').unlink()
        self.assertNotEqual(self.switch('new').returncode, 0)
        self.assertEqual((self.profiles / 'active').read_text().strip(), 'legacy')
        (self.profiles / 'deepseek-flash.env').unlink()
        for command in ['deepseek', 'deepseek-flash']:
            result = self.switch(command)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual((self.profiles / 'active').read_text().strip(), 'legacy')
            self.assertNotIn('test-secret', result.stdout + result.stderr)
        (self.profiles / 'legacy-plus.env').unlink()
        for command in ['plus', 'legacy-plus']:
            result = self.switch(command)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual((self.profiles / 'active').read_text().strip(), 'legacy')
            self.assertNotIn('test-secret', result.stdout + result.stderr)
        (self.profiles / 'lmu-max-fast.env').unlink()
        for command in ['max-fast', 'lmu', 'lmu-max-fast']:
            result = self.switch(command)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual((self.profiles / 'active').read_text().strip(), 'legacy')
            self.assertNotIn('test-secret', result.stdout + result.stderr)
        (self.profiles / 'lmu-max-fast-expensive.env').unlink()
        for command in ['expensive', 'max-fast-expensive', 'lmu-max-fast-expensive']:
            result = self.switch(command)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual((self.profiles / 'active').read_text().strip(), 'legacy')
            self.assertNotIn('test-secret', result.stdout + result.stderr)
            self.assertNotIn('API profile label:', result.stdout)
        (self.profiles / 'lmu-fast.env').unlink()
        for command in ['fast', 'lmu-fast']:
            result = self.switch(command)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual((self.profiles / 'active').read_text().strip(), 'legacy')
            self.assertNotIn('test-secret', result.stdout + result.stderr)
            self.assertNotIn('API profile label:', result.stdout)
        (self.profiles / 'lmu-fable-max.env').unlink()
        for command in ['fable', 'fable-max', 'lmu-fable-max']:
            result = self.switch(command)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual((self.profiles / 'active').read_text().strip(), 'legacy')
            self.assertNotIn('test-secret', result.stdout + result.stderr)
            self.assertNotIn('API profile label:', result.stdout)
        self.assertNotEqual(self.switch('../../outside').returncode, 0)

    def test_launcher_loads_profile_over_common_env_before_starting_any_bridge(self):
        (self.root / '.env').write_text('OPENAI_API_KEY=common-test-secret\nPHONE_GPS_TOPIC=/test/gps\nOPENAI_SERVICE_TIER=priority\nOPENAI_REASONING_EFFORT=low\n')
        deploy = self.root / 'deploy'
        deploy.mkdir()
        (deploy / 'setup_g1_foxy.sh').write_text('')
        probe = self.root / 'probe-python'
        probe.write_text('''#!/usr/bin/env python3
import json,os,sys
from pathlib import Path
Path(os.environ['PROBE_RESULT']).write_text(json.dumps({
 'new_key':os.getenv('OPENAI_API_KEY')=='new-test-secret',
 'old_key':os.getenv('OPENAI_API_KEY')=='old-test-secret',
 'deepseek_key':os.getenv('OPENAI_API_KEY')=='deepseek-test-secret',
 'lmu_key':os.getenv('OPENAI_API_KEY')=='lmu-test-secret',
 'expensive_key':os.getenv('OPENAI_API_KEY')=='expensive-test-secret',
 'screenshot_key':os.getenv('OPENAI_API_KEY')=='screenshot-test-secret',
 'fable_key':os.getenv('OPENAI_API_KEY')=='fable-test-secret',
 'profile_label':os.getenv('VLN_API_PROFILE_LABEL'),
 'base':os.getenv('OPENAI_BASE_URL'),'tier':os.getenv('OPENAI_SERVICE_TIER'),
 'model':os.getenv('OPENAI_MODEL'),
 'effort':os.getenv('OPENAI_REASONING_EFFORT'),
 'gps_topic':os.getenv('PHONE_GPS_TOPIC')}))
sys.exit(1)
''')
        probe.chmod(0o755)
        result_file = self.root / 'probe.json'
        environment = {**os.environ, 'HIKING_DEPLOY_ROOT': str(deploy), 'HIKING_ROS_PYTHON': sys.executable,
                       'VLN_AGENT_PYTHON': str(probe), 'PROBE_RESULT': str(result_file), 'OPENAI_SERVICE_TIER': 'ultrafast',
                       'OPENAI_REASONING_EFFORT': 'max', 'VLN_API_PROFILE_LABEL': '更贵'}
        for profile in ['expensive', 'max-fast-expensive', 'lmu-max-fast-expensive',
                        'new', 'old', 'medium-fast', 'deepseek', 'deepseek-flash', 'plus', 'legacy-plus',
                        'max-fast', 'lmu', 'lmu-max-fast', 'fast', 'lmu-fast',
                        'fable', 'fable-max', 'lmu-fable-max']:
            with self.subTest(profile=profile):
                self.assertEqual(self.switch(profile).returncode, 0)
                # The executable deliberately fails the dependency probe, before ROS is sourced or started.
                result = subprocess.run(['bash', str(self.root / 'run_harness.sh')], env=environment,
                                        capture_output=True, text=True, timeout=5)
                self.assertEqual(result.returncode, 1)
                values = json.loads(result_file.read_text())
                deepseek = profile in {'deepseek', 'deepseek-flash'}
                plus = profile in {'plus', 'legacy-plus'}
                lmu = profile in {'max-fast', 'lmu', 'lmu-max-fast'}
                expensive = profile in {'expensive', 'max-fast-expensive', 'lmu-max-fast-expensive'}
                screenshot = profile in {'fast', 'lmu-fast'}
                fable = profile in {'fable', 'fable-max', 'lmu-fable-max'}
                self.assertEqual(values['new_key'], profile in {'new', 'medium-fast'})
                self.assertEqual(values['old_key'], profile == 'old' or plus)
                self.assertEqual(values['deepseek_key'], deepseek)
                self.assertEqual(values['lmu_key'], lmu)
                self.assertEqual(values['expensive_key'], expensive)
                self.assertEqual(values['screenshot_key'], screenshot)
                self.assertEqual(values['fable_key'], fable)
                self.assertEqual(values['tier'], {'new': 'ultrafast', 'old': '', 'medium-fast': 'priority',
                                                 'deepseek': '', 'deepseek-flash': '',
                                                 'plus': 'ultrafast', 'legacy-plus': 'ultrafast',
                                                 'max-fast': 'fast', 'lmu': 'fast', 'lmu-max-fast': 'fast',
                                                 'expensive': 'fast', 'max-fast-expensive': 'fast', 'lmu-max-fast-expensive': 'fast',
                                                 'fast': 'priority', 'lmu-fast': 'priority',
                                                 'fable': '', 'fable-max': '', 'lmu-fable-max': ''}[profile])
                self.assertEqual(values['effort'], '' if screenshot else 'max' if deepseek or plus or lmu or expensive or fable else 'medium' if profile == 'medium-fast' else 'low')
                self.assertEqual(values['base'], 'https://api.lmuai.com/v1' if fable else 'https://api.lmuai.ai/v1' if lmu or expensive or screenshot else 'https://api.deepseek.com' if deepseek else
                                 'https://legacy.invalid/v1' if profile == 'old' or plus else 'https://api.openai.com/v1')
                self.assertEqual(values['model'], 'claude-fable-5-1' if fable else 'gpt-6-astra-plus' if plus else 'deepseek-flash' if deepseek else 'gpt-6-astra')
                self.assertEqual(values['gps_topic'], '/test/gps')
                if expensive:
                    self.assertEqual(values['profile_label'], '更贵')
                    self.assertIn('API profile label: 更贵', result.stderr)
                else:
                    # Each launcher inherits the previous expensive label on
                    # purpose; switching back must clear it before sourcing.
                    self.assertIn(values['profile_label'], (None, ''))
                    self.assertNotIn('更贵', result.stdout + result.stderr)
                self.assertNotIn('test-secret', result.stdout + result.stderr)

        # Fable must also clear a process-inherited GPT tier without relying on
        # the shared .env to define it, while retaining the explicit max effort.
        for profile in ['fable', 'fable-max', 'lmu-fable-max']:
            with self.subTest(profile=profile, tier_source='process_environment'):
                self.assertEqual(self.switch(profile).returncode, 0)
                result = subprocess.run(['bash', str(self.root / 'run_harness.sh')], env=environment,
                                        capture_output=True, text=True, timeout=5)
                self.assertEqual(result.returncode, 1)
                values = json.loads(result_file.read_text())
                self.assertTrue(values['fable_key'])
                self.assertEqual(values['base'], 'https://api.lmuai.com/v1')
                self.assertEqual(values['model'], 'claude-fable-5-1')
                self.assertEqual(values['tier'], '')
                self.assertEqual(values['effort'], 'max')
                self.assertEqual(values['gps_topic'], '/test/gps')
                self.assertIn(values['profile_label'], (None, ''))
                self.assertNotIn('更贵', result.stdout + result.stderr)
                self.assertNotIn('test-secret', result.stdout + result.stderr)

        # Also clear an inherited process value when the shared .env does not
        # define effort. Omission in lmu-fast.env would leave max in this case.
        (self.root / '.env').write_text('OPENAI_API_KEY=common-test-secret\nPHONE_GPS_TOPIC=/test/gps\n')
        for profile in ['fast', 'lmu-fast']:
            with self.subTest(profile=profile, effort_source='process_environment'):
                self.assertEqual(self.switch(profile).returncode, 0)
                result = subprocess.run(['bash', str(self.root / 'run_harness.sh')], env=environment,
                                        capture_output=True, text=True, timeout=5)
                self.assertEqual(result.returncode, 1)
                values = json.loads(result_file.read_text())
                self.assertEqual(values['effort'], '')
                self.assertTrue(values['screenshot_key'])
                self.assertEqual(values['base'], 'https://api.lmuai.ai/v1')
                self.assertEqual(values['model'], 'gpt-6-astra')
                self.assertEqual(values['tier'], 'priority')
                self.assertEqual(values['gps_topic'], '/test/gps')
                self.assertIn(values['profile_label'], (None, ''))
                self.assertNotIn('更贵', result.stdout + result.stderr)
                self.assertNotIn('test-secret', result.stdout + result.stderr)

    def actual_model_settings(self):
        source = (ROOT / 'agent_harness' / 'agent.py').read_text(encoding='utf-8')
        tree = ast.parse(source)
        entry = next(n for n in tree.body if isinstance(n, ast.AsyncFunctionDef) and n.name == 'run_task')
        helper = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == '_model_settings')
        agents = [n for n in ast.walk(tree) if isinstance(n, ast.Call)
                  and isinstance(n.func, ast.Name) and n.func.id == 'Agent']
        self.assertEqual(len(agents), 1)
        self.assertIn(agents[0], list(ast.walk(entry)))
        settings_value = next(k.value for k in agents[0].keywords if k.arg == 'model_settings')
        self.assertIsInstance(settings_value, ast.Name)
        self.assertEqual(settings_value.id, 'nav_model_settings')
        assignments = [n for n in ast.walk(entry) if isinstance(n, ast.Assign)
                       and any(isinstance(t, ast.Name) and t.id == 'nav_model_settings' for t in n.targets)]
        self.assertEqual(len(assignments), 1)
        assignment = assignments[0]
        self.assertIsInstance(assignment.value, ast.Call)
        self.assertIsInstance(assignment.value.func, ast.Name)
        self.assertEqual(assignment.value.func.id, '_model_settings')
        navigation = next(k.value for k in assignment.value.keywords if k.arg == 'navigation')
        self.assertIsInstance(navigation, ast.Constant)
        self.assertIs(navigation.value, True)
        initializations = [n for n in ast.walk(entry) if isinstance(n, ast.Call)
                           and isinstance(n.func, ast.Name) and n.func.id == 'understand_references']
        self.assertEqual(len(initializations), 1)
        reference_settings = [n for n in ast.walk(initializations[0]) if isinstance(n, ast.Call)
                              and isinstance(n.func, ast.Name) and n.func.id == '_model_settings']
        self.assertEqual(len(reference_settings), 1)
        for keyword in reference_settings[0].keywords:
            if keyword.arg == 'navigation':
                self.assertIsInstance(keyword.value, ast.Constant)
                self.assertIs(keyword.value.value, False)
        namespace = {'ModelSettings': ModelSettings, 'Reasoning': Reasoning, 'Settings': SimpleNamespace}
        exec(compile(ast.Module(body=[helper], type_ignores=[]), '<actual-model-settings-helper>', 'exec'), namespace)
        return namespace, assignment, reference_settings[0]

    def test_service_tier_is_optional_and_applies_to_the_single_task_entry(self):
        namespace, assignment, _ = self.actual_model_settings()
        for tier in [None, '', 'ultrafast', 'fast']:
            with self.subTest(service_tier=tier):
                # A missing model/effort is supported for existing fake-model
                # callers and must retain the non-DeepSeek navigation policy.
                namespace['settings'] = SimpleNamespace(service_tier=tier)
                exec(compile(ast.Module(body=[assignment], type_ignores=[]),
                             '<unified-task-model-settings>', 'exec'), namespace)
                settings = namespace['nav_model_settings']
                self.assertEqual(settings.extra_args, {'service_tier': tier} if tier else None)
                self.assertIsNone(settings.reasoning)
                self.assertTrue(settings.to_json_dict()['parallel_tool_calls'])
                self.assertEqual(settings.to_json_dict()['tool_choice'], 'required')

    def test_profile_reasoning_and_optional_tier_reach_the_actual_task_model_settings(self):
        namespace, assignment, reference_call = self.actual_model_settings()
        class FakeModel:
            def __init__(self, name):
                self.name = name

            def __str__(self):
                return self.name

        missing = object()
        cases = [
            ('legacy', 'gpt-6-astra', 'https://legacy.invalid/v1', 'required'),
            ('legacy-plus', 'gpt-6-astra-plus', 'https://legacy.invalid/v1', 'required'),
            ('lmu-max-fast', 'gpt-6-astra', 'https://api.lmuai.ai/v1', 'required'),
            ('openai', 'gpt-6-astra', 'https://api.openai.com/v1', 'required'),
            ('deepseek', 'deepseek-flash', 'https://api.deepseek.com', 'auto'),
            ('deepseek-case-alias', 'DeepSeek-Flash', 'https://api.deepseek.com', 'auto'),
            ('claude', 'claude-fable-5-1', 'https://api.lmuai.com/v1', 'auto'),
            ('claude-case-alias', 'Claude-Fable-5-1', 'https://api.lmuai.com/v1', 'auto'),
            ('fake-model-object', FakeModel('offline-scripted-model'), 'https://legacy.invalid/v1', 'required'),
            ('deepseek-model-object', FakeModel('DEEPSEEK-FLASH'), 'https://api.deepseek.com', 'auto'),
            ('claude-model-object', FakeModel('CLAUDE-FABLE-5-1'), 'https://api.lmuai.com/v1', 'auto'),
            ('none-model', None, 'https://legacy.invalid/v1', 'required'),
            ('missing-model', missing, 'https://legacy.invalid/v1', 'required'),
        ]
        combinations = [(None, None), (None, 'max'), ('', 'max'), ('priority', 'medium'),
                        ('ultrafast', 'max'), ('priority', None), ('priority', 'max'), ('fast', 'max')]
        for profile, model, base_url, expected_choice in cases:
            for tier, effort in combinations:
                with self.subTest(profile=profile, service_tier=tier, reasoning_effort=effort):
                    configured = SimpleNamespace(service_tier=tier, reasoning_effort=effort, base_url=base_url)
                    if model is not missing:
                        configured.model = model
                    namespace['settings'] = configured
                    # Execute both call sites extracted from run_task itself,
                    # using the exact production helper definition.
                    exec(compile(ast.Module(body=[assignment], type_ignores=[]), '<actual-task-settings>', 'exec'), namespace)
                    navigation = namespace['nav_model_settings']
                    initialization = eval(compile(ast.Expression(body=reference_call),
                                                  '<actual-reference-initialization-settings>', 'eval'), namespace)
                    expected_extra = {'service_tier': tier} if tier and expected_choice != 'auto' else None
                    for phase, settings in [('navigation', navigation), ('reference_initialization', initialization)]:
                        with self.subTest(phase=phase):
                            if effort is None:
                                self.assertIsNone(settings.reasoning)
                            else:
                                self.assertEqual(settings.reasoning.effort, effort)
                                self.assertEqual(settings.to_json_dict()['reasoning']['effort'], effort)
                            self.assertEqual(settings.extra_args, expected_extra)
                            self.assertEqual(settings.tool_choice, expected_choice if phase == 'navigation' else None)
                            self.assertTrue(settings.to_json_dict()['parallel_tool_calls'])


if __name__ == '__main__':
    unittest.main()
