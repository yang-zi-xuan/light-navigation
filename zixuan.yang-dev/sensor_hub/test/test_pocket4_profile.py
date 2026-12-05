"""The Pocket 4 selection starts one camera without adding navigation dependencies."""
from pathlib import Path
import shutil
import subprocess

import pytest

from sensor_hub.config import active_streams, load_yaml
from test_pocket3_integration import _launch_actions


ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[1]


def test_phone_pocket4_profile_launches_optional_camera_without_depth_or_odometry(tmp_path):
    config = load_yaml(ROOT / 'config/sensors_phone_pocket4.yaml')
    assert set(active_streams(config)) == {
        'phone_image', 'phone_image_hd', 'phone_gps',
        'pocket4_image_hd', 'pocket4_image_low', 'pocket4_state',
    }
    nodes = [action.executable for action in _launch_actions(config, tmp_path)
             if action.kind == 'Node']
    assert nodes.count('pocket4_node') == 1
    assert not {'pocket3_node', 'realsense_node', 'odometry_node'} & set(nodes)
    assert config['drivers']['pocket4']['required'] is False


@pytest.mark.parametrize('filename', ['sensors_g1_15.yaml', 'sensors_g1_15_navigation.yaml'])
def test_robot_profiles_select_pocket4_without_starting_pocket3(filename):
    config = load_yaml(ROOT / 'config' / filename)
    streams = active_streams(config)
    assert {'pocket4_image_hd', 'pocket4_image_low', 'pocket4_state'} <= streams.keys()
    assert not any(name.startswith('pocket3') for name in streams)


@pytest.mark.parametrize('option,profile', [
    ('--pocket4', 'sensors_phone_pocket4.yaml'),
    ('--pocket3', 'sensors_codex.yaml'),
    (None, 'sensors_phone.yaml'),
])
def test_phone_entrypoint_routes_camera_flag_and_preserves_launch_arguments(tmp_path, option, profile):
    shutil.copy2(WORKSPACE / 'run_phone_sensors.sh', tmp_path)
    for name, content in {
        'operations/cpu_scheduler/enroll.sh': 'astra_cpu_enroll() { :; }\n',
        'hiking_deploy_g1/setup_g1_foxy.sh': ':\n',
        'zixuan.yang-dev/sensor_hub/scripts/start_sensor_hub.sh': 'printf "%s\\n" "$@"\n',
    }.items():
        path = tmp_path / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(content)
    arguments = ['bash', str(tmp_path / 'run_phone_sensors.sh')]
    if option:
        arguments.append(option)
    result = subprocess.run(arguments + ['extra:=value'], check=True, capture_output=True, text=True)
    checkout = subprocess.check_output(['bash', '-c', 'cd -- "$1" && pwd', 'bash', str(tmp_path)], text=True).strip()
    assert result.stdout.splitlines() == [
        f'config:={checkout}/zixuan.yang-dev/sensor_hub/config/{profile}', 'extra:=value',
    ]
