"""Exercise the Bash lock using fake ROS launch, without ROS or hardware."""
import os
from pathlib import Path
import shutil
import subprocess
import time

import pytest


@pytest.mark.skipif(os.name != "posix" or not shutil.which("flock"), reason="requires Linux flock")
def test_repeated_start_is_rejected_and_lock_is_released_after_exit(tmp_path):
    root = tmp_path / "repo"
    scripts = root / "sensor_hub/scripts"
    scripts.mkdir(parents=True)
    source = Path(__file__).resolve().parents[1] / "scripts/start_sensor_hub.sh"
    entry = scripts / source.name
    shutil.copyfile(source, entry)
    shutil.copyfile(source.with_name('collection_process_guard.py'), scripts / 'collection_process_guard.py')
    (root / "install").mkdir()
    (root / "install/setup.bash").write_text(":\n")
    (root / "install/local_setup.bash").write_text(":\n")
    binary = tmp_path / "bin"
    binary.mkdir()
    fake = binary / "ros2"
    fake.write_text('#!/usr/bin/env bash\nprintf \'%s\\n\' "$SENSOR_HUB_REPO_ROOT" > "$AUDIT_READY"\nexec sleep 30\n')
    fake.chmod(0o755)
    ready = tmp_path / "ready"
    env = dict(os.environ, SENSOR_HUB_SKIP_UNITREE_SETUP="1", ROS_DOMAIN_ID="211",
               XDG_RUNTIME_DIR=str(tmp_path), AUDIT_READY=str(ready),
               PATH=str(binary) + os.pathsep + os.environ["PATH"])
    children = []
    def start():
        p = subprocess.Popen(["bash", str(entry)], env=env, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        children.append(p)
        deadline = time.monotonic() + 3
        while not ready.exists() and p.poll() is None and time.monotonic() < deadline:
            time.sleep(.02)
        assert ready.exists() and p.poll() is None
        assert ready.read_text().strip() == str(root)
        return p
    try:
        first = start()
        second = subprocess.run(["bash", str(entry)], env=env, capture_output=True, timeout=3)
        assert second.returncode == 73
        assert first.poll() is None
        first.terminate()
        first.wait(timeout=3)
        ready.unlink()
        start()  # Same domain can start again once the previous owner exits.
    finally:
        for p in children:
            if p.poll() is None:
                p.terminate()
            p.communicate(timeout=3)


@pytest.fixture
def replacement_stack(tmp_path):
    """Use only fixture-owned PIDs; no host process scan or systemctl calls."""
    source_root = Path(__file__).resolve().parents[1]
    binary = tmp_path / 'bin'
    binary.mkdir()
    events = tmp_path / 'events'
    target = tmp_path / 'target'
    guard_text = '''import json, os, signal, sys, time
from pathlib import Path
with open(os.environ['AUDIT_EVENTS'], 'a') as out:
    out.write('guard ' + ' '.join(sys.argv[1:]) + '\\n')
if os.environ.get('TEST_GUARD_FAILURE') == '1':
    raise SystemExit(1)
target = Path(os.environ['AUDIT_TARGET'])
if target.exists():
    pid, start = json.loads(target.read_text())
    def alive():
        try:
            fields = Path('/proc/%d/stat' % pid).read_text().rpartition(')')[2].split()
            return int(fields[19]) == start and fields[0] not in ('Z', 'X')
        except FileNotFoundError:
            return False
    if alive():
        os.kill(pid, signal.SIGINT)
    deadline = time.monotonic() + 3
    while alive() and time.monotonic() < deadline:
        time.sleep(.01)
    if alive():
        raise SystemExit(1)
'''
    fake_ros = binary / 'ros2'
    fake_ros.write_text('''#!/usr/bin/env python3
import json, os, signal, time
from pathlib import Path
pid = os.getpid()
def record(kind):
    with open(os.environ['AUDIT_EVENTS'], 'a') as out:
        out.write(kind + ' ' + str(pid) + '\\n')
def stop(*_):
    record('exit')
    raise SystemExit(0)
signal.signal(signal.SIGINT, stop)
signal.signal(signal.SIGTERM, stop)
fields = Path('/proc/%d/stat' % pid).read_text().rpartition(')')[2].split()
Path(os.environ['AUDIT_TARGET']).write_text(json.dumps([pid, int(fields[19])]))
record('start')
while True:
    time.sleep(.1)
''')
    fake_ros.chmod(0o755)
    children = []
    env = dict(os.environ, SENSOR_HUB_SKIP_UNITREE_SETUP='1', SENSOR_HUB_REPLACE_EXISTING='1',
               ROS_DOMAIN_ID='211', XDG_RUNTIME_DIR=str(tmp_path), AUDIT_EVENTS=str(events),
               AUDIT_TARGET=str(target), PATH=str(binary) + os.pathsep + os.environ['PATH'])

    def entry(name):
        root = tmp_path / name
        scripts = root / 'sensor_hub/scripts'
        scripts.mkdir(parents=True)
        shutil.copyfile(source_root / 'scripts/start_sensor_hub.sh', scripts / 'start_sensor_hub.sh')
        (scripts / 'collection_process_guard.py').write_text(guard_text)
        package = root / 'sensor_hub/sensor_hub'
        package.mkdir()
        (package / '__init__.py').write_text('')
        shutil.copyfile(source_root / 'sensor_hub/config.py', package / 'config.py')
        config = root / 'sensor_hub/config'
        config.mkdir()
        (config / 'sensors.yaml').write_text('{}\n')
        (root / 'install').mkdir()
        (root / 'install/local_setup.bash').write_text(':\n')
        return scripts / 'start_sensor_hub.sh'

    def launch(script, **extra):
        child = subprocess.Popen(['bash', str(script)], env={**env, **extra},
                                 stdout=subprocess.PIPE, stderr=subprocess.PIPE)
        children.append(child)
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if events.exists() and ('start %d\n' % child.pid) in events.read_text():
                return child
            if child.poll() is not None:
                pytest.fail(str(child.communicate()))
            time.sleep(.01)
        pytest.fail('fixture launch timed out')

    yield entry, launch, env, events
    for child in children:
        if child.poll() is None:
            child.terminate()
        child.communicate(timeout=5)


def test_replacement_stops_other_checkout_before_new_launch(replacement_stack):
    entry, launch, env, events = replacement_stack
    first = launch(entry('old-checkout'))
    second = launch(entry('new-checkout'))
    assert first.wait(timeout=3) == 0
    assert second.poll() is None
    lines = events.read_text().splitlines()
    assert lines.index('exit %d' % first.pid) < lines.index('start %d' % second.pid)
    assert sum(line.startswith('guard --domain 211 --config ') for line in lines) == 2


def test_invalid_configuration_leaves_existing_collection_running(replacement_stack):
    entry, launch, env, events = replacement_stack
    first = launch(entry('old-checkout'))
    candidate = entry('new-checkout')
    config = candidate.parents[1] / 'config/sensors.yaml'
    config.write_text('streams: invalid\n')
    before = events.read_text()
    result = subprocess.run(['bash', str(candidate)], env=env, capture_output=True, timeout=5)
    assert result.returncode != 0
    assert events.read_text() == before
    assert first.poll() is None


def test_cleanup_failure_prevents_new_launch(replacement_stack):
    entry, launch, env, events = replacement_stack
    first = launch(entry('old-checkout'))
    result = subprocess.run(['bash', str(entry('new-checkout'))],
                            env={**env, 'TEST_GUARD_FAILURE': '1'}, capture_output=True, timeout=5)
    assert result.returncode != 0
    assert first.poll() is None
    assert sum(line.startswith('start ') for line in events.read_text().splitlines()) == 1


def test_invalid_domain_does_not_run_cleanup(replacement_stack):
    entry, launch, env, events = replacement_stack
    first = launch(entry('old-checkout'))
    before = events.read_text()
    result = subprocess.run(['bash', str(entry('new-checkout'))],
                            env={**env, 'ROS_DOMAIN_ID': '233'}, capture_output=True, timeout=5)
    assert result.returncode == 2
    assert events.read_text() == before
    assert first.poll() is None


def test_unknown_collection_lock_is_not_bypassed(replacement_stack, tmp_path):
    import fcntl
    entry, launch, env, events = replacement_stack
    lock_dir = tmp_path / ('sensor-hub-%d' % os.getuid())
    lock_dir.mkdir()
    with (lock_dir / 'collection-211.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = subprocess.run(['bash', str(entry('new-checkout'))],
                                env=env, capture_output=True, timeout=5)
    assert result.returncode == 73
    assert not any(line.startswith('start ') for line in events.read_text().splitlines())
