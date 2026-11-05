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
