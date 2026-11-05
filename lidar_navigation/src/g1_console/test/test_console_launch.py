"""通过已安装 ros2 launch 验证启动、静态资源、参数、失败与退出清理。"""

import os
from pathlib import Path
import re
import signal
import socket
import subprocess
import sys
import time
from urllib.request import ProxyHandler, build_opener

import pytest


# 每次从系统取得空闲端口，避免占用用户的 8875 网关。
def free_port():
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        return listener.getsockname()[1]


# 使用独立进程组启动已安装入口，日志写文件以免管道堵塞影响启动。
@pytest.fixture
def start_launch(tmp_path):
    running = []

    def start(*arguments):
        log = tmp_path / f"launch-{len(running)}.log"
        environment = {
            **os.environ,
            "ROS_DOMAIN_ID": "227",
            "ROS_LOCALHOST_ONLY": "1",
            "G1_CONSOLE_PYTHON": sys.executable,
        }
        with log.open("w") as output:
            process = subprocess.Popen(
                ["ros2", "launch", "g1_console", "console.launch.py", *arguments],
                stdout=output,
                stderr=subprocess.STDOUT,
                env=environment,
                start_new_session=True,
            )
        running.append(process)
        return process, log

    yield start
    for process in running:
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)


# HTTP 成功才视为就绪；失败时给出具体 launch 日志。
def wait_http(process, log, port):
    opener = build_opener(ProxyHandler({}))
    deadline = time.monotonic() + 40
    last_error = None
    while time.monotonic() < deadline and process.poll() is None:
        try:
            return opener.open(f"http://127.0.0.1:{port}/", timeout=0.5).read().decode()
        except OSError as error:
            last_error = error
            time.sleep(0.1)
    pytest.fail(f"HTTP readiness failed: {last_error}\n{log.read_text()}")


# 实际页面和资源须可访问；指定 domain 进入子进程，Ctrl+C 后端口释放。
def test_launch_serves_assets_and_cleans_up(start_launch):
    port = free_port()
    process, log = start_launch(f"port:={port}", "domain_id:=226")
    html = wait_http(process, log, port)
    opener = build_opener(ProxyHandler({}))
    assets = re.findall(r'(?:src|href)="(/assets/[^\"]+)"', html)
    assert assets
    for asset in assets:
        with opener.open(f"http://127.0.0.1:{port}{asset}") as response:
            assert response.status == 200
    deadline = time.monotonic() + 3
    while "process started with pid" not in log.read_text() and time.monotonic() < deadline:
        time.sleep(0.05)
    child_pid = int(re.search(r"process started with pid \[(\d+)\]", log.read_text())[1])
    assert b"ROS_DOMAIN_ID=226\0" in Path(f"/proc/{child_pid}/environ").read_bytes()
    os.killpg(process.pid, signal.SIGINT)
    process.wait(timeout=12)
    assert not Path(f"/proc/{child_pid}").exists()
    with socket.socket() as connection:
        assert connection.connect_ex(("127.0.0.1", port)) != 0


# 远端端口占用与子进程异常必须令 launch 返回失败，不能保留空的启动会话。
def test_launch_port_conflict_returns_failure(start_launch):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        process, log = start_launch(f"port:={listener.getsockname()[1]}")
        assert process.wait(timeout=45) != 0, log.read_text()
        assert "Console gateway exited with code" in log.read_text()


def test_launch_gateway_failure_ends_launch(start_launch):
    port = free_port()
    process, log = start_launch(f"port:={port}")
    wait_http(process, log, port)
    deadline = time.monotonic() + 3
    while "process started with pid" not in log.read_text() and time.monotonic() < deadline:
        time.sleep(0.05)
    child_pid = int(re.search(r"process started with pid \[(\d+)\]", log.read_text())[1])
    os.kill(child_pid, signal.SIGKILL)
    assert process.wait(timeout=12) != 0, log.read_text()


@pytest.mark.parametrize("argument", ["domain_id:=233", "port:=80"])
def test_launch_rejects_invalid_arguments(start_launch, argument):
    process, log = start_launch(argument)
    assert process.wait(timeout=10) != 0, log.read_text()
    assert "must be an integer" in log.read_text()
