"""Replay terminal input using a pseudo-terminal and a simulated LightNav bridge."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import select
import signal
import subprocess
import sys
import tempfile
import time
import unittest


TESTS = Path(__file__).resolve().parent
CONSOLE = """
import json
from pathlib import Path
import sys

from agent_harness import lightnav_console
from test_lightnav_console import CapturedJournal, FakeBridge, console_runtime


requests = Path(sys.argv.pop(1))


class LoggedBridge(FakeBridge):
    def __call__(self, request, timeout_ms):
        with requests.open('a', encoding='utf-8') as log:
            log.write(json.dumps(request, ensure_ascii=False) + '\\n')
        if (request["op"] == "lightnav_query" and request["request_id"] == "fixture-request"
                and requests.with_suffix(".done").exists()):
            return {"ok": True, "request_id": request["request_id"], "state": "completed",
                    "reason": "model_stop", "cancel_reply": {"stopped": True}}
        return super().__call__(request, timeout_ms)


lightnav_console.RobotRuntime = lambda **kwargs: console_runtime(LoggedBridge(), CapturedJournal())
lightnav_console.main()
"""


@unittest.skipUnless(os.name == "posix", "requires a POSIX pseudo-terminal")
class LightNavConsoleTTYTests(unittest.TestCase):
    @contextmanager
    def console(self, *args, **kwargs):
        with tempfile.TemporaryDirectory() as directory:
            requests = Path(directory) / "requests.jsonl"
            python_paths = [str(TESTS.parent), str(TESTS)]
            if os.environ.get("PYTHONPATH"):
                python_paths.append(os.environ["PYTHONPATH"])
            env = dict(os.environ, TERM="xterm", PROMPT_TOOLKIT_NO_CPR="1", PYTHONUTF8="1",
                       PYTHONPATH=os.pathsep.join(python_paths))
            process = subprocess.Popen([sys.executable, "-B", "-c", CONSOLE, str(requests), *args],
                                       env=env, **kwargs)
            try:
                yield process, requests
            finally:
                if process.poll() is None:
                    process.kill()
                process.communicate(timeout=5)

    @contextmanager
    def terminal(self, output=None):
        import pty
        import termios

        master, slave = pty.openpty()
        try:
            original_mode = termios.tcgetattr(slave)
            if output is None:
                output = bytearray()

            def expect(fragment, start=0):
                fragment = fragment.encode()
                deadline = time.monotonic() + 8
                while (position := output.find(fragment, start)) < 0:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0 or not select.select([master], [], [], remaining)[0]:
                        self.fail(f"expected {fragment!r}, got {bytes(output)!r}")
                    output.extend(os.read(master, 8192))
                return position + len(fragment)

            with self.console(stdin=slave, stdout=slave, stderr=slave) as (process, requests):
                yield process, requests, master, expect
            self.assertEqual(termios.tcgetattr(slave), original_mode)
        finally:
            os.close(master)
            os.close(slave)

    def test_arrows_edit_chinese_and_ctrl_c_stops_without_submitting_partial_line(self):
        with self.terminal() as (process, requests, master, expect):
            expect("lightnav>")
            os.write(master, "前进\x1b[D方\x1b[C。\r".encode())
            receipt = expect("LightNav 已受理")
            prompt = expect("lightnav>", receipt)
            os.write(master, "没有发送".encode())
            expect("没有发送", prompt)
            os.write(master, b"\x03")
            expect("退出时的停止回执", prompt)
            self.assertEqual(process.wait(timeout=5), 0)
            commands = [json.loads(line) for line in requests.read_text(encoding="utf-8").splitlines()]
            actions = [c for c in commands if c["op"] != "lightnav_query"]
            self.assertEqual([c["op"] for c in actions], ["lightnav_navigate", "lightnav_stop"])
            self.assertEqual(actions[0]["instruction"], "前方进。")
            self.assertEqual(actions[1]["owner_id"], actions[0]["owner_id"])

    def test_completion_above_prompt_preserves_partial_input_and_cursor(self):
        output = bytearray()
        with self.terminal(output) as (process, requests, master, expect):
            expect("lightnav>")
            os.write(master, "第一条任务\r".encode())
            receipt = expect("LightNav 已受理")
            prompt = expect("lightnav>", receipt)
            os.write(master, "请走\x1b[D往".encode())
            draft = expect("请往走", prompt)
            requests.with_suffix(".done").touch()
            notice = expect("任务已完成", draft)
            expect("请往走", notice)
            os.write(master, "前\x1b[C。\r".encode())
            receipt = expect("LightNav 已受理", notice)
            expect("lightnav>", receipt)
            os.write(master, b"/exit\r")
            expect("退出时的停止回执", receipt)
            self.assertEqual(process.wait(timeout=5), 0)
            self.assertEqual(output.count("任务已完成".encode()), 1)
            commands = [json.loads(line) for line in requests.read_text(encoding="utf-8").splitlines()]
            self.assertEqual([c["instruction"] for c in commands if c["op"] == "lightnav_navigate"],
                             ["第一条任务", "请往前走。"])

    def test_sigterm_releases_terminal_even_with_partial_input(self):
        with self.terminal() as (process, requests, master, expect):
            prompt = expect("lightnav>")
            os.write(master, "没输入完".encode())
            expect("没输入完", prompt)
            process.send_signal(signal.SIGTERM)
            self.assertEqual(process.wait(timeout=5), 0)
            self.assertFalse(requests.exists())

    def test_piped_input_keeps_plain_line_reading(self):
        with self.console(stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE) as (process, requests):
            output, errors = process.communicate(b"/status\n/exit\n", timeout=8)
            self.assertEqual(process.returncode, 0, errors)
            self.assertIn("导航状态".encode(), output)
            self.assertNotIn(b"lightnav>", output)
            request = json.loads(requests.read_text(encoding="utf-8"))
            self.assertEqual(request["op"], "lightnav_status")


if __name__ == "__main__":
    unittest.main()
