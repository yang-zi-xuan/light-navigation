"""Exercise launcher isolation and process ownership without ROS or hardware."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
import unittest


FAKE_PYTHON = r'''
import json, os, signal, socket, sys, time
from pathlib import Path
args = sys.argv[1:]
kind = "check" if args[0] == "-c" else args[1].split(".")[-1]
with open(os.environ["LAUNCH_LOG"], "a") as log:
    log.write(json.dumps({"kind":kind, "args":args, "pid":os.getpid(),
        "endpoint":os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT"),
        "backend":os.getenv("VLN_MOTION_BACKEND"),
        "acquire":os.getenv("D435_AUTO_ACQUIRE")}) + "\n")
if kind == "check":
    sys.exit(0)
if kind == "ros_sensor_bridge":
    endpoint = os.environ["VLN_SENSOR_BRIDGE_ENDPOINT"]
    sock = socket.socket(socket.AF_UNIX)
    sock.bind(endpoint.removeprefix("ipc://"))
    print("fake bridge log", flush=True)
    def finish(*unused):
        sock.close()
        sys.exit(0)
    signal.signal(signal.SIGTERM, finish)
    signal.signal(signal.SIGINT, finish)
    while True:
        time.sleep(.01)
if kind == "codex_mcp" and os.getenv("FAKE_MCP_WAIT") == "1":
    while True:
        time.sleep(.01)
print(json.dumps({"protocol":"only", "kind":kind,
                  "input":sys.stdin.read() if kind == "codex_mcp" else "",
                  "endpoint":os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT")}))
'''


@unittest.skipUnless(Path("/proc/self/stat").exists() and shutil.which("bash"), "requires Linux and bash")
class CodexLauncherTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.root = Path(self.temporary.name)
        self.vln = self.root / "vln_demo"
        self.vln.mkdir()
        self.launcher = self.vln / "run_codex.sh"
        source = Path(__file__).resolve().parents[1] / "run_codex.sh"
        shutil.copyfile(source, self.launcher)
        scheduler = self.root / "cpu_scheduler"
        scheduler.mkdir()
        (scheduler / "enroll.sh").write_text(
            'astra_cpu_enroll() { [[ "$1" == background ]] || return 99; '
            'return "${TEST_SCHEDULER_RESULT:-0}"; }\n')
        # A launch must never source any API-related files.
        (self.vln / ".env").write_text("echo SECRET_FILE_WAS_READ; exit 99\n")
        (self.vln / ".api_profiles").mkdir()
        (self.vln / ".api_profiles/active").write_text("DO_NOT_READ\n")
        self.python = self.root / "fake-python"
        self.python.write_text("#!" + sys.executable + "\n" + FAKE_PYTHON)
        self.python.chmod(0o755)
        self.log = self.root / "launch.jsonl"
        self.env = {**os.environ, "VLN_CODEX_PYTHON":str(self.python),
                    "HIKING_ROS_PYTHON":str(self.python),
                    "LAUNCH_LOG":str(self.log), "VLN_LIBGOMP":"/nonexistent",
                    "ROS_LOG_DIR":str(self.root / "ros_logs"),
                    "XDG_RUNTIME_DIR":str(self.root)}
        self.env.pop("VLN_SENSOR_BRIDGE_ENDPOINT", None)

    def tearDown(self):
        self.temporary.cleanup()

    def local_setups(self):
        for relative in ("hiking_deploy_g1/setup_g1_foxy.sh",
                         "zixuan.yang-dev/install/local_setup.bash",
                         "lightnav_navigation/install/local_setup.bash"):
            target = self.root / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_text("echo local-setup-banner\nROOT=/deliberately/clobbered\n")

    def run_script(self, *args, input_text=""):
        return subprocess.run(["bash", str(self.launcher), *args], env=self.env,
                              capture_output=True, text=True, input=input_text, timeout=12)

    def events(self):
        return [json.loads(line) for line in self.log.read_text().splitlines()]

    def test_attach_does_not_require_ros_or_start_a_bridge(self):
        result = self.run_script("--attach", "ipc:///tmp/existing-test.sock")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)["kind"], "codex_mcp")
        self.assertEqual([e["kind"] for e in self.events()], ["check", "codex_mcp"])
        self.assertNotIn("SECRET", result.stdout + result.stderr)

    def test_cli_default_attaches_and_passes_arguments(self):
        result = self.run_script("--backend", "lightnav", "--cli", "robot_status")
        self.assertEqual(result.returncode, 0, result.stderr)
        event = self.events()[-1]
        self.assertEqual(event["kind"], "codex_cli")
        self.assertEqual(event["endpoint"], "ipc:///tmp/longan_codex_bridge.sock")
        self.assertEqual(event["args"][-1], "robot_status")
        self.assertEqual(event["backend"], "lightnav")
        self.assertEqual(event["acquire"], "0")

    def test_owned_bridge_is_cleaned_up_and_stdout_is_protocol_only(self):
        self.local_setups()
        result = self.run_script(input_text="MCP client request\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout)["protocol"], "only")
        self.assertEqual(json.loads(result.stdout)["input"], "MCP client request\n")
        self.assertIn("fake bridge log", result.stderr)
        self.assertIn("local-setup-banner", result.stderr)
        events = self.events()
        self.assertEqual([e["kind"] for e in events], ["check", "ros_sensor_bridge", "codex_mcp"])
        endpoint = events[-1]["endpoint"]
        self.assertEqual(endpoint, events[-2]["endpoint"])
        self.assertFalse(Path(endpoint[len("ipc://"):]).parent.exists())

    def test_missing_local_overlay_fails_without_starting_bridge(self):
        result = self.run_script()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("Missing local setup", result.stderr)
        self.assertEqual([e["kind"] for e in self.events()], ["check"])
        self.assertNotIn("/home/unitree/pihai", result.stderr)

    def test_external_ros_overlays_are_sourced_from_paths_with_spaces(self):
        self.local_setups()
        for variable, marker in (("G1_SENSOR_HUB_SETUP", "external sensors"),
                                 ("G1_NAV_ROS_SETUP", "external navigation")):
            overlay = self.root / marker / "local_setup.bash"
            overlay.parent.mkdir()
            overlay.write_text(f"echo '{marker}'\n")
            self.env[variable] = str(overlay)
        result = self.run_script(input_text="request\n")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("external sensors", result.stderr)
        self.assertIn("external navigation", result.stderr)
        self.assertEqual(json.loads(result.stdout)["input"], "request\n")

    def test_termination_reaps_only_owned_children_and_removes_private_socket(self):
        self.local_setups()
        self.env["FAKE_MCP_WAIT"] = "1"
        process = subprocess.Popen(["bash", str(self.launcher)], env=self.env,
                                   stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, text=True)
        events = []
        try:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                events = self.events() if self.log.exists() else []
                if any(event["kind"] == "codex_mcp" for event in events):
                    break
                if process.poll() is not None:
                    self.fail(process.communicate()[1])
                time.sleep(.02)
            self.assertTrue(any(event["kind"] == "codex_mcp" for event in events))
        finally:
            process.terminate()
            process.communicate(timeout=10)
        self.assertEqual(process.returncode, 143)
        for event in events:
            with self.assertRaises(ProcessLookupError):
                os.kill(event["pid"], 0)
        endpoint = events[-1]["endpoint"]
        self.assertFalse(Path(endpoint[len("ipc://"):]).parent.exists())

    def test_bridge_only_does_not_start_mcp_and_second_launch_is_rejected(self):
        self.local_setups()
        self.env["VLN_SENSOR_BRIDGE_ENDPOINT"] = "ipc://" + str(self.root / "persistent.sock")
        process = subprocess.Popen(["bash", str(self.launcher), "--bridge-only"],
                                   env=self.env, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        try:
            deadline = time.monotonic() + 5
            while not (self.root / "persistent.sock").exists() and time.monotonic() < deadline:
                if process.poll() is not None:
                    self.fail(process.communicate()[1])
                time.sleep(.02)
            self.assertTrue((self.root / "persistent.sock").exists())
            # An interactive shell and systemd --user need the same endpoint
            # lock even when their runtime directories differ.
            self.env["XDG_RUNTIME_DIR"] = str(self.root / "another-runtime")
            second = self.run_script("--bridge-only")
            self.assertEqual(second.returncode, 73, second.stderr)
            self.assertIsNone(process.poll())
            self.assertEqual([e["kind"] for e in self.events()], ["ros_sensor_bridge"])
        finally:
            process.terminate()
            stdout, stderr = process.communicate(timeout=5)
        self.assertEqual(stdout, "")
        self.assertIn("fake bridge log", stderr)

    def test_managed_bridge_delegates_without_starting_an_inline_bridge(self):
        result = self.run_script("--bridge-service", "install")
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual([e["kind"] for e in self.events()], ["check", "codex_bridge_service"])
        self.assertEqual(self.events()[-1]["args"][-1], "install")

    def test_scheduler_failure_prevents_bridge_socket_creation(self):
        self.local_setups()
        self.env["TEST_SCHEDULER_RESULT"] = "71"
        self.env["VLN_SENSOR_BRIDGE_ENDPOINT"] = "ipc://" + str(self.root / "persistent.sock")
        result = self.run_script("--bridge-only")
        self.assertEqual(result.returncode, 71, result.stderr)
        self.assertFalse((self.root / "persistent.sock").exists())
        self.assertFalse(self.log.exists())

    def test_managed_service_rejects_the_retired_direct_backend(self):
        result = self.run_script("--backend", "direct", "--bridge-service", "install")
        self.assertEqual(result.returncode, 2)
        self.assertFalse(self.log.exists())

    def test_bad_backend_is_rejected_before_python(self):
        result = self.run_script("--backend", "unknown")
        self.assertEqual(result.returncode, 2)
        self.assertFalse(self.log.exists())


if __name__ == "__main__":
    unittest.main()
