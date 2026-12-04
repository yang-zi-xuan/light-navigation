"""One-shot CLI listing and validation follow the same controller as the MCP connection."""
import contextlib
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from agent_harness import codex_cli


class CliControllerTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.state = self.root / "cli"
        self.profile = self.root / "controller.json"
        self.ops = []
        self.reply = {"ok": True, "control": {"controller": "sonic", "available": True}}
        for key, value in [
            ("LONGAN_CONTROLLER", ""), ("LONGAN_CONTROLLER_FILE", str(self.profile)),
            ("LONGAN_END_EFFECTOR", ""), ("LONGAN_ARM", "1"),
        ]:
            fixture = patch.dict(os.environ, {key: value})
            fixture.start()
            self.addCleanup(fixture.stop)
        def read_state(payload, timeout):
            self.ops.append(payload["op"])
            return self.reply
        for path in ("agent_harness.codex_cli.transport", "agent_harness.codex_runtime.transport"):
            fixture = patch(path, side_effect=read_state, create=True)
            fixture.start()
            self.addCleanup(fixture.stop)
        journal = patch("agent_harness.codex_runtime.DecisionJournal", return_value=None)
        journal.start()
        self.addCleanup(journal.stop)

    def cli(self, *args, expected_exit=0):
        out = io.StringIO()
        with contextlib.redirect_stdout(out), contextlib.redirect_stderr(io.StringIO()):
            if expected_exit:
                with self.assertRaises(SystemExit) as exc:
                    codex_cli.main(["--state-dir", str(self.state), *args])
                self.assertEqual(exc.exception.code, expected_exit)
            else:
                codex_cli.main(["--state-dir", str(self.state), *args])
        return json.loads(out.getvalue())

    def test_missing_record_discovers_sonic_for_list_and_argument_validation(self):
        self.assertIn("robot_arm_move", self.cli("--list-tools"))
        self.assertFalse(self.state.exists())
        # Incomplete input exercises selection and schema only, never an action.
        invalid = self.cli("robot_arm_move", "{}", expected_exit=1)
        self.assertIn("required property", invalid["error"])
        self.assertEqual(self.ops, ["lidar_state", "lidar_state"])

    def test_explicit_profile_wins_and_excludes_other_tools(self):
        with patch.dict(os.environ, {"LONGAN_CONTROLLER": "custom"}):
            self.assertNotIn("robot_arm_move", self.cli("--list-tools"))
            self.assertEqual(self.cli("robot_arm_move", "{}", expected_exit=1)["error"], "unknown_tool")
        self.assertEqual(self.ops, [])

    def test_unconfigured_embedded_caller_keeps_default_without_a_state_round_trip(self):
        with patch.dict(os.environ, {"LONGAN_CONTROLLER_FILE": ""}):
            self.assertNotIn("robot_arm_move", self.cli("--list-tools"))
        self.assertEqual(self.ops, [])

    def test_live_owner_record_and_unavailable_bridge(self):
        started = int(Path("/proc/self/stat").read_text().rpartition(")")[2].split()[19])
        self.profile.write_text(json.dumps(dict(controller="sonic", owner_pid=os.getpid(), owner_start_time=started)))
        self.assertIn("robot_arm_move", self.cli("--list-tools"))
        self.assertEqual(self.ops, [])
        self.profile.unlink()
        self.reply = {"ok": False, "error": "bridge_unavailable"}
        self.assertNotIn("robot_arm_move", self.cli("--list-tools"))
        self.assertEqual(self.ops, ["lidar_state"])
        self.assertFalse(self.state.exists())


if __name__ == "__main__":
    unittest.main()
