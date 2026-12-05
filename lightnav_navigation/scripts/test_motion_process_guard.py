"""Exercise the launch conflict scan using disposable process metadata."""

from pathlib import Path
import tempfile
import unittest

from motion_process_guard import conflicting_processes, is_motion_command


class MotionProcessGuardTests(unittest.TestCase):
    def test_only_motion_commands_are_recognized(self):
        self.assertTrue(is_motion_command(["/install/forward_path_tracking"]))
        self.assertTrue(is_motion_command([
            "/usr/bin/python3", "/opt/ros/bin/ros2", "launch",
            "navigation_bridge", "navigation_bridge.launch.py", "fusion_mode:=true",
        ]))
        self.assertFalse(is_motion_command([
            "ros2", "launch", "g1_navigation_bringup", "fusion.launch.py", "actuate:=false",
        ]))
        self.assertFalse(is_motion_command(["grep", "navigation_bridge_node"]))
        self.assertFalse(is_motion_command(["/usr/bin/pocket4_node"]))

    def test_only_live_same_domain_processes_are_reported(self):
        with tempfile.TemporaryDirectory(prefix="astra_motion_guard_") as temporary:
            for pid, state, domain in ((10, "S", 3), (11, "S", 4), (12, "Z", 3)):
                process = Path(temporary) / str(pid)
                process.mkdir()
                (process / "stat").write_text(f"{pid} (motion) {state}")
                (process / "cmdline").write_bytes(b"/opt/bin/navigation_bridge_node\0")
                (process / "environ").write_bytes(f"ROS_DOMAIN_ID={domain}\0".encode())
            self.assertEqual(
                list(conflicting_processes(temporary, "3")),
                [("10", "3", "navigation_bridge_node")],
            )


if __name__ == "__main__":
    unittest.main()
