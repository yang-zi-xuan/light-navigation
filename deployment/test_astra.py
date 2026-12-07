from dataclasses import asdict
import io
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from unittest.mock import call, patch

import astra
import configuration as config


class AstraDeploymentTests(unittest.TestCase):
    def setUp(self):
        # CLI wiring tests use a private dummy lock; the actual POSIX lock is tested separately.
        guard = patch.object(astra, "odometry_lock")
        self.guard = guard.start()
        self.addCleanup(guard.stop)

    def test_old_profile_defaults_to_lidar_and_rejects_invalid_sources(self):
        saved = asdict(config.new_deployment("old-g1"))
        saved.pop("odometry_source")
        self.assertEqual(config.parse_deployment(json.dumps(saved), config.state_path()).odometry_source, "lidar")
        with self.assertRaisesRegex(ValueError, "Unknown odometry source"):
            config.parse_deployment(json.dumps(dict(saved, odometry_source="other")), config.state_path())

    def test_body_mode_starts_independently_and_lidar_condition_skips(self):
        body = config.new_deployment("old-g1", odometry_source="body")
        with patch.object(astra, "check_capture_environment"), patch.object(astra, "active", return_value=False), \
             patch.object(astra, "start_units") as units, patch.object(astra, "unit_ctl") as ctl:
            astra.start(body, False)
            self.assertEqual(units.call_args_list[-1], call("restart", config.BODY_ODOMETRY))
            ctl.assert_not_called()
        with patch.object(astra, "read_deployment", return_value=body), patch.object(astra, "select_profile"):
            self.assertEqual(astra.main(["_lidar-selected", "--state-file", "site.json"]), 1)
        with patch.object(astra, "exec_enrolled") as launch:
            astra.service(body, "body-odometry")
        _, argv, env = launch.call_args.args
        self.assertEqual(env["ASTRA_ODOMETRY_SOURCE"], "body")
        self.assertEqual(argv[-2:], ["g1_body_odometry", "body_odometry.launch.py"])

    def test_source_switch_persists_and_updates_only_idle_localization_and_bridge(self):
        with tempfile.TemporaryDirectory() as temporary, \
             patch.object(config, "config_home", return_value=Path(temporary)), \
             patch.object(astra, "check_odometry_idle") as idle, patch.object(astra, "select_profile"), \
             patch.object(astra, "active", return_value=True), patch.object(astra, "unit_ctl") as ctl, \
             patch("sys.stdout", new=io.StringIO()):
            setup = config.new_deployment("old-g1", voice=True, pocket3=True)
            config.write_atomic(config.state_path(), json.dumps(asdict(setup)))
            self.assertEqual(astra.main(["odometry", "set", "body"]), 0)
            idle.assert_called_once_with(setup, True)
            self.assertEqual(ctl.call_args_list, [call("stop", config.LOCALIZATION), call("start", config.BODY_ODOMETRY),
                            call("restart", config.BRIDGE)])
            self.assertEqual(asdict(config.read_deployment()), dict(asdict(setup), odometry_source="body"))
            ctl.reset_mock()
            self.assertEqual(astra.main(["odometry", "set", "lidar"]), 0)
            self.assertEqual(ctl.call_args_list, [call("start", config.BODY_ODOMETRY), call("start", config.LOCALIZATION),
                            call("restart", config.BRIDGE)])
            self.assertEqual(config.read_deployment(), setup)

    def test_failed_start_restores_original_source_and_service_states(self):
        setup = config.new_deployment("old-g1", odometry_source="body")
        with tempfile.TemporaryDirectory() as temporary, \
             patch.object(config, "config_home", return_value=Path(temporary)), \
             patch.object(astra, "check_odometry_idle"), \
             patch.object(astra, "active", side_effect=lambda name: name != config.LOCALIZATION), \
             patch.object(astra, "unit_ctl") as ctl:
            original = json.dumps(asdict(setup))
            config.write_atomic(config.state_path(), original)
            with self.assertRaisesRegex(ValueError, "failed to stay active"):
                astra.set_odometry(setup, "lidar")
            self.assertEqual(config.state_path().read_text(encoding="utf-8"), original)
            self.assertEqual(ctl.call_args_list[-3:], [call("stop", config.LOCALIZATION),
                             call("start", config.BODY_ODOMETRY), call("restart", config.BRIDGE)])

    def test_refuse_running_executor_and_active_formal_or_preview_request(self):
        setup = config.new_deployment("old-g1")
        stopped = subprocess.CompletedProcess([], 0, stdout=json.dumps(dict(phase="stopped")))
        with patch.object(subprocess, "run", return_value=subprocess.CompletedProcess([], 0, stdout='{"phase":"running"}')):
            with self.assertRaisesRegex(ValueError, "motion shutdown"):
                astra.check_odometry_idle(setup, True)
        for key in ("active_request_id", "preview_active_request_id"):
            receipt = subprocess.CompletedProcess([], 0, stdout=json.dumps({"ok":True, "inference_phase":"idle", key:"active"}))
            with patch.object(subprocess, "run", side_effect=[stopped, receipt]), self.assertRaisesRegex(ValueError, "LightNav"):
                astra.check_odometry_idle(setup, True)

    def test_localization_recovers_when_foxy_launch_exits_cleanly(self):
        files = config.generated_files(config.new_deployment("old-g1"))
        unit = config.config_home() / "systemd/user" / config.LOCALIZATION
        self.assertIn("Restart=always", files[unit].splitlines())
        self.assertIn("KillSignal=SIGINT", files[unit].splitlines())

    def test_real_profile_actions_require_matching_board(self):
        with patch.object(config, "board_serial", return_value=None):
            with self.assertRaisesRegex(ValueError, "serial unavailable"):
                config.select_profile("old-g1")
            self.assertEqual(config.select_profile("old-g1", verify=False), "old-g1")
        with patch.object(config, "board_serial", return_value="1421426022480"):
            self.assertEqual(config.select_profile(), "g1-15")
            with self.assertRaisesRegex(ValueError, "does not match"):
                config.select_profile("old-g1")

    def test_profiles_resolve_sensor_and_transport(self):
        home = str(Path.home())
        with patch.dict(os.environ, {"USERPROFILE": home, "HOME": home}, clear=True):
            old = config.new_deployment("old-g1")
            g1 = config.new_deployment("g1-15")
        self.assertEqual(old.board["serial"], "1424325092443")
        self.assertEqual(old.ros_domain, 0)
        self.assertEqual(old.environment()["G1_SDK_INTERFACE"], "eth0")
        self.assertEqual(old.dds_config, str(Path.home() / "cyclonedds_ws/cyclonedds.xml"))
        self.assertEqual(Path(old.environment()["G1_SENSOR_CONFIG"]).name, "sensors_phone.yaml")
        self.assertEqual(Path(g1.environment()["G1_SENSOR_CONFIG"]).name, "sensors_g1_15_navigation.yaml")
        self.assertEqual(config.new_deployment("g1-15", pocket4=True).sensor_config, g1.sensor_config)
        self.assertTrue(Path(g1.dds_config).is_absolute())

    def test_pocket3_selection_is_exclusive_and_requires_a_supported_profile(self):
        with patch("sys.stderr", new=io.StringIO()), self.assertRaises(SystemExit) as error:
            astra.parser().parse_args(["install", "--profile", "old-g1", "--pocket3", "--pocket4"])
        self.assertEqual(error.exception.code, 2)
        with self.assertRaisesRegex(ValueError, "Pocket 3 capture is unavailable.*g1-15"):
            config.new_deployment("g1-15", pocket3=True)

        state_file = Path("deployment.json")
        saved = asdict(config.new_deployment("old-g1", pocket4=True))
        saved.pop("pocket3_enabled")
        previous = config.parse_deployment(json.dumps(saved), state_file)
        self.assertEqual(previous.sensor_config.name, "sensors_phone_pocket4.yaml")
        self.assertFalse(previous.pocket3_enabled)
        saved["pocket3_enabled"] = True
        with self.assertRaisesRegex(ValueError, "at most one optional Pocket camera"):
            config.parse_deployment(json.dumps(saved), state_file)

    def test_generated_mcp_and_voice_socket_from_same_profile(self):
        default = config.new_deployment("g1-15")
        _, plain = config.mcp_manifests(default)
        self.assertEqual(set(json.loads(plain)["mcpServers"]), {"astra-navigation"})
        setup = config.new_deployment("g1-15", voice=True, voice_socket="/tmp/shared voice.sock")
        codex, claude = config.mcp_manifests(setup)
        self.assertEqual(set(json.loads(claude)["mcpServers"]), {"astra-navigation", "astra-voice"})
        self.assertNotIn("astra-task-archive", codex)
        for name in ("astra-navigation", "astra-voice"):
            self.assertIn(f'[mcp_servers."{name}"]', codex)
        with patch.object(astra, "exec_process") as execute:
            astra.service(setup, "voice")
            service_args = execute.call_args.args[0]
            astra.launch_tool(setup, "voice")
            client_args = execute.call_args.args[0]
        self.assertEqual(service_args[service_args.index("--socket") + 1], setup.voice_socket)
        self.assertEqual(client_args[-1], setup.voice_socket)

    def test_render_in_spaces_skips_systemd_and_preserves_credential_path(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary)
            root = path / "Astra Navigation 25%"
            result = path / "candidate output"
            lightnav = root / ".runtime/old-g1/lightnav.env"
            python = root / "mcp env/bin/python"
            with patch.object(config, "ROOT", root), patch.object(astra, "ROOT", root), \
                 patch.object(config, "board_serial") as board, patch.object(astra, "unit_ctl") as ctl, \
                 patch("sys.stdout", new=io.StringIO()):
                result_code = astra.main([
                    "install", "--profile", "old-g1", "--render-only", "--output-dir", str(result),
                    "--lightnav-env", str(lightnav), "--mcp-python", str(python),
                    "--ros-domain", "24", "--pocket3",
                ])
            self.assertEqual(result_code, 0)
            board.assert_not_called()
            ctl.assert_not_called()
            state = json.loads((result / "config/astra/deployment.json").read_text(encoding="utf-8"))
            self.assertEqual(state["lightnav_env"], str(lightnav))
            self.assertEqual(state["mcp_python"], str(python))
            self.assertEqual(state["ros_domain"], 24)
            self.assertTrue(state["pocket3_enabled"])
            self.assertFalse(state["pocket4_enabled"])
            self.assertNotIn("archive_enabled", state)
            unit = (result / "config/systemd/user" / config.BRIDGE).read_text(encoding="utf-8")
            self.assertIn("EnvironmentFile=-" + str(lightnav).replace("%", "%%"), unit.splitlines())
            self.assertIn("WorkingDirectory=" + str(root).replace("%", "%%"), unit.splitlines())
            self.assertIn(config.unit_quote(root / "deployment/astra.py", command=True), unit)
            self.assertFalse((result / "config/systemd/user" / config.VOICE).exists())
            args = json.loads((result / "project/.mcp.json").read_text(encoding="utf-8"))["mcpServers"]
            self.assertEqual(args["astra-navigation"]["args"], [str(root / "astra"), "mcp", "navigation"])

    def test_install_refreshes_legacy_manifests_without_changing_active_service_settings(self):
        with tempfile.TemporaryDirectory() as temporary:
            folder = Path(temporary)
            root = folder / "Astra Navigation"
            home = folder / "xdg"
            with patch.object(config, "ROOT", root), patch.object(astra, "ROOT", root), \
                 patch.object(config, "config_home", return_value=home), \
                 patch.object(astra, "config_home", return_value=home), \
                 patch.object(config, "board_serial", return_value="1424325092443"), \
                 patch.object(astra, "active", return_value=True) as active, patch.object(astra, "unit_ctl") as ctl, \
                 patch("sys.stdout", new=io.StringIO()):
                setup = config.new_deployment("old-g1", voice=True)
                files = config.generated_files(setup)
                for path, content in files.items():
                    config.write_atomic(path, content)
                codex = root / ".codex/config.toml"
                claude = root / ".mcp.json"
                archive_args = [str(root / "astra"), "mcp", "archive"]
                legacy_json = json.loads(files[claude])
                legacy_json["mcpServers"]["astra-task-archive"] = {
                    "type": "stdio", "command": "/bin/bash", "args": archive_args,
                }
                legacy_toml = (files[codex] + '\n[mcp_servers."astra-task-archive"]\n'
                               'command = "/bin/bash"\nargs = ' + json.dumps(archive_args) + "\n")
                config.write_atomic(claude, json.dumps(legacy_json))
                config.write_atomic(codex, legacy_toml)
                legacy_fields = asdict(setup)
                legacy_fields.pop("pocket3_enabled")
                legacy_state = json.dumps({**legacy_fields, "archive_enabled": True})
                config.write_atomic(config.state_path(), legacy_state)
                args = ["install", "--profile", "old-g1", "--with-voice"]
                self.assertEqual(astra.main(args), 0)
                self.assertEqual(claude.read_text(encoding="utf-8"), files[claude])
                self.assertEqual(codex.read_text(encoding="utf-8"), files[codex])
                self.assertEqual(config.read_deployment(), setup)
                self.assertEqual(config.state_path().read_text(encoding="utf-8"), legacy_state)
                active.assert_not_called()
                with patch("sys.stderr", new=io.StringIO()) as stderr:
                    self.assertEqual(astra.main([*args, "--ros-domain", str((setup.ros_domain + 1) % 233)]), 1)
                self.assertIn("before updating it", stderr.getvalue())
                self.assertEqual(config.state_path().read_text(encoding="utf-8"), legacy_state)
            ctl.assert_called_once_with("daemon-reload")

    def test_install_rejects_custom_legacy_archive_command(self):
        setup = config.new_deployment("old-g1")
        _, generated = config.mcp_manifests(setup)
        manifest = json.loads(generated)
        manifest["mcpServers"]["astra-task-archive"] = {
            "type": "stdio", "command": "/bin/bash", "args": ["custom-script", "mcp", "archive"],
        }
        self.assertFalse(astra.established_manifest(Path(".mcp.json"), json.dumps(manifest)))

    def test_scheduler_failure_leaves_existing_camera_and_tool_units_alone(self):
        setup = config.new_deployment("g1-15")
        failure = subprocess.CalledProcessError(1, ["astra-cpu"])
        with patch.object(Path, "is_file", return_value=True), \
             patch.object(astra, "run", side_effect=failure) as run, \
             patch.object(astra, "unit_ctl") as ctl:
            with self.assertRaises(subprocess.CalledProcessError):
                astra.start(setup, False)
        self.assertIn("astra_cpu_enroll background", run.call_args.args[0][2])
        self.assertEqual(run.call_args.args[0][-1], config.ROOT / "operations/cpu_scheduler/enroll.sh")
        ctl.assert_not_called()

    def test_takeover_preview_is_read_only_and_reports_blockers(self):
        setup = config.new_deployment("g1-15")
        with patch.object(astra, "read_deployment", return_value=setup), patch.object(astra, "select_profile"), \
             patch.object(astra, "prepare_takeover", return_value=False) as takeover, \
             patch.object(astra, "check_runtime_environment") as runtime, patch.object(astra, "unit_ctl") as ctl, \
             patch.object(astra, "takeover_lock") as lock:
            self.assertEqual(astra.main(["start", "--takeover", "--dry-run"]), 1)
        takeover.assert_called_once_with(config.ROOT, "g1-15", dry_run=True)
        self.guard.assert_not_called()
        runtime.assert_not_called()
        lock.assert_not_called()
        ctl.assert_not_called()

    def test_takeover_only_starts_after_valid_install_and_handoff(self):
        setup = config.new_deployment("g1-15")
        with tempfile.TemporaryDirectory() as temporary:
            unit = Path(temporary) / config.BRIDGE
            with patch.object(astra, "generated_files", return_value={unit: "expected"}), \
                 patch.object(astra, "check_runtime_environment"), patch.object(astra, "check_legacy_units"), \
                 patch.object(astra, "takeover_lock") as lock, \
                 patch.object(astra, "prepare_takeover") as release, patch.object(astra, "start_units") as start:
                with self.assertRaisesRegex(ValueError, config.BRIDGE):
                    astra.start(setup, False, takeover=True)
                release.assert_not_called()
                lock.assert_not_called()
                unit.write_text("expected", encoding="utf-8")
                release.return_value = False
                self.assertEqual(astra.start(setup, False, takeover=True), 1)
                start.assert_not_called()
                release.return_value = True
                self.assertEqual(astra.start(setup, False, takeover=True), 0)
                self.assertEqual(lock.return_value.__exit__.call_count, 2)
                self.assertEqual(start.call_args_list, [
                    call("restart", config.SENSORS, config.POCKET, config.BRIDGE),
                    call("restart", config.BODY_ODOMETRY, config.LOCALIZATION)])

    def test_start_replaces_only_requested_units(self):
        setup = config.new_deployment("old-g1", voice=True)
        for voice in (False, True):
            with self.subTest(voice=voice), patch.object(Path, "is_file", return_value=True), \
                 patch.object(astra, "run") as run, patch.object(astra, "unit_ctl") as ctl, \
                 patch.object(astra, "active", side_effect=lambda unit: unit in (
                     config.SENSORS, config.BRIDGE, config.BODY_ODOMETRY, config.LOCALIZATION)) as active:
                astra.start(setup, voice)
            run.assert_called_once()
            expected = [call("restart", config.SENSORS, config.BRIDGE),
                        call("restart", config.BODY_ODOMETRY, config.LOCALIZATION)]
            if voice:
                expected.append(call("restart", config.VOICE))
            self.assertEqual(ctl.call_args_list, expected)
            active.assert_any_call("astra-lightnav-old-g1-bridge.service")
            self.assertNotIn(call("astra-lightnav-pro6000-control.service"), active.call_args_list)

    def test_managed_old_g1_capture_never_replaces_other_owners(self):
        for flags, profile in (({}, "sensors_phone.yaml"), ({"pocket3": True}, "sensors_codex.yaml"),
                               ({"pocket4": True}, "sensors_phone_pocket4.yaml")):
            with self.subTest(flags=flags), patch.object(astra, "exec_process") as execute:
                astra.service(config.new_deployment("old-g1", **flags), "sensors")
                args, env = execute.call_args.args
                self.assertEqual(Path(args[1]).name, "run_phone_sensors.sh")
                self.assertIn("external_pockets:=true", args)
                self.assertTrue(args[-1].endswith(profile))
                self.assertEqual(Path(env["G1_SENSOR_CONFIG"]).name, profile)
                self.assertEqual(env["SENSOR_HUB_REPLACE_EXISTING"], "0")

    def test_phone_start_starts_managed_capture_and_bridge_without_restarting_voice(self):
        setup = config.new_deployment("old-g1", voice=True, pocket4=True)
        with patch.object(astra, "read_deployment", return_value=setup), patch.object(astra, "select_profile"), \
             patch.object(Path, "is_file", return_value=True), patch.object(astra, "run"), \
             patch.object(astra, "unit_ctl") as ctl, \
             patch.object(astra, "active", side_effect=lambda unit: unit in (config.SENSORS, config.BRIDGE)):
            self.assertEqual(astra.main(["phone", "start"]), 0)
        self.assertEqual(ctl.call_args_list, [call("restart", config.SENSORS), call("start", config.BRIDGE)])

    def test_pocket_and_insta_outputs_restart_independently_and_keep_bridge_alive(self):
        setup = config.new_deployment("old-g1", pocket3=True)
        for cmd, unit in ((["pocket"], config.POCKET), (["insta360", "image"], config.INSTA_OUTPUTS["image"]),
                          (["insta360", "video"], config.INSTA_OUTPUTS["video"])):
            with self.subTest(cmd=cmd), patch.object(astra, "read_deployment", return_value=setup), \
                 patch.object(astra, "select_profile"), patch.object(astra, "check_capture_environment"), \
                 patch.object(astra.os, "access", return_value=True), patch.object(astra, "active", return_value=True), \
                 patch.object(astra, "unit_ctl") as ctl:
                ctl.return_value.returncode = 0
                self.assertEqual(astra.main([*cmd, "start"]), 0)
                self.assertEqual(astra.main([*cmd, "stop"]), 0)
                self.assertEqual(ctl.call_args_list, [call("restart", unit), call("start", config.BRIDGE), call("stop", unit)])

    def test_insta_outputs_depend_on_the_same_idle_stopped_owner(self):
        setup = config.new_deployment("old-g1", pocket3=True)
        units = config.units(setup, Path("/run/config.json"))
        self.assertIn("StopWhenUnneeded=yes", units[config.INSTA_CAPTURE])
        for mode, unit in config.INSTA_OUTPUTS.items():
            self.assertIn("Requires=" + config.INSTA_CAPTURE, units[unit])
            self.assertIn("After=" + config.INSTA_CAPTURE, units[unit])
            with patch.object(astra, "exec_enrolled") as execute:
                astra.service(setup, "insta360-" + mode)
            role, argv, env = execute.call_args.args
            self.assertEqual(role, "realtime-video")
            self.assertEqual(argv[-4:], ["/usr/bin/python3", "-m", "sensor_hub.insta360_relay", mode])
            self.assertEqual(env["CYCLONEDDS_URI"], "file://" + setup.dds_config)

    def test_project_start_retains_configured_pocket_but_not_insta(self):
        setup = config.new_deployment("old-g1", pocket3=True)
        with patch.object(astra, "check_capture_environment"), patch.object(astra, "start_units") as start:
            astra.start(setup, False)
        self.assertEqual(start.call_args_list, [call("restart", config.SENSORS, config.POCKET, config.BRIDGE),
                                               call("restart", config.BODY_ODOMETRY, config.LOCALIZATION)])

    def test_voice_start_starts_only_voice(self):
        setup = config.new_deployment("old-g1", voice=True)
        with patch.object(astra, "read_deployment", return_value=setup), patch.object(astra, "select_profile"), \
             patch.object(astra, "active", side_effect=lambda unit: unit == config.VOICE), \
             patch.object(astra, "unit_ctl") as ctl:
            self.assertEqual(astra.main(["voice", "start"]), 0)
        ctl.assert_called_once_with("start", config.VOICE)

    def test_control_uses_installed_ros_environment_and_requires_actuation_flag(self):
        setup = config.new_deployment("old-g1", domain=24, ros_python="old g1/venv/bin/python",
                                      robot_interfaces_setup="old g1/interfaces/setup.bash",
                                      dds_setup="old g1/dds/setup.bash", dds_config="old g1/dds.xml")
        with patch.object(astra, "read_deployment", return_value=setup), \
             patch.object(astra, "select_profile") as select, patch.object(astra, "exec_process") as execute:
            with patch("sys.stderr", new=io.StringIO()), self.assertRaises(SystemExit) as error:
                astra.main(["control"])
            self.assertEqual(error.exception.code, 2)
            execute.assert_not_called()
            self.assertEqual(astra.main(["control", "--actuate"]), 0)
        select.assert_called_once_with("old-g1")
        argv, env = execute.call_args.args
        self.assertEqual(argv, ["/bin/bash", config.ROOT / "hiking_deploy_g1/run_d435_cpp.sh",
                                "--interface", setup.sdk_interface, "--nodryrun"])
        self.assertEqual(env["HIKING_ROS_PYTHON"], setup.ros_python)
        self.assertEqual(env["G1_ROBOT_INTERFACES_SETUP"], setup.robot_interfaces_setup)
        self.assertEqual(env["G1_DDS_SETUP"], setup.dds_setup)
        self.assertEqual(env["G1_DDS_CONFIG"], setup.dds_config)
        self.assertEqual(env["ROS_DOMAIN_ID"], "24")

    def test_motion_requires_explicit_actuate_and_forwards_existing_controls(self):
        with patch("sys.stderr", new=io.StringIO()):
            with self.assertRaises(SystemExit) as error:
                astra.parser().parse_args(["motion", "start"])
        self.assertEqual(error.exception.code, 2)
        setup = config.new_deployment("g1-15")
        with patch.object(astra, "read_deployment", return_value=setup), \
             patch.object(astra, "select_profile"), patch.object(astra, "native", return_value=0) as native:
            self.assertEqual(astra.main(["motion", "start", "--actuate", "--pocket4"]), 0)
        native.assert_called_once_with(setup, "start", "--actuate", "--pocket4", check=False)

    def test_motion_status_is_bounded_lifecycle_query(self):
        setup = config.new_deployment("g1-15")
        with patch.object(astra, "read_deployment", return_value=setup), \
             patch.object(astra, "select_profile"), patch.object(astra, "native", return_value=0) as native:
            self.assertEqual(astra.main(["motion", "status"]), 0)
        native.assert_called_once_with(setup, "lifecycle-status", check=False)

    def test_call_keeps_tool_session_and_json_arguments(self):
        setup = config.new_deployment("old-g1")
        args = ["--session", "task-one", "navigation_status", "{}"]
        with patch.object(astra, "read_deployment", return_value=setup), \
             patch.object(astra, "select_profile"), patch.object(astra, "exec_enrolled") as execute:
            self.assertEqual(astra.main(["call", *args]), 0)
        role, argv, env = execute.call_args.args
        self.assertEqual(role, "navigation")
        self.assertEqual(argv, [setup.mcp_python, "-m", "agent_harness.codex_cli", *args])
        self.assertEqual(env["VLN_SENSOR_BRIDGE_ENDPOINT"], setup.endpoint)

    def test_lightnav_opens_console_with_the_deployed_bridge_and_python(self):
        setup = config.new_deployment("old-g1")
        with patch.object(astra, "read_deployment", return_value=setup), \
             patch.object(astra, "select_profile"), patch.object(astra, "exec_enrolled") as execute:
            self.assertEqual(astra.main(["lightnav"]), 0)
        role, argv, env = execute.call_args_list[0].args
        self.assertEqual(role, "navigation")
        self.assertEqual(argv, [setup.mcp_python, "-m", "agent_harness.lightnav_console"])
        self.assertEqual(env["VLN_SENSOR_BRIDGE_ENDPOINT"], setup.endpoint)
        execute.assert_called_once()

    def test_preview_loads_its_own_overlay_and_only_the_preview_module(self):
        setup = config.new_deployment("old-g1")
        with patch.object(astra, "read_deployment", return_value=setup), \
             patch.object(astra, "select_profile"), patch.object(Path, "is_file", return_value=True), \
             patch.object(astra, "exec_enrolled", side_effect=SystemExit(0)) as execute:
            with self.assertRaises(SystemExit) as result:
                astra.main(["lightnav", "--preview", "--rounds", "3", "--instruction", "走向门口"])
        self.assertEqual(result.exception.code, 0)
        role, argv, env = execute.call_args.args
        self.assertEqual(role, "navigation")
        self.assertIn(config.ROOT / "lightnav_navigation/install/setup.bash", argv)
        self.assertEqual(argv[-8:], ["-m", "agent_harness.lightnav_preview", "--odometry-source", "lidar",
                                     "--rounds", "3", "--instruction", "走向门口"])
        self.assertEqual(env["CYCLONEDDS_URI"], "file://" + setup.dds_config)

    def test_camera_selection_routes_to_requested_mode(self):
        setup = config.new_deployment("old-g1")
        for flags, module in (([], "lightnav_console"), (["--preview"], "lightnav_preview")):
            for name in ("insta360", "insta360_video", "phone"):
                with self.subTest(flags=flags, name=name), \
                     patch.object(astra, "read_deployment", return_value=setup), \
                     patch.object(astra, "select_profile"), patch.object(Path, "is_file", return_value=True), \
                     patch.object(astra, "exec_enrolled") as execute:
                    self.assertEqual(astra.main(["lightnav", *flags, "--source", name]), 0)
                    execute.assert_called_once()
                    options = (["--odometry-source", "lidar"] if flags else []) + [
                        "--source", "phone" if name == "phone" else "insta360"]
                    self.assertEqual(execute.call_args.args[1][-len(options)-1:], ["agent_harness." + module, *options])

    def test_only_preview_imports_the_site_websocket_settings_together(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "lightnav.env"
            path.write_text('LIGHTNAV_WS_URL="wss://nav.test:9000/route"\n'
                            'LIGHTNAV_WS_TOKEN_FILE="secrets/two words"\n'
                            'UNRELATED=$(exit 3)\n', encoding="utf-8")
            setup = config.new_deployment("old-g1", lightnav_env=str(path))
            with patch.dict(os.environ, {"LIGHTNAV_WS_CA_FILE":"wrong-site-cert"}), \
                    patch.object(astra, "read_deployment", return_value=setup), \
                    patch.object(astra, "select_profile"), patch.object(Path, "is_file", return_value=True), \
                    patch.object(astra, "exec_enrolled") as execute:
                self.assertEqual(astra.main(["lightnav", "--preview"]), 0)
                env = execute.call_args.args[2]
                self.assertEqual(env["LIGHTNAV_WS_URL"], "wss://nav.test:9000/route")
                self.assertEqual(Path(env["LIGHTNAV_WS_TOKEN_FILE"]), Path(setup.root) / "secrets/two words")
                self.assertNotIn("UNRELATED", env)
                self.assertNotIn("LIGHTNAV_WS_CA_FILE", env)

    def test_local_line_editor_packages_are_only_visible_to_the_console(self):
        setup = config.new_deployment("old-g1")
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            packages = root / ".runtime/lightnav-console-python"
            packages.mkdir(parents=True)
            with patch.object(astra, "ROOT", root), patch.object(astra, "exec_enrolled") as execute:
                astra.launch_tool(setup, "lightnav")
                astra.launch_tool(setup, "navigation")
        console_env, navigation_env = [result.args[2] for result in execute.call_args_list]
        self.assertEqual(console_env["PYTHONPATH"].split(os.pathsep)[0], str(packages))
        self.assertNotIn(str(packages), navigation_env["PYTHONPATH"].split(os.pathsep))

    def test_optional_voice_service_uses_realtime_scheduling(self):
        setup = config.new_deployment("old-g1", voice=True)
        with patch.object(astra, "exec_enrolled") as execute:
            astra.service(setup, "voice")
            astra.launch_tool(setup, "voice")
        self.assertEqual([call.args[0] for call in execute.call_args_list], ["realtime-audio", "background"])

    def test_realtime_uses_voice_socket_and_configured_key_path(self):
        setup = config.new_deployment("old-g1", voice=True)
        for flags in ([], ["--source", "phone"]):
            with self.subTest(flags=flags), patch.object(astra, "active", return_value=True), \
                 patch.object(astra, "exec_enrolled") as execute:
                astra.launch_realtime(setup, astra.parser().parse_args(["realtime", *flags]))
                self.assertEqual(execute.call_args.args[1], [setup.mcp_python, "-m", "agent_harness.realtime", *flags])
        for camera, profile in (("pocket3", "sensors_codex.yaml"), ("pocket4", "sensors_phone_pocket4.yaml")):
            with self.subTest(camera=camera):
                setup = config.new_deployment("old-g1", voice=True, doubao_api_key_file="private-key", **{camera: True})
                args = astra.parser().parse_args(["realtime", "--source", camera, "--observe-only"])
                with patch.object(astra, "active", return_value=True), patch.object(astra, "exec_enrolled") as execute:
                    astra.launch_realtime(setup, args)
                role, argv, env = execute.call_args.args
                self.assertEqual(role, "realtime-audio")
                self.assertEqual(argv[1:5], ["-m", "agent_harness.realtime", "--source", camera])
                self.assertEqual(argv[-3:], ["--api-key-file", setup.doubao_api_key_file, "--observe-only"])
                self.assertEqual(env["G1_VOICE_SOCKET"], setup.voice_socket)
                self.assertEqual(Path(env["G1_SENSOR_CONFIG"]).name, profile)
                self.assertTrue(Path(env["ASTRA_CPU_ENROLL"]).is_file())

    def test_archive_reader_remains_explicitly_available_with_an_installed_profile(self):
        setup = config.new_deployment("old-g1")
        with patch.object(astra, "read_deployment", return_value=setup) as read, \
             patch.object(astra, "select_profile") as select, patch.object(astra, "exec_enrolled") as execute:
            self.assertEqual(astra.main(["mcp", "archive"]), 0)
        read.assert_called_once()
        select.assert_called_once_with("old-g1")
        role, argv, env = execute.call_args.args
        self.assertEqual(role, "background")
        self.assertEqual(argv, [setup.mcp_python, "-m", "agent_harness.memory_mcp"])
        self.assertEqual(env["VLN_SENSOR_BRIDGE_ENDPOINT"], setup.endpoint)

    def test_cpu_status_samples_without_requiring_a_deployment(self):
        with patch.object(astra, "exec_process") as execute, patch.object(astra, "read_deployment") as read:
            self.assertEqual(astra.main(["cpu", "status", "--sample-seconds", "2"]), 0)
        read.assert_not_called()
        self.assertEqual(execute.call_args.args[0], ["/usr/bin/python3", config.ROOT / "operations/cpu_scheduler/scheduler.py",
                                                    "status", "--sample-seconds", "2.0"])


@unittest.skipUnless(os.name == "posix", "operator lifecycle uses POSIX locks")
class OdometryLockTests(unittest.TestCase):
    def test_executor_and_previews_share_ownership_and_exclude_source_switch(self):
        with tempfile.TemporaryDirectory() as temporary, patch.object(Path, "home", return_value=Path(temporary)):
            with astra.odometry_lock(False), astra.odometry_lock(False):
                with self.assertRaisesRegex(ValueError, "odometry|里程计"):
                    astra.odometry_lock(True)
            with astra.odometry_lock(True):
                with self.assertRaisesRegex(ValueError, "odometry|里程计"):
                    astra.odometry_lock(False)


if __name__ == "__main__":
    unittest.main()
