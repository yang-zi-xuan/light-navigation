"""Bounded read-only phone fallback; no ROS, Android, GPS or network is started."""
import ast
import asyncio
import copy
import json
from pathlib import Path
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

from agent_harness import coarse_location
from agent_harness import phone_reader
from agent_harness import phone_navigation
from agent_harness.phone_reader import PhoneContextReader, ReaderFailure


def payload():
    return {"schema_version": 1, "source": "amap_web_walking", "state": "navigating", "seq": 1,
            "ok": True, "fresh": True, "navigable": True, "session_id": "test",
            "snapshot_age_seconds": .1, "effective_location_age_seconds": .2,
            "location": {"longitude": 116.3, "latitude": 39.9, "coordinate_system": "wgs84", "accuracy_m": 10, "is_mock": False},
            "map_location": {"longitude": 116.306, "latitude": 39.906, "coordinate_system": "gcj02", "age_ms": 100},
            "destination": {"longitude": 116.32, "latitude": 39.91, "coordinate_system": "gcj02"},
            "navigation": {"instruction": "向前", "road": "步行道", "action": "", "assistant_action": "",
                           "step_index": 0, "step_count": 1, "remaining_distance_m": 1000, "remaining_duration_s": 700,
                           "distance_to_next_turn_m": 1000, "distance_to_destination_m": 900, "off_route_distance_m": 2,
                           "next_waypoint": {"longitude": 116.32, "latitude": 39.91, "coordinate_system": "gcj02"}}}


def coarse():
    return coarse_location.sanitize_snapshot({"schema_version": 1, "source": "phone_coarse_location", "enabled": True,
        "provider_id": "system", "state": "ready", "seq": 1, "updated_at_unix_ms": 1, "updated_elapsed_realtime_ms": 100000,
        "location": {"longitude": 116.3, "latitude": 39.9, "coordinate_system": "wgs84", "accuracy_m": 40,
                     "age_ms": 1000, "is_mock": False, "provider": "network", "fix_elapsed_realtime_ms": 99000},
        "map_location": None, "target": None,
        "limits": {"max_location_age_ms": 30000, "max_accuracy_m": 200, "bearing_min_distance_accuracy_ratio": 3}}, 100.1)


class FakeProcess:
    def __init__(self, output=b"{}", stderr=b"", hanging=False):
        self.stdout = asyncio.StreamReader()
        self.stderr = asyncio.StreamReader()
        self.pid = 999999999
        self.returncode = None if hanging else 0
        self.done = asyncio.Event()
        if not hanging:
            self.stdout.feed_data(output); self.stdout.feed_eof()
            self.stderr.feed_data(stderr); self.stderr.feed_eof()
            self.done.set()

    async def wait(self):
        await self.done.wait()
        return self.returncode

    def kill(self):
        self.returncode = -9
        self.done.set()


class PhoneReaderTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.reader_path = Path(self.directory.name) / "read_navigation.py"
        self.reader_path.write_text("# fixture only\n")
        self.settings = SimpleNamespace(phone_navigation_topic="/sensors/phone/navigation", phone_navigation_freshness_ms=5000,
            phone_context_fallback=True, phone_context_reader=str(self.reader_path), phone_context_python="")
        self.reader = PhoneContextReader()

    async def test_ros_is_preferred_even_when_navigation_is_not_ready_or_coarse_is_stale(self):
        for state in ["navigating", "waiting_location", "api_key_missing", "error"]:
            frame = payload(); frame.update(available=True, state=state, ok=False, fresh=False, navigable=False)
            bridge = Mock(return_value=frame)
            with patch.object(self.reader, "_execute", AsyncMock()) as execute:
                result = await self.reader.read(bridge, "tcp://bridge", self.settings)
            bridge.assert_called_once_with("phone_navigation")
            execute.assert_not_called()
            self.assertEqual(result["transport_source"], "ros")
            self.assertFalse(result["ok"])

    async def test_missing_socket_skips_bridge_wait_and_uses_readonly_reader(self):
        bridge = Mock(side_effect=AssertionError("must not wait for an absent IPC socket"))
        endpoint = "ipc://" + str(Path(self.directory.name) / "missing.sock")
        with patch.object(self.reader, "_execute", AsyncMock(return_value=json.dumps(payload()))) as execute:
            result = await self.reader.read(bridge, endpoint, self.settings)
        bridge.assert_not_called()
        execute.assert_awaited_once_with(sys.executable, self.reader_path.resolve())
        self.assertEqual(result["transport_source"], "adb_readonly")
        self.assertEqual(result["fallback_reason"], "bridge_missing")
        self.assertTrue(result["ok"])

    async def test_missing_phone_stream_and_transport_failure_have_fixed_reasons(self):
        for frame, expected in [({"ok": False, "available": False}, "phone_stream_missing"),
                                ({"ok": False, "error": "sensitive raw transport error"}, "bridge_unavailable")]:
            with patch.object(self.reader, "_execute", AsyncMock(return_value=json.dumps(payload()))):
                result = await self.reader.read(Mock(return_value=frame), "tcp://bridge", self.settings)
            self.assertEqual(result["fallback_reason"], expected)
            self.assertNotIn("sensitive", json.dumps(result))

    async def test_two_tools_share_one_fallback_and_cached_ages_keep_advancing(self):
        now = [1000.0]
        clock = SimpleNamespace(monotonic=lambda: now[0], monotonic_ns=lambda: int(now[0] * 1e9))
        with patch.object(phone_reader, "time", clock), patch.object(phone_navigation, "time", clock), \
             patch.object(coarse_location, "time", clock):
            frame = payload(); frame["coarse_location"] = coarse()
            async def execute(*args):
                await asyncio.sleep(0)
                return json.dumps(frame)
            with patch.object(self.reader, "_execute", AsyncMock(side_effect=execute)) as run:
                bridge = Mock(return_value={"available": False})
                first, second = await asyncio.gather(self.reader.read(bridge, "tcp://bridge", self.settings),
                                                     self.reader.read(bridge, "tcp://bridge", self.settings))
                self.assertEqual(run.await_count, 1)
                now[0] += .4
                cached = await self.reader.read(bridge, "tcp://bridge", self.settings)
                self.assertEqual(run.await_count, 1)
                self.assertAlmostEqual(cached["snapshot_age_seconds"], .5)
                self.assertAlmostEqual(cached["coarse_location"]["effective_location_age_seconds"], 1.5)
                first["destination"]["longitude"] = 0
                self.assertEqual(second["destination"]["longitude"], 116.32)
                now[0] += .2
                await self.reader.read(bridge, "tcp://bridge", self.settings)
                self.assertEqual(run.await_count, 2)

    async def test_rereading_an_old_file_does_not_make_it_fresh(self):
        frame = payload(); frame["snapshot_age_seconds"] = 60; frame["effective_location_age_seconds"] = 60
        frame["coarse_location"] = coarse_location.age_snapshot(coarse(), 60)
        with patch.object(self.reader, "_execute", AsyncMock(return_value=json.dumps(frame))):
            result = await self.reader.read(Mock(return_value={"available": False}), "tcp://bridge", self.settings)
        self.assertFalse(result["ok"] or result["fresh"])
        self.assertIsNone(result["navigation"])
        self.assertFalse(coarse_location.observation_from_navigation(result)["usable_for_visual_context"])

    async def test_fallback_can_be_disabled_without_touching_adb(self):
        self.settings.phone_context_fallback = False
        with patch.object(self.reader, "_execute", AsyncMock()) as run:
            result = await self.reader.read(Mock(return_value={"available": False}), "tcp://bridge", self.settings)
        run.assert_not_called()
        self.assertEqual(result["fallback_status"], "disabled")

    async def test_reader_failures_and_adb_disconnect_never_expose_raw_text(self):
        for code in ["reader_timeout", "reader_failed", "output_too_large", "invalid_json"]:
            self.reader = PhoneContextReader()
            with patch.object(self.reader, "_execute", AsyncMock(side_effect=ReaderFailure(code))):
                result = await self.reader.read(Mock(return_value=None), "tcp://bridge", self.settings)
            self.assertEqual(result["fallback_status"], code)
            self.assertFalse(result["ok"])
        self.reader = PhoneContextReader()
        disconnected = payload(); disconnected.update(state="error", status="disconnected", ok=False, fresh=False, navigation=None)
        with patch.object(self.reader, "_execute", AsyncMock(return_value=json.dumps(disconnected))):
            result = await self.reader.read(Mock(return_value=None), "tcp://bridge", self.settings)
        self.assertFalse(result["available"] or result["ok"])

    async def test_unknown_fields_and_multiple_json_lines_are_rejected_or_dropped(self):
        frame = payload(); frame.update(api_key="hidden-secret", raw_url="https://secret.example", motor={"forward": 1})
        with patch.object(self.reader, "_execute", AsyncMock(return_value=json.dumps(frame))):
            result = await self.reader.read(Mock(return_value=None), "tcp://bridge", self.settings)
        self.assertNotIn("hidden-secret", json.dumps(result))
        self.assertNotIn("motor", result)
        for text in ['not-json\n' + json.dumps(frame), json.dumps(frame) + "\n{}", '[]']:
            with self.assertRaises(ReaderFailure):
                self.reader._decode(text, "/nav")

    async def test_subprocess_argv_has_only_python_and_fixed_reader(self):
        process = FakeProcess(b"{}")
        with patch.object(phone_reader.asyncio, "create_subprocess_exec", AsyncMock(return_value=process)) as create:
            self.assertEqual(await self.reader._execute("/usr/bin/python3", self.reader_path), "{}")
        args, kwargs = create.call_args
        self.assertEqual(args, ("/usr/bin/python3", str(self.reader_path)))
        self.assertEqual(kwargs["stdin"], asyncio.subprocess.DEVNULL)
        self.assertNotIn("shell", kwargs)
        self.assertLessEqual(phone_reader.PROCESS_TIMEOUT_SECONDS + 1, 12)

    async def test_stream_output_is_bounded_and_stderr_is_discarded(self):
        for output, stderr in [(b"x" * (phone_reader.MAX_OUTPUT_BYTES + 1), b""),
                               (b"{}", b"credential=" + b"x" * phone_reader.MAX_STDERR_BYTES)]:
            process = FakeProcess(output, stderr)
            with patch.object(phone_reader.asyncio, "create_subprocess_exec", AsyncMock(return_value=process)), \
                 patch.object(phone_reader.os, "killpg", create=True):
                with self.assertRaisesRegex(ReaderFailure, "output_too_large"):
                    await self.reader._execute("python", self.reader_path)

    async def test_timeout_kills_only_the_created_process(self):
        process = FakeProcess(hanging=True)
        def group_kill(pid, sig):
            self.assertEqual(pid, process.pid)
            process.kill()
        with patch.object(phone_reader.asyncio, "create_subprocess_exec", AsyncMock(return_value=process)), \
             patch.object(phone_reader.os, "killpg", side_effect=group_kill, create=True), \
             patch.object(phone_reader, "PROCESS_TIMEOUT_SECONDS", .01):
            with self.assertRaisesRegex(ReaderFailure, "reader_timeout"):
                await self.reader._execute("python", self.reader_path)

    async def test_mcp_phone_tools_share_reader_and_propagate_transport(self):
        source = Path(phone_reader.__file__).with_name("mcp_server.py")
        tree = ast.parse(source.read_text(encoding="utf-8"))
        tree.body = [node for node in tree.body if isinstance(node, ast.AsyncFunctionDef) and node.name in {"_phone_context", "call_tool", "_dispatch_tool"}]
        self.settings.phone_coarse_location_enabled = True
        frame = payload(); frame["coarse_location"] = coarse()
        env = dict(os=SimpleNamespace(getenv=lambda key: None),
                   phone_context_reader=self.reader, _bridge_request=Mock(return_value={"available": False}),
                   BRIDGE_ENDPOINT="tcp://bridge", cfg=self.settings, coarse_location=coarse_location,
                   CallToolResult=lambda **kwargs: SimpleNamespace(**kwargs), TextContent=lambda **kwargs: SimpleNamespace(**kwargs), json=json)
        exec(compile(tree, str(source), "exec"), env)
        with patch.object(self.reader, "_execute", AsyncMock(return_value=json.dumps(frame))) as execute:
            strict = await env["call_tool"](None, SimpleNamespace(name="observe_phone_navigation", arguments={}))
            rough = await env["call_tool"](None, SimpleNamespace(name="observe_phone_coarse_location", arguments={}))
        self.assertEqual(execute.await_count, 1)
        for result in [strict, rough]:
            self.assertEqual(json.loads(result.content[0].text)["transport_source"], "adb_readonly")


if __name__ == "__main__":
    unittest.main()
