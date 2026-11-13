"""Offline tests: no network, no bridge. Run with run_jev_watch.sh --test."""
import http.client
import io
import json
import tempfile
import unittest
from pathlib import Path

import jev_client
import state_file
import watch
from jev_client import JevClient, JevError
from questions import QUESTIONS


class FakeResponse:
    def __init__(self, status, payload, headers=None):
        self.status, self._payload, self._headers = status, payload, headers or {}

    def read(self):
        return self._payload

    def getheader(self, name):
        return self._headers.get(name)


class FakeConnection:
    def __init__(self, script):
        self.script, self.requests, self.closed = script, [], False

    def request(self, method, path, body=None, headers=None):
        self.requests.append((method, path, body, headers))
        step = self.script.pop(0)
        if isinstance(step, Exception):
            raise step
        self._response = step

    def getresponse(self):
        return self._response

    def close(self):
        self.closed = True


def answers_payload(**nouls):
    return json.dumps({"model": "jev-1.14.0", "usage": {"input_tokens": 1200, "output_tokens": 0},
                       "answers": {name: {"type": "noul", "noul": value} for name, value in nouls.items()}}).encode()


def client_with(*scripts):
    """A client whose successive connections play the given scripts."""
    connections = [FakeConnection(list(script)) for script in scripts]
    opened = []

    def connect(proxy, timeout):
        opened.append(connections[len(opened)])
        return opened[-1]

    return JevClient("key", connect=connect), opened


class ClientTest(unittest.TestCase):
    def test_request_carries_image_once_and_header(self):
        client, opened = client_with([FakeResponse(200, answers_payload(blocked=0.123456))])
        result = client.ask(b"\xff\xd8jpeg", QUESTIONS)
        method, path, body, headers = opened[0].requests[0]
        self.assertEqual((method, path), ("POST", "/v1/systemone"))
        self.assertEqual(headers["TypeSafe-Danger-Zone-Images"], "true")
        self.assertEqual(headers["Authorization"], "Bearer key")
        sent = json.loads(body)
        (reference, asset), = sent["assets"].items()
        # The API rejects an asset that nothing references, and each extra
        # mention would send the image again.
        self.assertEqual(sent["state"], {"camera": reference})
        self.assertNotIn(reference, json.dumps(sent["questions"]))
        self.assertEqual(asset["format"], "jpg")
        self.assertEqual(result["answers"], {"blocked": 0.1235})
        self.assertEqual(result["input_tokens"], 1200)

    def test_context_joins_the_image_in_the_state(self):
        sent = json.loads(jev_client.build_request("m", b"jpeg", QUESTIONS, {"task": "go", "camera": "x"}))
        (reference,) = sent["assets"]
        self.assertEqual(sent["state"], {"task": "go", "camera": reference})  # the image keeps its name

    def test_dropped_keepalive_is_retried_on_a_new_connection(self):
        first = [FakeResponse(200, answers_payload(blocked=0.1)), http.client.RemoteDisconnected("idle")]
        client, opened = client_with(first, [FakeResponse(200, answers_payload(blocked=0.9))])
        client.ask(b"a", QUESTIONS)
        self.assertEqual(client.ask(b"b", QUESTIONS)["answers"]["blocked"], 0.9)
        self.assertTrue(opened[0].closed)
        self.assertEqual(len(opened), 2)

    def test_failure_on_a_fresh_connection_is_not_retried(self):
        client, opened = client_with([TimeoutError("timed out")])
        with self.assertRaises(JevError) as raised:
            client.ask(b"a", QUESTIONS)
        self.assertEqual(raised.exception.kind, "network")
        self.assertEqual(len(opened), 1)

    def test_status_codes_map_to_kinds(self):
        for status, kind in ((401, "auth"), (403, "auth"), (429, "busy"), (529, "busy"), (422, "rejected"),
                             (451, "rejected")):
            client, _ = client_with([FakeResponse(status, b'{"detail":"x"}', {"retry-after": "2"})])
            with self.assertRaises(JevError) as raised:
                client.ask(b"a", QUESTIONS)
            self.assertEqual(raised.exception.kind, kind, status)
        self.assertEqual(raised.exception.retry_after, None)  # only "busy" carries it
        client, _ = client_with([FakeResponse(529, b"{}", {"retry-after": "2"})])
        with self.assertRaises(JevError) as raised:
            client.ask(b"a", QUESTIONS)
        self.assertEqual(raised.exception.retry_after, 2.0)

    def test_proxy_resolution(self):
        resolve = jev_client.resolve_proxy
        self.assertIsNone(resolve({}))
        self.assertEqual(resolve({"https_proxy": "http://127.0.0.1:7890"}), "http://127.0.0.1:7890")
        self.assertEqual(resolve({"HTTPS_PROXY": "127.0.0.1:7890"}), "http://127.0.0.1:7890")
        self.assertIsNone(resolve({"https_proxy": "http://127.0.0.1:7890", "no_proxy": "localhost,.typesafe.ai"}))
        self.assertIsNone(resolve({"https_proxy": "http://127.0.0.1:7890", "JEV_PROXY": ""}))
        self.assertEqual(resolve({"JEV_PROXY": "http://10.0.0.2:8080", "no_proxy": "api.typesafe.ai"}),
                         "http://10.0.0.2:8080")
        with self.assertRaises(ValueError):
            resolve({"https_proxy": "socks5://127.0.0.1:7891"})

    def test_key_from_environment_then_file(self):
        with tempfile.TemporaryDirectory() as directory:
            key_file = Path(directory) / "api_key"
            self.assertIsNone(jev_client.load_key({}, key_file))
            key_file.write_text("from-file\nsecond line\n", encoding="utf-8")
            self.assertEqual(jev_client.load_key({}, key_file), "from-file")
            self.assertEqual(jev_client.load_key({"TYPESAFE_API_KEY": " from-env "}, key_file), "from-env")


class MotionGateTest(unittest.TestCase):
    @staticmethod
    def pose(x, yaw=0.0, session="a"):
        return {"available": True, "x": x, "y": 0.0, "yaw": yaw, "map_session_id": session}

    def test_unknown_until_a_baseline_then_still(self):
        gate = watch.MotionGate()
        self.assertIsNone(gate.update(self.pose(0.0), 0))
        self.assertIsNone(gate.update(self.pose(0.0), int(0.5e9)))
        self.assertIs(gate.update(self.pose(0.0), int(1.0e9)), False)

    def test_walking_and_turning_count_and_hold_briefly(self):
        gate = watch.MotionGate()
        gate.update(self.pose(0.0), 0)
        self.assertIs(gate.update(self.pose(0.5), int(1e9)), True)
        # Stopped: still reported as moving through the hold, then not.
        self.assertIs(gate.update(self.pose(0.5), int(2e9)), True)
        self.assertIs(gate.update(self.pose(0.5), int(3e9)), True)
        self.assertIs(gate.update(self.pose(0.5), int(4.5e9)), False)
        self.assertIs(gate.update(self.pose(0.5, yaw=0.3), int(5.5e9)), True)

    def test_no_pose_is_unknown_and_a_new_session_is_not_travel(self):
        gate = watch.MotionGate()
        gate.update(self.pose(0.0), 0)
        gate.update(self.pose(0.0), int(1e9))
        self.assertIsNone(gate.update({"available": False, "reason": "no_lidar_pose"}, int(2e9)))
        self.assertIsNone(gate.update(None, int(3e9)))
        gate.update(self.pose(0.0), int(4e9))
        gate.update(self.pose(0.0), int(5e9))
        # The map origin moved 40 m with the session; the robot did not.
        self.assertIs(gate.update(self.pose(40.0, session="b"), int(6e9)), False)


class Clock:
    def __init__(self):
        self.now = 100.0

    def __call__(self):
        return self.now

    def ns(self):
        return int(self.now * 1e9)


class ScriptedFrames:
    def __init__(self, clock, pose=None):
        self.clock, self.pose, self.frame_id, self.reads, self.error = clock, pose, 1, 0, None

    def latest(self):
        self.reads += 1
        if self.error:
            return {"ok": False, "error": self.error}
        return {"ok": True, "jpeg": b"jpeg-%d" % self.frame_id, "frame_id": self.frame_id,
                "received_ns": self.clock.ns(), "pose": self.pose}


class ScriptedClient:
    def __init__(self, clock, outcomes=()):
        self.clock, self.outcomes, self.asked = clock, list(outcomes), []

    def ask(self, jpeg, questions):
        self.asked.append(jpeg)
        self.clock.now += 0.4
        outcome = self.outcomes.pop(0) if self.outcomes else None
        if isinstance(outcome, Exception):
            raise outcome
        return {"answers": {"blocked": 0.1}, "model": "jev-1.14.0", "input_tokens": 1200, "latency_s": 0.4}


class WatcherTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        root = Path(self.directory.name)
        self.state_path = root / "state" / "latest.json"
        self.recorder = watch.Recorder(self.state_path, root / "session", clock_ns=self.clock.ns,
                                       wall=lambda: 1.7e9 + self.clock.now, out=io.StringIO())
        self.addCleanup(self.recorder.close)

    def watcher(self, frames, client, **options):
        return watch.Watcher(frames, client, self.recorder, clock=self.clock, **options)

    def events(self):
        log = Path(self.directory.name) / "session" / "answers.jsonl"
        return [json.loads(line) for line in log.read_text(encoding="utf-8").splitlines()]

    def test_each_frame_is_asked_once_and_published(self):
        frames, client = ScriptedFrames(self.clock), ScriptedClient(self.clock)
        watcher = self.watcher(frames, client)
        self.assertEqual(watcher.step(), 0)
        self.assertEqual(watcher.step(), watch.DUPLICATE_POLL_S)  # same frame again
        frames.frame_id = 2
        self.assertEqual(watcher.step(), 0)
        self.assertEqual(client.asked, [b"jpeg-1", b"jpeg-2"])
        state = state_file.read_state(self.state_path, now_ns=self.clock.ns())
        self.assertEqual(state["status"], "watching")
        self.assertEqual(state["last"]["seq"], 2)
        self.assertEqual(state["last"]["answers"], {"blocked": 0.1})
        self.assertEqual(state["answer_age_ms"], 400)
        self.assertTrue(state["fresh"])
        self.assertEqual((Path(self.directory.name) / "session" / "frames" / "000002.jpg").read_bytes(), b"jpeg-2")

    def test_standing_still_asks_rarely_and_keeps_the_file_alive(self):
        still = {"available": True, "x": 1.0, "y": 2.0, "yaw": 0.0, "map_session_id": "a"}
        frames, client = ScriptedFrames(self.clock, still), ScriptedClient(self.clock)
        watcher = self.watcher(frames, client, idle_interval_s=20.0)
        started = self.clock.now
        while self.clock.now - started < 60:
            wait = watcher.step()
            frames.frame_id += 1
            self.clock.now += max(wait, 0.1)
            state = state_file.read_state(self.state_path, now_ns=self.clock.ns())
            self.assertTrue(state["running"])
        # Pose is unknown for the first second (every frame asked), then one per 20 s.
        self.assertIn(len(client.asked), range(4, 8))
        self.assertEqual(self.events()[-1]["moving"], False)
        self.assertLess(frames.reads, 75)  # about one look a second while standing

    def test_busy_backs_off_then_takes_a_newer_frame(self):
        busy = JevError("busy", "overloaded", 529)
        frames, client = ScriptedFrames(self.clock), ScriptedClient(self.clock, [busy, busy, busy])
        watcher = self.watcher(frames, client)
        waits = []
        for _ in range(3):
            self.assertEqual(watcher.step(), 0)
            frames.frame_id += 1
            reads = frames.reads
            wait = watcher.step()  # inside the back-off: waits it out, bridge untouched
            waits.append(round(wait, 2))
            self.assertEqual(frames.reads, reads)
            self.clock.now = watcher.retry_at
        self.assertEqual(waits, [0.5, 1.0, 2.0])
        errors = [event for event in self.events() if event["event"] == "error"]
        self.assertEqual([event["bytes"] for event in errors], [len(b"jpeg-1")] * 3)
        self.assertEqual(self.recorder.document["status"], "degraded")
        self.assertEqual(self.recorder.document["failures"]["consecutive"], 3)
        self.assertEqual(watcher.step(), 0)  # recovers on the newest frame
        self.assertEqual(client.asked[-1], b"jpeg-%d" % frames.frame_id)
        self.assertEqual(self.recorder.document["status"], "watching")
        self.assertEqual(self.recorder.document["failures"]["consecutive"], 0)

    def test_retry_after_is_honoured_up_to_the_ceiling(self):
        frames = ScriptedFrames(self.clock)
        client = ScriptedClient(self.clock, [JevError("busy", "slow down", 429, retry_after=3.0),
                                             JevError("busy", "slow down", 429, retry_after=600.0)])
        watcher = self.watcher(frames, client)
        watcher.step()
        self.assertAlmostEqual(watcher.retry_at - self.clock.now, 3.0)
        self.clock.now = watcher.retry_at
        frames.frame_id = 2
        watcher.step()
        self.assertAlmostEqual(watcher.retry_at - self.clock.now, 5.0)

    def test_refused_key_stops_the_watcher(self):
        frames, client = ScriptedFrames(self.clock), ScriptedClient(self.clock, [JevError("auth", "bad key", 401)])
        watcher = self.watcher(frames, client)
        self.assertIsNone(watcher.step())
        self.assertEqual(watcher.exit_code, 3)
        self.assertEqual(self.recorder.document["status"], "stopped")

    def test_missing_camera_is_reported_without_asking(self):
        frames, client = ScriptedFrames(self.clock), ScriptedClient(self.clock)
        frames.error = "No color frame received"
        watcher = self.watcher(frames, client)
        self.assertEqual(watcher.step(), watch.NO_FRAME_POLL_S)
        self.assertEqual(client.asked, [])
        state = state_file.read_state(self.state_path, now_ns=self.clock.ns())
        self.assertEqual((state["status"], state["detail"]), ("no_frame", "No color frame received"))
        self.assertFalse(state["fresh"])
        # The camera comes back while the robot stands and no question is due yet.
        frames.error, watcher.last_sent = None, self.clock.now
        watcher.motion.update = lambda pose, received_ns: False
        watcher.step()
        self.assertEqual(client.asked, [])
        self.assertEqual(self.recorder.document["status"], "watching")

    def test_replay_runs_to_the_end(self):
        root = Path(self.directory.name) / "recorded"
        root.mkdir()
        for name in ("b.jpg", "a.jpg"):
            (root / name).write_bytes(name.encode())
        client = ScriptedClient(self.clock)
        watcher = self.watcher(watch.ReplayFrames(sorted(root.glob("*.jpg")), clock_ns=self.clock.ns), client,
                               sleep=lambda seconds: None)
        self.assertEqual(watcher.run(), 0)
        self.assertEqual(client.asked, [b"a.jpg", b"b.jpg"])
        # Replayed frames are referenced where they are, not copied.
        self.assertTrue(self.events()[-1]["frame"].endswith("b.jpg"))
        self.assertFalse(any((Path(self.directory.name) / "session" / "frames").iterdir()))


class StateFileTest(unittest.TestCase):
    def test_freshness_follows_capture_time(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "latest.json"
            self.assertIsNone(state_file.read_state(path))
            document = {"schema": state_file.SCHEMA, "status": "watching",
                        "updated_monotonic_ns": 10_400_000_000,
                        "last": {"frame_received_monotonic_ns": 10_000_000_000}}
            state_file.write_state(path, document)
            self.assertTrue(state_file.read_state(path, now_ns=11_500_000_000)["fresh"])
            stale = state_file.read_state(path, now_ns=13_000_000_000)
            self.assertEqual((stale["running"], stale["fresh"], stale["answer_age_ms"]), (True, False, 3000))
            # A watcher that died without saying so stops rewriting the file.
            dead = state_file.read_state(path, max_age_s=3600, now_ns=10_400_000_000 + 60_000_000_000)
            self.assertEqual((dead["running"], dead["fresh"]), (False, False))
            # Times "in the future" are leftovers from before a reboot.
            rebooted = state_file.read_state(path, now_ns=5_000_000_000)
            self.assertEqual((rebooted["running"], rebooted["answer_age_ms"]), (False, None))
            state_file.write_state(path, dict(document, status="stopped"))
            self.assertFalse(state_file.read_state(path, now_ns=10_500_000_000)["running"])
            path.write_text('{"schema": 99}', encoding="utf-8")
            self.assertIsNone(state_file.read_state(path))


if __name__ == "__main__":
    unittest.main()
