"""Real local RPC exchanges with fake handlers; no ROS nodes or hardware."""
import asyncio
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
import json
import queue
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import zmq

from agent_harness.codex_runtime import RobotRuntime
from agent_harness.ros_sensor_bridge import serve_requests


@contextmanager
def bridge(node=None, lidar=None, executor_thread=None):
    ready = queue.Queue()
    stopped = threading.Event()
    failures = []
    node = node or SimpleNamespace()
    executor_thread = executor_thread or SimpleNamespace(is_alive=lambda: True)

    def worker():
        context = zmq.Context()
        socket = context.socket(zmq.ROUTER)
        socket.setsockopt(zmq.LINGER, 0)
        try:
            port = socket.bind_to_random_port("tcp://127.0.0.1")
            ready.put("tcp://127.0.0.1:" + str(port))
            serve_requests(socket, executor_thread, node, lidar, object(),
                           SimpleNamespace(motion_backend="lidar"),
                           lambda: not stopped.is_set())
        except Exception as exc:
            failures.append(exc)
        finally:
            socket.close(0)
            context.term()

    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    endpoint = ready.get(timeout=3)

    def request(payload, timeout_ms=2000, correlate=False):
        context = zmq.Context()
        socket = context.socket(zmq.REQ)
        socket.setsockopt(zmq.LINGER, 0)
        socket.setsockopt(zmq.SNDTIMEO, timeout_ms)
        socket.setsockopt(zmq.RCVTIMEO, timeout_ms)
        if correlate:
            socket.setsockopt(zmq.REQ_CORRELATE, 1)
        try:
            socket.connect(endpoint)
            if isinstance(payload, bytes):
                socket.send(payload)
            else:
                socket.send_string(payload if isinstance(payload, str) else json.dumps(payload))
            return socket.recv_json()
        finally:
            socket.close(0)
            context.term()

    request.endpoint = endpoint

    try:
        yield request
    finally:
        stopped.set()
        thread.join(timeout=3)
        if thread.is_alive():
            raise AssertionError("test bridge did not stop")
        if failures:
            raise failures[0]


class BridgeResilienceTests(unittest.TestCase):
    def test_phone_handler_failure_keeps_next_request_available(self):
        node = SimpleNamespace(phone_frame=Mock(side_effect=[
            RuntimeError("one bad frame"), {"ok": True, "fresh": True, "sequence": 2}]))
        with bridge(node=node) as request:
            failed = request("phone_image")
            self.assertFalse(failed["ok"])
            self.assertEqual(failed["error"], "bridge_request_failed")
            self.assertEqual(failed["exception"], "RuntimeError")
            self.assertNotIn("command_outcome_unknown", failed)
            recovered = request("phone_image")
            self.assertTrue(recovered["ok"])
            self.assertEqual(recovered["sequence"], 2)
            self.assertTrue(request({"op": "capabilities"})["ok"])
        self.assertEqual(node.phone_frame.call_count, 2)

    def test_nonfinite_sensor_reply_keeps_next_request_available(self):
        node = SimpleNamespace(phone_frame=Mock(side_effect=[
            {"ok": True, "age_ms": float("nan")}, {"ok": True, "age_ms": 4}]))
        with bridge(node=node) as request:
            failed = request("phone_image")
            self.assertFalse(failed["ok"])
            self.assertEqual(failed["exception"], "ValueError")
            self.assertEqual(request("phone_image"), {"ok": True, "age_ms": 4})

    def test_invalid_request_bytes_and_operation_do_not_kill_bridge(self):
        with bridge() as request:
            for invalid in (b"\xff", {"op": []}, {"op": {}}):
                with self.subTest(invalid=invalid):
                    self.assertFalse(request(invalid)["ok"])
                    self.assertTrue(request({"op": "capabilities"})["ok"])

    def test_req_correlation_envelope_is_preserved(self):
        node = SimpleNamespace(phone_frame=lambda: {"ok": True, "sequence": 7})
        with bridge(node=node) as request:
            self.assertEqual(request("phone_image", correlate=True), {"ok": True, "sequence": 7})

    def test_timed_out_client_does_not_block_other_clients_or_repeat_motion(self):
        started = threading.Event()
        release = threading.Event()
        calls = []

        def handle(payload):
            calls.append(payload["op"])
            if payload["op"] == "set_lidar_goal":
                started.set()
                if not release.wait(3):
                    raise RuntimeError("test did not release motion handler")
                return {"ok": True, "accepted": True}
            return {"ok": True, "found": True, "accepted": True}

        node = SimpleNamespace(phone_frame=lambda: {"ok": True, "fresh": True})
        with bridge(node=node, lidar=SimpleNamespace(request=handle)) as request:
            try:
                with self.assertRaises(zmq.Again):
                    request({"op": "set_lidar_goal", "goal_id": "lost-reply"}, 300)
                self.assertTrue(started.is_set())
                self.assertTrue(request("phone_image", 800)["ok"])
            finally:
                release.set()
            recovered = request({"op": "query_lidar_goal", "goal_id": "lost-reply"})
            self.assertTrue(recovered["found"])
            self.assertTrue(request({"op": "capabilities"})["ok"])
        self.assertEqual(calls, ["set_lidar_goal", "query_lidar_goal"])

    def test_motion_failures_remain_unknown_and_are_not_redispatched(self):
        for failure_kind in ("handler", "encoding"):
            with self.subTest(failure_kind=failure_kind):
                calls = []
                receipts = {}

                def handle(payload):
                    calls.append(dict(payload))
                    if payload["op"] == "set_lidar_goal":
                        receipts[payload["goal_id"]] = {
                            "ok": True, "accepted": True, "status": "executing"}
                        if failure_kind == "handler":
                            raise RuntimeError("reply failed after dispatch")
                        return {**receipts[payload["goal_id"]], "invalid": float("inf")}
                    if payload["op"] == "query_lidar_goal":
                        return {**receipts[payload["goal_id"]], "found": True}
                    raise AssertionError("unexpected operation")

                async def check(request):
                    runtime = RobotRuntime(request=request)
                    args = {"request_id": "one", "reason": "offline test", "x": 2, "y": 1}
                    failed, _ = await runtime.call("robot_goal", args)
                    self.assertFalse(failed["ok"])
                    self.assertTrue(failed["command_outcome_unknown"])
                    self.assertNotIn("accepted", failed)
                    replay, _ = await runtime.call("robot_goal", args)
                    self.assertTrue(replay["replayed"])
                    blocked, _ = await runtime.call("robot_goal", {**args, "request_id": "two"})
                    self.assertIn("unresolved_motion", blocked["error"])
                    queried, _ = await runtime.call("robot_query", {"request_id": "one"})
                    self.assertTrue(queried["accepted"])
                    self.assertFalse(queried["command_outcome_unknown"])

                with bridge(lidar=SimpleNamespace(request=handle)) as request:
                    asyncio.run(check(request))
                    self.assertTrue(request({"op": "capabilities"})["ok"])
                self.assertEqual([call["op"] for call in calls],
                                 ["set_lidar_goal", "query_lidar_goal"])

    def test_failed_cancel_does_not_claim_motion_stopped(self):
        lidar = SimpleNamespace(request=Mock(side_effect=RuntimeError("cancel reply lost")))
        with bridge(lidar=lidar) as request:
            response = request({"op": "cancel_lidar_goal", "goal_id": "known-request"})
            self.assertFalse(response["ok"])
            self.assertTrue(response["command_outcome_unknown"])
            self.assertNotIn("accepted", response)
            self.assertNotIn("cancelled", response)
            self.assertTrue(request({"op": "capabilities"})["ok"])
        self.assertEqual(lidar.request.call_count, 1)

    def test_slow_motion_does_not_block_phone_or_lidar_state(self):
        started = threading.Event()
        release = threading.Event()
        calls = []

        def handle(payload):
            calls.append(payload["op"])
            if payload["op"] == "set_lidar_goal":
                started.set()
                if not release.wait(3):
                    raise RuntimeError("test did not release motion handler")
                return {"ok": True, "accepted": True}
            if payload["op"] == "lidar_state":
                return {"ok": True, "pose": {"x": 1, "y": 2}}
            raise AssertionError("unexpected operation")

        node = SimpleNamespace(phone_frame=lambda: {"ok": True, "fresh": True})
        with bridge(node=node, lidar=SimpleNamespace(request=handle)) as request:
            with ThreadPoolExecutor(max_workers=1) as clients:
                motion = clients.submit(request, {"op": "set_lidar_goal", "goal_id": "slow"}, 4000)
                try:
                    self.assertTrue(started.wait(1))
                    self.assertTrue(request("phone_image", 800)["ok"])
                    self.assertEqual(request({"op": "lidar_state"}, 800)["pose"]["x"], 1)
                    self.assertFalse(motion.done())
                finally:
                    release.set()
                self.assertTrue(motion.result(timeout=2)["accepted"])
        self.assertEqual(calls, ["set_lidar_goal", "lidar_state"])

    def test_motion_queue_and_cancel_requests_keep_receive_order(self):
        for next_op in ("set_lidar_goal", "manage_lidar_queue_v2", "cancel_lidar_goal"):
            with self.subTest(next_op=next_op):
                first_started = threading.Event()
                second_started = threading.Event()
                release = threading.Event()
                events = []

                def handle(payload):
                    number = payload["number"]
                    events.append(("start", number))
                    if number == 1:
                        first_started.set()
                        if not release.wait(3):
                            raise RuntimeError("test did not release first command")
                    else:
                        second_started.set()
                    events.append(("finish", number))
                    return {"ok": True, "number": number}

                with bridge(lidar=SimpleNamespace(request=handle)) as request:
                    context = zmq.Context()
                    socket = context.socket(zmq.DEALER)
                    socket.setsockopt(zmq.LINGER, 0)
                    socket.setsockopt(zmq.RCVTIMEO, 2000)
                    socket.connect(request.endpoint)
                    try:
                        # One pipe gives an exact receive order; the empty
                        # delimiter preserves the ordinary REQ wire envelope.
                        socket.send_multipart([b"", json.dumps({
                            "op": "set_lidar_goal", "number": 1}).encode()])
                        self.assertTrue(first_started.wait(1))
                        socket.send_multipart([b"", json.dumps({
                            "op": next_op, "number": 2}).encode()])
                        self.assertFalse(second_started.wait(.2))
                        release.set()
                        replies = [json.loads(socket.recv_multipart()[-1]) for _ in range(2)]
                        self.assertEqual([item["number"] for item in replies], [1, 2])
                    finally:
                        release.set()
                        socket.close(0)
                        context.term()
                self.assertEqual(events, [("start", 1), ("finish", 1),
                                          ("start", 2), ("finish", 2)])

    def test_dead_ros_executor_fails_instead_of_serving_cached_state(self):
        socket = Mock()
        with self.assertRaisesRegex(RuntimeError, "ros_executor_stopped"):
            serve_requests(socket, SimpleNamespace(is_alive=lambda: False),
                           object(), object(), object(), object(), lambda: True)
        socket.poll.assert_not_called()
        socket.send_multipart.assert_not_called()


if __name__ == "__main__":
    unittest.main()
