"""HTTP timing is tested with fake transports; no network or credentials used."""
import asyncio
import json
from types import SimpleNamespace
import unittest

from agent_harness import http_timing as timing


MARKS = {
    "connect_tcp.started": 0.0, "connect_tcp.complete": 0.04, "start_tls.complete": 0.08,
    "send_request_headers.started": 0.09, "send_request_body.complete": 0.11,
    "receive_response_headers.complete": 3.11, "receive_response_body.complete": 3.13,
}


class Clock:
    def __init__(self):
        self.value = 100.0

    def __call__(self):
        return self.value

    def advance(self, seconds):
        self.value += seconds


def fake_transport(clock, scripts):
    class FakeTransport:
        async def handle_async_request(self, request):
            script = scripts.pop(0)
            for delay, event in script.get("events", []):
                clock.advance(delay)
                await request.extensions["trace"]("http11." + event, {})
            error = script.get("error")
            if error is not None:
                raise error
            return SimpleNamespace(headers=script.get("headers", {}), status_code=script.get("status", 200))

    return FakeTransport


def success(*, headers=None, connect=True):
    events = ([(0.0, "connect_tcp.started"), (0.04, "connect_tcp.complete"), (0.04, "start_tls.complete")]
              if connect else [])
    events += [(0.01, "send_request_headers.started"), (0.02, "send_request_body.complete"),
               (3.0, "receive_response_headers.complete"), (0.02, "receive_response_body.complete")]
    return {"events": events, "headers": headers or {}}


class HttpPhaseTests(unittest.TestCase):
    def test_existing_complete_split_values_and_connection_reuse(self):
        phases = timing.http_phases(MARKS)
        self.assertAlmostEqual(phases["network_s"], 0.16)
        self.assertAlmostEqual(phases["server_s"], 2.96)
        self.assertEqual(phases["attribution"], "rtt_estimate")
        self.assertTrue(phases["estimate"])
        reused = timing.http_phases({key: value for key, value in MARKS.items()
                                    if not key.startswith(("connect_tcp", "start_tls"))}, remembered_rtt=0.04)
        self.assertAlmostEqual(reused["network_s"], 0.08)
        self.assertAlmostEqual(reused["server_s"], 2.96)
        self.assertEqual(reused["connect_s"], 0.0)
        measured = timing.http_phases(MARKS, server_header_s=2.5)
        self.assertFalse(measured["estimate"])
        self.assertEqual(measured["attribution"], "header")
        self.assertAlmostEqual(measured["server_s"], 2.5)
        self.assertAlmostEqual(measured["network_s"], 0.62)

    def test_invalid_server_header_cannot_label_rtt_estimates_as_measured(self):
        for header in (float("nan"), float("inf"), -1.0, 999.0, True, "2.5"):
            with self.subTest(header=header):
                phases = timing.http_phases(MARKS, server_header_s=header)
                self.assertTrue(phases["estimate"])
                self.assertEqual(phases["attribution"], "rtt_estimate")
                self.assertAlmostEqual(phases["server_s"], 2.96)

    def test_missing_or_invalid_rtt_keeps_split_unknown(self):
        reused = {key: value for key, value in MARKS.items() if not key.startswith(("connect_tcp", "start_tls"))}
        for rtt in (None, float("nan"), float("inf"), -1, True, "0.04"):
            with self.subTest(rtt=rtt):
                phases = timing.http_phases(reused, remembered_rtt=rtt)
                self.assertIsNone(phases["network_s"])
                self.assertIsNone(phases["server_s"])
                self.assertTrue(phases["estimate"])
                self.assertAlmostEqual(phases["response_wait_s"], 3.0)

    def test_incomplete_phases_are_not_silently_zero_filled(self):
        partial = dict(MARKS)
        del partial["receive_response_body.complete"]
        result = timing.http_phases(partial, server_header_s=2.5)
        self.assertIsNone(result["network_s"])
        self.assertIsNone(result["download_s"])
        self.assertEqual(result["server_s"], 2.5)
        self.assertEqual(result["attribution"], "partial")

    def test_timing_headers_accept_only_finite_nonnegative_values(self):
        for raw in ("nan", "NaN", "inf", "Infinity", "-1000", "not numeric"):
            with self.subTest(raw=raw):
                self.assertIsNone(timing._server_seconds({"openai-processing-ms": raw}))
        self.assertEqual(timing._server_seconds({"openai-processing-ms": "2500"}), 2.5)
        self.assertEqual(timing._server_seconds({"server-timing": "cache;dur=4, model;dur=2500"}), 2.5)
        self.assertEqual(timing._server_seconds({"server-timing": "bad;dur=-7, other;dur=10"}), 0.01)
        self.assertIsNone(timing._server_seconds({"server-timing": 'cache;desc="internal dur=99999"'}))
        self.assertIsNone(timing._server_seconds({"server-timing": "model;dur=1e3"}))


class HttpProbeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        timing._reset_for_tests()
        self.clock = Clock()

    def request(self, trace=None):
        return SimpleNamespace(extensions={} if trace is None else {"trace": trace},
                               url="https://secret.example/?api_key=VERY_PRIVATE",
                               headers={"authorization": "Bearer VERY_PRIVATE"})

    async def test_single_attempt_records_raw_phases_without_local_sdk_residual(self):
        cls = fake_transport(self.clock, [success(headers={"openai-processing-ms": "2500"})])
        timing.install_http_probe(cls, clock=self.clock)
        started = self.clock()
        await cls().handle_async_request(self.request())
        self.clock.advance(20.0)  # SDK/local time must not be added to server_s.
        result = timing.split_for_window(started, self.clock())
        self.assertEqual(result["http_attempts"], 1)
        self.assertEqual(result["attribution"], "header")
        self.assertAlmostEqual(result["server_s"], 2.5)
        self.assertAlmostEqual(result["network_s"], 0.62)
        self.assertEqual(result["attempts"][0]["status_code"], 200)

    async def test_failed_attempt_and_success_keep_both_without_fabricating_a_split(self):
        cls = fake_transport(self.clock, [
            {"events": [(0.0, "connect_tcp.started")], "error": TimeoutError("VERY_PRIVATE https://secret.example")},
            success(headers={"openai-processing-ms": "2500"}),
        ])
        timing.install_http_probe(cls, clock=self.clock)
        transport, request = cls(), self.request()
        started = self.clock()
        with self.assertRaises(TimeoutError):
            await transport.handle_async_request(request)
        self.clock.advance(4.0)
        await transport.handle_async_request(request)
        result = timing.split_for_window(started, self.clock())
        self.assertEqual(result["http_attempts"], 2)
        self.assertEqual(result["attribution"], "partial")
        self.assertIsNone(result["network_s"])
        self.assertIsNone(result["server_s"])
        self.assertEqual(result["attempts"][0]["error"], "TimeoutError")
        self.assertIsNone(result["attempts"][0]["upload_s"])
        self.assertAlmostEqual(result["attempts"][1]["server_s"], 2.5)
        self.assertEqual(result["attempts"][0]["start"], started)
        self.assertNotIn("VERY_PRIVATE", json.dumps(result))
        self.assertNotIn("secret.example", json.dumps(result))
        self.assertNotIn("authorization", json.dumps(result))

    async def test_connection_reuse_remembers_rtt_only_for_the_same_transport(self):
        cls = fake_transport(self.clock, [success(), success(connect=False), success(connect=False)])
        timing.install_http_probe(cls, clock=self.clock)
        transport = cls()
        await transport.handle_async_request(self.request())
        self.clock.advance(1)
        started = self.clock()
        await transport.handle_async_request(self.request())
        reused = timing.split_for_window(started, self.clock())
        self.assertEqual(reused["http_attempts"], 1)
        self.assertEqual(reused["attribution"], "rtt_estimate")
        self.assertAlmostEqual(reused["network_s"], 0.08)
        self.clock.advance(1)
        started = self.clock()
        await cls().handle_async_request(self.request())
        different = timing.split_for_window(started, self.clock())
        self.assertIsNone(different["network_s"])
        self.assertIsNone(different["server_s"])

    async def test_existing_sync_and_async_trace_callbacks_are_preserved_and_install_is_idempotent(self):
        for asynchronous in (False, True):
            timing._reset_for_tests()
            seen = []
            def callback(name, info):
                seen.append(name)
            async def async_callback(name, info):
                seen.append(name)
            cls = fake_transport(self.clock, [success()])
            timing.install_http_probe(cls, clock=self.clock)
            installed = cls.handle_async_request
            timing.install_http_probe(cls, clock=self.clock)
            self.assertIs(cls.handle_async_request, installed)
            started = self.clock()
            await cls().handle_async_request(self.request(async_callback if asynchronous else callback))
            result = timing.split_for_window(started, self.clock())
            self.assertEqual(len(seen), 7)
            self.assertEqual(result["http_attempts"], 1)

    async def test_body_completion_after_transport_return_is_still_observed(self):
        cls = fake_transport(self.clock, [{"events": success()["events"][:-1]}])
        timing.install_http_probe(cls, clock=self.clock)
        request = self.request()
        started = self.clock()
        await cls().handle_async_request(request)
        partial = timing.split_for_window(started, self.clock())
        self.assertIsNone(partial["network_s"])
        self.clock.advance(0.02)
        await request.extensions["trace"]("http11.receive_response_body.complete", {})
        result = timing.split_for_window(started, self.clock())
        self.assertAlmostEqual(result["network_s"], 0.16)
        self.assertTrue(result["attempts"][0]["complete"])

    async def test_adjacent_model_window_does_not_reuse_the_previous_http_attempt(self):
        cls = fake_transport(self.clock, [success(), success(connect=False)])
        timing.install_http_probe(cls, clock=self.clock)
        transport = cls()
        await transport.handle_async_request(self.request())
        started = self.clock()
        await transport.handle_async_request(self.request())
        result = timing.split_for_window(started, self.clock())
        self.assertEqual(result["http_attempts"], 1)
        self.assertFalse(result["truncated"])
        self.assertEqual(result["attribution"], "rtt_estimate")

    async def test_repeated_lower_level_phases_are_not_a_complete_split(self):
        script = success()
        script["events"] = [(0.0, "connect_tcp.started"), (0.01, "connect_tcp.complete")] + script["events"]
        cls = fake_transport(self.clock, [script])
        timing.install_http_probe(cls, clock=self.clock)
        started = self.clock()
        await cls().handle_async_request(self.request())
        result = timing.split_for_window(started, self.clock())
        self.assertTrue(result["attempts"][0]["repeated_phases"])
        self.assertEqual(result["attribution"], "partial")
        self.assertIsNone(result["network_s"])
        self.assertIsNone(result["server_s"])

    async def test_response_body_failure_keeps_only_error_class(self):
        cls = fake_transport(self.clock, [{"events": success()["events"][:-1]}])
        timing.install_http_probe(cls, clock=self.clock)
        request = self.request()
        started = self.clock()
        await cls().handle_async_request(request)
        self.clock.advance(0.5)
        await request.extensions["trace"]("http11.receive_response_body.failed", {
            "exception": RuntimeError("VERY_PRIVATE request body")})
        result = timing.split_for_window(started, self.clock())
        self.assertEqual(result["attribution"], "partial")
        self.assertEqual(result["attempts"][0]["error"], "RuntimeError")
        self.assertNotIn("VERY_PRIVATE", json.dumps(result))

    async def test_cancelled_transport_keeps_partial_timing_and_reraises(self):
        cls = fake_transport(self.clock, [{"events": [(0.0, "connect_tcp.started")],
                                          "error": asyncio.CancelledError()}])
        timing.install_http_probe(cls, clock=self.clock)
        started = self.clock()
        with self.assertRaises(asyncio.CancelledError):
            await cls().handle_async_request(self.request())
        result = timing.split_for_window(started, self.clock())
        self.assertEqual(result["attempts"][0]["error"], "CancelledError")
        self.assertIsNone(result["network_s"])

    async def test_attempt_storage_is_bounded_and_truncation_is_explicit(self):
        cls = fake_transport(self.clock, [success(connect=False) for _ in range(timing.MAX_HTTP_ATTEMPTS + 2)])
        timing.install_http_probe(cls, clock=self.clock)
        started, transport = self.clock(), cls()
        for _ in range(timing.MAX_HTTP_ATTEMPTS + 2):
            await transport.handle_async_request(self.request())
        result = timing.split_for_window(started, self.clock())
        self.assertEqual(result["http_attempts"], timing.MAX_HTTP_ATTEMPTS)
        self.assertTrue(result["truncated"])
        self.assertEqual(result["attribution"], "partial")
        self.assertIsNone(result["network_s"])

    async def test_unknown_windows_and_no_attempts_are_not_zero_seconds(self):
        for start, end in [(1, 2), (2, 1), (float("nan"), 2), (1, float("inf"))]:
            result = timing.split_for_window(start, end)
            self.assertEqual(result["http_attempts"], 0)
            self.assertEqual(result["attribution"], "unavailable")
            self.assertIsNone(result["network_s"])
            self.assertIsNone(result["response_wait_s"])


if __name__ == "__main__":
    unittest.main()
