"""Bounded, credential-free HTTP timing observations for model requests.

These are client transport timings, not measurements of pure model inference.
Response waiting can include network transit, a gateway, queues, visual input
processing and generation. Server timing headers retain their provider-defined
meaning. A TCP-derived split is explicitly an estimate (often to a local proxy).
No SDK timeout, retry setting, request body or API parameter is changed here.
"""
from __future__ import annotations

from collections import deque
from collections.abc import MutableMapping
from dataclasses import dataclass, field
import functools
import math
import re
import threading
import time
import weakref


MAX_HTTP_ATTEMPTS = 256
_PHASE_KEYS = ("connect_s", "upload_s", "response_wait_s", "download_s")
_DUR_RE = re.compile(
    r"(?:^|[;,\s])dur\s*=\s*([0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?=\s*(?:[,;]|$))", re.IGNORECASE)
_LOCK = threading.RLock()
_ATTEMPTS: deque = deque(maxlen=MAX_HTTP_ATTEMPTS)
_DROPPED_THROUGH: float | None = None
_INSTALLED: weakref.WeakSet = weakref.WeakSet()
_RTT_CACHE: weakref.WeakKeyDictionary = weakref.WeakKeyDictionary()


def _number(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    try:
        value = float(value)
    except (ValueError, OverflowError):
        return None
    return value if math.isfinite(value) else None


def _nonnegative(value):
    value = _number(value)
    return value if value is not None and value >= 0 else None


def _server_seconds(headers) -> float | None:
    """Read only allowlisted numeric timing values; never retain raw headers."""
    if headers is None:
        return None
    for name in ("x-envoy-upstream-service-time", "openai-processing-ms", "x-request-duration-ms"):
        try:
            raw = headers.get(name)
            value = _nonnegative(float(str(raw).strip())) if raw is not None else None
        except (AttributeError, TypeError, ValueError, OverflowError):
            continue
        if value is not None:
            return value / 1000.0
    try:
        raw = headers.get("server-timing")
        # A description containing the text 'dur=...' is not a duration metric.
        unquoted = re.sub(r'"(?:\\.|[^"\\])*"', '""', str(raw or ""))
        values = [_nonnegative(float(match.group(1))) for match in _DUR_RE.finditer(unquoted)]
    except (AttributeError, TypeError, ValueError, OverflowError):
        return None
    valid = [value for value in values if value is not None]
    return max(valid) / 1000.0 if valid else None


def _mark_span(marks, start, end):
    first, last = _number(marks.get(start)), _number(marks.get(end))
    return last - first if first is not None and last is not None and last >= first else None


def _raw_phases(marks):
    tcp = _mark_span(marks, "connect_tcp.started", "connect_tcp.complete")
    connect = None
    if "connect_tcp.started" in marks:
        end = "start_tls.complete" if "start_tls.complete" in marks else "connect_tcp.complete"
        connect = _mark_span(marks, "connect_tcp.started", end)
    elif ("send_request_headers.started" in marks and "send_request_body.complete" in marks):
        # No connection event during a successfully observed send is the usual
        # keep-alive path. It contributes no new connect/TLS time to this send.
        connect = 0.0
    return {
        "connect_s": connect,
        "upload_s": _mark_span(marks, "send_request_headers.started", "send_request_body.complete"),
        "response_wait_s": _mark_span(marks, "send_request_body.complete", "receive_response_headers.complete"),
        "download_s": _mark_span(marks, "receive_response_headers.complete", "receive_response_body.complete"),
    }, tcp


def http_phases(marks: dict[str, float], remembered_rtt: float | None = None,
                server_header_s: float | None = None) -> dict:
    """Return raw HTTP phases plus a compatible, explicitly attributed split.

    A complete split concerns this HTTP attempt only, not the surrounding SDK
    call. Missing phases stay unknown instead of being replaced with zero.
    Invalid/out-of-window server timing values fall back to a marked RTT
    estimate, and can never make an estimate appear provider-measured.
    """
    phases, tcp = _raw_phases(marks)
    rtt = tcp if tcp is not None else _nonnegative(remembered_rtt)
    wait = phases["response_wait_s"]
    header = _nonnegative(server_header_s)
    valid_header = header is not None and wait is not None and header <= wait + 1e-7
    result = {**phases, "network_s": None, "server_s": None,
              "estimate": True, "rtt_s": rtt, "attribution": "unavailable"}
    if wait is None:
        if any(value is not None for value in phases.values()):
            result["attribution"] = "partial"
        return result
    if valid_header:
        server, return_rtt = header, max(0.0, wait - header)
        result.update(server_s=server, estimate=False, attribution="header")
    elif rtt is not None:
        return_rtt = min(rtt, wait)
        server = max(0.0, wait - return_rtt)
        result.update(server_s=server, estimate=True, attribution="rtt_estimate")
    else:
        result["attribution"] = "partial"
        return result
    if any(phases[key] is None for key in _PHASE_KEYS):
        result["attribution"] = "partial"
        return result
    result["network_s"] = phases["connect_s"] + phases["upload_s"] + return_rtt + phases["download_s"]
    return result


@dataclass
class _Attempt:
    start: float
    marks: dict = field(default_factory=dict)
    transport_end: float | None = None
    body_end: float | None = None
    error: str | None = None
    error_end: float | None = None
    status_code: int | None = None
    server_header_s: float | None = None
    remembered_rtt: float | None = None
    repeated_phases: bool = False

    def end(self):
        return self.error_end if self.error_end is not None else (
            self.body_end if self.body_end is not None else self.transport_end)


def _normalize_trace(name):
    for suffix in ("connect_tcp.started", "connect_tcp.complete", "start_tls.complete",
                   "send_request_headers.started", "send_request_body.complete",
                   "receive_response_headers.complete", "receive_response_body.complete"):
        if name.endswith(suffix):
            return suffix
    return None


def _append_attempt(attempt):
    global _DROPPED_THROUGH
    with _LOCK:
        if len(_ATTEMPTS) == MAX_HTTP_ATTEMPTS:
            discarded = _ATTEMPTS[0]
            last = discarded.end() if discarded.end() is not None else discarded.start
            _DROPPED_THROUGH = last if _DROPPED_THROUGH is None else max(_DROPPED_THROUGH, last)
        _ATTEMPTS.append(attempt)


def _remembered_rtt(transport):
    with _LOCK:
        try:
            return _RTT_CACHE.get(transport)
        except TypeError:
            return None


def _remember_rtt(transport, value):
    if value is None:
        return
    with _LOCK:
        try:
            if len(_RTT_CACHE) >= MAX_HTTP_ATTEMPTS and transport not in _RTT_CACHE:
                _RTT_CACHE.popitem()
            _RTT_CACHE[transport] = value
        except TypeError:
            pass  # A transport without weak references simply has no RTT cache.


def install_http_probe(transport_class=None, *, clock=None) -> None:
    """Observe transport calls without changing requests or retry behaviour.

    The optional class/clock are dependency injection for network-free tests.
    Existing synchronous or asynchronous httpcore trace callbacks still run.
    Each transport invocation gets its own bounded record, including failures.
    """
    if transport_class is None:
        from httpx2._transports.default import AsyncHTTPTransport
        transport_class = AsyncHTTPTransport
    with _LOCK:
        if transport_class in _INSTALLED:
            return
        original = transport_class.handle_async_request
        now = time.perf_counter if clock is None else clock

        @functools.wraps(original)
        async def handle_async_request(self, request):
            attempt = _Attempt(start=now(), remembered_rtt=_remembered_rtt(self))
            _append_attempt(attempt)
            extensions = getattr(request, "extensions", None)
            if isinstance(extensions, MutableMapping):
                previous = extensions.get("trace")
                # SDK retries may reuse a request. Never chain a previous probe
                # callback and accidentally overwrite the earlier attempt.
                while getattr(previous, "_vln_http_timing_probe", False):
                    previous = getattr(previous, "_vln_http_timing_previous", None)

                async def trace(name, info):
                    event = str(name)
                    key = _normalize_trace(event)
                    observed = now()
                    with _LOCK:
                        if key is not None:
                            if key in attempt.marks:
                                attempt.repeated_phases = True
                            attempt.marks[key] = observed
                            if key == "receive_response_body.complete":
                                attempt.body_end = observed
                        if event.endswith(".failed"):
                            error = info.get("exception") if isinstance(info, dict) else None
                            attempt.error = type(error).__name__ if isinstance(error, BaseException) else "TransportError"
                            attempt.error_end = observed
                    if key == "connect_tcp.complete":
                        _remember_rtt(self, _mark_span(attempt.marks, "connect_tcp.started", key))
                    if previous is not None:
                        result = previous(name, info)
                        if hasattr(result, "__await__"):
                            await result

                trace._vln_http_timing_probe = True
                trace._vln_http_timing_previous = previous
                extensions["trace"] = trace
            try:
                response = await original(self, request)
            except BaseException as exc:
                with _LOCK:
                    attempt.error, attempt.error_end = type(exc).__name__, now()
                raise
            with _LOCK:
                attempt.transport_end = now()
                attempt.server_header_s = _server_seconds(getattr(response, "headers", None))
                status = getattr(response, "status_code", None)
                attempt.status_code = status if isinstance(status, int) and not isinstance(status, bool) else None
            return response

        transport_class.handle_async_request = handle_async_request
        _INSTALLED.add(transport_class)


def _snapshot(attempt, start, end):
    phases = http_phases(dict(attempt.marks), attempt.remembered_rtt, attempt.server_header_s)
    finished = attempt.end()
    fully_inside = attempt.start >= start and finished is not None and finished <= end + 1e-7
    transport_failed = attempt.error is not None or (attempt.status_code is not None and attempt.status_code >= 400)
    if transport_failed or attempt.repeated_phases or not fully_inside:
        phases.update(network_s=None, server_s=None, estimate=True, attribution="partial")
    return {"start": attempt.start, "end": finished,
            "duration_s": max(0.0, finished - attempt.start) if finished is not None else None,
            "error": attempt.error, "status_code": attempt.status_code,
            "complete": attempt.body_end is not None and not transport_failed,
            "within_window": fully_inside, "repeated_phases": attempt.repeated_phases,
            **phases}


def split_for_window(start: float, end: float) -> dict:
    """Snapshot every observed HTTP attempt overlapping one model timing span.

    Multiple attempts retain their raw phases but deliberately have no overall
    network/server split. The SDK may have spent additional time in retry
    backoff or local work; that residual must never be assigned to the server.
    No URLs, credentials, bodies, header values or exception messages are kept.
    """
    first, last = _number(start), _number(end)
    result = {"network_s": None, "server_s": None, "estimate": True,
              **{key: None for key in _PHASE_KEYS}, "http_attempts": 0,
              "attempts": [], "attribution": "unavailable", "rtt_s": None, "truncated": False}
    if first is None or last is None or last < first:
        return result
    with _LOCK:
        attempts = [_snapshot(attempt, first, last) for attempt in _ATTEMPTS
                    if attempt.start <= last and (attempt.end() is None or attempt.end() > first
                                                  or attempt.start >= first)]
        truncated = _DROPPED_THROUGH is not None and first <= _DROPPED_THROUGH
    attempts.sort(key=lambda attempt: attempt["start"])
    result.update(http_attempts=len(attempts), attempts=attempts, truncated=truncated)
    if not attempts:
        if truncated:
            result["attribution"] = "partial"
        return result
    result["attribution"] = "partial"
    for key in _PHASE_KEYS:
        values = [attempt[key] for attempt in attempts]
        if all(value is not None for value in values):
            result[key] = sum(values)
    if len(attempts) == 1 and not truncated:
        attempt = attempts[0]
        result["rtt_s"] = attempt["rtt_s"]
        if attempt["attribution"] in {"header", "rtt_estimate"}:
            for key in ("network_s", "server_s", "estimate", "attribution"):
                result[key] = attempt[key]
    return result


def _reset_for_tests():
    """Clear samples without unpatching transports; test classes are isolated."""
    global _DROPPED_THROUGH
    with _LOCK:
        _ATTEMPTS.clear()
        _RTT_CACHE.clear()
        _DROPPED_THROUGH = None
