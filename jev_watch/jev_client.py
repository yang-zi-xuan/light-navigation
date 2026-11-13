"""TypeSafe Jev client for the watcher: one kept-alive connection, no SDK.

Jev is not a chat model. One request carries an image and a set of typed
questions and returns a probability per question. This module only speaks that
HTTP exchange; what to ask and what to do with the answers live elsewhere.
"""
from __future__ import annotations

import base64
import http.client
import json
import os
import time
import uuid
from pathlib import Path
from urllib.parse import urlsplit

HOST = "api.typesafe.ai"
# Pinned on purpose: an alias such as jev-latest moves with every release and
# would shift the probabilities that thresholds are later tuned against.
DEFAULT_MODEL = "jev-1.14.0"
KEY_FILE = Path.home() / ".config" / "typesafe" / "api_key"


class JevError(Exception):
    """A request that produced no answers.

    kind: "auth" (the key is refused; retrying cannot help), "busy" (429/529/5xx),
    "network" (no HTTP response), "rejected" (the API refused this request).
    """

    def __init__(self, kind, detail, status=None, retry_after=None):
        super().__init__("{}: {}".format(kind, detail))
        self.kind, self.detail, self.status, self.retry_after = kind, detail, status, retry_after


def load_key(env=None, key_file=KEY_FILE):
    """TYPESAFE_API_KEY, else the first line of ~/.config/typesafe/api_key."""
    env = os.environ if env is None else env
    key = (env.get("TYPESAFE_API_KEY") or "").strip()
    if not key:
        try:
            lines = Path(key_file).read_text(encoding="utf-8").splitlines()
        except OSError:
            lines = []
        key = lines[0].strip() if lines else ""
    return key or None


def resolve_proxy(env=None, host=HOST):
    """HTTP proxy URL for the API host, or None for a direct connection.

    JEV_PROXY wins and an empty JEV_PROXY forces direct; otherwise https_proxy
    applies unless no_proxy lists the host.
    """
    env = os.environ if env is None else env
    if "JEV_PROXY" in env:
        proxy = env["JEV_PROXY"].strip()
    else:
        proxy = (env.get("https_proxy") or env.get("HTTPS_PROXY") or "").strip()
        excluded = (env.get("no_proxy") or env.get("NO_PROXY") or "").split(",")
        if any(entry.strip() and (host == entry.strip().lstrip(".") or host.endswith("." + entry.strip().lstrip(".")))
               for entry in excluded):
            proxy = ""
    if not proxy:
        return None
    parts = urlsplit(proxy if "://" in proxy else "http://" + proxy)
    if parts.scheme != "http" or not parts.hostname:
        raise ValueError("Jev needs an http:// proxy; got {!r}. Set JEV_PROXY.".format(parts.scheme or proxy))
    return "http://{}:{}".format(parts.hostname, parts.port or 80)


def _connect(proxy, timeout, host=HOST):
    if proxy:
        parts = urlsplit(proxy)
        connection = http.client.HTTPSConnection(parts.hostname, parts.port, timeout=timeout)
        connection.set_tunnel(host, 443)
        return connection
    return http.client.HTTPSConnection(host, 443, timeout=timeout)


def build_request(model, jpeg, questions, context=None):
    """Request body for one image, which questions refer to as `camera`.

    `context` adds text fields to the state next to the image, for questions
    that need more than the picture (a task, rules).
    """
    # References are matched as plain text anywhere in the request, so each one
    # must be a string that cannot occur in the questions by accident.
    reference = "img-" + uuid.uuid4().hex
    return json.dumps({
        "model": model,
        "state": {**(context or {}), "camera": reference},
        "assets": {reference: {"type": "image", "format": "jpg",
                               "data_base64": base64.b64encode(jpeg).decode("ascii")}},
        "questions": questions,
    }, separators=(",", ":")).encode("utf-8")


def parse_answers(payload):
    """Noul answers become plain probabilities; other types keep their fields."""
    data = json.loads(payload)
    answers = {}
    for name, answer in data["answers"].items():
        if answer.get("type") == "noul":
            answers[name] = round(float(answer["noul"]), 4)
        else:
            answers[name] = {key: value for key, value in answer.items() if key != "type"}
    return {"answers": answers, "model": data.get("model"),
            "input_tokens": (data.get("usage") or {}).get("input_tokens")}


def _retry_after(response):
    try:
        return max(0.0, float(response.getheader("retry-after")))
    except (TypeError, ValueError):
        return None


class JevClient:
    def __init__(self, key, model=DEFAULT_MODEL, proxy=None, timeout=2.5, connect=_connect, clock=time.monotonic):
        if not key:
            raise ValueError("a TypeSafe API key is required")
        self.model, self.proxy, self.timeout = model, proxy, timeout
        self._key, self._connect, self._clock = key, connect, clock
        self._connection = None

    def close(self):
        if self._connection is not None:
            try:
                self._connection.close()
            finally:
                self._connection = None

    def _exchange(self, body):
        if self._connection is None:
            self._connection = self._connect(self.proxy, self.timeout)
        self._connection.request("POST", "/v1/systemone", body=body, headers={
            "Authorization": "Bearer " + self._key,
            "Content-Type": "application/json",
            "Accept": "application/json",
            # Image input is an opt-in preview feature of the API.
            "TypeSafe-Danger-Zone-Images": "true",
        })
        response = self._connection.getresponse()
        return response, response.read()

    def ask(self, jpeg, questions, context=None):
        """Answers for one JPEG, or JevError. Adds the round-trip time as latency_s."""
        body = build_request(self.model, jpeg, questions, context)
        started = self._clock()
        reused = self._connection is not None
        try:
            response, payload = self._exchange(body)
        except (OSError, http.client.HTTPException) as first:
            self.close()
            # A kept-alive connection the far side dropped while idle fails on
            # first use; that says nothing about the network, so try once more.
            if not reused:
                raise JevError("network", "{}: {}".format(type(first).__name__, first)) from first
            try:
                response, payload = self._exchange(body)
            except (OSError, http.client.HTTPException) as second:
                self.close()
                raise JevError("network", "{}: {}".format(type(second).__name__, second)) from second
        status = response.status
        if status == 200:
            try:
                result = parse_answers(payload)
            except (ValueError, KeyError, TypeError) as exc:
                raise JevError("rejected", "unreadable answer: {}".format(type(exc).__name__), status) from exc
            result["latency_s"] = self._clock() - started
            return result
        detail = payload[:300].decode("utf-8", "replace")
        if status in (401, 403):
            raise JevError("auth", detail, status)
        if status == 429 or status >= 500:
            raise JevError("busy", detail, status, _retry_after(response))
        if status == 451:
            detail = "direct access is region-blocked; an http proxy is required. " + detail
        raise JevError("rejected", detail, status)
