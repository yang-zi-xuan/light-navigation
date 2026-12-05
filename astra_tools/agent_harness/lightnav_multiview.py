"""One synchronized camera group over LightNav's native WebSocket protocol."""

from __future__ import annotations

import base64
import ipaddress
import json
import math
import os
from pathlib import Path
import socket
import ssl
import time
from urllib.parse import urlsplit

from .config import RGB_CAMERA_OPERATIONS


def _loopback(host):
    try:
        return ipaddress.ip_address(host).is_loopback
    except ValueError:
        return False


def _finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _rig_config(rig):
    if not isinstance(rig, dict):
        raise ValueError("LightNav multiview rig must be a JSON object")
    sources = rig.get("sources")
    if (not isinstance(sources, list) or len(sources) < 2
            or any(not isinstance(source, str) or source not in RGB_CAMERA_OPERATIONS for source in sources)
            or len(sources) != len(set(sources))):
        raise ValueError("LightNav multiview rig needs distinct RGB sources in calibrated order")
    skew_ms = rig.get("max_sync_skew_ms", 50)
    if not _finite(skew_ms) or skew_ms < 0 or not _finite(skew_ms * 1_000_000):
        raise ValueError("Invalid LightNav multiview max_sync_skew_ms")
    camera = rig.get("camera")
    if not isinstance(camera, dict) or camera.get("model") != "multiview":
        raise ValueError("LightNav multiview rig needs camera.model=multiview")

    yaws = camera.get("yaws_deg")
    hfov = camera.get("hfov_deg")
    radius = camera.get("radius_m")
    height = camera.get("height_m")
    pitch = camera.get("pitch_deg", 0)
    if (not isinstance(yaws, list) or len(yaws) != len(sources) or not all(_finite(yaw) for yaw in yaws)
            or len({yaw % 360 for yaw in yaws}) != len(sources)):
        raise ValueError("LightNav multiview requires a distinct calibrated yaw per source")
    if (not all(_finite(value) for value in (hfov, radius, height, pitch))
            or not 0 < hfov < 180 or radius < 0 or height <= 0 or not -90 < pitch < 90):
        raise ValueError("Invalid LightNav multiview FOV, radius, height or pitch")
    payload = {"model": "multiview", "hfov_deg": hfov, "yaws_deg": list(yaws),
               "radius_m": radius, "height_m": height, "pitch_deg": pitch}
    if "canvas_pixels" in camera:
        canvas_pixels = camera["canvas_pixels"]
        if type(canvas_pixels) is not int or canvas_pixels <= 0:
            raise ValueError("Invalid LightNav multiview canvas_pixels")
        payload["canvas_pixels"] = canvas_pixels
    return tuple(sources), int(skew_ms * 1_000_000), payload


class LightNavMultiviewClient:
    def __init__(self, *, url, rig, ca_file=None, api_key_file=None, timeout=6.0):
        address = urlsplit(url)
        if (address.scheme not in {"ws", "wss"} or not address.hostname or address.username is not None
                or address.query or address.fragment or any(char.isspace() for char in url)):
            raise ValueError("Invalid LightNav multiview WebSocket URL")
        self._secure = address.scheme == "wss"
        if not self._secure:
            if address.hostname != "localhost" and not _loopback(address.hostname):
                raise ValueError("LightNav multiview requires wss:// outside loopback")
            if ca_file or api_key_file:
                raise ValueError("LightNav multiview credentials require wss://")
        self._url = url
        self._address = (address.hostname, address.port or (443 if self._secure else 80))
        self._ca_file = Path(ca_file) if ca_file else None
        self._api_key_file = Path(api_key_file) if api_key_file else None
        self._timeout = timeout
        self.sources, self.max_sync_skew_ns, self._camera = _rig_config(rig)

    @classmethod
    def from_environment(cls, env=None):
        env = os.environ if env is None else env
        url = env.get("LIGHTNAV_MULTIVIEW_URL")
        rig_file = env.get("LIGHTNAV_MULTIVIEW_RIG_FILE")
        if not rig_file:
            return None
        if not url:
            raise ValueError("Set LIGHTNAV_MULTIVIEW_URL for the configured multiview rig")
        ca_file = env.get("LIGHTNAV_MULTIVIEW_CA_FILE")
        api_key_file = env.get("LIGHTNAV_MULTIVIEW_API_KEY_FILE")
        rig = json.loads(Path(rig_file).read_text(encoding="utf-8"))
        return cls(url=url, rig=rig, ca_file=ca_file, api_key_file=api_key_file)

    def predict(self, instruction, frames):
        from .lightnav import MAX_REQUEST_BYTES, Prediction

        if len(frames) != len(self.sources) or not all(frames):
            raise ValueError("LightNav multiview requires one image per calibrated source")
        try:
            from websockets.sync.client import connect
        except ImportError as error:
            raise RuntimeError("LightNav multiview requires websockets with the synchronous client") from error

        images = [base64.b64encode(frame).decode("ascii") for frame in frames]
        headers = None
        if self._api_key_file is not None:
            key = self._api_key_file.read_text(encoding="utf-8").strip()
            if not key or "\r" in key or "\n" in key:
                raise ValueError("Invalid LightNav multiview API key file")
            headers = {"Authorization": "Bearer " + key}
        tls = ssl.create_default_context(cafile=str(self._ca_file) if self._ca_file else None) if self._secure else None
        deadline = time.monotonic() + self._timeout

        def remaining():
            duration = deadline - time.monotonic()
            if duration <= 0:
                raise TimeoutError("LightNav multiview inference timed out")
            return duration

        def exchange(connection, action, data):
            message = json.dumps({"action": action, "data": data}, ensure_ascii=False, separators=(",", ":"))
            if len(message.encode("utf-8")) > MAX_REQUEST_BYTES:
                raise ValueError("LightNav multiview request exceeds 64 MiB")
            connection.send(message)
            raw = connection.recv(timeout=remaining())
            if not isinstance(raw, str):
                raise RuntimeError("LightNav multiview returned a binary response")
            reply = json.loads(raw)
            payload = reply.get("data") if isinstance(reply, dict) else None
            if not isinstance(payload, dict) or type(payload.get("rc")) is not int:
                raise RuntimeError("Invalid LightNav multiview response for " + action)
            if payload["rc"] != 0:
                raise RuntimeError("LightNav multiview {} failed with rc={}".format(action, payload["rc"]))
            if reply.get("action") != action:
                raise RuntimeError("Unexpected LightNav multiview response for " + action)
            return payload

        # A supplied socket pins the connection to the configured peer, including on clients that support redirects.
        with socket.create_connection(self._address, timeout=remaining()) as sock:
            if not self._secure and not _loopback(sock.getpeername()[0]):
                raise RuntimeError("LightNav multiview cleartext connection is not loopback")
            with connect(self._url, sock=sock, ssl_context=tls, additional_headers=headers,
                         open_timeout=remaining(), close_timeout=1, compression=None,
                         max_size=MAX_REQUEST_BYTES) as connection:
                exchange(connection, "login", {"clientId": "astra-navigation"})
                exchange(connection, "reset", {"camera": self._camera})
                payload = exchange(connection, "next", {"seq": 1, "images": images, "instruction": instruction})
        actions = payload.get("actions")
        if type(payload.get("seq")) is not int or payload["seq"] != 1 or not isinstance(actions, dict):
            raise RuntimeError("Invalid LightNav multiview prediction envelope")
        return Prediction.from_actions(actions.get("actions"), payload.get("waypoint_dt_s"), payload.get("stop"),
                                       response_metadata={"seq": payload["seq"], "rc": payload["rc"]})
