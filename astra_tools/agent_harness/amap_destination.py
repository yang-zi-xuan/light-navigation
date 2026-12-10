"""Resolve a named AMap destination on the attached phone and verify its receipt."""

import argparse
from collections import Counter
from hashlib import sha256
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import sys
import time
import unicodedata
import uuid
import xml.etree.ElementTree as ET


def _phone_reader():
    # Load the same app contract used by the ROS phone publisher in this release.
    path = Path(__file__).resolve().parents[2] / "zixuan.yang-dev/phone_gps/read_navigation.py"
    spec = importlib.util.spec_from_file_location("astra_phone_navigation_reader", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def read_walking_plan(route_id, route_version):
    """Read the phone's saved, start-to-finish plan independently of live progress."""
    if (not isinstance(route_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,100}", route_id)
            or not isinstance(route_version, str) or not re.fullmatch(r"[a-f0-9]{64}", route_version)):
        return None
    try:
        reader = _phone_reader()
        serial = reader.find_serial(os.getenv("ANDROID_SERIAL") or None)
        record = reader.export_route(serial, route_id)
        if record.get("route_id") != route_id or record.get("route_version") != route_version:
            return None
        # A different route may have been selected since the bridge snapshot.
        # Check its identity without requiring a usable position or turn reading.
        current = reader.read_navigation(serial)
        if (current.get("route_id") != route_id or current.get("route_version") != route_version
                or not current.get("destination")
                or current.get("state") not in {"waiting_location", "planning", "navigating", "off_route", "arrived"}):
            return None
        walking = record.get("walking")
        if not isinstance(walking, dict) or not isinstance(walking.get("actions"), list):
            return None
        actions = walking["actions"]
        steps = []
        for step in actions[:12]:
            if not isinstance(step, dict):
                return None
            steps.append({"instruction": reader._text(step.get("instruction"), 512),
                          "distance_m": reader._number(step.get("distance_m"))})
        duration = reader._number(walking.get("duration_s"))
        minutes, seconds = divmod(round(duration), 60)
        return {"distance_m": reader._number(walking.get("distance_m")),
                "duration_s": duration, "duration_text": f"{minutes}分{seconds}秒",
                "step_count": len(actions), "steps": steps}
    except (ImportError, OSError, RuntimeError, ValueError, OverflowError):
        return None


def _normalized(text):
    return "".join(unicodedata.normalize("NFKC", text).casefold().split())


def _point_id(point):
    key = "{name}|{longitude:.6f}|{latitude:.6f}".format(**point)
    return sha256(key.encode("utf-8")).hexdigest()[:12]


def _candidates(points):
    counts = Counter(_normalized(point["name"]) for point in points)
    return [point["name"] if counts[_normalized(point["name"])] == 1 else
            "{}｜{}｜{}".format(point["name"], point["address"] or "未列地址", _point_id(point))
            for point in points]


def _choices(xml, package):
    # Only this app's POI chooser contains GCJ02 result rows. Ignore other
    # windows (keyboard, lock screen, etc.) and never return the XML to callers.
    start = xml.find("<hierarchy")
    end = xml.find("</hierarchy>", start)
    if start < 0 or end < 0:
        return None
    root = ET.fromstring(xml[start:end + len("</hierarchy>")])
    nodes = [node for node in root.iter("node") if node.get("package") == package]
    if not any(node.get("resource-id") == "android:id/alertTitle"
               and node.get("text") == "确认目的地（GCJ02）" for node in nodes):
        return None
    points = []
    for node in nodes:
        if node.get("resource-id") != "android:id/text1":
            continue
        lines = node.get("text", "").split("\n")
        if len(lines) < 3 or not lines[0].strip():
            continue
        values = lines[-1].split(",")
        if len(values) != 2:
            continue
        try:
            lon, lat = (float(value) for value in values)
        except ValueError:
            continue
        if not (math.isfinite(lon) and math.isfinite(lat) and -180 <= lon <= 180 and -90 <= lat <= 90):
            continue
        point = {"name": lines[0].strip(), "address": " ".join(lines[1:-1]).strip(),
                 "longitude": lon, "latitude": lat, "coordinate_system": "gcj02"}
        if point not in points:
            points.append(point)
    scroll = next((n for n in nodes if n.get("resource-id") == "android:id/select_dialog_listview"
                   and n.get("scrollable") == "true"), None)
    bounds = re.fullmatch(r"\[(\d+),(\d+)\]\[(\d+),(\d+)\]", scroll.get("bounds", "")) if scroll is not None else None
    return points, tuple(map(int, bounds.groups())) if bounds else None


def _dialog(reader, serial):
    raw = reader._run(["adb", "-s", serial, "exec-out", "uiautomator", "dump", "/dev/tty"], timeout=8)
    if raw.returncode or len(raw.stdout) > 1024 * 1024:
        return None
    return _choices(raw.stdout, reader.PACKAGE)


def _screen_unavailable(reader, serial):
    power = reader._shell(serial, ["dumpsys", "power"])
    if re.search(r"mWakefulness=(?:Asleep|Dozing)", power.stdout):
        return "phone_screen_off"
    policy = reader._shell(serial, ["dumpsys", "window", "policy"])
    if re.search(r"^\s*showing=true\s*$", policy.stdout, re.MULTILINE):
        return "phone_locked"
    return None


def _all_choices(reader, serial, page):
    collected = {}
    while page is not None:
        points, bounds = page
        previous = len(collected)
        for point in points:
            collected[_point_id(point)] = point
        # The phone's AMap PlaceSearch requests the first 10 results.
        if not bounds or not points or len(collected) == previous or len(collected) >= 10:
            return list(collected.values())
        left, top, right, bottom = bounds
        x = str((left + right) // 2)
        inset = max(1, (bottom - top) // 6)
        reader._shell(serial, ["input", "swipe", x, str(bottom - inset), x, str(top + inset), "360"])
        page = _dialog(reader, serial)
    return None


def _search(reader, serial, name, request_id):
    # The installed app performs the search using its private JSAPI key. Its
    # name-only start Intent opens a chooser; the target command below records
    # the actual selection using the app's request-id/receipt protocol.
    screen = _screen_unavailable(reader, serial)
    if screen:
        return None, screen
    if _dialog(reader, serial) is not None:
        reader._shell(serial, ["input", "keyevent", "KEYCODE_BACK"])
        if _dialog(reader, serial) is not None:
            return None, "phone_chooser_busy"
    args = ["am", "start", "-n", reader.ACTIVITY, "--es", "navigation_action", "start",
            "--es", "destination_name", name, "--es", "session_id", request_id]
    launched = reader._shell(serial, args)
    if launched.returncode or "Error:" in launched.stdout or "Exception" in launched.stderr:
        return None, "phone_search_unavailable"
    deadline = time.monotonic() + 18
    while time.monotonic() < deadline:
        page = _dialog(reader, serial)
        if page is not None:
            points = _all_choices(reader, serial, page)
            if points is None:
                return None, "phone_chooser_changed"
            reader._shell(serial, ["input", "keyevent", "KEYCODE_BACK"])
            return points, None
        snap = reader.read_navigation(serial)
        if snap.get("state") in {"error", "api_key_missing"}:
            return None, snap.get("error_code") or snap["state"]
        time.sleep(0.15)
    return None, _screen_unavailable(reader, serial) or "phone_search_timeout"


def _set_locked(reader, serial, destination, request_id):
    selection = destination.rsplit("｜", 2)
    name = selection[0] if len(selection) == 3 else destination
    marker = selection[-1] if len(selection) == 3 else None
    if not name or len(name) > 200 or marker is not None and not re.fullmatch(r"[a-f0-9]{12}", marker):
        return {"ok": False, "reason": "invalid_destination"}
    # Repeat deliveries must not even reopen the place chooser: searching
    # inside this app pauses its current route.
    kind, receipt = reader._target_receipt(serial, request_id, time.monotonic() + 3.0)
    if kind == "present":
        point = receipt.get("destination") or {}
        if (not receipt.get("start_requested") or _normalized(point.get("name", "")) != _normalized(name)
                or marker is not None and marker != _point_id(point)):
            return {"ok": False, "reason": "request_id_reused"}
    elif kind == "missing":
        old_route = reader.read_navigation(serial)
        active = bool(old_route.get("destination")) and old_route.get("state") in {
            "waiting_location", "planning", "navigating", "off_route"}
        matches, issue = _search(reader, serial, name, request_id)
        if issue:
            result = {"ok": False, "reason": issue}
            if active and issue not in {"phone_screen_off", "phone_locked", "phone_chooser_busy"}:
                result["previous_phone_route_may_be_paused"] = True
            return result
        exact = [point for point in matches if _normalized(point["name"]) == _normalized(name)
                 and (marker is None or _point_id(point) == marker)]
        if len(exact) != 1:
            result = {"ok": False, "reason": "ambiguous_destination" if matches else "no_poi",
                      "candidates": _candidates(matches)}
            if active:
                result["previous_phone_route_may_be_paused"] = True
            return result
        point = {key: value for key, value in exact[0].items() if key != "address"}
    else:
        return {"ok": False, "reason": "receipt_unavailable"}
    response = reader.set_navigation_target(serial, point, start_navigation=True, request_id=request_id)
    if not response.get("ok") or not response.get("confirmed"):
        return {"ok": False, "reason": response.get("reason") or "unconfirmed_destination"}
    current = response["current_target"]
    return {"ok": True, "destination": point["name"], "state": current["navigation_state"],
            "session_id": current["session_id"], "target_request_id": current["target_request_id"]}


def set_amap_destination(destination, *, request_id=None):
    """Start the phone's walking route. A successful readback can still be waiting for GPS."""
    if (not isinstance(destination, str) or not destination.strip() or len(destination) > 1300
            or len(destination.rsplit("｜", 2)[0]) > 200
            or any(unicodedata.category(ch).startswith("C") for ch in destination)):
        return {"ok": False, "reason": "invalid_destination"}
    request_id = uuid.uuid4().hex if request_id is None else request_id
    if not isinstance(request_id, str) or not re.fullmatch(r"[A-Za-z0-9_-]{1,100}", request_id):
        return {"ok": False, "reason": "invalid_request_id"}
    reader = _phone_reader()
    try:
        import fcntl
        serial = reader.find_serial(os.getenv("ANDROID_SERIAL") or None)
        base = Path(os.environ.get("XDG_RUNTIME_DIR") or Path.home() / ".cache") / "astra-navigation"
        base.mkdir(mode=0o700, parents=True, exist_ok=True)
        with (base / "amap-destination.lock").open("a") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return {"ok": False, "reason": "another_destination_pending"}
            return _set_locked(reader, serial, destination.strip(), request_id)
    except reader.NavigationError as exc:
        return {"ok": False, "reason": exc.status}
    except (ET.ParseError, OSError, ValueError):
        return {"ok": False, "reason": "phone_search_unavailable"}


def main(argv=None):
    parser = argparse.ArgumentParser(description="Set a walking destination in the phone's AMap.")
    parser.add_argument("destination")
    args = parser.parse_args(argv)
    result = set_amap_destination(args.destination)
    print(json.dumps(result, ensure_ascii=False))
    return 0 if result["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
