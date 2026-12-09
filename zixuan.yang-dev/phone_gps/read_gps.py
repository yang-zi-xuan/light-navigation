#!/usr/bin/env python3
"""Request a fresh GPS fix from an Android helper and read it over ADB."""
from __future__ import annotations
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
import uuid
from typing import Optional

PROVIDER_HEADER = re.compile(r"(?m)^    (passive|fused|gps|network) provider:\n")
LOCATION_RE = re.compile(
    r"Location\[(?P<provider>\S+)\s+"
    r"(?P<lat>-?\d+(?:\.\d+)?)(?P<latmask>\**),"
    r"\s*(?P<lon>-?\d+(?:\.\d+)?)(?P<lonmask>\**)(?P<tail>[^\]]*)\]"
)
ROOT = Path(__file__).resolve().parent
try:
    from phone_gps import navigation_app
except ImportError:
    sys.path.insert(0, str(ROOT))
    import navigation_app

HELPER_PACKAGE = navigation_app.selected()
HELPER_ACTIVITY = navigation_app.activity(HELPER_PACKAGE)
HELPER_BUILD_DIR = ROOT / "android-helper" / "build"
if HELPER_PACKAGE != navigation_app.ORIGINAL:
    HELPER_BUILD_DIR = HELPER_BUILD_DIR / HELPER_PACKAGE
HELPER_APK = HELPER_BUILD_DIR / "phone-gps-helper.apk"
HELPER_BUILD_SCRIPT = ROOT / "android-helper" / "build.sh"


def adb(serial: str, *args: str) -> str:
    result = subprocess.run(["adb", "-s", serial, "shell", *args], text=True, capture_output=True)
    if result.returncode:
        raise RuntimeError(result.stderr.strip() or "adb shell 执行失败")
    return result.stdout


def adb_result(serial: str, *args: str) -> subprocess.CompletedProcess:
    return subprocess.run(["adb", "-s", serial, *args], text=True, capture_output=True)


def find_serial(requested: Optional[str]) -> str:
    if requested:
        return requested
    result = subprocess.run(["adb", "devices"], text=True, capture_output=True, check=True)
    devices = [
        line.split()[0] for line in result.stdout.splitlines()
        if len(line.split()) >= 2 and line.split()[1] == "device" and not line.startswith("emulator-")
    ]
    if len(devices) != 1:
        raise RuntimeError("请确保只有一台已授权的实体手机连接，或用 --serial 指定序列号")
    return devices[0]


def parse_providers(dump: str) -> dict:
    headers = list(PROVIDER_HEADER.finditer(dump))
    providers = {}
    for i, header in enumerate(headers):
        end = headers[i + 1].start() if i + 1 < len(headers) else len(dump)
        # Trim following top-level sections after the last provider.
        section = dump[header.end():end]
        for marker in ("  Historical Aggregate", "  GNSS Manager:", "  Geofence Manager:", "  Event Log:"):
            at = section.find(marker)
            if at >= 0:
                section = section[:at]
        name = header.group(1)
        last = re.search(r"(?m)^\s*last location=(Location\[[^\n]*\]|null)", section)
        entry = {
            "enabled": bool(re.search(r"(?m)^\s*enabled=true\s*$", section)),
            "active": bool(re.search(r"mStarted=true", section)) or bool(re.search(r"ProviderRequest\[(?!OFF\])", section)),
            "last_location_available": bool(last and last.group(1) != "null"),
        }
        if last and last.group(1) != "null":
            raw_location = last.group(1)
            match = LOCATION_RE.search(raw_location)
            if match:
                redacted = bool(match.group("latmask") or match.group("lonmask"))
                entry["coordinates_redacted"] = redacted
                if not redacted:
                    entry["latitude"] = float(match.group("lat"))
                    entry["longitude"] = float(match.group("lon"))
                    accuracy = re.search(r"\bhAcc=([-+\w.]+)", match.group("tail"))
                    altitude = re.search(r"\balt=([-+\w.]+)", match.group("tail"))
                    speed = re.search(r"\bvel=([-+\w.]+)", match.group("tail"))
                    if accuracy:
                        entry["accuracy_m"] = float(accuracy.group(1))
                    if altitude:
                        entry["altitude_m"] = float(altitude.group(1))
                    if speed:
                        entry["speed_mps"] = float(speed.group(1))
        providers[name] = entry
    return providers


def read_cached_location(serial: str) -> dict:
    dump = adb(serial, "dumpsys", "location")
    setting = re.search(r"(?m)^\s*Location Setting:\s*(true|false)\s*$", dump)
    providers = parse_providers(dump)
    coordinates = None
    coordinate_provider = None
    for name in ("gps", "fused", "network", "passive"):
        state = providers.get(name, {})
        if "latitude" in state and "longitude" in state:
            coordinates = {k: state[k] for k in ("latitude", "longitude", "accuracy_m", "altitude_m", "speed_mps") if k in state}
            coordinate_provider = name
            break
    result = {
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "serial": serial,
        "location_enabled": setting.group(1) == "true" if setting else None,
        "gps_provider": providers.get("gps", {}),
        "network_provider": providers.get("network", {}),
        "cached_provider_names": [name for name, state in providers.items() if state.get("last_location_available")],
    }
    if coordinates is not None:
        result["provider"] = coordinate_provider
        result["location"] = coordinates
    else:
        result["location"] = None
        if any(state.get("coordinates_redacted") for state in providers.values()):
            result["message"] = "系统缓存存在，但坐标已被 Android 脱敏；GPS 当前无可用 fix。ADB 无法替代带定位权限的 Android 应用主动请求新位置。"
        elif providers.get("gps", {}).get("active") is False:
            result["message"] = "GPS 当前未运行且没有可读缓存。请在手机上由有定位权限的应用请求定位后重试。"
        else:
            result["message"] = "手机暂未提供可读坐标。请确认系统定位已开启并等待定位应用获取位置。"
    return result


def prepare_helper(serial: str) -> None:
    """Build and install the small Android app that can request fine GPS access."""
    source_files = [ROOT / "android-helper" / "AndroidManifest.xml", HELPER_BUILD_SCRIPT]
    source_files.extend((ROOT / "android-helper" / "src").rglob("*.java"))
    source_files.extend(p for p in (ROOT / "android-helper" / "assets").rglob("*") if p.is_file())
    if not HELPER_APK.exists() or any(path.stat().st_mtime > HELPER_APK.stat().st_mtime for path in source_files):
        result = subprocess.run([str(HELPER_BUILD_SCRIPT)], text=True, capture_output=True,
                                env={**os.environ, "PHONE_GPS_APPLICATION_ID": HELPER_PACKAGE})
        if result.returncode:
            raise RuntimeError(result.stderr.strip() or result.stdout.strip() or "无法构建 Android GPS 助手")

    installed = adb_result(serial, "shell", "pm", "path", HELPER_PACKAGE)
    installed_apk = next((line.partition(":")[2].strip() for line in installed.stdout.splitlines()
                          if line.startswith("package:")), "")
    current_digest = hashlib.sha256(HELPER_APK.read_bytes()).hexdigest()
    same_apk = False
    if installed_apk:
        copied = adb_result(serial, "pull", installed_apk, str(HELPER_APK.with_name("installed-base.apk")))
        copied_path = HELPER_APK.with_name("installed-base.apk")
        if copied.returncode == 0 and copied_path.exists():
            same_apk = hashlib.sha256(copied_path.read_bytes()).hexdigest() == current_digest
            copied_path.unlink(missing_ok=True)
    if not same_apk:
        install = adb_result(serial, "install", "-r", str(HELPER_APK))
        if install.returncode:
            raise RuntimeError(install.stderr.strip() or install.stdout.strip() or "安装/更新 GPS 助手失败")


def _start_location_request(serial: str, timeout_seconds: int, target_accuracy_m: float,
                            provider_mode: str, continuous: bool = False) -> str:
    if provider_mode not in {"gps", "network", "auto"}:
        raise ValueError("provider_mode 必须是 gps、network 或 auto")
    if not 5 <= timeout_seconds <= 180:
        raise ValueError("--timeout 必须在 5 到 180 秒之间")
    if not math.isfinite(target_accuracy_m) or not 1 <= target_accuracy_m <= 1000:
        raise ValueError("--accuracy 必须是 1 到 1000 米之间的有限数值")
    request_id = uuid.uuid4().hex
    # The navigation map owns the GPS stream. This intent only binds its
    # output request ID; it must not reset the destination or map viewport.
    launch = adb_result(
        serial, "shell", "am", "start", "-n", HELPER_ACTIVITY,
        "--es", "navigation_action", "gps_stream",
        "--es", "request_id", request_id,
        "--ei", "timeout_seconds", str(timeout_seconds),
        "--ef", "target_accuracy_m", str(target_accuracy_m),
        "--es", "provider_mode", provider_mode,
        "--ei", "cached_network_max_age_seconds", "300",
        "--ez", "continuous", "true" if continuous else "false",
    )
    if launch.returncode or "Error:" in launch.stdout or "Exception" in launch.stderr:
        raise RuntimeError(launch.stderr.strip() or launch.stdout.strip() or "启动手机定位请求失败")
    return request_id


def _read_request_result(serial: str, request_id: str, timeout_seconds: int,
                         provider_mode: str = "auto", started_unix_ms: Optional[int] = None,
                         wait_for_result: bool = True) -> dict:
    deadline = time.monotonic() + (timeout_seconds + 12 if wait_for_result else 0)
    last_error = ""
    while True:
        result = adb_result(serial, "shell", "run-as", HELPER_PACKAGE, "cat", "files/location.json")
        if result.returncode == 0 and result.stdout.strip():
            try:
                payload = json.loads(result.stdout)
            except json.JSONDecodeError:
                last_error = "手机返回的定位结果不是有效 JSON"
            else:
                if payload.get("request_id") == request_id:
                    if (wait_for_result and payload.get("status") == "no_fix"
                            and payload.get("stream_active") is True
                            and time.monotonic() < deadline):
                        # The unified map publishes waiting heartbeats. A
                        # one-shot caller still waits for its requested fix.
                        time.sleep(0.5)
                        continue
                    payload.update({
                        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
                        "serial": serial,
                        "source": "android_location_manager_" + provider_mode,
                    })
                    if started_unix_ms is not None:
                        payload["request_started_unix_ms"] = int(started_unix_ms)
                    if payload.get("status") == "ok":
                        provider = payload.get("provider", provider_mode)
                        payload["source"] = "android_location_manager_" + provider
                        payload["gps_provider"] = {
                            "enabled": payload.get("gps_provider_enabled", False),
                            "active": payload.get("provider") == "gps",
                        }
                        payload["network_provider"] = {
                            "enabled": payload.get("network_provider_enabled", False),
                            "active": payload.get("provider") == "network",
                        }
                        payload["location"] = {
                            key: payload[key] for key in (
                                "latitude", "longitude", "accuracy_m", "altitude_m", "speed_mps",
                                "provider", "is_fresh", "age_seconds",
                            ) if key in payload
                        }
                        if payload.get("time_unix_ms"):
                            payload["age_seconds"] = max(
                                0.0, time.time() - float(payload["time_unix_ms"]) / 1000.0
                            )
                            payload["location"]["age_seconds"] = payload["age_seconds"]
                    else:
                        payload["location"] = None
                        payload.setdefault("message", "手机未能取得新 GPS 定位")
                    return payload
        else:
            last_error = result.stderr.strip() or result.stdout.strip()
        if not wait_for_result or time.monotonic() >= deadline:
            break
        time.sleep(0.5)

    message = "等待手机 GPS 结果超时"
    if last_error and "not debuggable" in last_error.lower():
        message = "手机 GPS 助手无法读取结果文件：run-as 权限不可用"
    return {
        "status": "host_timeout",
        "request_id": request_id,
        "timestamp": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "serial": serial,
        "source": "android_location_manager_" + provider_mode,
        "location": None,
        "message": message,
    }


def request_fresh_location(serial: str, timeout_seconds: int = 60,
                           target_accuracy_m: float = 10.0,
                           provider_mode: str = "auto", continuous: bool = False) -> dict:
    started_unix_ms = int(time.time() * 1000)
    request_id = _start_location_request(serial, timeout_seconds, target_accuracy_m,
                                          provider_mode, continuous=continuous)
    return _read_request_result(serial, request_id, timeout_seconds, provider_mode,
                                started_unix_ms=started_unix_ms)


def start_location_stream(serial: str, timeout_seconds: int = 60,
                          target_accuracy_m: float = 10.0,
                          provider_mode: str = "auto") -> str:
    """Start a long-lived Android request and return its request id.

    The helper keeps requesting providers and atomically updates its private
    JSON file.  Call :func:`read_location_stream_result` to read each update.
    """
    # Installation is an explicit deployment action, never stream recovery.
    # Rebuilding here could replace the phone app during a navigation task.
    return _start_location_request(serial, timeout_seconds, target_accuracy_m,
                                   provider_mode, continuous=True)


def read_location_stream_result(serial: str, request_id: str,
                                timeout_seconds: int = 5,
                                provider_mode: str = "auto") -> dict:
    started = time.monotonic()
    result = _read_request_result(serial, request_id, timeout_seconds, provider_mode,
                                  wait_for_result=False)
    if "updated_elapsed_realtime_ms" not in result:
        return result
    # A no-fix result can be a healthy, continuously updating stream. Compare
    # the phone's heartbeat to the phone clock, never the host wall clock or
    # the GPS acquisition time (which remains independently validated).
    try:
        stamp = result["updated_elapsed_realtime_ms"]
        if isinstance(stamp, bool) or not isinstance(stamp, (int, float)):
            raise ValueError("invalid stream clock")
        phone_clock = adb_result(serial, "shell", "cat", "/proc/uptime")
        if phone_clock.returncode:
            raise ValueError("phone clock unavailable")
        phone_now = float(phone_clock.stdout.split()[0])
        age = phone_now - float(stamp) / 1000.0
        if not math.isfinite(age) or stamp <= 0 or age < -1.0:
            raise ValueError("invalid stream age")
        if type(result.get("stream_active")) is not bool:
            raise ValueError("invalid stream state")
        result["snapshot_age_seconds"] = max(0.0, age) + time.monotonic() - started
    except (ValueError, IndexError, TypeError, OverflowError):
        result["snapshot_age_seconds"] = None
        result["stream_observation_error"] = "invalid_or_unavailable_phone_clock"
    return result


def read_location(serial: str, *, fresh: bool = True, timeout_seconds: int = 60,
                  target_accuracy_m: float = 10.0, provider_mode: str = "auto") -> dict:
    if fresh:
        prepare_helper(serial)
        return request_fresh_location(serial, timeout_seconds, target_accuracy_m, provider_mode)
    return read_cached_location(serial)


def main() -> int:
    parser = argparse.ArgumentParser(description="通过手机端 LocationManager 主动请求 GPS 定位并经 ADB 读取")
    parser.add_argument("--serial", help="ADB 设备序列号")
    parser.add_argument("--watch", type=float, metavar="SECONDS", help="按间隔重新请求定位")
    parser.add_argument("--timeout", type=int, default=60, metavar="SECONDS", help="单次 GPS 等待时限（默认 60 秒）")
    parser.add_argument("--accuracy", type=float, default=10.0, metavar="METERS", help="目标水平精度（默认 10 米）")
    parser.add_argument("--source", choices=("gps", "network", "auto"), default="auto",
                        help="统一导航页定位来源：gps、network 或 auto（默认 auto）；网络位置始终标记实际来源")
    parser.add_argument("--cached", action="store_true", help="只读取 dumpsys 中已有缓存，不主动请求定位")
    parser.add_argument("--json", action="store_true", help="输出 JSON")
    args = parser.parse_args()
    if not args.cached and not 5 <= args.timeout <= 180:
        parser.error("--timeout 必须在 5 到 180 秒之间")
    if not args.cached and (not math.isfinite(args.accuracy) or not 1 <= args.accuracy <= 1000):
        parser.error("--accuracy 必须是 1 到 1000 米之间的有限数值")
    try:
        serial = find_serial(args.serial)
        if not args.cached:
            prepare_helper(serial)
        value = None
        while True:
            if args.cached:
                value = read_cached_location(serial)
            else:
                value = request_fresh_location(serial, args.timeout, args.accuracy, args.source)
            if args.json:
                print(json.dumps(value, ensure_ascii=False), flush=True)
            else:
                print(json.dumps(value, ensure_ascii=False, indent=2), flush=True)
            if args.watch is None:
                break
            time.sleep(max(args.watch, 0.1))
    except KeyboardInterrupt:
        pass
    except Exception as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1
    if not args.cached and value is not None and value.get("status") != "ok":
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
