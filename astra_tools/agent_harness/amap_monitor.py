"""Read-only operator view of the phone's current walking route."""
import argparse
import base64
import hashlib
import json
import os
import queue
import threading
import time
from datetime import datetime, timezone
from functools import partial
from types import SimpleNamespace

from . import amap_switch
from .amap_destination import _phone_reader, read_walking_plan
from .phone_navigation import map_fix_diagnostics, navigation_observation, navigation_record_from_message, spoken_walking_guidance


STATUS = {
    "ok": "正在导航", "idle": "未开始导航", "stopped": "导航已停止",
    "planning": "正在规划路线", "off_route": "偏离路线，等待重算",
    "arrived": "已到达", "waiting_location": "等待手机定位",
    "stale": "手机导航快照已过期", "stale_location": "定位暂未更新",
    "poor_accuracy": "定位精度不足", "disconnected": "手机未连接或 USB 调试未授权",
    "missing_state": "等待手机导航程序", "unavailable": "手机导航不可用",
    "invalid": "手机导航数据无效", "incomplete": "路段信息不完整",
    "error": "手机导航报错", "api_key_missing": "手机缺少高德配置",
    "mock_location": "定位数据无效",
}


class Monitor:
    def __init__(self):
        self.read = _phone_reader().read_navigation
        self.serial = os.getenv("ANDROID_SERIAL") or None
        self.route = None
        self.plan = None
        self.retry_at = 0
        self.worker = None
        self.completed = queue.SimpleQueue()

    def _load_plan(self, route):
        self.completed.put((route, read_walking_plan(*route)))

    def sample(self, *, wait_plan=False):
        raw = self.read(self.serial)
        observed = navigation_observation(
            navigation_record_from_message(SimpleNamespace(data=json.dumps(raw)), ""), "")
        spoken = spoken_walking_guidance(observed)
        route = (observed.get("route_id"), observed.get("route_version"))
        if route != self.route:
            self.route, self.plan, self.retry_at = route, None, 0
        while not self.completed.empty():
            loaded, plan = self.completed.get()
            if loaded == route:
                self.plan = plan
        if all(route) and self.plan is None and time.monotonic() >= self.retry_at:
            if self.worker is None or not self.worker.is_alive():
                self.retry_at = time.monotonic() + 8
                self.worker = threading.Thread(target=self._load_plan, args=(route,), daemon=True)
                self.worker.start()
                if wait_plan:
                    self.worker.join(timeout=1)
                    return self.sample()
        pending = spoken.get("error_code") == "confirming_reroute"
        status = observed.get("status") or raw.get("status")
        state = observed.get("state")
        entry, step = spoken.get("route_entry"), spoken.get("guidance")
        current = entry or step or {}
        number = current.get("step_number")
        steps = (self.plan or {}).get("steps", [])
        next_index = 0 if entry else number
        following = None
        if isinstance(next_index, int) and 0 <= next_index < len(steps):
            following = steps[next_index]["instruction"]
        source_time = raw.get("updated_at_unix_ms")
        phone_text = (observed.get("navigation") or {}).get("instruction")
        title = "接入步行路网" if entry else ("已到达" if state == "arrived" and observed.get("ok") else STATUS.get(status, status))
        if pending:
            title = "候选路线待确认"
        elif spoken.get("error_code") == "checking_deviation":
            title = "定位波动，正在核对"
        elif spoken.get("error_code") == "guidance_held":
            title = "定位波动，沿用已确认路段"
        mapped = map_fix_diagnostics(observed) or {}

        return {
            "read_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "phone_time_ms": source_time, "seq": raw.get("seq"), "state": state,
            "status": status, "status_label": title, "detail": spoken.get("status_detail"),
            "destination": (observed.get("destination") or {}).get("name"),
            "route_id": route[0], "route_version": route[1], "lightnav_enabled": amap_switch.enabled(),
            "instruction": current.get("instruction"), "phone_instruction": phone_text, "next_instruction": following,
            "planned_first_instruction": steps[0]["instruction"] if steps and not pending else None,
            "step": number, "steps": (self.plan or {}).get("step_count") or current.get("step_count"),
            "phase": current.get("phase"),
            "entry_distance_m": current.get("entry_distance_m"),
            "entry_body_bearing_deg": current.get("entry_body_bearing_deg"),
            "distance_to_turn_m": current.get("distance_to_next_turn_m"),
            "remaining_m": current.get("remaining_distance_m"),
            "remaining_s": current.get("remaining_duration_s"),
            "fix_age_s": mapped.get("age_s"), "accuracy_m": mapped.get("accuracy_m"),
            "map_fix": mapped or None,
        }


class MapMonitor:
    """Stream the phone application's validated map pixels and their original capture age."""

    def __init__(self):
        self.read = _phone_reader().read_navigation_map
        self.serial = os.getenv("ANDROID_SERIAL") or None
        self.last_frame = None

    def sample(self):
        image = self.read(self.serial)
        record = {
            "read_at": datetime.now(timezone.utc).isoformat(timespec="milliseconds"),
            "source": "phone_navigation_map", "status": image["status"],
            "ok": image["ok"], "fresh": image["fresh"],
        }
        if not (image["ok"] and image["fresh"]):
            self.last_frame = None
            return {**record, "kind": "unavailable"}
        frame_id = hashlib.sha256(base64.b64decode(image["png_base64"], validate=True)).hexdigest()
        record.update(frame_id=frame_id, mime_type=image["mime_type"], width=image["width"],
                      height=image["height"], seq=image["seq"], age_ms=image["age_ms"])
        context = (frame_id, image.get("session_id"), image.get("route_version"))
        for key in ("session_id", "route_version"):
            if image.get(key):
                record[key] = image[key]
        if context == self.last_frame:
            return {**record, "kind": "heartbeat"}
        self.last_frame = context
        return {**record, "kind": "frame", "png_base64": image["png_base64"]}


def format_line(sample):
    instruction = sample.get("instruction") or sample.get("detail") or "暂无实时路段"
    following = sample.get("next_instruction")
    local_time = datetime.fromisoformat(sample["read_at"]).astimezone().strftime("%H:%M:%S")
    fields = [local_time, sample["status_label"] or "未知状态",
              sample.get("destination") or "未设置目的地", instruction]
    if sample.get("phone_instruction") and sample["phone_instruction"] != instruction:
        label = "当前路段原文 " if sample.get("phase") in {"junction", "final_step_end"} else "手机原文 "
        fields.append(label + sample["phone_instruction"])
    if sample.get("entry_distance_m") is not None:
        fields.append(f"距入口直线 {sample['entry_distance_m']:.0f} 米")
    if sample.get("distance_to_turn_m") is not None and sample.get("phase") not in {"junction", "final_step_end"}:
        fields.append(f"距下次转弯 {sample['distance_to_turn_m']:g} 米")
    fix = sample.get("map_fix") or {}
    if fix.get("provider"):
        source = {"gps": "卫星 GPS", "network": "网络定位", "fused": "融合定位"}.get(fix["provider"], fix["provider"])
        accuracy = fix.get("accuracy_m")
        fields.append("地图定位 " + source + ("" if accuracy is None else f"（估计精度 {accuracy:g} 米）"))
    if sample.get("remaining_m") is not None:
        fields.append(f"剩余 {sample['remaining_m']:g} 米")
    if following:
        fields.append("下一段 " + following)
    if not sample.get("instruction") and sample.get("planned_first_instruction"):
        fields.append("已存路线第一段（供参考） " + sample["planned_first_instruction"])
    return "  |  ".join(fields)


def main(argv=None):
    parser = argparse.ArgumentParser(description="查看手机此刻的步行指引")
    parser.add_argument("--jsonl", action="store_true")
    parser.add_argument("--once", action="store_true")
    parser.add_argument("--map", action="store_true", help="输出手机高德地图原图 JSONL")
    args = parser.parse_args(argv)
    read = MapMonitor().sample if args.map else partial(Monitor().sample, wait_plan=args.once)
    try:
        while True:
            started = time.monotonic()
            sample = read()
            print(json.dumps(sample, ensure_ascii=False, allow_nan=False) if args.jsonl or args.map else format_line(sample),
                  flush=True)
            if args.once:
                return
            time.sleep(max(0, 1.0 - (time.monotonic() - started)))
    except (KeyboardInterrupt, BrokenPipeError):
        return


if __name__ == "__main__":
    main()
