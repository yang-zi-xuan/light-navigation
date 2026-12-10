"""Validate optional phone route guidance without coupling it to motor commands."""
from __future__ import annotations

import json
import math
import re
import time

from . import coarse_location


STATES = {"idle", "api_key_missing", "waiting_location", "planning", "navigating", "off_route", "arrived", "error", "stopped"}


def _number(value, minimum=0.0):
    if isinstance(value, bool):
        return None
    try:
        value = float(value)
    except (TypeError, ValueError, OverflowError):
        return None
    return value if math.isfinite(value) and value >= minimum else None


def _text(value, limit=400):
    if not isinstance(value, str):
        return ""
    value = re.sub(r"https?://\S+", "[endpoint]", value)
    value = re.sub(r"(?i)(?:key|token|secret)\s*[=:]\s*[^\s,;]+", "[credential]", value)
    return value[:limit]


# AMap's walking instructions give a compass octant for the current leg.
_BEARINGS = {"北": 0, "东北": 45, "东": 90, "东南": 135, "南": 180, "西南": 225, "西": 270, "西北": 315}
_WALK_HEADING = re.compile(r"(?:向|往|朝)(?:正)?(东北|东南|西南|西北|北|东|南|西)(?:方向|方)?"
                           r"(?=\s*(?:步行|行走|行进|前进|直行|出发|走|行\d))")
_TURNS = ("向前", "转向右前方，再", "向右转，再", "转向右后方，再", "掉头，再", "转向左后方，再", "向左转，再", "转向左前方，再")


def _body_compass(value, elapsed=0.0):
    if not isinstance(value, dict) or value.get("axis") != "rear_camera":
        return None
    age = _number(value.get("age_seconds"))
    heading = _number(value.get("heading_deg"))
    if (age is None or heading is None or heading >= 360 or value.get("reference") not in ("true_north", "magnetic_north")
            or type(value.get("accuracy")) is not int or value["accuracy"] not in (1, 2, 3)):
        return None
    return {"heading_deg": heading, "axis": "rear_camera", "reference": value["reference"],
            "age_seconds": age + elapsed, "accuracy": value["accuracy"]}


def _departure_match(text):
    match = _WALK_HEADING.search(text)
    if match and not re.search(r"左转|右转|掉头|调头|然后|随后|接着|到达|[。；;]", text[:match.start()]):
        return match
    return None


def _body_direction(bearing, compass):
    details = {"map_bearing_deg": bearing}
    if not compass:
        return {**details, "body_relative": False, "heading_status": "unavailable"}
    if compass["age_seconds"] > 3:
        return {**details, "body_relative": False, "heading_status": "stale"}
    if compass["reference"] != "true_north":
        return {**details, "body_relative": False, "heading_status": "magnetic_north_only"}
    heading = compass["heading_deg"]
    delta = (bearing - heading + 180) % 360 - 180
    return {**details, "body_relative": True, "heading_deg": round(heading, 2),
            "heading_age_s": round(compass["age_seconds"], 3), "turn_deg_clockwise": round(delta, 2)}


def body_relative_instruction(text, compass):
    """Convert the first leg's map bearing. A turn at its far end still applies there."""
    match = _departure_match(text)
    if not match:
        return text, {}
    direction = {"map_instruction": text, **_body_direction(_BEARINGS[match[1]], compass)}
    if not direction["body_relative"]:
        return text, direction
    sector = math.floor((direction["turn_deg_clockwise"] + 22.5) / 45) % 8
    suffix = re.sub(r"(?<=米)(?=左转|右转|掉头)", "后", text[match.end():], count=1)
    return text[:match.start()] + _TURNS[sector] + suffix, direction


def _position(value, coordinate_system):
    if not isinstance(value, dict) or str(value.get("coordinate_system", "")).lower() != coordinate_system:
        return None
    longitude = _number(value.get("longitude"), -180)
    latitude = _number(value.get("latitude"), -90)
    if longitude is None or latitude is None or longitude > 180 or latitude > 90:
        return None
    result = {"longitude": longitude, "latitude": latitude, "coordinate_system": coordinate_system}
    for key in ["accuracy_m", "age_ms"]:
        if key in value:
            result[key] = _number(value[key])
    if coordinate_system == "gcj02" and value.get("provider") in ("gps", "network", "fused"):
        result["provider"] = value["provider"]
    if coordinate_system == "wgs84":
        result["provider"] = _text(value.get("provider"), 32)
        result["is_mock"] = bool(value.get("is_mock"))
    if "name" in value:
        result["name"] = _text(value["name"], 120)
    return result


def _target_waypoints(value):
    if not isinstance(value, list) or len(value) > 8:
        return None
    result = []
    for item in value:
        if (not isinstance(item, dict) or item.get("coordinate_system") != "gcj02"
                or type(item.get("longitude")) not in (int, float) or type(item.get("latitude")) not in (int, float)):
            return None
        point = _position(item, "gcj02")
        name = item.get("name", "")
        try:
            if point is None or not isinstance(name, str) or len(name.encode("utf-16-le")) // 2 > 256:
                return None
        except UnicodeError:
            return None
        result.append({"longitude": point["longitude"], "latitude": point["latitude"],
                       "coordinate_system": "gcj02", "name": _text(name, 256)})
    return result


def navigation_record_from_message(msg, topic):
    record = {"receive_time_ns": time.monotonic_ns(), "payload": None}
    try:
        if len(msg.data) > 1_000_000:
            raise ValueError("navigation message too large")
        payload = json.loads(msg.data)
        if isinstance(payload, dict) and isinstance(payload.get("coarse_location"), dict):
            # Independent of strict route validity, GPS, key or nav state.
            record["coarse_location"] = coarse_location.age_snapshot(payload["coarse_location"], 0)
            record["coarse_receive_time_ns"] = record["coarse_location"].get("host_age_reference_monotonic_ns", time.monotonic_ns())
        if (not isinstance(payload, dict) or type(payload.get("schema_version")) is not int
                or payload["schema_version"] != 1 or payload.get("source") != "amap_web_walking"):
            raise ValueError("unsupported navigation schema")
        state = payload.get("state")
        if state not in STATES:
            raise ValueError("unknown navigation state")
        clean = {"schema_version": 1, "source": "amap_web_walking", "state": state,
                 "session_id": _text(payload.get("session_id"), 128),
                 "seq": _number(payload.get("seq")),
                 "message": _text(payload.get("message")),
                 "error_code": _text(payload.get("error_code"), 80),
                 "status": _text(payload.get("status"), 80),
                 "ok": payload.get("ok") is True,
                 "fresh": payload.get("fresh") is True,
                 "navigable": payload.get("navigable") is True,
                 "snapshot_age_seconds": _number(payload.get("snapshot_age_seconds")),
                 "effective_location_age_seconds": _number(payload.get("effective_location_age_seconds")),
                 "location": _position(payload.get("location"), "wgs84"),
                 "map_location": _position(payload.get("map_location"), "gcj02"),
                 "destination": _position(payload.get("destination"), "gcj02"),
                 "navigation": None}
        if state == "off_route":
            distance = payload.get("off_route_distance_m")
            if type(distance) in (int, float) and _number(distance) is not None:
                clean["off_route_distance_m"] = distance
            if payload.get("off_route_reversed") is True:
                clean["off_route_reversed"] = True
        compass = _body_compass(payload.get("compass"))
        if compass:
            clean["compass"] = compass
        for key, pattern in (("route_id", r"[A-Za-z0-9_-]{1,100}"),
                             ("route_version", r"[a-f0-9]{64}")):
            value = payload.get(key)
            if isinstance(value, str) and re.fullmatch(pattern, value):
                clean[key] = value
        if type(payload.get("route_saved")) is bool:
            clean["route_saved"] = payload["route_saved"]
        if isinstance(payload.get("route_name"), str):
            clean["route_name"] = _text(payload["route_name"], 256)
        count = payload.get("planning_waypoint_count")
        if type(count) is int and 0 <= count <= 8:
            clean["planning_waypoint_count"] = count
        target_id = payload.get("target_request_id")
        if isinstance(target_id, str) and (not target_id or re.fullmatch(r"[A-Za-z0-9_-]{1,100}", target_id)):
            clean["target_request_id"] = target_id
        if "target_waypoints" in payload:
            clean["target_waypoints"] = _target_waypoints(payload["target_waypoints"])
        if isinstance(payload.get("target_update_status"), str) and payload["target_update_status"] in {"accepted", "cleared"}:
            clean["target_update_status"] = payload["target_update_status"]
        navigation = payload.get("navigation")
        if isinstance(navigation, dict):
            nav = {key: _text(navigation.get(key), 500 if key == "instruction" else 120)
                   for key in ["instruction", "road", "action", "assistant_action"]}
            for key in ["step_index", "step_count", "remaining_distance_m", "remaining_duration_s", "distance_to_next_turn_m", "distance_to_destination_m", "off_route_distance_m"]:
                nav[key] = _number(navigation.get(key))
            nav["next_waypoint"] = _position(navigation.get("next_waypoint"), "gcj02")
            if navigation.get("phase") == "approaching_route":
                distance = _number(navigation.get("entry_distance_m"))
                bearing = _number(navigation.get("entry_bearing_deg"))
                if (state == "navigating" and distance is not None and bearing is not None
                        and bearing < 360 and nav["instruction"].strip() and nav["next_waypoint"]):
                    # A road-network segment hasn't been matched. The phone reports a
                    # straight-line reference to its start, without a walkable length or ETA.
                    clean["navigation"] = {key: nav[key] for key in (
                        "instruction", "step_count", "next_waypoint", "off_route_distance_m",
                        "distance_to_destination_m") if nav[key] is not None}
                    clean["navigation"].update(phase="approaching_route",
                                               entry_distance_m=distance, entry_bearing_deg=bearing)
            elif (nav["remaining_distance_m"] is not None and nav["step_index"] is not None
                    and nav["step_count"] is not None and nav["step_index"] < nav["step_count"]):
                index = navigation.get("next_step_index")
                if (type(index) is int and index == nav["step_index"] + 1 and index < nav["step_count"]):
                    nav["next_step_index"] = index
                    nav["next_step_instruction"] = _text(navigation.get("next_step_instruction"), 500)
                    bearing = _number(navigation.get("next_step_bearing_deg"))
                    if bearing is not None and bearing < 360:
                        nav["next_step_bearing_deg"] = bearing
                clean["navigation"] = nav
        record["payload"] = clean
    except (ValueError, TypeError, OverflowError):
        record["error"] = "Invalid phone navigation message"
    return record


def navigation_observation(record, topic, freshness_ms=5000.0):
    result = {"ok": False, "available": record is not None, "sensor": "phone_navigation", "topic": topic,
              "fresh": False, "navigable": False, "state": "unavailable", "age_ms": None,
              "freshness_limit_ms": freshness_ms, "navigation": None}
    if record is None:
        result["error"] = "No phone navigation message received"
        return result
    delta_ms = max(0.0, (time.monotonic_ns() - record["receive_time_ns"]) / 1e6)
    if "coarse_location" in record:
        coarse_delta = max(0.0, (time.monotonic_ns() - record.get("coarse_receive_time_ns", record["receive_time_ns"])) / 1e9)
        result["coarse_location"] = coarse_location.age_snapshot(record["coarse_location"], coarse_delta)
    payload = record.get("payload")
    if not isinstance(payload, dict):
        result.update(error=record.get("error", "Invalid phone navigation message"), age_ms=delta_ms)
        return result
    result.update(payload)
    if "compass" in payload:
        result["compass"] = _body_compass(payload["compass"], delta_ms / 1000.0)
    result.update(sensor="phone_navigation", topic=topic, available=True, age_ms=delta_ms,
                  freshness_limit_ms=freshness_ms)
    for key in ["snapshot_age_seconds", "effective_location_age_seconds"]:
        initial = payload.get(key)
        result[key] = None if initial is None else initial + delta_ms / 1000.0
    ages = [result[key] for key in ["snapshot_age_seconds", "effective_location_age_seconds"]]
    mapped = payload.get("map_location")
    map_age = None if mapped is None else mapped.get("age_ms")
    result["effective_map_location_age_seconds"] = (None if map_age is None or result["snapshot_age_seconds"] is None
                                                    else map_age / 1000.0 + result["snapshot_age_seconds"])
    ages.append(result["effective_map_location_age_seconds"])
    result["fresh"] = payload["fresh"] and delta_ms <= freshness_ms and all(age is not None and age * 1000 <= freshness_ms for age in ages)
    location = payload.get("location")
    positions_valid = (location is not None and not location.get("is_mock")
                       and payload.get("map_location") is not None and payload.get("destination") is not None)
    result["ok"] = (payload["ok"] and result["fresh"] and positions_valid and payload.get("navigation") is not None
                    and (payload["state"] == "arrived" or payload["state"] == "navigating" and payload["navigable"]))
    result["navigable"] = bool(result["ok"] and payload["state"] == "navigating" and payload["navigable"])
    if not result["ok"]:
        result["navigation"] = None
        result["error"] = ("Phone navigation is stale" if payload["state"] in {"navigating", "arrived"} and not result["fresh"]
                           else "Phone navigation is not ready: " + payload["state"])
    return result


def _spoken_route_step(navigation):
    step = {key: navigation[key] for key in (
        "instruction", "road", "action", "assistant_action", "distance_to_next_turn_m",
        "remaining_distance_m", "remaining_duration_s", "step_count",
    ) if navigation.get(key) not in (None, "")}
    if navigation.get("step_index") is not None:
        step["step_number"] = int(navigation["step_index"]) + 1
    return step


def _route_entry(navigation, compass):
    entry = {key: navigation[key] for key in
             ("instruction", "entry_distance_m", "entry_bearing_deg", "step_count") if key in navigation}
    if compass and compass["reference"] == "true_north" and compass["age_seconds"] <= 3:
        delta = (entry["entry_bearing_deg"] - compass["heading_deg"] + 180) % 360 - 180
        entry["entry_body_bearing_deg"] = round(delta, 2)  # Clockwise from body forward.
    return entry


def map_fix_diagnostics(snapshot):
    """Report the phone fix paired with the plotted GCJ-02 position, including its age."""
    mapped = snapshot.get("map_location")
    if not mapped:
        return None
    return {**mapped, "age_s": snapshot.get("effective_map_location_age_seconds")}


def spoken_walking_guidance(observation):
    """Describe the current phone state and explicitly date any previous route step."""
    if not observation or not observation.get("available") or observation.get("state") not in STATES:
        return {"ok": False, "state": "unavailable", "reason": "phone_navigation_unavailable"}
    age = observation.get("age_ms")
    phone_age = observation.get("snapshot_age_seconds")
    limit = observation["freshness_limit_ms"]
    if age is None or age > limit or (phone_age is not None and phone_age * 1000 > limit):
        return {"ok": False, "state": "unavailable", "reason": "stale_snapshot"}

    state = observation["state"]
    status = observation.get("status") or state
    result = {"ok": True, "state": state, "status": status, "guidance_available": False}
    compass = observation.get("compass")
    if compass and compass["age_seconds"] <= 3:
        result["compass"] = compass
    destination = observation.get("destination") or {}
    if destination.get("name"):
        result["destination"] = destination["name"]
    if observation.get("error_code"):
        result["error_code"] = observation["error_code"]
    if state == "planning" and observation.get("error_code") == "confirming_reroute":
        result["status_detail"] = "手机正在用新定位核对候选路线，尚未切换，当前没有可确认的步行指引。"
        return result
    if observation.get("error_code") == "checking_deviation":
        result["status_detail"] = "定位与已确认路段不一致，正在等待新的定位核对。"
        return result
    if observation.get("error_code") == "guidance_held":
        result["status_detail"] = "定位出现波动，暂时沿用最近确认的路段。"
    if state == "off_route":
        detail = "手机高德报告已偏离规划路线"
        distance = _number(observation.get("off_route_distance_m"))
        if distance is not None:
            result["off_route_distance_m"] = distance
            detail += f"约 {distance:g} 米"
        if observation.get("off_route_reversed") is True:
            result["off_route_reversed"] = True
            detail += "，手机定位对应的路线进度已明显回退"
        result["status_detail"] = detail + "，正在等待重新规划，当前路段和下一步尚未确认。"
        return result
    if state in {"arrived", "navigating"} and not observation.get("ok"):
        result["status"] = status if status not in {"ok", state} else "guidance_unavailable"
        if state == "arrived":
            result["state"] = "unconfirmed_arrival"
    if observation.get("navigable") and observation.get("navigation"):
        navigation = observation["navigation"]
        if navigation.get("phase") == "approaching_route":
            result["phase"] = navigation["phase"]
            result["status_detail"] = "正在接入步行路线起点。方位和直线距离仅描述起点的位置，实际接入路径需根据现场判断。"
            result["route_entry"] = _route_entry(navigation, compass)
            return result
        step = _spoken_route_step(navigation)
        junction = _junction_instruction(navigation, compass)
        if junction:
            step["instruction"], details = junction
            step.update(details)
        elif step.get("instruction"):
            step["instruction"], _ = body_relative_instruction(step["instruction"], compass)
        result.update(guidance_available=True, guidance=step)
    elif state in {"waiting_location", "navigating"}:
        previous = observation.get("last_confirmed_guidance")
        if previous and previous.get("navigation"):
            result["last_confirmed_guidance"] = {
                "age_seconds": round(previous["age_seconds"], 1),
                **_spoken_route_step(previous["navigation"]),
            }
    return result


# In map directions the step length is measured from the beginning of the
# step. The phone's live remaining distance is the one relevant to this frame.
_STEP_LENGTH = r"(?:(?:大约|约)?\s*\d+(?:\.\d+)?\s*(?:公里|千米|米))"
_LEG_START = re.compile(r"\s*(?:出发[，,、]?\s*)?(?:步行|行走|行进|前进|直行|出发|走|行)\s*(?:" + _STEP_LENGTH + r")?")
_WALK_LENGTH = re.compile(r"(步行|行走|行进|前进|直行|走|行)\s*" + _STEP_LENGTH)


def _junction_instruction(nav, compass):
    """At a reported step end, describe the outgoing leg in the current body frame."""
    distance = nav.get("distance_to_next_turn_m")
    index, count = nav.get("step_index"), nav.get("step_count")
    if distance is None or distance > 0.5 or index is None or count is None:
        return None
    if index + 1 >= count:
        return "高德当前指引已到最后一段末端，请结合画面确认目的地位置。", {"phase": "final_step_end"}

    raw = nav.get("instruction", "")
    info = {"phase": "junction", "map_instruction": raw}
    action = nav.get("action") or ""
    if not action:
        match = _WALK_LENGTH.search(raw)
        tail = raw[match.end():].strip("，, 。") if match else ""
        action = re.sub(r"^(?:然后|后|在路口)", "", tail)
        if not action and re.fullmatch(r"(?:前方|在路口)?(?:左转|右转|掉头|直行)", raw):
            action = re.sub(r"^(?:前方|在路口)", "", raw)
    assistant_action = nav.get("assistant_action") or ""
    actions = "，".join(dict.fromkeys(a for a in (action, assistant_action) if a))
    if actions:
        info["junction_maneuver"] = actions
    next_index = nav.get("next_step_index")
    if next_index == index + 1:
        next_text = nav.get("next_step_instruction", "")
        bearing = nav.get("next_step_bearing_deg")
        if bearing is None:
            # Only a departure heading can define the outgoing leg; words after
            # an intervening crossing or maneuver may describe a later heading.
            match = _departure_match(next_text)
            if match and not re.search(r"后|再|穿过|经过|通过|到达", next_text[:match.start()]):
                bearing = _BEARINGS[match[1]]
        info.update(next_step_index=next_index, next_step_instruction=next_text)
        if bearing is not None:
            info.update(next_step_bearing_deg=bearing, bearing_basis="next_step_departure",
                        **_body_direction(bearing, compass))
            if info["body_relative"]:
                delta = info["turn_deg_clockwise"]
                if abs(delta) < 22.5:
                    instruction = "从当前路口向机身前方进入下一段。"
                elif abs(delta) >= 179.5:
                    instruction = "在当前路口掉头，进入下一段。"
                else:
                    side = "右" if delta > 0 else "左"
                    instruction = f"在当前路口向{side}转约{abs(delta):.0f}度，进入下一段。"
                notes = [a for a in dict.fromkeys((action, assistant_action)) if a and not re.fullmatch(
                    r"(?:向|稍向)?(?:左|右)(?:前方|后方)?转弯?|(?:向左|向右)?转弯|掉头|调头|直行", a)]
                if notes:
                    instruction += "高德路口提示：" + "，".join(notes) + "。"
                return instruction, info
    if actions:
        return f"在当前路口，按高德标注的“{actions}”进入下一段；转向以原路线进入路口的方向为基准。", info
    if info.get("next_step_instruction"):
        return f"当前路段已到路口，请结合画面确认入口。下一段高德原文：“{info['next_step_instruction']}”。", info
    return "当前路段已到路口，请结合现场画面确认下一段入口。", info


def _bound_step_text(text, direction, remaining):
    distance = "" if remaining is None else f"{remaining:.0f}米"
    if direction.get("body_relative"):
        raw = direction["map_instruction"]
        heading = _WALK_HEADING.search(raw)
        motion = _LEG_START.match(raw, heading.end())
        lead = raw[:heading.start()]
        delta = direction["turn_deg_clockwise"]
        if abs(delta) < 22.5:
            turn = ""
        elif abs(delta) == 180:
            turn = "掉头，再"
        else:
            side = "右" if delta > 0 else "左"
            turn = f"向{side}转约{abs(delta):.0f}度，再"
        # Put the first maneuver before the road, while preserving all road
        # names and instructions that follow the end of the current leg.
        tail = raw[motion.end():].lstrip()
        if re.match(r"(左转|右转|掉头)", tail):
            tail = "，在路口" + tail
        return (turn + lead + "向前步行" + distance + tail).rstrip("。") + "。"

    if _WALK_LENGTH.search(text):
        return _WALK_LENGTH.sub(lambda m: m[1] + distance, text, count=1)
    if remaining is not None:
        return text + f"（距本路段终点约 {remaining:.0f} 米）"
    return text


def instruction_with_amap(task, enabled, read_navigation, target_request_id=None, *, include_task=True):
    """For a bound route, include the overall goal only on its first inference."""
    guidance = {"enabled": enabled, "applied": False, "state": "disabled"}
    if not enabled:
        return task, guidance
    guidance["state"] = "unavailable"
    if read_navigation is None:
        return task, guidance
    try:
        snapshot = read_navigation()
    except Exception:
        # Callers can keep visual navigation running or wait for a required map route.
        guidance["state"] = "read_error"
        return task, guidance
    if not isinstance(snapshot, dict) or not snapshot:
        return task, guidance
    state = snapshot.get("state", "unavailable")
    guidance["state"] = state
    # Kept in the local navigation journal. The model receives the instruction text only.
    for key, value in (("phone_seq", snapshot.get("seq")), ("route_version", snapshot.get("route_version")),
                       ("map_fix", map_fix_diagnostics(snapshot))):
        if value is not None:
            guidance[key] = value
    if snapshot.get("error_code"):
        guidance["phone_status"] = snapshot["error_code"]
    if target_request_id and snapshot.get("target_request_id") != target_request_id:
        guidance["state"] = "target_mismatch"
        return task, guidance
    if state == "arrived" and target_request_id:
        if snapshot.get("fresh") is True and snapshot.get("ok") is True:
            guidance["arrival_confirmed"] = True
        else:
            guidance["state"] = "unconfirmed_arrival"
        return task, guidance
    if not snapshot.get("navigable"):
        if state == "navigating" and not snapshot.get("fresh"):
            guidance["state"] = "stale"
        return task, guidance
    nav = snapshot["navigation"]
    task_suffix = "\n总任务：" + task if include_task or not target_request_id else ""
    if nav.get("phase") == "approaching_route":
        entry = _route_entry(nav, snapshot.get("compass"))
        guidance.update(phase=nav["phase"], source=snapshot["source"], **entry)
        angle = entry.get("entry_body_bearing_deg")
        if angle is None and target_request_id:
            guidance["state"] = "waiting_heading"
            return task, guidance
        text = "接入步行路线起点。手机指引：" + entry["instruction"]
        if angle is not None:
            text += f" 起点相对机身正前方的方位为 {angle:g}°（右为正，左为负）。"
        text += " 方位和直线距离仅用于定位起点，请根据画面选择可通行的接入路径。"
        guidance["applied"] = True
        return text + task_suffix, guidance
    text = nav["instruction"].strip() or "，".join(
        action.strip() for action in (nav["action"], nav["assistant_action"]) if action.strip())
    junction = _junction_instruction(nav, snapshot.get("compass"))
    if junction:
        text, direction = junction
    elif text:
        text, direction = body_relative_instruction(text, snapshot.get("compass"))
    else:
        guidance["state"] = "missing_step_text"
        return task, guidance
    guidance.update(direction)
    if target_request_id and direction.get("body_relative") is False:
        guidance["state"] = "waiting_heading"
        return task, guidance
    distance = nav["distance_to_next_turn_m"]
    if target_request_id:
        instruction = (text if junction else _bound_step_text(text, direction, distance)) + task_suffix
    else:
        instruction = task + "\n高德步行导航当前路段：" + text
        if distance is not None and not junction:
            instruction += "（距本路段终点约 %.0f 米）" % distance
    guidance.update(applied=True, source=snapshot["source"], step_index=int(nav["step_index"]))
    if nav.get("step_count") is not None:
        guidance["step_count"] = int(nav["step_count"])
    for key in ("remaining_distance_m", "distance_to_next_turn_m"):
        if nav.get(key) is not None:
            guidance[key] = nav[key]
    location_age = snapshot.get("effective_location_age_seconds")
    if location_age is not None:
        guidance["location_age_s"] = round(location_age, 3)
    return instruction, guidance
