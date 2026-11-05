"""Post-decision log visuals. Never acquire sensors or alter model inputs."""
from __future__ import annotations

import copy
import io
import math


MAP_FIELDS = ("map_session_id", "snapshot_id", "view", "views", "pose", "start",
              "active_goal", "pending_goal", "last_goal", "observation_stamp_ns",
              "pose_stamp_ns", "rendered_stamp_ns", "frame_id", "sensor", "source_stream", "source_tool")


def enrich_image_metadata(metadata, original):
    """Recover missing capture geometry from the same archived source only."""
    value = copy.deepcopy(metadata) if isinstance(metadata, dict) else {}
    if isinstance(original, dict):
        conflicts = {key: {"request": value[key], "archive": original[key]}
                     for key in ("map_session_id", "snapshot_id", "view")
                     if key in value and key in original and value[key] != original[key]}
        if conflicts:
            # Geometry belongs to the exact archived bytes; never splice an old
            # projection into a different session named by a request manifest.
            value = {key: child for key, child in value.items() if key not in MAP_FIELDS}
            value["capture_metadata_conflicts"] = conflicts
        for key in MAP_FIELDS:
            if key not in value and key in original:
                value[key] = copy.deepcopy(original[key])
    return value


def _is_map(metadata):
    return isinstance(metadata, dict) and (metadata.get("sensor") == "lidar_map" or any(
        str(metadata.get(key, "")).split(".")[-1] == "observe_lidar"
        for key in ("source_tool", "source_stream", "obtained_via")))


def _state(frame):
    events = (getattr(frame, "terminal", {}) or {}).get("navigation_events", [])
    for event in reversed(events):
        if event.get("kind") == "navigation_status" and isinstance(event.get("content"), dict):
            return event["content"]
    return {}


def _current_candidates(frame):
    for request in reversed(getattr(frame, "image_requests", []) or []):
        for image in reversed(request.get("images", [])):
            metadata = image.get("metadata", {})
            if _is_map(metadata) and image.get("image"):
                yield image["image"], metadata, {
                    "basemap_kind": "model_input", "image_id": image.get("image_id"),
                    "model_request": request.get("model_request"),
                    "basemap_note": "本轮模型实际使用过的雷达图；目标为决策后日志标注"}
    for call in reversed(getattr(frame, "batch_calls", []) or []):
        for image in reversed(getattr(call, "images", []) or []):
            if _is_map(image.metadata) and image.image:
                yield image.image, image.metadata, {
                    "basemap_kind": "tool_result", "image_id": image.metadata.get("image_id"),
                    "basemap_note": "本轮工具返回底图；是否实际入模请查请求页；目标为决策后日志标注"}


def _archive_candidates(store, cycle):
    if store is None or not hasattr(store, "recent_image_records"):
        return
    for row in store.recent_image_records(source="observe_lidar", max_cycle=cycle, limit=8):
        for image_id in reversed(row.get("image_ids", [])):
            metadata, payload = store.get_image(image_id)
            if _is_map(metadata):
                yield payload, metadata, {"basemap_kind": "archive", "image_id": image_id,
                    "original_cycle": row.get("cycle"),
                    "basemap_note": "日志使用此前归档底图；不表示本轮模型读取过它；目标为决策后日志标注"}


def _schematic(arguments, receipt, state):
    from PIL import Image, ImageDraw
    width, height = 960, 720
    pose = state.get("pose") if state.get("map_session_id") == receipt.get("map_session_id") else None
    if not isinstance(pose, dict) or not all(isinstance(pose.get(key), (int, float)) and
            math.isfinite(pose[key]) for key in ("x", "y")):
        pose = None
    points = [(arguments["x"], arguments["y"])]
    if pose:
        points.append((pose["x"], pose["y"]))
    xmin, xmax = min(x for x, _ in points)-2, max(x for x, _ in points)+2
    ymin, ymax = min(y for _, y in points)-2, max(y for _, y in points)+2
    scale = min(860/max(8, xmax-xmin), 540/max(8, ymax-ymin))
    cx, cy = (xmin+xmax)/2, (ymin+ymax)/2
    xmin, xmax, ymin, ymax = cx-430/scale, cx+430/scale, cy-270/scale, cy+270/scale
    image = Image.new("RGB", (width, height), (24, 28, 36))
    draw = ImageDraw.Draw(image)
    draw.rectangle((60, 65, 920, 605), fill=(58, 62, 70))
    draw.text((25, 20), "COORDINATE SCHEMATIC - NO RADAR OBSTACLE DATA", fill=(235, 235, 235))
    step = max(1, math.ceil(max(xmax-xmin, ymax-ymin)/12))
    for n in range(math.ceil(xmin/step), math.floor(xmax/step)+1):
        x = 60+(n*step-xmin)*scale
        draw.line((x, 65, x, 605), fill=(90, 96, 106))
        draw.text((x, 613), str(n*step), fill=(220, 220, 220))
    for n in range(math.ceil(ymin/step), math.floor(ymax/step)+1):
        y = 65+(ymax-n*step)*scale
        draw.line((60, y, 920, y), fill=(90, 96, 106))
        draw.text((10, y), str(n*step), fill=(220, 220, 220))
    bounds = dict(xmin=xmin, xmax=xmax, ymin=ymin, ymax=ymax, pixels_per_metre=scale,
                  x_right=True, y_up=True, plot_rect=[60, 65, 920, 605])
    metadata = dict(map_session_id=receipt.get("map_session_id"), frame_id="map", view="schematic",
                    views={"schematic": bounds}, pose=pose)
    output = io.BytesIO()
    image.save(output, format="PNG")
    return output.getvalue(), metadata


def prepare_goal_visual(frame, store=None):
    """Freeze originals while memory is open; defer raster work to trace thread."""
    terminal = getattr(frame, "terminal", {}) or {}
    arguments, receipt = terminal.get("arguments", {}), terminal.get("receipt", {})
    if terminal.get("kind") != "goal" or receipt.get("accepted") is not True:
        return None
    if not isinstance(arguments, dict) or not all(isinstance(arguments.get(k), (int, float)) and
            not isinstance(arguments[k], bool) and math.isfinite(arguments[k]) for k in ("x", "y")):
        return {"image": None, "error": "本轮目标坐标无效，无法绘制", "details": {}}
    details = dict(goal_id=receipt.get("goal_id"), x=arguments["x"], y=arguments["y"],
                   map_session_id=receipt.get("map_session_id"), accepted=True, reached=False,
                   accepted_stamp_ns=receipt.get("accepted_stamp_ns"),
                   note="日志中的模型目标标注，不是原始传感器观测；已接受不代表已执行或到达")
    calls = getattr(frame, "calls", []) or []
    submissions = [call for call in calls if str(getattr(call, "name", "")).endswith("set_lidar_goal")]
    if submissions:
        submitted = submissions[-1]
        if isinstance(getattr(submitted, "seconds", None), (int, float)):
            details["goal_submission_s"] = submitted.seconds
        request_number = getattr(submitted, "model_request", None)
        models = [call for call in calls if getattr(call, "kind", None) == "model" and
                  (request_number is None or getattr(call, "model_request", None) == request_number)]
        if models:
            model = models[-1]
            details["model_api_s"] = getattr(model, "seconds", None)
            if all(isinstance(v, (int, float)) for v in (getattr(submitted, "started_s", None),
                                                       getattr(model, "ended_s", None))):
                details["model_response_to_submit_s"] = max(0, submitted.started_s-model.ended_s)
    details["raw_record_ids"] = list(getattr(frame, "raw_record_ids", []) or [])
    candidates, errors = [], []
    def originals():
        yield from _current_candidates(frame)
        if candidates:
            return
        try:
            yield from _archive_candidates(store, getattr(frame, "cycle", None) or frame.index)
        except (AttributeError, OSError, KeyError, ValueError, TypeError) as exc:
            errors.append(type(exc).__name__)
    for payload, metadata, source in originals():
        view = metadata.get("view", "overview")
        views = metadata.get("views", {})
        if metadata.get("map_session_id") != receipt.get("map_session_id") or not isinstance(views, dict) or not isinstance(views.get(view), dict):
            continue
        identity = (source.get("image_id"), metadata.get("snapshot_id"), view)
        if any(identity == (old_source.get("image_id"), old_metadata.get("snapshot_id"), old_metadata.get("view", "overview"))
               for _, old_metadata, old_source in candidates):
            continue
        candidates.append((bytes(payload), copy.deepcopy(metadata), copy.deepcopy(source)))
        if len(candidates) >= 3:
            break  # Freeze a bounded set; all raster validation stays in the worker.
    return {"prepared": True, "arguments": copy.deepcopy(arguments), "receipt": copy.deepcopy(receipt),
            "state": copy.deepcopy(_state(frame)), "candidates": candidates, "details": details, "errors": errors}


def render_prepared_goal_visual(prepared, font=None):
    if prepared is None or not prepared.get("prepared"):
        return prepared
    arguments, receipt, details = prepared["arguments"], prepared["receipt"], prepared["details"]
    try:
        from .lidar_goal_trace import render_goal_overlay, GoalOverlayUnavailable
        errors = list(prepared.get("errors", []))
        for payload, metadata, source in prepared.get("candidates", []):
            try:
                image, overlay = render_goal_overlay(payload, metadata, arguments, receipt,
                    snapshot_active=metadata.get("active_goal"), font=font)
                merged = {**details, **overlay, **source}
                observed, accepted = merged.get("observation_stamp_ns"), merged.get("accepted_stamp_ns")
                if isinstance(observed, int) and isinstance(accepted, int):
                    merged["observation_to_accept_s"] = (accepted-observed)/1e9
                return {"image": image, "details": merged}
            except GoalOverlayUnavailable as exc:
                errors.append(str(exc))
        schematic_receipt = dict(receipt)
        if not isinstance(receipt.get("map_session_id"), str) or not receipt["map_session_id"]:
            schematic_receipt["map_session_id"] = "unknown-session-schematic"
        payload, metadata = _schematic(arguments, schematic_receipt, prepared.get("state", {}))
        image, overlay = render_goal_overlay(payload, metadata, arguments, schematic_receipt, font=font)
        overlay["map_session_id"] = receipt.get("map_session_id")
        return {"image": image, "details": {**details, **overlay,
                "basemap_kind": "schematic", "basemap_note": "坐标示意：没有可用雷达底图，不包含障碍信息",
                "map_errors": errors}}
    except Exception as exc:
        return {"image": None, "details": details, "error": type(exc).__name__+": "+str(exc)}


def build_goal_visual(frame, store=None, font=None):
    return render_prepared_goal_visual(prepare_goal_visual(frame, store), font)
