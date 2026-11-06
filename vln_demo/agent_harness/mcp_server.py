from __future__ import annotations
import asyncio
import base64
import io
import json
import math
import os
import subprocess
import sys
import uuid
from pathlib import Path
import zmq
import numpy as np
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import CallToolResult, ImageContent, ListToolsResult, TextContent, Tool
from .config import Settings
from .d435 import D435Subscriber
from .navigation import list_phone_cycles, read_phone_history
from . import coarse_location
from .pocket3_control import validate_control_request
from .pocket3_observation import Pocket3Observer
from .phone_reader import PhoneContextReader
from .phone_navigation_target import PhoneNavigationTargetWriter

cfg = Settings()
BRIDGE_ENDPOINT = os.getenv("VLN_SENSOR_BRIDGE_ENDPOINT", "ipc:///tmp/vln_sensor_bridge.sock")
d435: D435Subscriber | None = None
camera_owner: str | None = None
camera_start_error: str | None = None
phone_context_reader = PhoneContextReader()
phone_navigation_target_writer = PhoneNavigationTargetWriter()
pocket3_observer = Pocket3Observer()


def _camera_control_paths() -> tuple[Path, Path]:
    deploy_root = Path(os.getenv("HIKING_DEPLOY_ROOT", "/home/unitree/pihai/hiking_deploy_g1"))
    control = Path(os.getenv("D435_CAMERA_CONTROL", str(deploy_root.parent / "g1_sensor_recorder" / "camera_control.py")))
    config = Path(os.getenv("D435_DEPLOY_CONFIG", str(deploy_root / "instinct_onboard" / "configs" / "g1_four_policies.yaml")))
    return control, config


def _camera_control_python() -> str:
    configured = os.getenv("D435_CAMERA_CONTROL_PYTHON") or os.getenv("HIKING_ROS_PYTHON")
    if configured:
        return configured
    deploy_root = Path(os.getenv("HIKING_DEPLOY_ROOT", "/home/unitree/pihai/hiking_deploy_g1"))
    deploy_python = deploy_root / ".venv" / "bin" / "python"
    return str(deploy_python) if deploy_python.is_file() else sys.executable


def _camera_acquire() -> str | None:
    # Observation should attach to an existing publisher by default. Starting or
    # taking ownership of the physical camera can conflict with video_hub_pc4
    # and the robot deployment process; opt into lifecycle management explicitly.
    auto_acquire = os.getenv("D435_AUTO_ACQUIRE", "0").strip().lower() not in {"0", "false", "no", "off"}
    if not auto_acquire:
        return None
    control, deploy_config = _camera_control_paths()
    if not control.is_file():
        raise RuntimeError(f"D435 camera control script not found: {control}; set D435_AUTO_ACQUIRE=0 only if the stream is already running")
    if not deploy_config.is_file():
        raise RuntimeError(f"D435 deployment config not found: {deploy_config}")
    owner = f"vln_mcp:{os.getpid()}"
    command = [_camera_control_python(), str(control), "acquire", "--owner", owner, "--pid", str(os.getpid()), "--config", str(deploy_config)]
    result = subprocess.run(command, capture_output=True, text=True, timeout=30)
    if result.returncode != 0:
        details = (result.stderr or result.stdout).strip()
        raise RuntimeError(f"D435 camera acquire failed: {details or result.returncode}")
    return owner


def _camera_release(owner: str | None) -> None:
    if not owner:
        return
    control, _ = _camera_control_paths()
    if not control.is_file():
        return
    command = [_camera_control_python(), str(control), "release", "--owner", owner]
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=35)
        if result.returncode != 0:
            details = (result.stderr or result.stdout).strip()
            print(f"D435 camera release failed: {details or result.returncode}", file=sys.stderr)
    except Exception as exc:
        print(f"D435 camera release failed: {exc}", file=sys.stderr)


def _bridge_request(command: str, timeout_ms: int = 400) -> dict:
    context = zmq.Context.instance()
    sock = context.socket(zmq.REQ)
    sock.setsockopt(zmq.LINGER, 0)
    sock.setsockopt(zmq.SNDTIMEO, 250)
    sock.setsockopt(zmq.RCVTIMEO, timeout_ms)
    sock.connect(BRIDGE_ENDPOINT)
    try:
        sock.send_string(command)
        return json.loads(sock.recv_string())
    except zmq.Again:
        return {"ok": False, "error": "ROS sensor bridge is not responding", "sensors": {}}
    finally:
        sock.close(0)


def _bridge_snapshot() -> dict:
    return _bridge_request("snapshot")


async def _pocket3_request(command, timeout_ms=1000):
    if not isinstance(command, str):
        command = json.dumps(command, separators=(",", ":"), allow_nan=False)
    return await asyncio.to_thread(_bridge_request, command, timeout_ms=timeout_ms)


async def _phone_context() -> dict:
    return await phone_context_reader.read(_bridge_request, BRIDGE_ENDPOINT, cfg)


def _fresh(record, threshold_ms: float) -> bool:
    return record is not None and float(record.get("age_ms", 1e9)) <= threshold_ms


async def list_tools(ctx, params) -> ListToolsResult:
    tools = [
        Tool(name="observe_d435", description="Read the latest D435 depth observation from the existing shared stream. Returns metric depth statistics in meters and a compact grayscale depth image (normally 85x48), not an RGB photograph. Preview: brighter is nearer, black is invalid, and valid distances at or beyond 5 meters are darkest. Missing or stale depth returns a status without an image.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_phone_navigation", description="Read optional live AMap walking-route guidance from the phone: route state, destination, next instruction/turn, next geographic waypoint, remaining route distance and estimated walking time, off-route distance and location quality. Check ok, fresh and navigable; missing key, missing/poor/stale GPS or unavailable route yields no usable guidance from this source. Continue using existing task information; do not diagnose errors or end the task for this alone. Raw phone location is WGS84; map location, destination and route waypoints are GCJ02 and must not be mixed. Walking ETA is an estimate for the map route, not a robot motion duration. Geographic bearing or a turn instruction is not robot heading. Use for outdoor global route context alongside local camera observations. This tool only reads information and never starts navigation or sends movement commands.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_phone_gps", description="Read the latest phone GPS NavSatFix from the ROS sensor bridge. Returns WGS84 latitude/longitude in degrees, altitude in meters when available, original header and timestamps, fix status, GNSS service mask/names, 3x3 position covariance and its type, and receive/fix ages. Check ok, has_fix and fresh: no fix, stale or invalid data returns null coordinates with an explicit status. Covariance type 0 means uncertainty is unknown, not zero. This message does not encode Android provider, satellite count, or robot heading. Use as an optional geographic reference; GPS absence does not prevent visual navigation.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_realsense_color", description="Read the latest RealSense RGB photograph. It shows nearby appearance, not a wide or far view, and it is a color image, not a depth map.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_phone_image", description="Read the latest phone color photograph. It is a wide-angle view that sees wider and farther than the RealSense. Use it for scene appearance, objects, and indoor/outdoor cues. This is a color image, not a depth map.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_phone_image_hd", description="Read the latest high-resolution phone color photograph from the separate HD stream. Preserves the source resolution by default (currently 1280x720), with more detail than observe_phone_image for inspecting small objects, text, and scene details. This is a color image, not a depth map. Returns availability and frame age alongside the image.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_pocket3_image", description="Read one latest DJI Pocket 3 low-resolution color photograph (640x360) from its 1 Hz ROS stream. Use for a compact scene overview. Choose this tool OR observe_pocket3_image_hd according to the task; each call returns only the selected stream, and neither tool reads the 30 Hz stream. Returns frame timestamps and freshness; missing or stale data returns status without an image. This is a color image, not a depth map or calibrated robot pose.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_pocket3_image_hd", description="Read one latest DJI Pocket 3 HD color photograph (1280x720) from its 1 Hz ROS stream, preserving source resolution by default. Use for text, small objects, and scene details. May be called directly without first fetching the low-resolution image; do not automatically request both Pocket tools. Returns frame timestamps and freshness; missing or stale data returns status without an image. This is a color image, not a depth map or calibrated robot pose.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_pocket3_state", description="Read current DJI Pocket 3 camera state and live writable ranges before controlling it: pan/tilt angles in degrees in the uncalibrated device reference, read-only roll, native zoom_raw value/range/step, and zoom_ratio using the user-confirmed mapping zoom_raw/100. Check ok/fresh and controls[control].writable. The ratio is derived from that mapping; it is not an independently measured optical calibration. This tool never changes the camera or robot.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
        Tool(name="observe_pocket3_at", description="Aim the independent Pocket 3 gimbal, then read post-aim color images. Specify BOTH absolute pan_deg and tilt_deg in the current device reference, the tool checks current writable ranges internally; an extra state query is optional when current angles are needed. This reference is not calibrated to robot left/right. resolution selects low (640x360), hd (1280x720), or both. The tool serializes camera controls, checks device angle readback, waits for new frames after settling, and returns requested/applied/reported positions with each image. Readback is not independent physical pose measurement. Unavailable state, invalid direction, timeout or no new image yields explicit status; a timed-out control may have applied, so read state before retrying. Do not call set_pocket3_control or step in parallel with this observation.", inputSchema={"type": "object", "properties": {"pan_deg": {"type": "number", "description": "Absolute horizontal angle in degrees from current device state ranges"}, "tilt_deg": {"type": "number", "description": "Absolute vertical angle in degrees from current device state ranges"}, "resolution": {"type": "string", "enum": ["low", "hd", "both"], "description": "low=640×360普通图，hd=1280×720高清图，both=同方向两张；两路均为1Hz。"}}, "required": ["pan_deg", "tilt_deg", "resolution"], "additionalProperties": False}),
        Tool(name="set_pocket3_control", description="Set one absolute DJI Pocket 3 camera control. Read observe_pocket3_state first for current values and allowed ranges: pan_deg and tilt_deg are degrees in the device reference; zoom_ratio is a multiplier (e.g. 2.5 for 2.5x) using the user-confirmed mapping zoom_raw/100; zoom_raw is the integer native value. Use the corresponding live range, not a fixed assumed range. Only the specified control changes; the camera driver quantizes to the native step and rejects out-of-range values. A successful write is acceptance, not confirmed physical arrival; read state and a new image afterward to verify. Timeout has an unknown outcome: do not blindly retry; read state first. This adjusts the camera only and does not move the robot chassis.", inputSchema={"type": "object", "properties": {"control": {"type": "string", "enum": ["pan_deg", "tilt_deg", "zoom_ratio", "zoom_raw"]}, "value": {"type": "number"}}, "required": ["control", "value"], "additionalProperties": False}),
        Tool(name="observe_phone_history", description="Read the wide-angle phone photograph saved for one earlier navigation cycle. Call it only when the current view needs comparison with a past view. The cycle argument is that cycle's number. A cycle that did not call observe_phone_image has no saved image.", inputSchema={"type": "object", "properties": {"cycle": {"type": "integer"}}, "required": ["cycle"], "additionalProperties": False}),
        Tool(name="sensor_health", description="Read source availability and age only when needed to select navigation information. Do not use for routine health checks or error diagnosis; this tool does not start or repair devices.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}),
    ]
    if os.getenv("VLN_POCKET3_DIRECTED_ONLY") == "1":
        tools = [tool for tool in tools if tool.name not in {"observe_pocket3_image", "observe_pocket3_image_hd"}]
    if cfg.phone_coarse_location_enabled:
        tools.append(Tool(name="observe_phone_coarse_location", description="Read independent approximate phone location as optional visual context, including WGS84 location, provider, reported accuracy and data age; when a matching fresh GCJ02 conversion and target are available, return robot-recomputed distance and geographic compass direction. Check ok/usable_for_visual_context; direction is null when the target is too close relative to position uncertainty. This is not precise indoor navigation, robot heading or robot-relative left/right, and never provides motor commands. Missing strict GPS/key/walking guidance does not by itself invalidate this separate context. Only reads the existing phone-navigation channel; never starts location, navigation or an app.", inputSchema={"type": "object", "properties": {}, "additionalProperties": False}))
    if cfg.phone_navigation_target_enabled:
        point_schema = {"type": "object", "properties": {
            "longitude": {"type": "number", "minimum": -180, "maximum": 180},
            "latitude": {"type": "number", "minimum": -90, "maximum": 90},
            "name": {"type": "string", "maxLength": 256}},
            "required": ["longitude", "latitude"], "additionalProperties": False}
        tools.append(Tool(name="set_phone_navigation_target", description="Submit a final destination and up to eight ordered waypoints to the phone navigation app. Coordinates must already be verified GCJ02 longitude/latitude; do not invent coordinates or pass WGS84 as GCJ02. By default start_navigation=false: replace the phone target in idle mode for visual/coarse context. Set true only to request phone GPS/walking navigation; acceptance does not mean GPS, route planning or arrival succeeded. Check accepted, receipt_received, confirmed and current_target_matches, then read observe_phone_navigation. Optional request_id enables bounded phone-side deduplication: reuse it only for exactly the same request. Timeout has an unknown outcome: inspect current target before retrying, never blindly resubmit with a new ID. This sets a phone navigation task and sends no robot motion command.", inputSchema={
            "type": "object", "properties": {"coordinate_system": {"type": "string", "enum": ["gcj02"]},
                "destination": point_schema, "waypoints": {"type": "array", "maxItems": 8, "items": point_schema},
                "start_navigation": {"type": "boolean", "default": False},
                "request_id": {"type": "string", "minLength": 1, "maxLength": 100, "pattern": "^[A-Za-z0-9_-]+$"}},
            "required": ["coordinate_system", "destination"], "additionalProperties": False}))
    if getattr(cfg, "motion_backend", "lidar") == "lidar":
        tools.append(Tool(
            name="observe_lidar",
            description=("Read map-frame pose, goal and progress while moving. include_image=true adds one "
                         "fused /esdf_map distance-field and /dynamic_obstacles projection picture as a position and obstacle reference. "
                         "The model-visible picture already includes a blue ROBOT marker from the same snapshot pose and, when yaw is valid, a map-heading arrow. "
                         "Uniform borders are automatically cropped without interpolation or resizing. geometry describes the current native model picture. "
                         "Use this frame's native u/v and token without secondary scaling or client display pixels; read current geometry for every frame. "
                         "It is a display overlay, not an obstacle, and covered cells are not free-space evidence. Missing or invalid poses are not guessed. "
                         "pose_stamp_ns remains independent of the map-layer timestamps; the archived model PNG preserves the same marked image bytes, with a separate full frame and transform. "
                         "Environmental and hardware factors can distort lidar scans or cause missed/false detections; "
                         "combine visual detail, lidar wide-field and long-range spatial information, and phone navigation to plan goals and intermediate points; prefer justified long-distance plans while respecting low-level avoidance and stops. "
                         "Phone images offer rich detail but a limited field of view; lidar covers wider and farther areas but may have substantial nearby noise under environmental or hardware constraints. "
                         "Goals may lie outside this picture: use justified absolute map x/y, never out-of-image pixels; image bounds are not goal bounds. "
                         "Lidar owns low-level path planning and avoidance; do not audit its path. Coordinates are map metres, "
                         "not GPS. Bright cells or missing obstacles do not prove traversability. The old grid view is temporarily unavailable. This read-only tool never stops the robot."),
            inputSchema={"type": "object", "properties": {
                "include_image": {"type": "boolean", "default": False,
                                  "description": "true 返回自适应ESDF与障碍融合图及当前图片geometry；false 仅读取状态。"},
                "view": {"type": "string", "enum": ["fused"], "default": "fused",
                         "description": "fused：ESDF灰度底图叠加橙红障碍、蓝色ROBOT及有效yaw朝向箭头。自动收紧纯色边缘，不插值缩放；geometry就是当前图片，用本帧原生u/v与token，不自行二次缩放。标记不是障碍，亮色或覆盖格不证明可通行；结合视觉细节、雷达远广信息和手机导航规划终点和中间点，依据充分尽量长距离规划。可以选点选在地图外，使用有依据的map x/y，不提交图外像素。位置与两层源时间戳独立保留，完整全图另归档。"}},
                "additionalProperties": False}))
    for tool in tools:
        if tool.name.startswith("observe_pocket3_") or tool.name == "set_pocket3_control":
            tool.description = ("TEMPORARILY DISABLED by the user: do not call until Pocket 3 is explicitly restored. "
                                + tool.description)
    return ListToolsResult(tools=tools)


def _phone_history_dir() -> Path | None:
    raw = os.getenv("VLN_PHONE_HISTORY_DIR", "").strip()
    return Path(raw) if raw else None


def _phone_history_result(arguments: dict) -> CallToolResult:
    directory = _phone_history_dir()
    if directory is None:
        return CallToolResult(content=[TextContent(type="text", text=json.dumps({"ok": False, "error": "phone_history_unconfigured"}))])
    try:
        cycle = int(arguments.get("cycle"))
    except (TypeError, ValueError):
        return CallToolResult(content=[TextContent(type="text", text=json.dumps({"ok": False, "error": "cycle_required", "saved_cycles": list_phone_cycles(directory)}))])
    payload = read_phone_history(directory, cycle)
    if payload is None:
        return CallToolResult(content=[TextContent(type="text", text=json.dumps({"ok": False, "error": "phone_history_missing", "cycle": cycle, "saved_cycles": list_phone_cycles(directory)}, separators=(",", ":")))])
    note = {"ok": True, "cycle": cycle, "sensor": "phone_image", "file": f"{cycle}.jpg"}
    return CallToolResult(content=[
        TextContent(type="text", text=json.dumps(note, separators=(",", ":"))),
        ImageContent(type="image", data=base64.b64encode(payload).decode("ascii"), mimeType="image/jpeg"),
    ])


def _depth_result() -> CallToolResult:
    frame = None if d435 is None else d435.latest()
    metadata = {"ok": False, "sensor": "d435", "freshness_limit_ms": 500.0}
    image = None
    if frame is None:
        metadata["error"] = camera_start_error or (None if d435 is None else d435.error) or "No depth frame received"
    else:
        metadata.update({key: value for key, value in frame.items() if key != "depth_grid_m"})
        if not _fresh(frame, 500.0):
            metadata["error"] = "depth frame is stale"
        else:
            from PIL import Image

            grid = np.asarray(frame["depth_grid_m"], dtype=np.float32).reshape(frame["grid_height"], frame["grid_width"])
            valid = np.isfinite(grid) & (grid > 0)
            if not valid.any():
                metadata["error"] = "depth frame has no valid pixels"
            else:
                distances = np.where(valid, np.clip(grid, 0, 5.0), 5.0)
                pixels = np.where(valid, 1 + np.rint(254 * (1 - distances / 5.0)), 0).astype(np.uint8)
                encoded = io.BytesIO()
                Image.fromarray(pixels).convert("RGB").save(encoded, format="PNG")
                image = base64.b64encode(encoded.getvalue()).decode("ascii")
                metadata.update(ok=True, depth_unit="m", preview_range_m=5.0,
                                preview_encoding="near=255, far>=5m=1, invalid=0")
    content = [TextContent(type="text", text=json.dumps(metadata, separators=(",", ":"), allow_nan=False))]
    if image is not None:
        content.append(ImageContent(type="image", data=image, mimeType="image/png"))
    return CallToolResult(content=content)


async def call_tool(ctx, params) -> CallToolResult:
    name = params.name
    arguments = params.arguments or {}
    if name == "observe_lidar":
        data = await asyncio.to_thread(_bridge_request, json.dumps({"op": "observe_lidar", **arguments}), 4000)
        image = data.pop("image_base64", None)
        content = [TextContent(type="text", text=json.dumps(data, ensure_ascii=False, allow_nan=False))]
        if data.get("ok") and image:
            content.append(ImageContent(type="image", data=image, mimeType="image/png"))
        return CallToolResult(content=content, isError=not bool(data.get("ok")))
    if os.getenv("VLN_POCKET3_DIRECTED_ONLY") == "1" and name in {"observe_pocket3_image", "observe_pocket3_image_hd"}:
        return CallToolResult(content=[TextContent(type="text", text=json.dumps({
            "ok": False, "error": "This session requires observe_pocket3_at with pan_deg, tilt_deg and resolution"}))], isError=True)
    if name == "observe_pocket3_at":
        try:
            timeout_ms = float(cfg.pocket3_control_timeout_ms)
            if not math.isfinite(timeout_ms) or not 0 < timeout_ms <= 10000:
                raise ValueError("POCKET3_CONTROL_TIMEOUT_MS must be finite and in (0, 10000]")
            tolerance = cfg.pocket3_angle_tolerance_deg
            if (isinstance(tolerance, bool) or not isinstance(tolerance, (int, float))
                    or not math.isfinite(tolerance) or tolerance <= 0):
                raise ValueError("POCKET3_ANGLE_TOLERANCE_DEG must be a positive finite number")
        except (TypeError, ValueError) as exc:
            return CallToolResult(content=[TextContent(type="text", text=json.dumps({
                "sensor": "pocket3_observation", "ok": False, "error": str(exc)}))], isError=True)
        metadata, frames = await pocket3_observer.observe(
            arguments, _pocket3_request, control_timeout_ms=min(10000, timeout_ms + 1000),
            angle_tolerance_deg=tolerance)
        metadata["image_stream_order"] = [stream for stream in ("low", "hd") if stream in frames]
        metadata["frames"] = metadata.get("images", {})
        content = [TextContent(type="text", text=json.dumps(metadata, separators=(",", ":"), allow_nan=False))]
        for stream in metadata["image_stream_order"]:
            frame = frames[stream]
            content.append(ImageContent(type="image", data=frame["jpeg_base64"], mimeType=frame.get("mime_type", "image/jpeg")))
        return CallToolResult(content=content, isError=not bool(metadata.get("ok")))
    if name == "set_phone_navigation_target":
        result = await phone_navigation_target_writer.send(arguments, cfg)
        await phone_context_reader.invalidate()
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(result, separators=(",", ":"), allow_nan=False))])
    if name == "observe_d435":
        return _depth_result()
    if name == "observe_pocket3_state":
        frame = {"sensor": "pocket3_state", "topic": cfg.pocket3_state_topic,
                 "available": False, "connected": False, "valid": False, "fresh": False,
                 "ok": False, **_bridge_request("pocket3_state", timeout_ms=1000)}
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(frame, separators=(",", ":"), allow_nan=False))])
    if name == "set_pocket3_control":
        try:
            if not isinstance(arguments, dict) or set(arguments) - {"control", "value"}:
                raise ValueError("Only control and value are accepted")
            command = validate_control_request(arguments)
            timeout_ms = float(cfg.pocket3_control_timeout_ms)
            if not math.isfinite(timeout_ms) or not 0 < timeout_ms <= 10000:
                raise ValueError("POCKET3_CONTROL_TIMEOUT_MS must be finite and in (0, 10000]")
        except (ValueError, TypeError) as exc:
            frame = {"ok": False, "success": False, "error": str(exc),
                     "outcome": "rejected", "may_have_applied": False}
            return CallToolResult(content=[TextContent(type="text", text=json.dumps(frame, separators=(",", ":"), allow_nan=False))], isError=True)
        command.update(op="pocket3_control", request_id=uuid.uuid4().hex)
        async with pocket3_observer.lock:
            frame = await _pocket3_request(command, timeout_ms=int(timeout_ms) + 1000)
        if frame.get("error") == "ROS sensor bridge is not responding":
            frame = {**frame, "success": False, "control": command["control"],
                     "requested_value": command["value"], "request_id": command["request_id"],
                     "outcome": "unknown", "may_have_applied": True,
                     "physical_arrival_confirmed": False,
                     "message": "Control outcome is unknown; read camera state before issuing another command. Do not automatically retry."}
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(frame, separators=(",", ":"), allow_nan=False))])
    if name == "observe_phone_coarse_location":
        if not cfg.phone_coarse_location_enabled:
            frame = coarse_location.failure_snapshot("disabled", False)
        else:
            navigation = await _phone_context()
            frame = coarse_location.observation_from_navigation(navigation)
            for key in ("transport_source", "fallback_reason", "fallback_status"):
                if key in navigation:
                    frame[key] = navigation[key]
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(frame, separators=(",", ":"), allow_nan=False))])
    if name == "observe_phone_navigation":
        frame = await _phone_context()
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(frame, separators=(",", ":"), allow_nan=False))])
    if name == "observe_phone_gps":
        frame = {"sensor": "phone_gps", "topic": cfg.phone_gps_topic,
                 "available": False, "has_fix": False, "fresh": False,
                 "latitude": None, "longitude": None, "altitude": None,
                 **_bridge_request("phone_gps")}
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(frame, separators=(",", ":"), allow_nan=False))])
    if name == "observe_phone_history":
        return _phone_history_result(arguments)
    image_commands = {
        "observe_realsense_color": "realsense_color",
        "observe_phone_image": "phone_image",
        "observe_phone_image_hd": "phone_image_hd",
        "observe_pocket3_image": "pocket3_image",
        "observe_pocket3_image_hd": "pocket3_image_hd",
    }
    if name in image_commands:
        command = image_commands[name]
        if command in {"pocket3_image", "pocket3_image_hd"}:
            async with pocket3_observer.lock:
                frame = await _pocket3_request(command, timeout_ms=1500)
        else:
            frame = _bridge_request(command, timeout_ms=1500)
        if command in {"pocket3_image", "pocket3_image_hd"}:
            topic = cfg.pocket3_image_topic if command == "pocket3_image" else cfg.pocket3_image_hd_topic
            frame = {"sensor": command, "topic": topic, "available": False,
                     "fresh": False, "ok": False, **frame}
        image = frame.pop("jpeg_base64", None) if isinstance(frame, dict) else None
        mime = frame.pop("mime_type", "image/jpeg") if isinstance(frame, dict) else "image/jpeg"
        content = [TextContent(type="text", text=json.dumps(frame, separators=(",", ":"), allow_nan=False))]
        if frame.get("ok") and image:
            content.append(ImageContent(type="image", data=image, mimeType=mime))
        return CallToolResult(content=content)
    bridge = _bridge_snapshot()
    sensors = bridge.get("sensors", {})
    if name == "observe_livox":
        cloud, imu = sensors.get("livox_cloud"), sensors.get("livox_imu")
        result = {"ok": bool(bridge.get("ok")) and (_fresh(cloud, 500.0) or _fresh(imu, 500.0)),
                  "freshness_limit_ms": 500.0, "livox_cloud": cloud, "livox_imu": imu}
        if not bridge.get("ok"): result["error"] = bridge.get("error")
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(result, separators=(",", ":"), allow_nan=False))])
    if name == "sensor_health":
        depth = None if d435 is None else d435.latest()
        color = sensors.get("realsense_color")
        phone = sensors.get("phone_image")
        phone_hd = sensors.get("phone_image_hd")
        pocket3 = sensors.get("pocket3_image")
        pocket3_hd = sensors.get("pocket3_image_hd")
        pocket3_state = sensors.get("pocket3_state") or {}
        gps = sensors.get("phone_gps") or {}
        navigation = await _phone_context()
        result = {"d435": {"available": depth is not None, "age_ms": None if depth is None else depth["age_ms"], "fresh": _fresh(depth, 500.0)},
                  "realsense_color": {"available": color is not None and "error" not in color, "age_ms": None if color is None else color.get("age_ms"), "fresh": _fresh(color, 500.0) and (color is None or "error" not in color)},
                  "phone_image": {"available": phone is not None and "error" not in phone, "age_ms": None if phone is None else phone.get("age_ms"), "fresh": _fresh(phone, cfg.phone_image_freshness_ms) and (phone is None or "error" not in phone)},
                  "phone_image_hd": {"available": phone_hd is not None and "error" not in phone_hd, "age_ms": None if phone_hd is None else phone_hd.get("age_ms"), "fresh": _fresh(phone_hd, cfg.phone_image_hd_freshness_ms) and (phone_hd is None or "error" not in phone_hd)},
                  "pocket3_image": {"available": bool(pocket3 and pocket3.get("available")),
                                    "age_ms": None if pocket3 is None else pocket3.get("age_ms"),
                                    "fresh": bool(pocket3 and pocket3.get("fresh"))},
                  "pocket3_image_hd": {"available": bool(pocket3_hd and pocket3_hd.get("available")),
                                       "age_ms": None if pocket3_hd is None else pocket3_hd.get("age_ms"),
                                       "fresh": bool(pocket3_hd and pocket3_hd.get("fresh"))},
                  "pocket3_state": {"available": bool(pocket3_state.get("available")),
                                    "connected": bool(pocket3_state.get("connected")),
                                    "valid": bool(pocket3_state.get("valid")),
                                    "fresh": bool(pocket3_state.get("fresh")), "ok": bool(pocket3_state.get("ok")),
                                    "age_ms": pocket3_state.get("age_ms"), "error": pocket3_state.get("error")},
                  "phone_gps": {"available": bool(gps.get("available")), "has_fix": bool(gps.get("has_fix")),
                                "fresh": bool(gps.get("fresh")), "ok": bool(gps.get("ok")),
                                "age_ms": gps.get("age_ms"), "fix_age_ms": gps.get("fix_age_ms"), "error": gps.get("error")},
                  "ros_bridge": bridge.get("ok", False), "livox_cloud": _fresh(sensors.get("livox_cloud"), 500.0),
                  "phone_navigation": {"available": bool(navigation.get("available")), "state": navigation.get("state"),
                                       "ok": bool(navigation.get("ok")), "fresh": bool(navigation.get("fresh")),
                                       "navigable": bool(navigation.get("navigable")), "age_ms": navigation.get("age_ms"),
                                       "error": navigation.get("error"), "transport_source": navigation.get("transport_source"),
                                       "fallback_reason": navigation.get("fallback_reason")},
                  "livox_imu": _fresh(sensors.get("livox_imu"), 500.0),
                  "d435_error": None if d435 is None else camera_start_error or d435.error}
        if cfg.phone_coarse_location_enabled:
            coarse = coarse_location.observation_from_navigation(navigation)
            result["phone_coarse_location"] = {key: coarse.get(key) for key in (
                "ok", "available", "state", "status", "usable_for_visual_context", "effective_location_age_seconds")}
            result["phone_coarse_location"]["transport_source"] = navigation.get("transport_source")
        if not bridge.get("ok"): result["bridge_error"] = bridge.get("error")
        return CallToolResult(content=[TextContent(type="text", text=json.dumps(result, separators=(",", ":"), allow_nan=False))])
    return CallToolResult(content=[TextContent(type="text", text=json.dumps({"ok": False, "error": "unknown tool"}))], isError=True)


server = Server("vln-robot-sensors", on_list_tools=list_tools, on_call_tool=call_tool)


async def main():
    global d435, camera_owner, camera_start_error
    try:
        try:
            camera_owner = _camera_acquire()
        except Exception as exc:
            camera_start_error = str(exc)
            print(f"D435 acquire failed; continuing with sensor subscriptions: {exc}", file=sys.stderr, flush=True)
        d435 = D435Subscriber(cfg.d435_addr, cfg.d435_width, cfg.d435_height)
        async with stdio_server() as (read_stream, write_stream):
            await server.run(read_stream, write_stream, server.create_initialization_options())
    finally:
        if d435 is not None:
            d435.close()
        _camera_release(camera_owner)

if __name__ == "__main__":
    asyncio.run(main())
