"""Associate annotated camera frames and independent panel responses with actual arm receipts."""
import math
import time
import uuid

from .panel_response import panel_displacement, read_panel_switch


def _point_in_image(point, frame):
    if not (len(point) == 2 and all(isinstance(x, (int, float)) and math.isfinite(x) for x in point)
            and 0 <= point[0] < frame["jpeg_width"] and 0 <= point[1] < frame["jpeg_height"]):
        raise ValueError("pixel_outside_returned_image")
    return point


def _key_in_image(args, frame):
    center = _point_in_image(args["key_center_px"], frame)
    x, y = center
    if args["key_radius_px"] > min(x, frame["jpeg_width"] - 1 - x, y, frame["jpeg_height"] - 1 - y):
        raise ValueError("use_the_visible_button_inscribed_radius")
    return center


def _motion(runtime, request_id, after_ns, frame_ns):
    record = runtime.records.get(request_id, {})
    receipt = record.get("receipt", {})
    issued, finished = record.get("issued_at_ns", 0), record.get("finished_at_ns", 0)
    if (record.get("owner") != runtime.owner or record.get("backend") != "arm"
            or not receipt.get("accepted") or not receipt.get("trajectory_completed")
            or not after_ns < issued <= finished <= frame_ns):
        raise ValueError("use_completed_arm_move_and_an_image_captured_after_completion")
    if any(r.get("issued_at_ns", 0) > issued and r.get("backend") in ("arm", "arm_step")
           for r in list(runtime.records.values())):
        raise ValueError("arm_moved_since_evidence")
    return receipt


def _response(baseline, current, tracking):
    if tracking is None:
        return {"available": False, "reason": "no_panel_mark_selected"}
    try:
        return {"available": True, **panel_displacement(baseline, current, tracking)}
    except (ValueError, KeyError, OSError) as exc:
        return {"available": False, "reason": str(exc)}


def _switch_edge(first, second, pressed):
    return (first.get("available") is True and second.get("available") is True
            and (first["device"], first["key_code"]) == (second["device"], second["key_code"])
            and first["pressed"] is not pressed and second["pressed"] is pressed)


def _exposure(frame):
    lo, hi = frame.get("exposure_earliest_ns"), frame.get("exposure_latest_ns")
    if type(lo) is int and type(hi) is int and 0 < lo <= hi <= frame["stamp_ns"]:
        return lo, hi
    return None


def sample_switch(label, frame, reader=None):
    saved = frame.get("panel_switch") or {}
    if saved.get("target_label") == label:
        return saved
    switch = (reader or read_panel_switch)(label)
    if switch.get("available"):
        taken = time.time_ns()
        if not 0 <= taken - frame["stamp_ns"] <= 3_000_000_000:
            return {"available": False, "target_label": label, "reason": "switch_sample_not_synchronized_with_image"}
        return {**switch, "target_label": label, "sample_ns": taken}
    return {**switch, "target_label": label}


def check_press(runtime, args, switch_reader=None):
    switch_reader = switch_reader or read_panel_switch
    phase = args["phase"]
    frame = runtime.point_frames.get(args["image_id"])
    now = time.time_ns()
    if not frame or not 0 <= now - frame["stamp_ns"] <= 30_000_000_000:
        raise ValueError("observe_a_fresh_camera_image_and_use_its_image_id")
    if phase == "before":
        key = _key_in_image(args, frame)
        track = args.get("tracking")
        if track:
            for p in [track["mark_px"], *track["references_px"]]:
                _point_in_image(p, frame)
            if math.dist(key, track["mark_px"]) > 6 * args["key_radius_px"]:
                raise ValueError("use_a_visible_panel_mark_near_the_target")
        label = args["target_label"]
        token = uuid.uuid4().hex
        while len(runtime.press_attempts) >= 24:
            del runtime.press_attempts[next(iter(runtime.press_attempts))]
        switch = sample_switch(label, frame, switch_reader)
        runtime.press_attempts[token] = {
            "owner": runtime.owner, "label": label, "image_id": args["image_id"], "stamp_ns": frame["stamp_ns"],
            "started": time.time_ns(), "source": frame["source"], "size": (frame["jpeg_width"], frame["jpeg_height"]),
            "map_session": (frame.get("robot_pose") or {}).get("map_session_id"),
            "exposure": _exposure(frame),
            "switch": switch, "tracking": track, "radius": args["key_radius_px"],
        }
        return {"ok": True, "phase": phase, "target_label": label, "attempt_id": token,
                "switch": switch, "tracking_requested": bool(track), "contact_confirmed": None,
                "image_timing_verified": _exposure(frame) is not None}
    attempt = runtime.press_attempts.get(args["attempt_id"])
    if (not attempt or attempt["owner"] != runtime.owner or now - attempt["started"] > 300_000_000_000):
        raise ValueError("press_attempt_expired_start_new_baseline")
    baseline = runtime.point_frames.get(attempt["image_id"])
    if frame["source"] != attempt["source"] or (frame["jpeg_width"], frame["jpeg_height"]) != attempt["size"]:
        raise ValueError("use_same_camera_source_and_resolution_as_baseline")
    if attempt["map_session"] != (frame.get("robot_pose") or {}).get("map_session_id"):
        raise ValueError("camera_pose_session_changed_retake_baseline")
    previous = attempt.get("press") if phase == "after" else None
    if phase == "after" and not previous:
        raise ValueError("press_frame_required_before_withdrawal")
    after_ns = previous["stamp_ns"] if previous else attempt["started"]
    receipt = _motion(runtime, args["arm_request_id"], after_ns, frame["stamp_ns"])
    record = runtime.records[args["arm_request_id"]]
    exposure = _exposure(frame)
    if exposure and exposure[0] < record["finished_at_ns"]:
        raise ValueError("exposure_may_precede_arm_completion_observe_again")
    image_timing_verified = bool(attempt["exposure"] and exposure)
    if previous:
        if previous["side"] != receipt["side"]:
            raise ValueError("withdraw_with_the_same_arm")
        if (not previous["reached"] or not receipt.get("reached")
                or math.dist(previous["reached"], receipt["reached"]) < .002):
            raise ValueError("withdrawal_displacement_unconfirmed")
    label = attempt["label"]
    switch = sample_switch(label, frame, switch_reader)
    if not baseline:
        response = {"available": False, "reason": "baseline_image_evicted"}
    else:
        response = _response(baseline, frame, attempt["tracking"])
    # Optical tracking may run while another tool starts an arm/base command.
    _motion(runtime, args["arm_request_id"], after_ns, frame["stamp_ns"])
    result = {"ok": True, "phase": phase, "attempt_id": args["attempt_id"], "target_label": label,
              "image_id": args["image_id"], "arm_request_id": args["arm_request_id"],
              "switch": switch, "panel_tracking": response, "contact_confirmed": None,
              "switch_activated": None, "image_timing_verified": image_timing_verified}
    if phase == "press":
        center = _key_in_image(args, frame)
        tip = _point_in_image(args["tip_px"], frame)
        distance = math.dist(center, tip)
        aligned = distance <= args["key_radius_px"]
        # Reject wildly inconsistent scales, e.g. accidentally using full-image dimensions as the button radius.
        if not .65 <= args["key_radius_px"] / attempt["radius"] <= 1.5:
            raise ValueError("button_scale_changed_retake_baseline")
        result.update(aligned_in_image=aligned, tip_offset_px=[tip[i] - center[i] for i in range(2)],
                      offset_in_key_radii=distance / args["key_radius_px"])
        edge = _switch_edge(attempt["switch"], switch, True)
        result["evidence"] = "aligned_in_image" if aligned else "tip_off_target"
        if edge:
            result.update(switch_activated=True, evidence="target_switch_activated_alignment_unverified")
            if aligned and image_timing_verified:
                result.update(evidence="target_switch_activated", contact_confirmed=True)
        attempt["press"] = dict(result, stamp_ns=frame["stamp_ns"], side=receipt["side"],
                                reached=receipt.get("reached"))
        return result
    result.update(aligned_in_press_image=previous["aligned_in_image"], evidence=previous["evidence"],
                  contact_confirmed=previous["contact_confirmed"], switch_activated=previous["switch_activated"])
    if previous["switch_activated"]:
        result["switch_release_observed"] = _switch_edge(previous["switch"], switch, False)
    pressed_tracking = previous["panel_tracking"]
    if (previous["aligned_in_image"] and response["available"] and pressed_tracking["available"]
            and previous["image_timing_verified"] and image_timing_verified):
        press_px = math.hypot(*pressed_tracking["residual_px"])
        after_px = math.hypot(*response["residual_px"])
        noise = max(1., response["reference_error_px"], pressed_tracking["reference_error_px"])
        rebound = press_px >= 4*noise and after_px <= 1.5*noise and after_px <= .3*press_px
        result["reversible_panel_motion"] = rebound
        if rebound and not result["contact_confirmed"]:
            result["evidence"] = "aligned_with_reversible_panel_motion"
    return result
