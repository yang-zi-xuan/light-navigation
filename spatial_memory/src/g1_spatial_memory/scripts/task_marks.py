"""Persistent task coordinates, frame queries and scan-driven surface anchors.

One TaskMarks instance is the sole writer of its JSON file. Public methods are
thread-safe; mutations validate the whole batch and publish through atomic file
replacement before updating memory. All vectors use metres in their named frame.
The service owns observation provenance: clients cannot submit historical pool
points through set() as though they were fresh scans.
"""
import copy
from functools import lru_cache
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time

import numpy as np
from scene_data import FEEDBACK_HOLD_S, MAP_POSE_HOLD_S

from body_kinematics import inverse, pose_json, quaternion, transform
from dfq_feedback import AXES, MAX_AGE_NS, PAIR_NS, FingerModel
from task_surface import SurfaceObservation
from task_tool_api import TRACKING_STEP, validate_value


def file_operation(operation):
    """Windows readers/antivirus can briefly hold a replaced JSON file open."""
    for delay in (0, .02, .05, .10):
        if delay:
            time.sleep(delay)
        try:
            return operation()
        except PermissionError:
            if delay == .10:
                raise


def vector(value, name="position_m"):
    a = np.asarray(value, dtype=float)
    if a.shape != (3,) or not np.isfinite(a).all() or np.max(abs(a)) > 1e6:
        raise ValueError("invalid " + name)
    return a


def unit(value):
    n = vector(value, "normal")
    length = np.linalg.norm(n)
    if length < 1e-9:
        raise ValueError("zero normal")
    return n / length


def label(value, name):
    if not isinstance(value, str) or not value.strip() or len(value) > 128 or any(ord(c) < 32 for c in value):
        raise ValueError("invalid " + name)
    return value


def session_id(value):
    text = str(value)
    if not text.isascii() or not text.isdecimal() or text != str(int(text)) or not 0 < int(text) < 2**64:
        raise ValueError("invalid session")
    return text


def rigid_fit(local, measured, previous):
    """Known correspondences only. Return a gated group pose and diagnostics."""
    def solve(a, b):
        ca, cb = a.mean(axis=0), b.mean(axis=0)
        centered = a - ca
        spread = np.linalg.eigvalsh(centered.T @ centered / len(a))
        if spread[1] < .000025:
            raise ValueError("rigid_correspondences_collinear")
        u, _, vt = np.linalg.svd(centered.T @ (b - cb))
        correction = np.diag([1., 1., np.linalg.det(vt.T @ u.T)])
        matrix = np.eye(4)
        matrix[:3, :3] = vt.T @ correction @ u.T
        matrix[:3, 3] = cb - matrix[:3, :3] @ ca
        return matrix
    if len(local) < 3:
        return None, dict(status="rigid_requires_three_correspondences")
    try:
        matrix = solve(local, measured)
        residual = np.linalg.norm(local @ matrix[:3, :3].T + matrix[:3, 3] - measured, axis=1)
        rms = float(np.sqrt(np.mean(residual ** 2)))
        if rms > .004 or residual.max() > .008:
            raise ValueError("rigid_correspondence_conflict")
        holdout = []
        if len(local) >= 4:
            for i in range(len(local)):
                use = np.arange(len(local)) != i
                alternate = solve(local[use], measured[use])
                holdout.append(float(np.linalg.norm(alternate[:3, :3] @ local[i] + alternate[:3, 3] - measured[i])))
            if max(holdout) > .010:
                raise ValueError("rigid_holdout_conflict")
        delta = matrix[:3, :3] @ previous[:3, :3].T
        angle = math.acos(float(np.clip((np.trace(delta) - 1) / 2, -1, 1)))
        before = local @ previous[:3, :3].T + previous[:3, 3]
        if np.max(np.linalg.norm(measured - before, axis=1)) > .5 or angle > math.pi / 3:
            raise ValueError("rigid_motion_gate")
        return matrix, dict(status="confirmed", correspondences=len(local), rms_m=rms,
                            holdout_max_m=max(holdout) if holdout else None,
                            validation="leave_one_out" if holdout else "minimal_three_point_no_holdout")
    except ValueError as error:
        return None, dict(status=str(error))


@lru_cache(maxsize=1)
def query_finger_model(checksum):
    scripts = Path(__file__).resolve()
    path = scripts.parents[1]/"config/g1_dfq_fingers.json"
    if not path.is_file():
        path = scripts.parents[2]/"share/g1_spatial_memory/config/g1_dfq_fingers.json"
    try:
        return FingerModel(path, checksum)
    except (OSError, ValueError) as error:
        raise ValueError("finger_model_unavailable_or_mismatched") from error


def current_palm_finger(frame, snapshot, side, retained):
    """Solve from this snapshot's measured palm and an independently dated encoder sample."""
    body = snapshot["body"]
    hand = body["hands"][side]
    raw = hand.get("positions_raw")
    if (side not in ("left", "right") or not hand.get("geometry_available")
            or not (hand.get("held") or hand.get("fresh"))
            or hand.get("source") not in ("dfq_fc03_1546", "dfq_broker_state")
            or tuple(hand.get("axis_order") or ()) != AXES or not isinstance(raw, (tuple, list))
            or len(raw) != 6 or any(type(value) is not int or not 0 <= value <= 1000 for value in raw)):
        raise ValueError("measured_hand_shape_unavailable")
    stamp, pose, current = int(hand["sample_ns"]), int(body["pose_ns"]), int(snapshot["pose_ns"])
    age, span = float(hand["age_ms"]), float(hand["read_span_ms"])
    if (stamp <= 0 or not 0 <= age <= FEEDBACK_HOLD_S * 1000 or not 0 <= span <= 250
            or max(pose, current) - stamp > FEEDBACK_HOLD_S * 1e9):
        raise ValueError("hand_shape_expired_or_unavailable")
    paired = abs(stamp - current) + span * 500_000 <= PAIR_NS
    reused = bool(hand.get("held") or not hand.get("fresh") or not paired or age * 1e6 > MAX_AGE_NS)
    if reused and stamp > pose:
        raise ValueError("future_hand_shape")
    palm_name = ("L_" if side == "left" else "R_") + "hand_base_link"
    palms = [row for row in body["links"] if row.get("name") == palm_name and not row.get("hand_side")]
    if len(palms) != 1:
        raise ValueError("current_palm_unavailable")
    model = query_finger_model(body["sources"]["urdf_sha256"])
    _, links = model.chain(side, raw, palms[0])
    link = next((row for row in links if row["name"] == frame[5:]), None)
    if link is None:
        raise ValueError("finger_not_in_verified_model")
    if reused and retained is not None:
        retained[frame] = dict(component="hand_shape", arm_fresh=True, hand_side=side,
                               hand_sample_ns=str(stamp), hand_age_ms=age, palm_link=palm_name)
    return transform(link["xyz"], link["quat_xyzw"])


def map_transform(frame, snapshot, retained=None):
    """Return T_map_frame using the same bounded snapshot for an entire query."""
    if not isinstance(frame, str) or not frame:
        raise ValueError("unsupported_frame")
    if frame in ("map", snapshot.get("frame")):
        return np.eye(4)
    if not snapshot.get("fresh") or snapshot.get("status") != "ok":
        raise ValueError("stale_map_pose")
    if frame in ("base", "g1_base_link"):
        base = snapshot.get("base") or {}
        return transform(base.get("position"), base.get("orientation"))
    if not isinstance(frame, str) or not frame.startswith("body/"):
        raise ValueError("unsupported_frame")
    body = snapshot.get("body") or {}
    if (body.get("held") or not body.get("fresh") or not body.get("overlay_allowed") or body.get("status") != "ok"
            or str(body.get("session")) != str(snapshot.get("session")) or body.get("frame") != snapshot.get("frame")):
        raise ValueError("body_unavailable")
    try:
        pose, joint, current = int(body["pose_ns"]), int(body["joint_ns"]), int(snapshot["pose_ns"])
        age = float(body["joint_age_ms"]) + 1000 * float(body.get("receipt_age_s", 0))
        age_limit_ms = 650 if snapshot.get("body_time_basis") == "scan_aligned" else 350
        if min(pose, joint, current) <= 0 or not math.isfinite(age) or not 0 <= age <= age_limit_ms:
            raise ValueError("stale_joint_sample")
        if max(abs(pose - current), abs(joint - pose), abs(joint - current)) > 100_000_000:
            raise ValueError("body_time_unaligned")
        links = [row for row in body["links"] if row.get("name") == frame[5:]]
        if len(links) != 1:
            raise ValueError("link_unavailable")
        link = links[0]
        side = link.get("hand_side")
        if side:
            if snapshot.get("body_time_basis") == "live_arm_held_shape":
                return current_palm_finger(frame, snapshot, side, retained)
            hand = body.get("hands", {}).get(side, {})
            span = float(hand["read_span_ms"]) * 1e6
            if (hand.get("held") or not hand.get("fresh") or not hand.get("geometry_available") or not 0 <= span <= 250_000_000
                    or abs(current - int(hand["sample_ns"])) + span / 2 > 130_000_000):
                raise ValueError("hand_time_unaligned")
        return transform(link["xyz"], link["quat_xyzw"])
    except (KeyError, TypeError, OverflowError) as error:
        raise ValueError("body_time_unavailable") from error


def read_transform(frame, snapshot, retained):
    """Use bridge-approved display geometry as remembered data only in default reads."""
    try:
        return map_transform(frame, snapshot, retained)
    except ValueError:
        if retained is None or not frame.startswith("body/") or snapshot.get("body_time_basis") != "live":
            raise
        body = snapshot.get("body") or {}
        if (not body.get("display_allowed") or not snapshot.get("session") or
                str(snapshot["session"]) == "0" or str(body.get("session")) != str(snapshot["session"]) or
                not snapshot.get("frame") or body.get("frame") != snapshot["frame"]):
            raise
        links = [row for row in body.get("links", []) if row.get("name") == frame[5:]]
        if len(links) != 1:
            raise
        link = links[0]
        side = link.get("hand_side")
        hand = (body.get("hands") or {}).get(side, {}) if side else {}
    try:
        pose, joint = int(body["pose_ns"]), int(body["joint_ns"])
        residence_ms = 1000 * float(body["receipt_age_s"])
        age = float(body["joint_age_ms"]) + residence_ms
        pose_age = float(body.get("pose_source_age_ms", 0.)) + residence_ms
        # held_joints explicitly combines a newer base pose with measured older
        # encoders. Preserve both times; it cannot satisfy a scan-aligned query.
        skew_limit_ns = FEEDBACK_HOLD_S * 1e9 if body.get("held") and body.get("status") == "held_joints" else 200_000_000
        if (min(pose, joint) <= 0 or abs(pose-joint) > skew_limit_ns or
                not 0 <= age <= FEEDBACK_HOLD_S*1000 or not 0 <= pose_age <= MAP_POSE_HOLD_S*1000):
            raise ValueError("retained_body_expired_or_unaligned")
        if not body.get("held"):
            # The bridge may still have a valid display overlay after the stricter
            # 350 ms age or 100 ms alignment gate failed. Label this output held.
            current = int(snapshot["pose_ns"])
            if (not body.get("fresh") or not body.get("overlay_allowed") or body.get("status") != "ok" or
                    not snapshot.get("fresh") or snapshot.get("status") != "ok" or current <= 0 or
                    abs(pose-current) > 200_000_000):
                raise ValueError("body_unavailable")
        evidence = dict(body_pose_ns=str(pose), pose_age_ms=round(pose_age, 2),
                        joint_ns=str(joint), joint_age_ms=round(age, 2),
                        pose_minus_joint_ms=round((pose-joint)*1e-6, 2))
        for field in ("feedback_epoch", "joint_tick"):
            if body.get(field) is not None:
                evidence[field] = body[field]
        for field in ("joint_topic", "joint_writer_gid"):
            source = body.get("sources", {}).get(field)
            if source:
                evidence[field] = source
        if side:
            stamp, hand_age = int(hand["sample_ns"]), float(hand["age_ms"])
            span_ms = float(hand["read_span_ms"])
            if (not hand.get("geometry_available") or not (hand.get("fresh") or hand.get("held")) or
                    stamp <= 0 or not 0 <= span_ms <= 250 or not 0 <= hand_age <= FEEDBACK_HOLD_S*1000 or
                    abs(stamp-pose) > FEEDBACK_HOLD_S*1e9):
                raise ValueError("retained_hand_expired_or_unavailable")
            evidence.update(hand_side=side, hand_sample_ns=str(stamp), hand_age_ms=round(hand_age, 2))
        matrix = transform(link["xyz"], link["quat_xyzw"])
    except (KeyError, TypeError, OverflowError) as error:
        raise ValueError("retained_body_time_unavailable") from error
    retained[frame] = evidence
    return matrix


def query_contact_point(spec, snapshot, output_matrix, frame_error, frame_observation, reference):
    """Express a link-local point in the output frame, using the same FK snapshot as the marks."""
    if not isinstance(spec, dict) or set(spec) not in ({"link", "offset_m"}, {"link", "site"}):
        raise ValueError("contact_point requires link and exactly one of offset_m or site")
    link = label(spec["link"], "contact_point.link")
    link = link[5:] if link.startswith("body/") else link
    if not link or "/" in link:
        raise ValueError("invalid contact_point.link")
    output = dict(link=link, status="unavailable", position_m=None)
    if "site" in spec:
        if spec["site"] != "model_tip" or link not in ("L_index_intermediate", "R_index_intermediate"):
            raise ValueError("model_tip requires L_index_intermediate or R_index_intermediate")
        output.update(site="model_tip", point_basis="model_fingertip", offset_m=None)
    else:
        offset = vector(spec["offset_m"], "contact_point.offset_m")
        output.update(offset_m=offset.tolist(), point_basis="link_offset" if np.any(offset) else "link_origin")
    if output_matrix is None:
        return dict(output, reason=frame_error)
    # Transform the offset as a point. Its axes turn with the selected link.
    retained = dict(reference) if reference is not None else None
    try:
        origin = read_transform("body/" + link, snapshot, retained)
        if "site" in spec:
            model = query_finger_model(snapshot["body"].get("sources", {}).get("urdf_sha256"))
            if link not in model.model_tip_m:
                raise ValueError("model_tip_geometry_unavailable")
            offset = vector(model.model_tip_m[link], "model_tip_m")
            output["offset_m"] = offset.tolist()
    except ValueError as error:
        return dict(output, reason=str(error))
    link_in_output = inverse(output_matrix) @ origin
    map_point = origin[:3, :3] @ offset + origin[:3, 3]
    point = output_matrix[:3, :3].T @ (map_point - output_matrix[:3, 3])
    observation = dict(frame_observation, held=bool(retained), fresh=not retained)
    if snapshot.get("body_time_basis") == "live_arm_held_shape":
        observation["arm_fresh"] = True
    if retained:
        observation["retained_links"] = retained
    body = snapshot["body"]
    for field in ("feedback_epoch", "joint_tick"):
        if body.get(field) is not None:
            observation[field] = body[field]
    row = next(row for row in body["links"] if row.get("name") == link)
    if row.get("hand_side"):
        side = row["hand_side"]
        hand = body["hands"][side]
        observation.update(hand_side=side, hand_sample_ns=hand["sample_ns"],
                           hand_read_span_ms=hand["read_span_ms"], hand_age_ms=hand.get("age_ms"))
        # Keep the shape and its FK basis with this sample. A later hand read
        # can refer to a different shape even if the wrist tick is unchanged.
        observation["hand_shape"] = {key: copy.deepcopy(hand[key]) for key in
                                     ("axis_order", "positions_raw", "source", "mapping") if key in hand}
        if snapshot.get("body_time_basis") == "live_arm_held_shape":
            observation.update(hand_shape_held="body/" + link in (retained or {}),
                               fk_basis="current_palm_measured_hand_shape")
        if "position_basis" in row:
            observation["position_basis"] = row["position_basis"]
    return dict(output, status="remembered" if retained else "observed", fresh=not retained,
                held=bool(retained), position_m=point.tolist(), map_position_m=map_point.tolist(),
                link_pose=pose_json(link_in_output), observation=observation)


def sonic_waypoint_palm(side, contact, snapshot):
    """Reproduce SonicPlanner::threePoint's pelvis-frame wrist site for these encoders."""
    wrist = side + "_wrist_yaw_link"
    hand = ("L_" if side == "left" else "R_") + "hand_base_link"
    observation = contact["observation"]
    # Finger links qualify only after current_palm_finger has resolved the
    # verified DFQ chain. The wrist roll/pitch and elbow are upstream of yaw.
    if contact["link"] not in (wrist, hand) and not (
            observation.get("hand_side") == side and observation.get("fk_basis") == "current_palm_measured_hand_shape"):
        raise ValueError("contact_not_on_selected_hand")
    pelvis = map_transform("body/pelvis", snapshot)
    palm = inverse(pelvis) @ map_transform("body/" + wrist, snapshot)
    # These are SONIC's kOffsets in wrist-yaw axes, not URDF hand-base origins.
    offset = [.18, -.025 if side == "left" else .025, 0.]
    position = (palm[:3, 3] + palm[:3, :3] @ offset).tolist()
    x, y, z, w = quaternion(palm)
    return position, [w, x, y, z]


def waypoint_step(args, result, marks, snapshot):
    """Bound the pelvis translation to a static waypoint using this single query's FK."""
    spec = args["tracking_step"]
    validate_value(TRACKING_STEP, spec, "tracking_step")
    name = spec["name"]
    step = dict(status="unavailable", name=name, frame=result["frame"])
    if result["status"] != "ok":
        return dict(step, reason=result["status"])
    if "expected_session" not in args:
        return dict(step, reason="expected_session_required")
    if result["frame"] != "body/pelvis" or args.get("body_time_basis") != "live_arm_held_shape":
        return dict(step, reason="live_pelvis_frame_required")
    frame = result["frame_observation"]
    if not result.get("map_frame") or not frame["map_fresh"] or frame["map_status"] != "ok":
        return dict(step, reason="stale_map_pose")
    contact = result.get("contact_point", {})
    observation = contact.get("observation", {})
    if not observation.get("arm_fresh"):
        return dict(step, reason=contact.get("reason", "live_contact_point_required"))
    epoch, tick = observation.get("feedback_epoch"), observation.get("joint_tick")
    if not isinstance(epoch, str) or not epoch or type(tick) is not int or not 0 <= tick < 2**32:
        return dict(step, reason="arm_sample_unavailable")
    step["sample"] = dict(feedback_epoch=epoch, joint_tick=tick)
    hand_sample = observation.get("hand_sample_ns")
    if hand_sample is not None:
        step["hand_sample_ns"] = str(hand_sample)
    if "min_hand_sample_ns" in spec:
        if hand_sample is None:
            return dict(step, reason="hand_sample_unavailable")
        if int(hand_sample) < int(spec["min_hand_sample_ns"]):
            return dict(step, reason="new_hand_sample_required")
    previous = spec.get("after_sample")
    if previous is not None:
        if epoch != previous["feedback_epoch"]:
            return dict(step, reason="feedback_epoch_changed")
        if not 0 < (tick - previous["joint_tick"]) % 2**32 < 2**31:
            return dict(step, reason="new_arm_sample_required")
    target = next((item for item in result["marks"] if item["name"] == name), {})
    if "from_contact" not in target:
        return dict(step, reason=target.get("reason", "waypoint_unavailable"))
    if target.get("map_state") not in ("usable", "remembered"):
        return dict(step, reason=target.get("map_state", "waypoint_unavailable"))
    # _resolve has already checked this entire dependency chain, including cycles.
    root = marks[name]
    while root["mode"] == "relative":
        root = marks[root["parent"]]
    if root["mode"] not in ("fixed", "surface"):
        return dict(step, reason="static_waypoint_required")
    residual = target["from_contact"]
    distance = residual["distance_m"]
    if not math.isfinite(distance):
        return dict(step, reason="invalid_waypoint_geometry")
    step["distance_m"] = distance
    side = spec.get("sonic_side")
    if side:
        try:
            palm, orientation = sonic_waypoint_palm(side, contact, snapshot)
        except ValueError as error:
            return dict(step, reason=str(error))
        step.update(contact_position_m=contact["position_m"], waypoint_position_m=target["position_m"])
    if distance <= spec["tolerance_m"]:
        if side:
            step["sonic_palm_measurement"] = dict(side=side, position_m=palm, orientation_wxyz=orientation)
        return dict(step, status="within_tolerance")
    scale = min(1., spec["max_step_m"] / distance)
    translation = [axis * scale for axis in residual["delta_m"]]
    if side:
        step["sonic_palm_target"] = dict(side=side, position_m=np.add(palm, translation).tolist(),
            orientation_wxyz=orientation, measured_position_m=palm, measured_orientation_wxyz=orientation.copy())
    return dict(step, status="advance", translation_m=translation)


class TaskMarks:
    MAX_MARKS = 128
    MAX_BATCH = 32
    ACTIVE_SURFACES = 4
    # At the verified 5 Hz or faster observation cadence, a 1.2 s batch can
    # finish an >=0.8 s scan group. Two batches cover eight anchors while each
    # waits less than the unchanged 2 s evidence-freshness threshold. More
    # anchors, slow delivery or failed support correctly degrade to remembered.
    SURFACE_BATCH_NS = 1_200_000_000

    def __init__(self, path):
        self.path = Path(path)
        self.lock = threading.RLock()
        self.runtime = {}
        self.schedule = dict(session=None, keys=[], until_ns=0, cursor=0)
        self.last_persist = time.monotonic()
        self.data = dict(schema=1, revision=0, tasks={}, requests={}, observations={})
        if self.path.exists():
            if self.path.stat().st_size > 8 * 1024 * 1024:
                raise ValueError("task mark file exceeds budget")
            loaded = json.loads(file_operation(lambda: self.path.read_text(encoding="utf8")), parse_constant=lambda s: (_ for _ in ()).throw(ValueError(s)))
            if (loaded.get("schema") != 1 or not isinstance(loaded.get("tasks"), dict)
                    or not isinstance(loaded.get("revision"), int) or loaded["revision"] < 0):
                raise ValueError("invalid task mark file")
            self.data = loaded

    def clear_runtime(self):
        with self.lock:
            self.runtime.clear()
            self.schedule.update(session=None, keys=[], until_ns=0, cursor=0)

    def _save(self, data):
        payload = json.dumps(data, allow_nan=False, ensure_ascii=False, separators=(",", ":"))
        if len(payload.encode("utf8")) > 8 * 1024 * 1024:
            raise ValueError("task mark storage budget exceeded")
        self.path.parent.mkdir(parents=True, exist_ok=True)
        descriptor, filename = tempfile.mkstemp(prefix=self.path.name + ".", suffix=".tmp", dir=self.path.parent)
        try:
            with os.fdopen(descriptor, "w", encoding="utf8") as stream:
                stream.write(payload)
                stream.flush()
                os.fsync(stream.fileno())
            file_operation(lambda: os.replace(filename, self.path))
        finally:
            if os.path.exists(filename):
                file_operation(lambda: os.unlink(filename))
        self.data = data
        self.last_persist = time.monotonic()

    def _begin(self, args, operation):
        if not isinstance(args, dict):
            raise ValueError("arguments must be an object")
        task = label(args.get("task", "default"), "task")
        request = args.get("request_id")
        request_key, digest = None, None
        if request is not None:
            request = label(request, "request_id")
            request_key = task + "\x1f" + request
            digest = hashlib.sha256(json.dumps([operation, args], sort_keys=True, allow_nan=False).encode()).hexdigest()
            previous = self.data["requests"].get(request_key)
            if previous:
                if previous["digest"] != digest:
                    raise ValueError("request_id_conflict")
                return task, request_key, digest, copy.deepcopy(previous["result"])
        expected = args.get("expected_revision")
        if expected is not None and str(expected) != str(self.data["revision"]):
            raise ValueError("revision_conflict")
        return task, request_key, digest, None

    def _commit(self, draft, task, request, digest, result):
        draft["revision"] += 1
        result.update(task=task, revision=str(draft["revision"]))
        if request:
            draft["requests"][request] = dict(digest=digest, result=copy.deepcopy(result))
            while len(draft["requests"]) > 128:
                del draft["requests"][next(iter(draft["requests"]))]
        self._save(draft)
        return result

    @staticmethod
    def _resolve(name, marks, snapshot, visiting=None, retained=None):
        visiting = set() if visiting is None else visiting
        if name in visiting:
            raise ValueError("cyclic_mark_dependency")
        if name not in marks:
            raise ValueError("parent_unavailable")
        visiting.add(name)
        row = marks[name]
        if str(row["session"]) != str(snapshot.get("session")):
            raise ValueError("map_session_changed")
        state, quality = row["state"], row["quality"]
        normal = np.asarray(row["normal"]) if row.get("normal") else None
        if row["mode"] == "relative":
            position, normal, state, quality = TaskMarks._resolve(row["parent"], marks, snapshot, visiting, retained)
            position = position + vector(row.get("offset_m", [0, 0, 0]))
            if row.get("normal_offset_m"):
                if normal is None:
                    raise ValueError("parent_normal_unavailable")
                position = position + normal * row["normal_offset_m"]
        elif row["mode"] in ("attached", "rigid"):
            matrix = (read_transform(row["parent_frame"], snapshot, retained) if row["mode"] == "attached"
                      else transform(row["group_pose"]["xyz"], row["group_pose"]["quat_xyzw"]))
            position = matrix[:3, :3] @ vector(row["local_position_m"]) + matrix[:3, 3]
            normal = matrix[:3, :3] @ normal if normal is not None else None
            if row["mode"] == "rigid" and state == "usable":
                if not snapshot.get("fresh") or int(snapshot.get("pose_ns") or "0") - int(row["confirmed_pose_ns"]) > 2_000_000_000:
                    state = "remembered"
        else:
            position = vector(row["position_m"])
            if row["mode"] == "surface" and state == "usable":
                observed = int(row.get("last_observation_ns", "0"))
                current = int(snapshot.get("pose_ns") or "0")
                if not observed or not snapshot.get("fresh") or current - observed > 2_000_000_000:
                    state = "remembered"
        visiting.remove(name)
        return position, normal, state, quality

    def _query(self, data, args, snapshot, allow_held=False):
        if not isinstance(args, dict):
            raise ValueError("arguments must be an object")
        task = label(args.get("task", "default"), "task")
        marks = data["tasks"].get(task, {})
        names = args.get("names") or list(marks)
        if (not isinstance(names, list) or len(names) > self.MAX_MARKS
                or any(not isinstance(v, str) for v in names) or len(set(names)) != len(names)):
            raise ValueError("invalid names")
        frame = args.get("frame", "map")
        basis = args.get("body_time_basis", "live")
        if basis not in ("live", "scan_aligned", "live_arm_held_shape"):
            raise ValueError("invalid body_time_basis")
        snapshot = dict(snapshot, body_time_basis=basis)
        result = dict(status="ok", task=task, revision=str(data["revision"]), session=snapshot.get("session"),
                      frame=frame, map_frame=snapshot.get("frame"), marks=[])
        if "expected_session" in args and session_id(args["expected_session"]) != str(result["session"]):
            reason = "map_session_changed" if result["session"] and str(result["session"]) != "0" else "map_session_unavailable"
            return dict(result, status=reason, expected_session=args["expected_session"])
        body = snapshot.get("body") or {}
        result["frame_observation"] = dict(body_time_basis=basis, map_pose_ns=snapshot.get("pose_ns"),
            map_fresh=bool(snapshot.get("fresh")), map_status=snapshot.get("status"),
            body_pose_ns=body.get("pose_ns"), joint_ns=body.get("joint_ns"))
        if isinstance(body.get("joint_age_ms"), (int, float)):
            result["frame_observation"]["joint_age_ms"] = round(
                body["joint_age_ms"] + 1000 * float(body.get("receipt_age_s", 0)), 2)
        reference = {} if allow_held else None
        frame_error = None
        try:
            matrix = read_transform(frame, snapshot, reference)
        except ValueError as error:
            matrix, frame_error = None, str(error)
        if reference:
            result["frame_observation"].update(held=True, fresh=False, retained_links=reference)
        contact = None
        if "contact_point" in args:
            contact = query_contact_point(args["contact_point"], snapshot, matrix, frame_error,
                                          result["frame_observation"], reference)
            result["contact_point"] = dict(contact, frame=frame)
        for name in names:
            label(name, "name")
            output = dict(name=name, state="unavailable", quality="unknown", position_m=None)
            try:
                if matrix is None and contact is None:
                    raise ValueError(frame_error)
                retained = {} if allow_held else None
                position, normal, state, quality = self._resolve(name, marks, snapshot, retained=retained)
                if contact is not None:
                    # Mark provenance in map is independent of the output frame's pose.
                    map_state = "remembered" if retained and state == "usable" else state
                    output.update(map_position_m=position.tolist(), map_state=map_state, map_quality=quality)
                if matrix is None:
                    raise ValueError(frame_error)
                if reference:
                    retained.update(reference)
                output.update(position_m=(matrix[:3, :3].T @ (position - matrix[:3, 3])).tolist(), state=state, quality=quality)
                if retained:
                    output.update(state="needs_view" if state=="needs_view" else "remembered",
                                  held=True, fresh=False, retained_links=retained)
                if normal is not None:
                    output["normal"] = (matrix[:3, :3].T @ normal).tolist()
                if args.get("diagnostics"):
                    output["details"] = copy.deepcopy(marks[name])
                if contact is not None and contact["position_m"] is not None:
                    delta = np.subtract(output["position_m"], contact["position_m"])
                    output["from_contact"] = dict(delta_m=delta.tolist(), distance_m=float(np.linalg.norm(delta)),
                                                  map_delta_m=(position - contact["map_position_m"]).tolist(),
                                                  held=bool(retained) or contact["held"], point_basis=contact["point_basis"],
                                                  target_mode=marks[name]["mode"], target_state=output["state"], target_quality=quality)
                    if normal is not None:
                        axis = np.asarray(output["normal"])
                        along = float(delta @ axis)
                        normal_delta = along * axis
                        tangent = delta - normal_delta
                        output["from_contact"].update(normal_component_m=along, normal_delta_m=normal_delta.tolist(),
                                                      tangent_delta_m=tangent.tolist(),
                                                      tangent_distance_m=float(np.linalg.norm(tangent)))
            except ValueError as error:
                output["reason"] = str(error)
            result["marks"].append(output)
        pairs = args.get("pairs", [])
        if not isinstance(pairs, list) or len(pairs) > 32:
            raise ValueError("invalid pairs")
        if pairs:
            result["relations"] = []
            for pair in pairs:
                if not isinstance(pair, list) or len(pair) != 2:
                    raise ValueError("invalid pair")
                for name in pair:
                    label(name, "name")
                relation = dict(names=pair, state="unavailable")
                try:
                    retained = dict(reference) if allow_held else None
                    a, _, sa, _ = self._resolve(pair[0], marks, snapshot, retained=retained)
                    b, _, sb, _ = self._resolve(pair[1], marks, snapshot, retained=retained)
                    if matrix is None:
                        raise ValueError(frame_error)
                    delta = matrix[:3, :3].T @ (b - a)
                    relation.update(vector_m=delta.tolist(), distance_m=float(np.linalg.norm(delta)),
                                    state="needs_view" if "needs_view" in (sa, sb) else "usable" if sa == sb == "usable" else "remembered")
                    if retained:
                        relation.update(state="needs_view" if relation["state"]=="needs_view" else "remembered",
                                        held=True, fresh=False, retained_links=retained)
                except ValueError as error:
                    relation["reason"] = str(error)
                result["relations"].append(relation)
        return result

    def get(self, args, snapshot):
        with self.lock:
            result = self._query(self.data, args, snapshot, allow_held=True)
            if "tracking_step" in args:
                marks = self.data["tasks"].get(result["task"], {})
                result["tracking_step"] = waypoint_step(args, result, marks, snapshot)
            return result

    def set(self, args, snapshot, resolve_pixel=None):
        with self.lock:
            task, request, digest, previous = self._begin(args, "set")
            if previous is not None:
                return previous
            if set(args) - {"task", "marks", "frame", "output_frame", "session", "request_id", "expected_revision"}:
                raise ValueError("unsupported set argument")
            if not snapshot.get("fresh") or snapshot.get("status") != "ok" or int(snapshot.get("pose_ns") or "0") <= 0:
                raise ValueError("fresh_scene_required")
            session = session_id(snapshot.get("session"))
            if args.get("session") is not None and str(args["session"]) != session:
                raise ValueError("map_session_changed")
            inputs = args.get("marks")
            if not isinstance(inputs, list) or not 1 <= len(inputs) <= self.MAX_BATCH:
                raise ValueError("marks must contain 1..32 entries")
            draft = copy.deepcopy(self.data)
            marks = draft["tasks"].setdefault(task, {})
            changed, rigid_updates = [], {}
            for value in inputs:
                if not isinstance(value, dict):
                    raise ValueError("invalid mark")
                if "pixel" in value or "view_ref" in value:
                    if resolve_pixel is None:
                        raise ValueError("pixel_resolver_required")
                    value = resolve_pixel(copy.deepcopy(value))
                    if not isinstance(value, dict):
                        raise ValueError("invalid resolved mark")
                allowed = {"name", "mode", "frame", "position_m", "normal", "radius_m", "parent", "offset_m",
                           "normal_offset_m", "parent_frame", "attachment_confirmed", "group"}
                if set(value) - allowed:
                    raise ValueError("unsupported mark argument")
                name = label(value.get("name"), "name")
                if name in changed:
                    raise ValueError("duplicate mark name")
                mode = value.get("mode", "surface")
                if mode not in ("surface", "fixed", "relative", "attached", "rigid"):
                    raise ValueError("unsupported mark mode")
                mode_fields = dict(surface={"position_m", "normal", "radius_m", "frame"},
                                   fixed={"position_m", "normal", "frame"},
                                   relative={"parent", "offset_m", "normal_offset_m"},
                                   rigid={"position_m", "normal", "frame", "group"},
                                   attached={"position_m", "normal", "frame", "parent_frame", "attachment_confirmed"})
                if set(value) - {"name", "mode"} - mode_fields[mode]:
                    raise ValueError("arguments incompatible with mark mode")
                row = dict(name=name, mode=mode, session=session, state="usable", quality="coarse")
                if mode == "relative":
                    row["parent"] = label(value.get("parent"), "parent")
                    row["offset_m"] = vector(value.get("offset_m", [0, 0, 0]), "offset_m").tolist()
                    distance = float(value.get("normal_offset_m", 0))
                    if not math.isfinite(distance) or abs(distance) > 10:
                        raise ValueError("invalid normal_offset_m")
                    row["normal_offset_m"] = distance
                else:
                    frame = value.get("frame", args.get("frame", "map"))
                    matrix = map_transform(frame, snapshot)
                    position = matrix[:3, :3] @ vector(value.get("position_m")) + matrix[:3, 3]
                    normal = matrix[:3, :3] @ unit(value["normal"]) if value.get("normal") is not None else None
                    row["position_m"] = position.tolist()
                    if normal is not None:
                        row["normal"] = normal.tolist()
                    if mode == "surface":
                        radius = float(value.get("radius_m", .10))
                        if not math.isfinite(radius) or not .03 <= radius <= .25:
                            raise ValueError("radius_m must be 0.03..0.25 m")
                        row.update(state="remembered", last_observation_ns="0", surface=dict(reference_m=position.tolist(), radius_m=radius, groups=[]))
                    elif mode == "rigid":
                        group = label(value.get("group"), "group")
                        members = [m for m in marks.values() if m["mode"] == "rigid" and m["group"] == group]
                        if any(m["session"] != session for m in members):
                            raise ValueError("map_session_changed")
                        if name in marks and marks[name]["mode"] == "rigid" and marks[name]["group"] == group:
                            rigid_updates.setdefault(group, []).append((name, position, normal))
                            changed.append(name)
                            continue
                        parent_pose = members[0]["group_pose"] if members else dict(xyz=[0, 0, 0], quat_xyzw=[0, 0, 0, 1])
                        parent_matrix = transform(parent_pose["xyz"], parent_pose["quat_xyzw"])
                        row.update(group=group, group_pose=copy.deepcopy(parent_pose), confirmed_pose_ns=str(snapshot.get("pose_ns") or "0"),
                                   local_position_m=(parent_matrix[:3, :3].T @ (position - parent_matrix[:3, 3])).tolist())
                        if normal is not None:
                            row["normal"] = (parent_matrix[:3, :3].T @ normal).tolist()
                    elif mode == "attached":
                        parent = label(value.get("parent_frame"), "parent_frame")
                        if not parent.startswith("body/") or value.get("attachment_confirmed") is not True:
                            raise ValueError("confirmed body attachment required")
                        parent_matrix = map_transform(parent, snapshot)
                        row.update(parent_frame=parent, local_position_m=(parent_matrix[:3, :3].T @ (position - parent_matrix[:3, 3])).tolist())
                        if normal is not None:
                            row["normal"] = (parent_matrix[:3, :3].T @ normal).tolist()
                # Reinsertion gives updated anchors the same scheduling priority
                # as newly selected anchors without changing their task name.
                marks.pop(name, None)
                marks[name] = row
                changed.append(name)
            group_results = []
            for group, measurements in rigid_updates.items():
                local = np.array([marks[name]["local_position_m"] for name, _, _ in measurements])
                measured = np.array([position for _, position, _ in measurements])
                pose = marks[measurements[0][0]]["group_pose"]
                matrix, evidence = rigid_fit(local, measured, transform(pose["xyz"], pose["quat_xyzw"]))
                if matrix is not None:
                    for name, _, normal in measurements:
                        if normal is not None and marks[name].get("normal"):
                            predicted = matrix[:3, :3] @ np.array(marks[name]["normal"])
                            if float(predicted @ normal) < math.cos(math.radians(20)):
                                matrix, evidence = None, dict(status="rigid_normal_conflict")
                                break
                if not snapshot.get("fresh"):
                    matrix, evidence = None, dict(status="stale_confirmation_snapshot")
                group_results.append(dict(group=group, **evidence))
                for name, member in marks.items():
                    if member["mode"] != "rigid" or member["group"] != group:
                        continue
                    member["state"] = "usable" if matrix is not None else "needs_view"
                    member["group_evidence"] = evidence
                    if matrix is not None:
                        member.update(group_pose=dict(xyz=matrix[:3, 3].tolist(), quat_xyzw=quaternion(matrix)),
                                      confirmed_pose_ns=str(snapshot["pose_ns"]), quality="confirmed_rigid")
                        for measured_name, _, normal in measurements:
                            if measured_name == name and normal is not None and not member.get("normal"):
                                member["normal"] = (matrix[:3, :3].T @ normal).tolist()
                    if name not in changed:
                        changed.append(name)
            if sum(len(v) for v in draft["tasks"].values()) > self.MAX_MARKS:
                raise ValueError("mark budget exceeded")
            for name in marks:
                # Dependencies are validated independently of the freshness of
                # unrelated attached marks; a stale hand cannot hide a cycle.
                visited, current = set(), name
                while marks[current]["mode"] == "relative":
                    if current in visited:
                        raise ValueError("cyclic_mark_dependency")
                    visited.add(current)
                    current = marks[current]["parent"]
                    if current not in marks:
                        raise ValueError("parent_unavailable")
            result = self._query(draft, dict(task=task, names=changed, frame=args.get("output_frame", "map")), snapshot)
            if group_results:
                result["groups"] = group_results
            result = self._commit(draft, task, request, digest, result)
            for name in changed:
                self.runtime.pop((task, name), None)
            return result

    def remove(self, args, snapshot):
        with self.lock:
            task, request, digest, previous = self._begin(args, "remove")
            if previous is not None:
                return previous
            names = args.get("names")
            if not isinstance(names, list) or not 1 <= len(names) <= self.MAX_BATCH:
                raise ValueError("names must contain 1..32 entries")
            names = set(label(v, "name") for v in names)
            draft = copy.deepcopy(self.data)
            marks = draft["tasks"].get(task, {})
            affected = set(names)
            while True:
                extra = {name for name, row in marks.items() if row["mode"] == "relative" and row["parent"] in affected} - affected
                if not extra:
                    break
                affected.update(extra)
            dependents = affected - names
            policy = args.get("dependents", "reject")
            if policy not in ("reject", "cascade", "freeze"):
                raise ValueError("invalid dependents policy")
            if dependents and policy == "reject":
                return dict(status="dependent_marks", task=task, names=sorted(dependents), revision=str(self.data["revision"]))
            if policy == "freeze":
                frozen = {}
                for name in dependents:
                    position, normal, state, quality = self._resolve(name, marks, snapshot)
                    row = dict(name=name, mode="fixed", session=marks[name]["session"], position_m=position.tolist(), state=state, quality=quality)
                    if normal is not None:
                        row["normal"] = normal.tolist()
                    frozen[name] = row
                marks.update(frozen)
            removed = affected if policy == "cascade" else names
            for name in removed:
                marks.pop(name, None)
            if not marks:
                draft["tasks"].pop(task, None)
            result = self._commit(draft, task, request, digest, dict(status="ok", removed=sorted(removed), frozen=sorted(dependents) if policy == "freeze" else []))
            for name in affected:
                self.runtime.pop((task, name), None)
            return result

    def _regions(self, session, stamp_ns=None):
        rows = {(task, name): row for task, marks in self.data["tasks"].items() for name, row in marks.items()
                if row["mode"] == "surface" and row["session"] == str(session)}
        keys = list(rows)
        if not keys:
            return []
        if self.schedule["session"] != str(session):
            self.schedule = dict(session=str(session), keys=[], until_ns=0, cursor=0)
        active = [key for key in self.schedule["keys"] if key in rows]
        if stamp_ns is not None and (not active or stamp_ns >= self.schedule["until_ns"]):
            start = self.schedule["cursor"] % len(keys)
            active = [keys[(start + i) % len(keys)] for i in range(min(self.ACTIVE_SURFACES, len(keys)))]
            self.schedule.update(keys=active, until_ns=stamp_ns + self.SURFACE_BATCH_NS,
                                 cursor=(start + len(active)) % len(keys))
        elif not active:
            active = keys[:self.ACTIVE_SURFACES]
        return [dict(task=task, name=name, center_m=rows[task, name]["surface"]["reference_m"],
                     radius_m=rows[task, name]["surface"]["radius_m"]) for task, name in active]

    def active_regions(self, session):
        """Current four-anchor, 1.2-second batch; round-robin prevents starvation."""
        with self.lock:
            return self._regions(session)

    @staticmethod
    def _reset_surface_support(data, session):
        """Retain coordinates, discard support for every anchor in a reset epoch."""
        changes = 0
        for marks in data["tasks"].values():
            for row in marks.values():
                if row["mode"] != "surface" or row["session"] != session:
                    continue
                prior = row["surface"]
                surface = dict(reference_m=prior["reference_m"], radius_m=prior["radius_m"], groups=[])
                if prior.get("constraint_axis"):
                    surface["constraint_axis"] = prior["constraint_axis"]
                changes += (prior != surface or row["state"] != "remembered" or row["quality"] != "coarse"
                            or row["last_observation_ns"] != "0")
                row.update(surface=surface, state="remembered", quality="coarse", last_observation_ns="0")
        return changes

    def observe(self, session, stamp_ns, points, sensor_origin, source_id="registered", frame="map", reset=False):
        session = session_id(session)
        stamp_ns = int(stamp_ns)
        if stamp_ns <= 0 or frame != "map":
            raise ValueError("invalid observation frame or timestamp")
        points = np.asarray(points, dtype=np.float64)
        if points.ndim != 2 or points.shape[1] != 3 or len(points) > 90000 or not np.isfinite(points).all():
            raise ValueError("invalid observation points")
        origin = vector(sensor_origin, "sensor_origin")
        source_id = label(source_id, "source_id")
        with self.lock:
            stream = session + ":" + source_id
            if stamp_ns <= int(self.data["observations"].get(stream, "0")):
                changes = 0
                if reset:
                    self.runtime.clear()
                    # After a service restart, its first stream packet can be
                    # already committed in this store. The scan stays deduped,
                    # but a real generation reset still invalidates old support.
                    draft = copy.deepcopy(self.data)
                    changes = self._reset_surface_support(draft, session)
                    if changes:
                        draft["revision"] += 1
                        self._save(draft)
                return dict(status="duplicate", updated=int(changes), revision=str(self.data["revision"]))
            draft = copy.deepcopy(self.data)
            runtime = {} if reset else copy.deepcopy(self.runtime)
            changes, significant = 0, False
            if reset:
                # Discontinuity applies to every anchor, including those outside
                # this four-anchor scheduling batch. Keep historical coordinates
                # but discard all support from the preceding stream generation.
                changes = self._reset_surface_support(draft, session)
                significant = bool(changes)
            for region in self._regions(session, stamp_ns):
                key = region["task"], region["name"]
                estimator = runtime.setdefault(key, SurfaceObservation())
                row = draft["tasks"][key[0]][key[1]]
                changes += estimator.observe(row, stamp_ns, points, origin, source_id)
                old = self.data["tasks"][key[0]][key[1]]
                significant |= (any(row[k] != old[k] for k in ("state", "quality", "position_m"))
                                or len(row["surface"]["groups"]) != len(old["surface"]["groups"]))
            draft["observations"][stream] = str(stamp_ns)
            while len(draft["observations"]) > 16:
                del draft["observations"][next(iter(draft["observations"]))]
            if changes:
                draft["revision"] += 1
            if significant or time.monotonic() - self.last_persist >= 1.0:
                self._save(draft)
            else:
                # A crash may discard at most this uncommitted scan-summary
                # interval. Its watermark is discarded with it, so replay cannot
                # double-count any already persisted accepted group.
                self.data = draft
            known = {(task, name) for task, marks in draft["tasks"].items() for name, row in marks.items()
                     if row["mode"] == "surface" and row["session"] == session}
            self.runtime = {k: v for k, v in runtime.items() if k in known}
            return dict(status="ok", updated=int(changes), revision=str(draft["revision"]))

    def rebase(self, args, snapshot):
        """Apply an externally verified T_new_map_old_map; never infer a reset transform."""
        with self.lock:
            task, request, digest, previous = self._begin(args, "rebase")
            if previous is not None:
                return previous
            old = session_id(args.get("from_session"))
            new = session_id(snapshot.get("session"))
            if old == new or args.get("alignment_verified") is not True:
                raise ValueError("verified_new_session_alignment_required")
            pose = args.get("transform", {})
            matrix = transform(pose.get("xyz"), pose.get("quat_xyzw"))
            draft = copy.deepcopy(self.data)
            marks = draft["tasks"].get(task, {})
            moved = []
            for name, row in marks.items():
                if row["session"] != old:
                    continue
                row["session"] = new
                if row["mode"] not in ("relative", "attached", "rigid"):
                    row["position_m"] = (matrix[:3, :3] @ vector(row["position_m"]) + matrix[:3, 3]).tolist()
                    if row.get("normal"):
                        row["normal"] = (matrix[:3, :3] @ vector(row["normal"])).tolist()
                    if row.get("surface"):
                        # Keep the verified migrated estimate, require new source
                        # groups before refining it in the new localization epoch.
                        row["surface"] = dict(reference_m=row["position_m"], radius_m=row["surface"]["radius_m"], groups=[])
                        row.update(state="remembered", quality="coarse", last_observation_ns="0")
                elif row["mode"] == "relative":
                    row["offset_m"] = (matrix[:3, :3] @ vector(row["offset_m"])).tolist()
                elif row["mode"] == "rigid":
                    old_pose = row["group_pose"]
                    new_pose = matrix @ transform(old_pose["xyz"], old_pose["quat_xyzw"])
                    row["group_pose"] = dict(xyz=new_pose[:3, 3].tolist(), quat_xyzw=quaternion(new_pose))
                    row["state"] = "remembered"
                moved.append(name)
            result = self._commit(draft, task, request, digest, dict(status="ok", migrated=moved))
            for name in moved:
                self.runtime.pop((task, name), None)
            return result

    def surface_models(self, session):
        """Accepted local model descriptors for an explicitly requested refinement view."""
        with self.lock:
            models = []
            for task, marks in self.data["tasks"].items():
                for name, row in marks.items():
                    surface = row.get("surface", {})
                    if (row["session"] == str(session) and row.get("normal") and "accepted_ns" in surface and not surface.get("external_refinement")
                            and row["state"] != "needs_view"):
                        models.append(dict(task=task, name=name, reference_m=surface["reference_m"], normal=row["normal"],
                                           offset_m=surface["offset_m"], radius_m=surface["radius_m"],
                                           support_band_m=.012, model="normal_only", revision=str(self.data["revision"])))
            return models

    def refine(self, frozen):
        """Apply the renderer's immutable validated surface model to task anchors.

        The frozen.constraint contract checks support, layer association and
        held-out fit quality. This method additionally enforces session/version,
        the fixed tangent anchor and an 8 mm correction bound. Unsupported areas
        keep their independent scan-group estimate. Static refinement never
        touches fixed, rigid or attached marks.
        """
        with self.lock:
            draft = copy.deepcopy(self.data)
            updates = 0
            versions = set()
            for marks in draft["tasks"].values():
                for row in marks.values():
                    if row["mode"] != "surface":
                        continue
                    surface = row["surface"]
                    reference = vector(surface["reference_m"])
                    axis = surface.get("constraint_axis", row.get("normal"))
                    axis = unit(axis) if axis is not None else None
                    result = frozen.constraint(reference.tolist(), normal=axis.tolist() if axis is not None else None)
                    if str(result.get("session")) != row["session"]:
                        continue
                    version = result.get("version")
                    if not isinstance(version, int) or version < 0:
                        raise ValueError("invalid surface model version")
                    versions.add(version)
                    if len(versions) != 1:
                        raise ValueError("mixed surface model versions")
                    status = result.get("status")
                    if status == "unsupported":
                        # Restore only independently validated recent support.
                        # A 4 s accepted-estimate horizon covers the 2.4 s
                        # eight-anchor cycle; actual supporting scans must still
                        # be within the same 2 s evidence window as queries.
                        estimate = surface.get("normal_estimate", {})
                        source = surface.get("source_id")
                        newest = max((int(stamp) for key, stamp in draft["observations"].items()
                                      if key.startswith(row["session"] + ":")), default=0)
                        current = int(draft["observations"].get(row["session"] + ":" + str(source), "0"))
                        observed = int(row.get("last_observation_ns", "0"))
                        accepted = int(estimate.get("accepted_ns", "0"))
                        if (estimate.get("session") == row["session"] and estimate.get("source_id") == source
                                and newest == current and current > 0 and observed > 0 and accepted > 0
                                and 0 <= current - observed <= 2_000_000_000
                                and 0 <= current - accepted <= 4_000_000_000
                                and surface.get("status") == "supported" and row["state"] != "needs_view"
                                and not surface.get("conflict_ns")):
                            changed = (row["position_m"] != estimate["position_m"] or row["normal"] != estimate["normal"]
                                       or row["quality"] != "refined_normal" or surface.get("external_refinement"))
                            row.update(position_m=estimate["position_m"].copy(), normal=estimate["normal"].copy(),
                                       quality="refined_normal", state="usable")
                            surface.update(offset_m=estimate["offset_m"], accepted_ns=estimate["accepted_ns"], external_refinement=False)
                            surface.pop("model_version", None)
                            surface.pop("model_kind", None)
                            updates += bool(changed)
                            continue
                        if surface.get("external_refinement") and surface.get("model_version") != version:
                            next_state = "needs_view" if row["state"] == "needs_view" else "remembered"
                            if row["state"] != next_state or row["quality"] != "coarse":
                                row.update(state=next_state, quality="coarse")
                                updates += 1
                        continue
                    if status == "conflict":
                        conflict = draft["observations"].get(row["session"] + ":" + str(surface.get("source_id")), "0")
                        changed = surface.get("conflict_ns") != conflict or "normal_estimate" in surface
                        surface["conflict_ns"] = conflict
                        surface.pop("normal_estimate", None)
                        if row["state"] != "needs_view" or changed:
                            row.update(state="needs_view", quality="coarse")
                            updates += 1
                        continue
                    if status != "ok":
                        raise ValueError("invalid surface constraint status")
                    if surface.get("conflict_ns"):
                        # A cached external model cannot overturn contradictory
                        # fresh geometry. The scan estimator owns revalidation.
                        continue
                    position, normal = vector(result["position_m"]), unit(result["normal"])
                    axis = normal if axis is None else axis
                    delta = position - reference
                    if (np.linalg.norm(delta) > .0080001 or np.linalg.norm(delta - axis * (delta @ axis)) > 1e-6
                            or abs(float(axis @ normal)) < .8
                            or result.get("model_kind") not in ("plane", "quadratic")):
                        raise ValueError("invalid constrained surface coordinate")
                    if normal @ axis < 0:
                        normal = -normal
                    changed = (surface.get("model_version") != version or row["position_m"] != position.tolist()
                               or row.get("normal") != normal.tolist() or row["quality"] != "refined_" + result["model_kind"]
                               or row["state"] == "needs_view")
                    row.update(position_m=position.tolist(), normal=normal.tolist(), quality="refined_" + result["model_kind"])
                    if row["state"] == "needs_view":
                        row["state"] = "remembered"
                    surface.update(constraint_axis=axis.tolist(), model_version=version, model_kind=result["model_kind"],
                                   offset_m=float(delta @ axis), external_refinement=True)
                    updates += changed
            if updates:
                draft["revision"] += 1
                self._save(draft)
            return dict(status="ok", updated=int(updates), revision=str(self.data["revision"]),
                        model_version=next(iter(versions)) if versions else None)
