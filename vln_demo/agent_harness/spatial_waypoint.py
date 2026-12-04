"""Resolve named hand waypoints with the same loopback client as the spatial MCP."""
from functools import lru_cache
import importlib.util
import json
from pathlib import Path


@lru_cache(maxsize=1)
def _task_api():
    path = (Path(__file__).resolve().parents[2] / "spatial_memory" / "src" /
            "g1_spatial_memory" / "scripts" / "task_tool_api.py")
    spec = importlib.util.spec_from_file_location("g1_task_tool_api", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def spatial_target_schema():
    api = _task_api()
    query = api.SCENE_SCHEMAS["get_spatial_marks"]["properties"]
    fields = {key: query[key] for key in ("task", "expected_session", "contact_point")}
    step = query["tracking_step"]["properties"]
    fields.update({key: value for key, value in step.items() if key != "sonic_side"})
    return api.obj(fields, ["task", "expected_session", "contact_point", "name", "max_step_m", "tolerance_m"])


def read_spatial_target(spec, side):
    """Fetch the latest same-session fingertip and absolute SONIC palm goal before dispatch."""
    step = {key: value for key, value in spec.items() if key not in ("task", "expected_session", "contact_point")}
    args = dict(task=spec["task"], expected_session=spec["expected_session"], names=[spec["name"]],
                frame="body/pelvis", body_time_basis="live_arm_held_shape", contact_point=spec["contact_point"],
                tracking_step=dict(step, sonic_side=side))
    response = _task_api().call_task("get_spatial_marks", args, timeout_s=3.)
    payload = response["content"][0]["text"]
    if response.get("isError"):
        raise ValueError("spatial_query_failed: " + payload[:200])
    result = json.loads(payload)
    if result.get("status") != "ok":
        return dict(status="unavailable", reason=result.get("status", "spatial_snapshot_unavailable"))
    if (str(result.get("session")) != spec["expected_session"] or result.get("task") != spec["task"]
            or result.get("frame") != "body/pelvis"):
        raise ValueError("spatial_query_context_mismatch")
    answer = result.get("tracking_step")
    if not isinstance(answer, dict) or answer.get("name") != spec["name"] or answer.get("frame") != "body/pelvis":
        raise ValueError("spatial_waypoint_reply_unavailable")
    return dict(answer, session=result["session"], revision=result["revision"])
