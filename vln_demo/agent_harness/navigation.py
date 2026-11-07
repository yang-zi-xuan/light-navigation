from __future__ import annotations
import base64
import json
import math
import re
import time
from pathlib import Path
from dataclasses import dataclass, field

NAV_HINTS = (
    "走到", "走去", "走过去", "前往", "导航", "前进", "绕到", "绕过",
    "走向", "去到", "移动到", "靠到", "walk to", "go to", "navigate",
    "上台阶", "上楼梯", "登上", "爬上", "跨上", "跨越", "climb the stairs", "go up the stairs", "step onto",
)
_VERDICT_RE = re.compile(r"\{[^{}]*\"verdict\"\s*:[^{}]*\}", re.DOTALL)
_PLACES = {"left", "center", "right", "unseen", "unknown"}
_RANGES = {"far", "mid", "near", "unknown"}
_VERDICTS = {"step", "confirm", "arrived"}


def image_urls(value) -> list[str]:
    """Collect data-URL images from a tool output without walking the same object twice."""
    found: list[str] = []
    seen: set[int] = set()

    def walk(item) -> None:
        if item is None or isinstance(item, (str, int, float, bool)):
            if isinstance(item, str) and item.startswith("data:image"):
                found.append(item)
            return
        marker = id(item)
        if marker in seen:
            return
        seen.add(marker)
        if isinstance(item, dict):
            url = item.get("image_url")
            if isinstance(url, str):
                walk(url)
            elif isinstance(url, dict):
                walk(url.get("url"))
            for key, child in item.items():
                if key != "image_url":
                    walk(child)
            return
        if isinstance(item, (list, tuple)):
            for child in item:
                walk(child)
            return
        dumped = getattr(item, "model_dump", None)
        if callable(dumped):
            walk(dumped())
            return
        url = getattr(item, "image_url", None)
        if url is not None:
            walk(url)

    walk(value)
    return found


def remembered_reason(events: list[tuple[str, str]]) -> str:
    """Detailed reason written before step, plus the reason argument on that call.

    events are ("message", text) in model order, or ("step", reason) for a step call.
    Text after the first step is kept only when it is not the trailing VLN line.
    """
    before: list[str] = []
    tool_reason = ""
    after: list[str] = []
    seen_step = False
    for kind, text in events:
        if kind == "step" and not seen_step:
            seen_step = True
            tool_reason = text.strip()
            continue
        cleaned = text.strip()
        if not cleaned:
            continue
        if seen_step:
            after.append(cleaned)
        else:
            before.append(cleaned)
    parts: list[str] = []
    for text in ("\n".join(before).strip(), tool_reason, _prose_without_verdict("\n".join(after))):
        if text and text not in "\n".join(parts):
            parts.append(text)
    return "\n".join(parts).strip()


def _prose_without_verdict(text: str) -> str:
    lines = []
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("VLN ") or stripped.startswith("VLN{") or '"verdict"' in stripped:
            continue
        lines.append(line)
    return "\n".join(lines).strip()


_DATA_URL_RE = re.compile(r"^data:(image/[a-zA-Z0-9.+-]+);base64,([A-Za-z0-9+/=\s]+)$", re.DOTALL)


def phone_image_from_calls(calls: list[tuple[str, object]]) -> str | None:
    """Last phone frame from this cycle. Other cameras are not kept."""
    last = None
    for name, output in calls:
        leaf = name.replace(":", ".").replace("/", ".").split(".")[-1]
        if leaf != "observe_phone_image":
            continue
        urls = image_urls(output)
        if urls:
            last = urls[-1]
    return last


def phone_history_path(directory: Path, cycle: int) -> Path:
    return directory / f"{int(cycle)}.jpg"


def save_phone_history(directory: Path, cycle: int, data_url: str) -> Path | None:
    """Write one phone frame. The file name is the cycle number."""
    if cycle < 1 or not data_url:
        return None
    match = _DATA_URL_RE.match(data_url.strip())
    if not match:
        return None
    try:
        payload = base64.b64decode(match.group(2), validate=False)
    except Exception:
        return None
    if not payload:
        return None
    directory.mkdir(parents=True, exist_ok=True)
    path = phone_history_path(directory, cycle)
    path.write_bytes(payload)
    return path


def list_phone_cycles(directory: Path) -> list[int]:
    if not directory.is_dir():
        return []
    cycles = []
    for path in directory.glob("*.jpg"):
        if path.stem.isdigit():
            cycles.append(int(path.stem))
    return sorted(cycles)


def read_phone_history(directory: Path, cycle: int) -> bytes | None:
    if cycle < 1:
        return None
    path = phone_history_path(directory, cycle)
    if not path.is_file():
        return None
    return path.read_bytes()


def cycle_memory(cycle: int, command: str, decision: str, reason: str = "", phone_saved: bool = False) -> dict | None:
    """One past cycle as text: why it moved, the command, and whether a phone frame was stored.

    Pictures stay on disk. The live task prompt is not stored here.
    """
    lines = [f"第 {cycle} 圈"]
    if reason:
        lines.append(f"原因：{reason}")
    if command:
        lines.append(f"已执行指令：{command}")
    if decision:
        lines.append(f"决策：{decision}")
    if phone_saved:
        lines.append(f"手机图：已保存，回顾时调用 observe_phone_history，cycle={cycle}")
    if len(lines) == 1:
        return None
    return {"role": "user", "content": "\n".join(lines)}


def is_navigation_goal(prompt: str) -> bool:
    text = prompt.strip()
    lowered = text.lower()
    return any(hint in text or hint in lowered for hint in NAV_HINTS)


def parse_verdict(text: str) -> dict:
    empty = {"verdict": "", "place": "unknown", "range": "unknown", "reason": ""}
    if not text:
        return empty
    matches = list(_VERDICT_RE.finditer(text))
    if not matches:
        empty["reason"] = " ".join(text.split())[:240]
        return empty
    try:
        data = json.loads(matches[-1].group(0))
    except json.JSONDecodeError:
        empty["reason"] = " ".join(text.split())[:240]
        return empty
    if not isinstance(data, dict):
        return empty
    verdict = str(data.get("verdict", "")).strip().lower()
    place = str(data.get("place", data.get("box", "unknown"))).strip().lower()
    distance = str(data.get("range", "unknown")).strip().lower()
    reason = str(data.get("reason", "")).strip()
    return {
        "verdict": verdict if verdict in _VERDICTS else "",
        "place": place if place in _PLACES else "unknown",
        "range": distance if distance in _RANGES else "unknown",
        "reason": reason,
    }


def claims_arrival(verdict: dict) -> bool:
    return verdict.get("verdict") in {"confirm", "arrived"} and verdict.get("place") not in {"unseen", "unknown"}


def output_text(output) -> str:
    if output is None:
        return ""
    if isinstance(output, str):
        return output
    if isinstance(output, dict):
        text = output.get("text")
        if isinstance(text, str) and text.strip():
            return text
        return json.dumps(output)
    if isinstance(output, list):
        chunks = [part if isinstance(part, str) else output_text(part) for part in output]
        return "\n".join(chunk for chunk in chunks if chunk)
    text = getattr(output, "text", None)
    if isinstance(text, str) and text.strip():
        return text
    content = getattr(output, "content", None)
    if content is not None and content is not output:
        rendered = output_text(content)
        if rendered:
            return rendered
    return str(output)


def _json_dict(text: str) -> dict | None:
    start = text.find("{")
    end = text.rfind("}")
    if start < 0 or end <= start:
        return None
    try:
        data = json.loads(text[start:end + 1])
    except json.JSONDecodeError:
        return None
    return data if isinstance(data, dict) else None


_STEP_ERRORS = {
    "remote_unavailable", "remote_stale", "remote_buttons", "remote_override", "estop",
    "phone_stale", "image_stale", "livox_stale", "depth_stale", "bridge_unavailable",
}
_REMOTE_STOPS = {"estop", "remote_override", "remote_buttons"}


def _is_step_tool(name: str) -> bool:
    leaf = name.replace(":", ".").replace("/", ".").split(".")[-1]
    return leaf == "step"


def _looks_like_step(name: str, data: dict) -> bool:
    if _is_step_tool(name):
        return True
    if "accepted" in data or "command_topic" in data or "stick_topic" in data:
        return True
    return data.get("error") in _STEP_ERRORS


@dataclass
class StepReport:
    ok: bool
    duration_s: float = 0.0
    error: str = ""
    lx: float = 0.0
    ly: float = 0.0
    rx: float = 0.0
    deadline_monotonic_s: float | None = None


def _step_payload(text: str) -> dict:
    """Read the step result, including the text block wrapped around an MCP tool result."""
    data = _json_dict(text) or {}
    nested = data.get("text")
    if isinstance(nested, str):
        inner = _json_dict(nested)
        if isinstance(inner, dict):
            return inner
    return data


def step_report_from_outputs(outputs: list[tuple[str, str]]) -> StepReport | None:
    """Use the last successful step. Any refusal cancels the segment."""
    accepted: StepReport | None = None
    for name, text in outputs:
        data_preview = _step_payload(text)
        if not _looks_like_step(name, data_preview):
            continue
        data = data_preview
        if data.get("ok") is False or data.get("accepted") is False:
            return StepReport(ok=False, error=str(data.get("error") or "step_rejected"))
        try:
            duration = float(data.get("duration_s", 1.5))
            lx = float(data.get("lx", 0.0))
            ly = float(data.get("ly", 0.0))
            rx = float(data.get("rx", 0.0))
        except (TypeError, ValueError):
            return StepReport(ok=False, error="step_rejected")
        deadline = None
        try:
            value = float(data.get("deadline_monotonic_s"))
            if math.isfinite(value) and value >= 0:
                deadline = value
        except (TypeError, ValueError):
            pass
        accepted = StepReport(ok=True, duration_s=duration, lx=lx, ly=ly, rx=rx,
                              deadline_monotonic_s=deadline)
    return accepted


@dataclass
class CycleAction:
    kind: str
    seconds: float = 0.0
    message: str = ""
    summary: str = ""


@dataclass
class NavigationSession:
    """Legacy round/verdict policy for old clients and recordings.

    Active navigation is orchestrated by autonomous.RoundContext and agent.navigate;
    it does not apply the old prefetch, confirmation or search-stop rules here.
    """
    goal: str
    max_cycles: int = 0
    max_unseen: int = 4
    max_stuck: int = 3
    max_missed_steps: int = 3
    settle_s: float = 0.4
    cycles: int = 0
    steps: int = 0
    unseen: int = 0
    stuck: int = 0
    missed_steps: int = 0
    pending_arrival: bool = False
    target: str = ""
    last_visual: tuple[str, str] | None = None
    last_summary: str = "尚未开始。"
    history: list[str] = field(default_factory=list)
    max_search_observations: int = 8
    max_search_no_progress: int = 3
    search_observations: int = 0
    search_no_progress: int = 0
    search_directions: list[tuple[float, float]] = field(default_factory=list)
    search_records: list[str] = field(default_factory=list)
    _seen_pocket_stamps: set[int] = field(default_factory=set, repr=False)

    @staticmethod
    def _pocket_position(value) -> tuple[float, float] | None:
        if not isinstance(value, dict):
            return None
        position = []
        for name in ("pan_deg", "tilt_deg"):
            number = value.get(name)
            if isinstance(number, bool) or not isinstance(number, (int, float)):
                return None
            try:
                number = float(number)
            except (OverflowError, ValueError):
                return None
            if not math.isfinite(number):
                return None
            position.append(number)
        return position[0], position[1]

    @staticmethod
    def _position_text(position: tuple[float, float] | None) -> str:
        if position is None:
            return "未知"
        return f"pan={position[0]:g}° tilt={position[1]:g}°"

    def _note_pocket_observations(self, observations) -> tuple[bool, str]:
        """Keep compact tool evidence, never a model-provided claim or an image.

        Readback jitter within half a degree is the same view. A direction is
        visited only after a successful image with a previously unseen stamp.
        Stamps survive body movement so old frames cannot restart a scan.
        """
        progress = False
        records = []
        if not isinstance(observations, (list, tuple)):
            return progress, ""
        for observation in observations:
            if not isinstance(observation, dict):
                continue
            requested = self._pocket_position(observation.get("requested_position"))
            reported = self._pocket_position(observation.get("reported_position"))
            stamp = observation.get("stamp_ns")
            if isinstance(stamp, bool) or not isinstance(stamp, int) or not 0 < stamp <= 2**63 - 1:
                stamp = None
            new_stamp = stamp is not None and stamp not in self._seen_pocket_stamps
            if stamp is not None:
                self._seen_pocket_stamps.add(stamp)
            if observation.get("ok") is not True:
                outcome = "取图失败"
            elif reported is None:
                outcome = "回读角度无效"
            elif stamp is None:
                outcome = "图像时间戳无效"
            elif not new_stamp:
                outcome = "重复帧，不计进展"
            elif any(abs(reported[0] - pan) <= 0.5 and abs(reported[1] - tilt) <= 0.5
                     for pan, tilt in self.search_directions):
                outcome = "重复方向，不计进展"
            else:
                self.search_directions.append(reported)
                progress = True
                outcome = "新方向新图"
            resolution = observation.get("resolution")
            resolution = resolution if resolution in ("low", "hd", "both") else "未知"
            record = (
                f"Pocket 3 请求 {self._position_text(requested)}；"
                f"回读 {self._position_text(reported)}；{resolution}；"
                f"stamp_ns={stamp if stamp is not None else '未知'}；{outcome}"
            )
            error = observation.get("error")
            if isinstance(error, str) and error.strip():
                record += "；error=" + " ".join(error.split())[:120]
            records.append(record)
        self.search_records.extend(records)
        self.search_records[:] = self.search_records[-8:]
        return progress, "。".join(records)

    def _reset_search(self) -> None:
        self.search_observations = 0
        self.search_no_progress = 0
        self.search_directions.clear()
        self.search_records.clear()

    def _search_context(self) -> str:
        directions = "；".join(self._position_text(position) for position in self.search_directions) or "尚无确认的新方向新图"
        recent = "\n".join(self.search_records[-2:]) or "无"
        return (
            "云台搜索记录（仅来自已调用工具的回读，不是本轮实时状态；机身运动后清空旧方向）：\n"
            f"已看方向：{directions}\n"
            f"静止观察 {self.search_observations}/{self.max_search_observations} 轮，"
            f"连续无新方向新图 {self.search_no_progress}/{self.max_search_no_progress} 轮。\n"
            f"最近云台结果：{recent}"
        )

    def prompt(self) -> str:
        recent = "\n".join(f"- {item}" for item in self.history[-4:]) or "- 无"
        target = self.target or "尚未锁定。第一圈根据用户任务，在画面里锁定参照物。"
        pending = "上一圈判断用户任务已经完成。这一圈不要调用 step，只重新观察并确认。" if self.pending_arrival else "还没有待确认的到达。"
        return f"""用户任务：{self.goal}
锁定参照：{target}
{pending}
最近几圈：
{recent}
{self._search_context()}

只完成用户已选择的direct任务，自己选择传感器，不自动切换后端。用必要且尽量少的信息快速决策，依据充分即行动，尽量走宽敞道路和大路。结合Pocket相机和手机、导航计算路线及参考资料等信息，规划终点和必要中间阶段，尽量做有依据的长距离规划。按各来源的新鲜度、可靠性和位置关系判断；相机视角有限、导航依赖定位，未知区域不当空闲。
终点和必要中间点先根据现有信息确定相对自身的位置；需要提交map目标时，用雷达返回的当前pose.yaw（弧度）将机身相对前/左位移旋转到map坐标系，再加pose.x/y合成绝对x/y并直接下发，无需查看雷达图；不将机身位移直接加到map坐标上，仍遵守本会话既定后端。
只按工具说明收发信息和指令，不读源码、日志或进程，不分析故障原因或排障，不修改、启动或重启服务。信息缺失或报错时按返回状态用现有信息继续决策，不凭空设点、不据此结束任务；关键依据缺失时等待必要新信息。不重发相同动作或无变化轮询，必要新信息和未知回执查询仍可读取，不绕过底层停止。
Pocket 3相机安装高度距地面约1.55米，配有独立可转动云台，可持续转动获取更广泛的信息；pan用于看左右、tilt用于抬头/低头，roll表示画面倾斜且当前只读；可用observe_pocket3_image、observe_pocket3_image_hd读取普通或高清图，observe_pocket3_state读取角度和可写范围，observe_pocket3_at转向后取图，set_pocket3_control调整云台或变焦。角度是设备绝对角，不直接等于机身方向；控制须遵循实时范围，未知回执先读状态，不盲目重发。不要调用 observe_livox。
本轮已预取手机普通图，成功即用，不重复读取；失败可选其他必要来源，不分析原因。细节用observe_phone_image_hd，脚前外观用observe_realsense_color，深度用observe_d435；center_m仅中心像素距离。旧图不当新观测；必要历史图用observe_phone_history(cycle)，未必每轮都有。
可按需用手机、联网检索或地图接口，核验地点和坐标来源；实时定位以观测为准。set_phone_navigation_target用已核验GCJ02，start_navigation=true才请求步行导航；已有匹配导航或结果未知时可直接读observe_phone_navigation，核对目标ID及ok/fresh/navigable，不盲目重发。地理方位非机身方向，定位须核对精度与新鲜度，步行ETA非动作时长。

lx右移、ly前进、rx右转；运控死区是 0.15。时长按距离/预计速度选择1.0 到 60.0 秒，60秒只是上限；策略未知满杆初始参考0.5米/秒，非实测。D435策略限幅0.8 m/s、0.8 rad/s，不保证实际位移或转角。底层负责步态、平衡与落脚；台阶任务规划接近、对正和前进。
每轮最多一个step，信息够用即行动，运动不与观测混批；不增加等待或停顿来分析。调用 step 之前写简短原因，并放入reason；手柄、急停和显式暂停优先。末行：
VLN {{"verdict":"step","place":"center","range":"far","reason":"任务依据"}}
verdict 只能是 step、confirm、arrived。place用left、center、right、unseen；range用far、mid、near。
画面满足任务时先confirm且不step，下一圈仍满足再arrived。"""

    def observe_cycle(self, verdict: dict, step: StepReport | None, pocket_observations=None) -> CycleAction:
        self.cycles += 1
        if self.max_cycles > 0 and self.cycles > self.max_cycles:
            return self.stop(f"已走 {self.steps} 段，达到轮数上限 {self.max_cycles}")
        search_progress, pocket_summary = self._note_pocket_observations(pocket_observations)
        if step is not None and not step.ok:
            if step.error in _REMOTE_STOPS:
                return self.stop(f"step 被拒绝：{step.error}")
            summary = (
                f"第 {self.cycles} 圈 step 未被接受：{step.error}。"
                f"导航继续。下一圈按任务改用其他传感器，再决定要不要移动。"
            )
            if pocket_summary:
                summary += pocket_summary
            self._remember(summary)
            return CycleAction("again", summary=summary)
        if step is not None:
            if step.lx == 0.0 and step.ly == 0.0 and step.rx == 0.0:
                return self._after_observation(verdict, step, search_progress, pocket_summary)
            return self._after_step(verdict, step, pocket_summary)
        return self._after_look(verdict, pocket_summary)

    def _after_step(self, verdict: dict, step: StepReport, pocket_summary: str = "") -> CycleAction:
        if not step.ok:
            return self.stop(f"step 被拒绝：{step.error}")
        self._reset_search()
        self.pending_arrival = False
        self.missed_steps = 0
        self.stuck = 0
        self.last_visual = None
        self.unseen = 0
        self.steps += 1
        self._see(verdict)
        summary = (
            f"第 {self.cycles} 圈发出摇杆 lx={step.lx:.2f} ly={step.ly:.2f} rx={step.rx:.2f}，"
            f"保持 {step.duration_s:.1f} 秒。参照 {verdict['place']}，距离 {verdict['range']}。{verdict['reason']}"
        )
        if pocket_summary:
            summary += pocket_summary
        self._remember(summary)
        return self._wait_for_step(step, summary)

    def _after_observation(self, verdict: dict, step: StepReport, progress: bool, pocket_summary: str) -> CycleAction:
        self.pending_arrival = False
        self.missed_steps = 0
        self.unseen = 0
        self.stuck = 0
        self.last_visual = None
        if verdict["place"] not in {"unseen", "unknown"}:
            self._see(verdict)
        self.search_observations += 1
        self.search_no_progress = 0 if progress else self.search_no_progress + 1
        summary = (
            f"第 {self.cycles} 圈全零 step：机身保持静止，观察 {step.duration_s:.1f} 秒，"
            f"不计运动段。静止搜索 {self.search_observations}/{self.max_search_observations} 轮，"
            f"连续无新方向新图 {self.search_no_progress}/{self.max_search_no_progress} 轮。"
            f"参照 {verdict['place']}，距离 {verdict['range']}。{verdict['reason']}"
        )
        if pocket_summary:
            summary += pocket_summary
        else:
            summary += "本轮没有有效的云台取图记录。"
        self._remember(summary)
        if self.search_no_progress >= self.max_search_no_progress:
            return self.stop(f"云台静止搜索连续 {self.search_no_progress} 轮没有新方向新图，保持机身静止并结束搜索")
        if self.search_observations >= self.max_search_observations:
            return self.stop(f"达到云台静止搜索 {self.max_search_observations} 轮上限，保持机身静止并结束搜索")
        return self._wait_for_step(step, summary)

    def _wait_for_step(self, step: StepReport, summary: str) -> CycleAction:
        wait_s = step.duration_s + self.settle_s
        if step.deadline_monotonic_s is not None:
            # The bridge and Agent share this robot's monotonic clock. The model's
            # final response runs while the gate is already executing the command.
            wait_s = max(0.0, step.deadline_monotonic_s + self.settle_s - time.monotonic())
        return CycleAction("wait", wait_s, summary=summary)

    def _after_look(self, verdict: dict, pocket_summary: str = "") -> CycleAction:
        self._see(verdict)
        if self.unseen >= self.max_unseen:
            return self.stop("连续多圈看不到用户任务里的参照物")
        visual = (verdict["place"], verdict["range"])
        if self.last_visual == visual and visual != ("unknown", "unknown"):
            self.stuck += 1
        else:
            self.stuck = 0
        self.last_visual = visual
        if claims_arrival(verdict):
            if self.pending_arrival:
                return self.stop(f"已完成用户任务。{verdict['reason']}", success=True)
            self.pending_arrival = True
            summary = f"第 {self.cycles} 圈待确认：当前画面符合用户任务。{verdict['reason']}"
            if pocket_summary:
                summary += pocket_summary
            self._remember(summary)
            return CycleAction("again", summary=summary)
        self.pending_arrival = False
        if self.stuck >= self.max_stuck:
            return self.stop("连续多圈画面没有变化，停止以免原地蹭行")
        if verdict["verdict"] in {"", "step"}:
            self.missed_steps += 1
            if self.missed_steps >= self.max_missed_steps:
                return self.stop("连续多圈没有调用 step，也没有确认到达")
            summary = (
                f"第 {self.cycles} 圈没有调用 step。下一圈仍需寻找时，转动云台取图后用全零 step 保持机身静止；"
                "找到目标再规划运动，已到达用 confirm。"
            )
            if pocket_summary:
                summary += pocket_summary
            self._remember(summary)
            return CycleAction("again", summary=summary)
        summary = f"第 {self.cycles} 圈尚未完成用户任务。参照 {verdict['place']}，距离 {verdict['range']}。{verdict['reason']}"
        if pocket_summary:
            summary += pocket_summary
        self._remember(summary)
        return CycleAction("again", summary=summary)

    def _see(self, verdict: dict) -> None:
        if verdict["place"] in {"unseen", "unknown"}:
            self.unseen += 1
            return
        self.unseen = 0
        if not self.target:
            self.target = verdict["reason"] or self.goal

    def _remember(self, summary: str) -> None:
        self.last_summary = summary
        self.history.append(summary)

    def stop(self, reason: str, success: bool = False) -> CycleAction:
        prefix = "导航成功" if success else "导航结束"
        message = f"{prefix}：{reason}（共 {self.steps} 段）"
        self._remember(message)
        return CycleAction("stop", message=message, summary=message)
