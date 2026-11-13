#!/usr/bin/env python3
"""Jev drive: a vision-only walking experiment.

Each step: take the newest chest camera picture, send it to TypeSafe Jev with
the task and the rules, let Jev pick one of seven movements, run that movement
open-loop at the speed and for the time set in config.toml, stop, look again.
No lidar data is used for deciding, and nothing avoids obstacles.

  drive.py --task "..."                      decide only: show what Jev would do, send no motion
  drive.py --task "..." --go                 actually move the robot
  drive.py --task "..." --replay DIR [-n N]  decide on recorded .jpg frames
"""
from __future__ import annotations

import argparse
import fcntl
import json
import math
import os
import signal
import statistics
import sys
import threading
import time
import tomllib
from dataclasses import dataclass
from pathlib import Path

import policy
from agent_harness.motion_plan import MovePlanError, plan_move  # vln_demo: the calibrated joystick table
from bridge import DEFAULT_ENDPOINT, Bridge
from jev_client import DEFAULT_MODEL, JevClient, JevError, load_key, resolve_proxy  # jev_watch

HERE = Path(__file__).resolve().parent
RUNTIME_DIR = HERE.parent / ".runtime" / "jev_drive"
ACTION_TEXT = {"forward": "前进", "backward": "后退", "left": "左移", "right": "右移",
               "turn_left": "左转", "turn_right": "右转", "stop": "停止"}
HELD_TEXT = {"stop": "Jev 选择停止", "low_confidence": "把握不足", "stairs_ahead": "前方可能是楼梯"}
# One step runs blind from start to finish, so its length is bounded.
MAX_ACTION_S = 3.0
FRAME_POLL_S = 0.2


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Move:
    name: str
    speed: float
    unit: str
    duration_s: float
    hold_s: float      # how long the joystick is held: duration plus the startup lag
    wire: list
    plan: dict

    def text(self):
        return "{:g} {} × {:g} s".format(self.speed, self.unit, self.duration_s)


@dataclass(frozen=True)
class Settings:
    moves: dict
    min_confidence: float
    stairs_block: float
    stop_count: int
    hold_limit: int
    max_steps: int
    max_seconds: float
    settle_s: float
    frame_timeout_s: float
    api_timeout_s: float
    api_failure_limit: int
    rules: tuple


def _positive(table, key, where):
    value = table.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ConfigError("{}.{} 必须是正数".format(where, key))
    return float(value)


def plan_action(name, table):
    """One configured movement as a joystick segment, or ConfigError."""
    where = "actions." + name
    if not isinstance(table, dict):
        raise ConfigError("缺少 [{}]".format(where))
    duration = _positive(table, "duration_s", where)
    if duration > MAX_ACTION_S:
        raise ConfigError("{}.duration_s 最长 {:g} 秒".format(where, MAX_ACTION_S))
    sign = -1.0 if name in ("backward", "right", "turn_right") else 1.0
    if name in ("turn_left", "turn_right"):
        speed, unit = _positive(table, "speed_deg_s", where), "°/s"
        segment = {"turn_deg": sign * speed * duration, "turn_speed_deg_s": speed}
    else:
        speed, unit = _positive(table, "speed_m_s", where), "m/s"
        segment = {("left_m" if name in ("left", "right") else "forward_m"): sign * speed * duration,
                   "speed_m_s": speed}
    try:
        plan, wire = plan_move([segment])
    except MovePlanError as exc:
        raise ConfigError("{}: {}".format(where, exc)) from exc
    notes = plan["segments"][0]["notes"]
    if notes:
        # The planner would clamp the speed or the controller would barely
        # respond; either way the robot would not do what the file says.
        raise ConfigError("{} 的速度 {:g} {} 不在可用范围内（{}），范围见 config.toml 开头".format(
            where, speed, unit, ", ".join(notes)))
    return Move(name, speed, unit, duration, plan["total_duration_s"], wire, plan)


def load_settings(path):
    try:
        with open(path, "rb") as handle:
            data = tomllib.load(handle)
    except (OSError, tomllib.TOMLDecodeError) as exc:
        raise ConfigError("读不了配置 {}: {}".format(path, exc)) from exc
    actions = data.get("actions") if isinstance(data.get("actions"), dict) else {}
    moves = {name: plan_action(name, actions.get(name)) for name in policy.ACTIONS if name != "stop"}
    try:
        decision, limits, timing = data["decision"], data["limits"], data["timing"]
        rules = tuple(str(rule) for rule in data.get("task", {}).get("rules", []))
        return Settings(
            moves=moves,
            min_confidence=float(decision["min_confidence"]), stairs_block=float(decision["stairs_block"]),
            stop_count=int(decision["stop_count"]), hold_limit=int(decision["hold_limit"]),
            max_steps=int(limits["max_steps"]), max_seconds=float(limits["max_seconds"]),
            settle_s=float(timing["settle_s"]), frame_timeout_s=float(timing["frame_timeout_s"]),
            api_timeout_s=float(timing["api_timeout_s"]), api_failure_limit=int(timing["api_failure_limit"]),
            rules=rules)
    except (KeyError, TypeError, ValueError) as exc:
        raise ConfigError("配置 {} 缺少或写错了一项: {}".format(path, exc)) from exc


class ReplayFrames:
    """Recorded frames in name order, each handed out once."""

    def __init__(self, paths, clock_ns=time.monotonic_ns):
        self.paths, self.clock_ns, self.index = list(paths), clock_ns, 0

    def frame(self):
        if self.index >= len(self.paths):
            return {"ok": False, "error": "replay_finished", "finished": True}
        path = self.paths[self.index]
        self.index += 1
        return {"ok": True, "jpeg": path.read_bytes(), "received_ns": self.clock_ns(), "source": str(path)}


class Recorder:
    """The run's log: run.json, steps.jsonl, the pictures decided on, and the console lines."""

    def __init__(self, session_dir, out=sys.stderr, wall=time.time):
        self.session_dir, self.out, self.wall = session_dir, out, wall
        session_dir.mkdir(parents=True, exist_ok=True)
        (session_dir / "frames").mkdir(exist_ok=True)
        self._log = open(session_dir / "steps.jsonl", "a", encoding="utf-8", buffering=1)

    def say(self, text):
        print(text, file=self.out, flush=True)

    def header(self, document):
        (self.session_dir / "run.json").write_text(json.dumps(document, ensure_ascii=False, indent=1),
                                                   encoding="utf-8")

    def event(self, event, **fields):
        self._log.write(json.dumps({"t": round(self.wall(), 3), "event": event, **fields},
                                   ensure_ascii=False, separators=(",", ":")) + "\n")

    def step(self, record, frame):
        reference = frame.get("source")
        if reference is None:
            reference = "frames/{:06d}.jpg".format(record["step"])
            (self.session_dir / reference).write_bytes(frame["jpeg"])
        self.event("step", frame=reference, **record)
        line = "[{:02d}] {} 把握{:.2f}".format(record["step"], ACTION_TEXT[record["action"]], record["confidence"])
        if record["stairs"] >= 0.3:
            line += " 楼梯{:.2f}".format(record["stairs"])
        if record["held"]:
            line += " → 不动：" + HELD_TEXT[record["held"]]
        elif "outcome" in record:
            outcome = record["outcome"]
            line += " → 执行 " + record["move"]["text"]
            if outcome["status"] != "finished":
                line += "，未完成：{} {}".format(outcome["status"], outcome.get("reason") or "")
        else:
            line += " → 只决策，会执行 " + record["move"]["text"]
        self.say(line + "  （决策 {:.2f} s）".format(record["latency_ms"] / 1000))

    def close(self):
        self._log.close()


class Driver:
    """Look, ask, move, stop, look again. `outlet` is None when only deciding."""

    def __init__(self, source, client, outlet, recorder, settings, task, rules, *, enforce_limits=None,
                 clock=time.monotonic, clock_ns=time.monotonic_ns, sleep=time.sleep, stopped=lambda: False):
        self.source, self.client, self.outlet, self.recorder = source, client, outlet, recorder
        self.settings, self.context = settings, policy.context(task, rules)
        # Limits and end conditions exist to bound real motion; a decide-only
        # session keeps watching until the operator or the recording ends it.
        self.enforce_limits = (outlet is not None) if enforce_limits is None else enforce_limits
        self.clock, self.clock_ns, self.sleep, self.stopped = clock, clock_ns, sleep, stopped
        self.decisions = self.executed = 0
        self.latencies, self.cycles, self.counts = [], [], {}

    def run(self):
        """Run until something ends it; returns why."""
        try:
            return self._loop()
        finally:
            if self.outlet is not None:
                # Whatever ended the run, no step of it may keep moving the robot.
                self.outlet.cancel("jev_drive ended")

    def _loop(self):
        settings = self.settings
        started = self.clock()
        not_before_ns = 0
        stops = holds = failures = 0
        while True:
            if self.stopped():
                return "operator_stop"
            if self.enforce_limits and self.decisions >= settings.max_steps:
                return "max_steps"
            if self.enforce_limits and self.clock() - started >= settings.max_seconds:
                return "max_seconds"
            cycle_started = self.clock()
            frame, why = self._next_frame(not_before_ns)
            if frame is None:
                return why
            # Whatever happens next, this picture is not decided on twice.
            not_before_ns = frame["received_ns"]
            try:
                result = self.client.ask(frame["jpeg"], policy.questions(), self.context)
            except JevError as error:
                failures += 1
                self.recorder.event("api_error", kind=error.kind, status=error.status, detail=error.detail[:200],
                                    consecutive=failures)
                self.recorder.say("Jev 请求失败（{}{}），这一步不动".format(
                    error.kind, " HTTP {}".format(error.status) if error.status else ""))
                if error.kind == "auth":
                    return "api_key_refused"
                if self.enforce_limits and failures >= settings.api_failure_limit:
                    return "api_unavailable"
                self.sleep(min(2.0, 0.5 * failures))
                continue
            failures = 0
            decision = policy.decide(result["answers"], settings.min_confidence, settings.stairs_block)
            self.decisions += 1
            self.latencies.append(result["latency_s"])
            self.counts[decision.action] = self.counts.get(decision.action, 0) + 1
            record = {"step": self.decisions, "action": decision.action, "confidence": decision.confidence,
                      "probabilities": decision.probabilities, "stairs": decision.stairs, "held": decision.held,
                      "latency_ms": round(result["latency_s"] * 1000),
                      "frame_age_ms": round((self.clock_ns() - frame["received_ns"]) / 1e6),
                      "tokens": result.get("input_tokens")}
            if decision.execute is None:
                self.recorder.step(record, frame)
                if decision.held == "stop":
                    stops, holds = stops + 1, 0
                    if self.enforce_limits and stops >= settings.stop_count:
                        return "jev_stop"
                else:
                    stops, holds = 0, holds + 1
                    if self.enforce_limits and holds >= settings.hold_limit:
                        return "undecided"
                continue
            stops = holds = 0
            move = settings.moves[decision.execute]
            record["move"] = {"speed": move.speed, "unit": move.unit, "duration_s": move.duration_s,
                              "hold_s": move.hold_s, "text": move.text()}
            if self.outlet is None:
                self.recorder.step(record, frame)
                continue
            outcome = self._execute(decision, move)
            record["outcome"] = {key: outcome[key] for key in ("status", "reason")}
            record["cycle_s"] = round(self.clock() - cycle_started, 2)
            self.recorder.step(record, frame)
            if outcome["status"] != "finished":
                return "step_{}:{}".format(outcome["status"], outcome["reason"])
            self.executed += 1
            self.cycles.append(record["cycle_s"])
            # The next decision needs a picture taken after the robot stopped.
            not_before_ns = outcome["ended_ns"] + int(settings.settle_s * 1e9)

    def _next_frame(self, not_before_ns):
        """A picture that arrived after not_before_ns: (frame, None) or (None, why not)."""
        deadline = self.clock() + self.settings.frame_timeout_s + max(0.0, (not_before_ns - self.clock_ns()) / 1e9)
        problem = "no_frame"
        while not self.stopped():
            frame = self.source.frame()
            if frame.get("finished"):
                return None, "replay_finished"
            if frame["ok"] and frame["received_ns"] > not_before_ns:
                return frame, None
            if not frame["ok"]:
                problem = frame.get("error") or "no_frame"
            if self.clock() >= deadline:
                return None, "no_camera:" + ("camera_stalled" if frame["ok"] else problem)
            self.sleep(FRAME_POLL_S)
        return None, "operator_stop"

    def _execute(self, decision, move):
        """Run one step to its end: {"status", "reason", "ended_ns"}."""
        request_id = "{}_{:04d}".format(self.outlet.owner, self.decisions)
        reply = self.outlet.step(request_id, move.wire, move.plan, "jev_drive {} confidence {:.2f}".format(
            decision.action, decision.confidence))
        if reply.get("accepted") is not True:
            # Refused outright (takeover, pause, outlet down), or no clear answer.
            unknown = bool(reply.get("transport_unknown") or reply.get("command_outcome_unknown")
                           or "accepted" not in reply or reply.get("error") == "navigation_service_timeout")
            return {"status": "unknown" if unknown else "rejected", "reason": str(reply.get("error")),
                    "ended_ns": self.clock_ns()}
        self.sleep(float(reply.get("duration_s") or move.hold_s))
        deadline = self.clock() + 2.0
        while True:
            if self.stopped():
                self.outlet.cancel("operator stop")
                return {"status": "cancelled", "reason": "operator_stop", "ended_ns": self.clock_ns()}
            state = self.outlet.query(request_id)
            if state.get("found") and state.get("status") in ("finished", "interrupted", "cancelled", "rejected"):
                return {"status": state["status"], "reason": str(state.get("reason") or state.get("error")),
                        "ended_ns": self.clock_ns()}
            if self.clock() >= deadline:
                self.outlet.cancel("step did not report its end")
                return {"status": "unknown", "reason": "no_end_reported", "ended_ns": self.clock_ns()}
            self.sleep(0.1)

    def summary(self, reason):
        result = {"ended": reason, "decisions": self.decisions, "executed": self.executed, "actions": self.counts}
        if self.latencies:
            result["decision_p50_s"] = round(statistics.median(self.latencies), 3)
        if self.cycles:
            result["cycle_p50_s"] = round(statistics.median(self.cycles), 2)
        return result


END_TEXT = {
    "operator_stop": "操作员停止", "max_steps": "达到步数上限", "max_seconds": "达到时间上限",
    "jev_stop": "Jev 连续选择停止，认为任务结束", "undecided": "连续多步没有可执行的动作",
    "api_key_refused": "TypeSafe 密钥被拒绝", "api_unavailable": "Jev 连续请求失败",
    "replay_finished": "回放结束",
}


def end_text(reason):
    if reason.startswith("no_camera:"):
        return "拿不到新的相机画面（{}）".format(reason.split(":", 1)[1])
    if reason.startswith("step_"):
        return "动作没有正常完成（{}）；手柄接管、暂停或运控出口断开都会这样".format(reason[5:])
    return END_TEXT.get(reason, reason)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--task", required=True, help="the instruction Jev follows, in plain words")
    parser.add_argument("--rule", action="append", default=[], help="an extra rule for Jev; may be repeated")
    parser.add_argument("--go", action="store_true", help="send the movements to the robot (default: decide only)")
    parser.add_argument("--replay", type=Path, metavar="DIR", help="decide on recorded .jpg frames instead of the camera")
    parser.add_argument("-n", type=int, default=0, help="with --replay: at most this many frames, spread evenly")
    parser.add_argument("--config", type=Path, default=HERE / "config.toml")
    parser.add_argument("--max-steps", type=int, help="override limits.max_steps")
    parser.add_argument("--max-seconds", type=float, help="override limits.max_seconds")
    parser.add_argument("--model", default=DEFAULT_MODEL)
    parser.add_argument("--endpoint", default=os.environ.get("VLN_SENSOR_BRIDGE_ENDPOINT", DEFAULT_ENDPOINT))
    args = parser.parse_args(argv)
    if args.go and args.replay:
        parser.error("--go cannot be combined with --replay")

    try:
        settings = load_settings(args.config)
        proxy = resolve_proxy()
    except (ConfigError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 2
    overrides = {key: value for key, value in (("max_steps", args.max_steps), ("max_seconds", args.max_seconds))
                 if value is not None}
    if overrides:
        settings = Settings(**{**settings.__dict__, **overrides})
    rules = settings.rules + tuple(args.rule)
    key = load_key()
    if not key:
        print("没有 TypeSafe 密钥：设置 TYPESAFE_API_KEY，或写入 ~/.config/typesafe/api_key（权限 600）。", file=sys.stderr)
        return 2

    mode = "replay" if args.replay else "go" if args.go else "decide_only"
    session_dir = RUNTIME_DIR / (time.strftime("%Y-%m-%d_%H-%M-%S") + "_" + mode)
    bridge = lock = None
    if args.replay:
        paths = sorted(args.replay.resolve().glob("*.jpg"))
        if args.n and len(paths) > args.n:
            paths = paths[::len(paths) // args.n][:args.n]
        if not paths:
            print("{} 里没有 .jpg".format(args.replay), file=sys.stderr)
            return 2
        source = ReplayFrames(paths)
    else:
        source = bridge = Bridge(args.endpoint)
    if args.go:
        lock_dir = Path("/tmp/longan-jev-{}".format(os.getuid()))
        lock_dir.mkdir(mode=0o700, parents=True, exist_ok=True)
        lock = open(lock_dir / "drive.lock", "w")
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            print("已有一个 jev_drive 在控制机器人。", file=sys.stderr)
            return 73
        ready, reason = bridge.outlet()
        if not ready:
            print("不能开始：{}".format({
                "actuator_bridge_not_seen": "直控出口没有运行（先按启动手册启动运控和雷达导航的 --actuate）",
                "actuator_bridge_stale": "直控出口状态过期", "manual_takeover": "手柄正在接管",
                "paused": "已暂停", "sdk_not_ready": "运控未就绪",
                "controller_not_ready": "官方运控不在行走状态",
                "lidar_route_pending": "雷达导航队列里还有目标，它会在两步之间带着机器人走；先结束那个导航任务",
            }.get(reason, reason)), file=sys.stderr)
            return 1

    stop = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.set())
    recorder = Recorder(session_dir)
    recorder.header({"mode": mode, "task": args.task, "rules": list(rules), "model": args.model,
                     "policy_version": policy.VERSION, "questions": policy.questions(),
                     "started_unix": round(time.time(), 3), "owner": bridge.owner if bridge else None,
                     "settings": {**{key: value for key, value in settings.__dict__.items() if key not in ("moves", "rules")},
                                  "moves": {name: move.text() for name, move in settings.moves.items()}}})
    recorder.say("任务：{}".format(args.task))
    for rule in rules:
        recorder.say("规则：{}".format(rule))
    recorder.say("动作：" + "，".join("{} {}".format(ACTION_TEXT[name], move.text())
                                    for name, move in settings.moves.items()))
    if args.go:
        recorder.say("将实际控制机器人：最多 {} 步、{:g} 秒。不避障；手柄接管随时可以打断。".format(
            settings.max_steps, settings.max_seconds))
        for remaining in (3, 2, 1):
            recorder.say("{} 秒后开始，Ctrl+C 取消".format(remaining))
            if stop.wait(1.0):
                recorder.say("已取消，没有下发任何动作。")
                recorder.close()
                return 130
    else:
        recorder.say("只决策，不下发动作。" + ("" if args.replay else "加 --go 才会控制机器人。按 Ctrl+C 结束。"))

    client = JevClient(key, args.model, proxy, settings.api_timeout_s)
    driver = Driver(source, client, bridge if args.go else None, recorder, settings, args.task, rules,
                    sleep=stop.wait, stopped=stop.is_set)
    reason = "error"
    try:
        reason = driver.run()
    finally:
        client.close()
        summary = driver.summary(reason)
        recorder.event("end", **summary)
        recorder.say("结束：{}。决策 {} 次，执行 {} 步。记录在 {}".format(
            end_text(reason), summary["decisions"], summary["executed"], session_dir))
        recorder.close()
        print(json.dumps(summary, ensure_ascii=False), flush=True)
    return 0 if reason in ("jev_stop", "max_steps", "max_seconds", "operator_stop", "replay_finished") else 1


if __name__ == "__main__":
    sys.exit(main())
