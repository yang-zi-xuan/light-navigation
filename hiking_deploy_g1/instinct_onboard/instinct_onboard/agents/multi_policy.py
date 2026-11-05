# Copyright (c) 2022-2026, The Isaac Lab Project Developers.
# All rights reserved.
# Original code is licensed under BSD-3-Clause.
#
# Copyright (c) 2025-2026, The Legged Lab Project Developers.
# All rights reserved.
# Modifications are licensed under BSD-3-Clause.
#
# This file contains code derived from Isaac Lab Project (BSD-3-Clause license)
# with modifications by Legged Lab Project (BSD-3-Clause license).

from __future__ import annotations

import time
from collections.abc import Callable
from dataclasses import dataclass
from enum import Enum
from typing import Any

import numpy as np
from instinct_onboard.target_joint_state import TargetJointState


class MultiPolicyState(str, Enum):
    ACTIVE = "active"
    TRANSITION = "transition"
    FAULT = "fault"


@dataclass(frozen=True)
class SwitchEvent:
    timestamp_ns: int
    kind: str
    source: str
    target: str
    reason: str = ""


def blend_target_joint_states(source: TargetJointState, target: TargetJointState, weight: float) -> TargetJointState:
    if source.num_joints != target.num_joints:
        raise ValueError("Cannot blend target states with different joint counts")
    weight = float(np.clip(weight, 0.0, 1.0))
    return TargetJointState(
        position=(1.0 - weight) * source.position + weight * target.position,
        velocity=(1.0 - weight) * source.velocity + weight * target.velocity,
        effort=(1.0 - weight) * source.effort + weight * target.effort,
        kp=(1.0 - weight) * source.kp + weight * target.kp,
        kd=(1.0 - weight) * source.kd + weight * target.kd,
    ).as_dtype(np.float32)


class MultiPolicyController:
    """One-publisher controller for preloaded policies and smooth transitions."""

    def __init__(
        self,
        agents: dict[str, Any],
        initial_policy: str,
        transition_duration_s: float = 0.6,
        control_period_s: float = 0.02,
        event_sink: Callable[[SwitchEvent], None] | None = None,
    ):
        if initial_policy not in agents:
            raise KeyError(initial_policy)
        if transition_duration_s <= 0.0 or control_period_s <= 0.0:
            raise ValueError("Transition duration and control period must be positive")
        self.agents = dict(agents)
        self.current_policy = initial_policy
        self.target_policy: str | None = None
        self.state = MultiPolicyState.ACTIVE
        self.transition_ticks = max(1, int(round(transition_duration_s / control_period_s)))
        self.transition_tick = 0
        self.tick_id = 0
        self.last_nominal_target: TargetJointState | None = None
        self.event_sink = event_sink
        self.events: list[SwitchEvent] = []

    def _event(self, kind: str, target: str, reason: str = "") -> None:
        event = SwitchEvent(time.monotonic_ns(), kind, self.current_policy, target, reason)
        self.events.append(event)
        if self.event_sink is not None:
            self.event_sink(event)

    @staticmethod
    def _ready(agent: Any) -> tuple[bool, str]:
        result = agent.ready() if hasattr(agent, "ready") else True
        if isinstance(result, tuple):
            return bool(result[0]), str(result[1])
        return bool(result), "ready" if result else "not ready"

    def request_switch(self, target: str, *, immediate: bool = False) -> bool:
        self._event("request", target)
        if self.state == MultiPolicyState.FAULT:
            self._event("reject", target, "controller is in fault state")
            return False
        if target not in self.agents:
            self._event("reject", target, "unknown policy")
            return False
        if self.state == MultiPolicyState.TRANSITION:
            self._event("reject", target, "transition already in progress")
            return False
        if target == self.current_policy:
            self._event("reject", target, "policy is already active")
            return False
        ready, reason = self._ready(self.agents[target])
        if not ready:
            self._event("reject", target, reason)
            return False
        # Native Hiking's immediate switch resets its local state. Blended
        # switches preserve continuously maintained target observations.
        if immediate and hasattr(self.agents[target], "reset"):
            self.agents[target].reset()
        if immediate:
            old_policy = self.current_policy
            self._event("start", target)
            self.current_policy = target
            self.target_policy = None
            self.state = MultiPolicyState.ACTIVE
            event = SwitchEvent(time.monotonic_ns(), "complete", old_policy, target, "")
            self.events.append(event)
            if self.event_sink is not None:
                self.event_sink(event)
            return True
        self.target_policy = target
        self.transition_tick = 0
        self.state = MultiPolicyState.TRANSITION
        self._event("start", target)
        return True

    def observe_inactive(self, command: np.ndarray, active_policy: str, nominal_target: TargetJointState) -> None:
        """Maintain standby histories after the active command was published.

        Keeping this work off the active policy's read/infer/publish path
        preserves the native controller latency while still preparing the
        other policies for a later transition.
        """
        command = np.asarray(command, dtype=np.float32)
        for name, agent in self.agents.items():
            if name == active_policy:
                continue
            agent.update_observation(
                tick_id=self.tick_id,
                command=command,
                q_nominal_node=nominal_target.position,
                exclusive_control=False,
            )
        self.last_nominal_target = nominal_target.copy()
        self.tick_id += 1

    def _update_all(self, command: np.ndarray) -> None:
        nominal_position = None if self.last_nominal_target is None else self.last_nominal_target.position
        for name, agent in self.agents.items():
            agent.update_observation(
                tick_id=self.tick_id,
                command=command,
                q_nominal_node=nominal_position,
                exclusive_control=(self.state == MultiPolicyState.ACTIVE and name == self.current_policy),
            )

    def observe_only(self, command: np.ndarray, nominal_target: TargetJointState) -> None:
        """Advance all histories while cold-start owns the sole command."""
        if self.state == MultiPolicyState.FAULT:
            raise RuntimeError("Multi-policy controller is in fault state")
        self.last_nominal_target = nominal_target.copy()
        self._update_all(np.asarray(command, dtype=np.float32))
        self.tick_id += 1

    @staticmethod
    def _infer(agent: Any) -> TargetJointState:
        if hasattr(agent, "infer"):
            return agent.infer()
        target, _status = agent.step()
        return target

    @staticmethod
    def _commit(agent: Any, exclusive_control: bool) -> None:
        if hasattr(agent, "commit_output"):
            agent.commit_output(exclusive_control=exclusive_control)

    def step(self, command: np.ndarray) -> TargetJointState:
        if self.state == MultiPolicyState.FAULT:
            raise RuntimeError("Multi-policy controller is in fault state")
        command = np.asarray(command, dtype=np.float32)
        try:
            self._update_all(command)
            source_agent = self.agents[self.current_policy]
            source_target = self._infer(source_agent)
            if self.state == MultiPolicyState.ACTIVE:
                output = source_target
                self._commit(source_agent, exclusive_control=True)
            else:
                target_agent = self.agents[self.target_policy]
                target_target = self._infer(target_agent)
                self.transition_tick += 1
                phase = min(1.0, self.transition_tick / self.transition_ticks)
                weight = phase * phase * (3.0 - 2.0 * phase)
                output = blend_target_joint_states(source_target, target_target, weight)
                if phase >= 1.0:
                    self._commit(source_agent, exclusive_control=False)
                    self._commit(target_agent, exclusive_control=True)
                    old_policy = self.current_policy
                    self.current_policy = self.target_policy
                    self.target_policy = None
                    self.state = MultiPolicyState.ACTIVE
                    event = SwitchEvent(
                        time.monotonic_ns(),
                        "complete",
                        old_policy,
                        self.current_policy,
                        "",
                    )
                    self.events.append(event)
                    if self.event_sink is not None:
                        self.event_sink(event)
                else:
                    self._commit(source_agent, exclusive_control=False)
                    self._commit(target_agent, exclusive_control=False)
            if not output.isfinite_all:
                raise RuntimeError("Controller produced a non-finite target")
        except Exception as exc:
            self.state = MultiPolicyState.FAULT
            self._event("fault", self.target_policy or self.current_policy, str(exc))
            raise
        self.last_nominal_target = output.copy()
        self.tick_id += 1
        return output
