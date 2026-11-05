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

import hashlib
import os
import time
from pathlib import Path
from dataclasses import dataclass
from typing import Any

import numpy as np
import yaml
from instinct_onboard.ros_nodes.depth_history import (
    DepthFrameHistory,
    build_d435_history,
)
from instinct_onboard.target_joint_state import TargetJointState

SCHEMA_VERSION = 1
PROPRIO_FRAME_DIM = 96
ACTION_DIM = 29


def _array(config: dict, name: str, length: int) -> np.ndarray:
    value = np.asarray(config[name], dtype=np.float32)
    if value.shape != (length,):
        raise ValueError(f"deploy.yaml field '{name}' must have shape ({length},), got {value.shape}")
    if not np.isfinite(value).all():
        raise ValueError(f"deploy.yaml field '{name}' contains NaN or Inf")
    return value


def _sha256(path: str) -> str:
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def joint_permutation(source_names: list[str], destination_names: list[str]) -> np.ndarray:
    """Indices that reorder a source-order array into destination order."""
    if len(source_names) != len(set(source_names)):
        raise ValueError("Source joint names are not unique")
    if len(destination_names) != len(set(destination_names)):
        raise ValueError("Destination joint names are not unique")
    if set(source_names) != set(destination_names):
        missing = sorted(set(destination_names) - set(source_names))
        extra = sorted(set(source_names) - set(destination_names))
        raise ValueError(f"Joint-name sets differ; missing={missing}, extra={extra}")
    source_index = {name: index for index, name in enumerate(source_names)}
    return np.asarray([source_index[name] for name in destination_names], dtype=np.int64)


@dataclass(frozen=True)
class LeggedLabContract:
    policy_type: str
    model_path: str
    model_sha256: str
    input_shapes: dict[str, tuple[int, ...]]
    output_name: str
    policy_joint_names: list[str]
    node_joint_names: list[str]
    default_joint_pos: np.ndarray
    default_joint_vel: np.ndarray
    stiffness: np.ndarray
    damping: np.ndarray
    policy_to_node_sign: np.ndarray
    action_scale: np.ndarray
    action_clip: float
    proprio_history_length: int
    imu_source: str
    state_max_age_s: float
    depth_max_age_s: float
    depth_output_size: tuple[int, int]
    depth_history_length: int
    depth_stride: int
    depth_sample_offsets: tuple[int, ...]
    depth_capture_frequency_hz: float
    depth_min_m: float
    depth_max_m: float
    depth_norm_divisor: float

    @classmethod
    def load(
        cls,
        bundle_dir: str,
        model_path: str | None = None,
        depth_config: dict | None = None,
        depth_capture_frequency_hz: float | None = None,
        proprio_history_length: int | None = None,
    ) -> LeggedLabContract:
        manifest_path = os.path.join(bundle_dir, "deploy.yaml")
        with open(manifest_path, encoding="utf-8") as stream:
            config = yaml.safe_load(stream)
        if config.get("schema_version") != SCHEMA_VERSION:
            raise ValueError(f"Unsupported deploy schema {config.get('schema_version')}; expected {SCHEMA_VERSION}")
        policy_type = config.get("policy_type")
        if policy_type not in {"blind", "depth", "crouch"}:
            raise ValueError(f"policy_type must be 'blind', 'depth' or 'crouch', got {policy_type!r}")

        model = config["model"]
        bundle_model_path = os.path.join(bundle_dir, model.get("file", "policy.onnx"))
        model_path = model_path or bundle_model_path
        if not os.path.isfile(model_path):
            raise FileNotFoundError(model_path)
        actual_hash = _sha256(model_path)
        expected_hash = model.get("sha256") if os.path.abspath(model_path) == os.path.abspath(bundle_model_path) else None
        if expected_hash and expected_hash != actual_hash:
            raise ValueError(f"Model SHA256 mismatch: expected {expected_hash}, got {actual_hash}")

        joint_names = config["joints"]
        policy_joint_names = list(joint_names["policy_order"])
        node_joint_names = list(joint_names["node_order"])
        if len(policy_joint_names) != ACTION_DIM or len(node_joint_names) != ACTION_DIM:
            raise ValueError("The G1 contract must contain exactly 29 policy and node joints")
        joint_permutation(policy_joint_names, node_joint_names)

        action = config["action"]
        scale_value = action["scale"]
        if np.isscalar(scale_value):
            action_scale = np.full(ACTION_DIM, float(scale_value), dtype=np.float32)
        else:
            action_scale = np.asarray(scale_value, dtype=np.float32)
        if action_scale.shape != (ACTION_DIM,) or not np.isfinite(action_scale).all() or (action_scale == 0).any():
            raise ValueError("action.scale must be a finite non-zero scalar or 29-vector")

        io_config = model["inputs"]
        input_shapes = {name: tuple(int(dim) for dim in shape) for name, shape in io_config.items()}
        camera = {**config.get("camera", {}), **(depth_config or {})}
        depth_output_size = tuple(int(dim) for dim in camera.get("output_size", [85, 48]))
        if len(depth_output_size) != 2 or min(depth_output_size) <= 0:
            raise ValueError("D435 output_size must be [width, height] with positive dimensions")
        depth_history_length = int(camera.get("history_length", 4))
        history_length = int(
            config["proprio"]["history_length"] if proprio_history_length is None else proprio_history_length
        )
        expected_proprio = history_length * PROPRIO_FRAME_DIM
        if proprio_history_length is not None:
            input_shapes["proprio_history"] = (1, expected_proprio)
        if input_shapes.get("proprio_history") != (1, expected_proprio):
            raise ValueError(
                f"proprio_history shape must be (1, {expected_proprio}), got {input_shapes.get('proprio_history')}"
            )
        if policy_type == "depth":
            depth_shape = (1, depth_history_length, depth_output_size[1], depth_output_size[0])
            if (
                not {"output_size", "history_length"}.intersection(depth_config or {})
                and input_shapes.get("depth_history") != depth_shape
            ):
                raise ValueError(f"D435 depth_history must have shape {depth_shape}")
            input_shapes["depth_history"] = depth_shape
        if policy_type == "blind" and set(input_shapes) != {"proprio_history"}:
            raise ValueError("Blind LSIO model must expose only proprio_history")

        if policy_type == "crouch" and input_shapes != {
            "proprio_history": (1, expected_proprio), "posture_command": (1, 2)
        }:
            raise ValueError("Crouch requires proprio_history and posture_command [1, 2]")

        depth_stride = int(camera.get("stride", 3))
        depth_sample_offsets = tuple(
            int(x) for x in camera.get("sample_offsets", range(0, depth_history_length * depth_stride, depth_stride))
        )
        if (
            len(depth_sample_offsets) != depth_history_length
            or not depth_sample_offsets
            or depth_sample_offsets[0] != 0
            or any(b <= a for a, b in zip(depth_sample_offsets, depth_sample_offsets[1:]))
        ):
            raise ValueError("Depth sample_offsets must match history_length, start at zero and increase")

        depth_min_m = float(camera.get("min_depth_m", 0.2))
        depth_max_m = float(camera.get("max_depth_m", 5.0))
        depth_norm_divisor = float(camera.get("norm_divisor", depth_max_m))
        if not (0.0 <= depth_min_m < depth_max_m and depth_norm_divisor > 0.0):
            raise ValueError("D435 depth range and normalization divisor must be positive and ordered")
        node_sign = _array(joint_names, "node_to_motor_sign", ACTION_DIM)
        node_to_policy = joint_permutation(node_joint_names, policy_joint_names)
        return cls(
            policy_type=policy_type,
            model_path=model_path,
            model_sha256=actual_hash,
            input_shapes=input_shapes,
            output_name=model.get("output", "actions"),
            policy_joint_names=policy_joint_names,
            node_joint_names=node_joint_names,
            default_joint_pos=_array(joint_names, "default_pos", ACTION_DIM),
            default_joint_vel=_array(joint_names, "default_vel", ACTION_DIM),
            stiffness=_array(joint_names, "stiffness", ACTION_DIM),
            damping=_array(joint_names, "damping", ACTION_DIM),
            # The LeggedLab USD uses URDF coordinates. Hiking's node order
            # follows its simulator convention, whose three waist axes are
            # reversed at the Unitree motor boundary.
            policy_to_node_sign=node_sign[node_to_policy],
            action_scale=action_scale,
            action_clip=float(action.get("clip", 100.0)),
            proprio_history_length=history_length,
            imu_source=str(config["proprio"]["imu_source"]),
            state_max_age_s=float(config["proprio"].get("state_max_age_s", 0.1)),
            depth_max_age_s=float(camera.get("max_age_s", 0.1)),
            depth_output_size=depth_output_size,
            depth_history_length=depth_history_length,
            depth_stride=depth_stride,
            depth_sample_offsets=depth_sample_offsets,
            depth_capture_frequency_hz=float(
                depth_capture_frequency_hz
                if depth_capture_frequency_hz is not None
                else camera.get("capture_frequency_hz", 60)
            ),
            depth_min_m=depth_min_m,
            depth_max_m=depth_max_m,
            depth_norm_divisor=depth_norm_divisor,
        )


class LeggedLabAgent:
    """Deployment adapter for LSIO and D435 student ONNX policies."""

    def __init__(
        self,
        bundle_dir: str,
        ros_node: Any,
        depth_history: DepthFrameHistory | None = None,
        session: Any | None = None,
        providers: list[str] | None = None,
        session_options: Any | None = None,
        model_path: str | None = None,
        depth_config: dict | None = None,
        depth_capture_frequency_hz: float | None = None,
        backend: str = "onnxruntime",
        proprio_history_length: int | None = None,
        engine_path: str | None = None,
    ):
        self.bundle_dir = bundle_dir
        self.ros_node = ros_node
        self.contract = LeggedLabContract.load(
            bundle_dir,
            model_path=model_path,
            depth_config=depth_config,
            depth_capture_frequency_hz=depth_capture_frequency_hz,
            proprio_history_length=proprio_history_length,
        )
        if list(ros_node.sim_joint_names) != self.contract.node_joint_names:
            raise ValueError("deploy.yaml node_order does not match ros_node.sim_joint_names")
        self.depth_history = depth_history
        if self.contract.policy_type == "depth" and depth_history is None:
            raise ValueError("D435 policy requires a DepthFrameHistory")

        if session is None and backend == "tensorrt":
            from instinct_onboard.agents.tensorrt_session import TensorRTSession

            session = TensorRTSession(engine_path or Path(self.contract.model_path).with_suffix(".engine"))
        elif session is None and backend != "onnxruntime":
            raise ValueError(f"Unknown inference backend: {backend}")
        if session is None:
            import onnxruntime as ort

            session = ort.InferenceSession(
                self.contract.model_path,
                sess_options=session_options,
                providers=providers or ["CPUExecutionProvider"],
            )
        self.session = session
        self._validate_session()

        self._node_to_policy = joint_permutation(self.contract.node_joint_names, self.contract.policy_joint_names)
        self._policy_to_node = joint_permutation(self.contract.policy_joint_names, self.contract.node_joint_names)
        self._sign_policy = self.contract.policy_to_node_sign
        self._sign_node = self._sign_policy[self._policy_to_node]
        self._history = np.zeros((self.contract.proprio_history_length, PROPRIO_FRAME_DIM), dtype=np.float32)
        self._history_count = 0
        self._last_tick_id: int | None = None
        self._last_raw_action = np.zeros(ACTION_DIM, dtype=np.float32)
        self._pending_raw_action: np.ndarray | None = None
        self.posture_command = np.zeros((1, 2), dtype=np.float32)
        self.last_depth_frame = None
        self.last_depth_read_time_ns = 0

        self.default_joint_pos = self.contract.default_joint_pos[self._policy_to_node] * self._sign_node
        self.default_joint_vel = self.contract.default_joint_vel[self._policy_to_node] * self._sign_node
        self._p_gains = self.contract.stiffness[self._policy_to_node]
        self._d_gains = self.contract.damping[self._policy_to_node]

    def _validate_session(self) -> None:
        def batch_one(shape):
            return tuple(1 if i == 0 and not isinstance(dim, int) else dim for i, dim in enumerate(shape))

        actual_inputs = {item.name: batch_one(item.shape) for item in self.session.get_inputs()}
        if actual_inputs != self.contract.input_shapes:
            raise ValueError(
                f"ONNX inputs differ from deploy.yaml: model={actual_inputs}, manifest={self.contract.input_shapes}"
            )
        outputs = self.session.get_outputs()
        action_outputs = [item for item in outputs if item.name == self.contract.output_name]
        if len(action_outputs) != 1:
            raise ValueError(
                f"ONNX output must include '{self.contract.output_name}', got {[item.name for item in outputs]}"
            )
        output_shape = batch_one(action_outputs[0].shape)
        if output_shape != (1, ACTION_DIM):
            raise ValueError(f"ONNX output shape must be (1, {ACTION_DIM}), got {output_shape}")

    @property
    def p_gains(self) -> np.ndarray:
        return self._p_gains

    @property
    def d_gains(self) -> np.ndarray:
        return self._d_gains

    @property
    def model_sha256(self) -> str:
        return self.contract.model_sha256

    def reset(self) -> None:
        self.posture_command[:] = 0.0
        self._history[:] = 0.0
        self._history_count = 0
        self._last_tick_id = None
        self._last_raw_action[:] = 0.0
        self._pending_raw_action = None

    def _state_is_fresh(self) -> bool:
        age_method = getattr(self.ros_node, "state_age_s", None)
        return age_method is None or age_method() <= self.contract.state_max_age_s

    def ready(self) -> tuple[bool, str]:
        if not self._state_is_fresh():
            return False, "lowstate is stale"
        if self._history_count < self.contract.proprio_history_length:
            return False, "proprio history is not full"
        if self.contract.policy_type == "depth" and not self.depth_history.is_ready(
            history_length=self.contract.depth_history_length,
            stride=self.contract.depth_stride,
            max_age_s=self.contract.depth_max_age_s,
            now_ns=getattr(self.ros_node, "sim_time_ns", None),
            capture_frequency_hz=self.contract.depth_capture_frequency_hz,
            sample_offsets=self.contract.depth_sample_offsets,
        ):
            return False, "depth history is not ready or is stale"
        return True, "ready"

    def update_observation(
        self,
        tick_id: int,
        command: np.ndarray,
        q_nominal_node: np.ndarray | None = None,
        exclusive_control: bool = False,
    ) -> None:
        """Append exactly one policy frame for a control tick."""
        if tick_id == self._last_tick_id:
            raise RuntimeError(f"Observation for tick {tick_id} was already appended")
        command = np.asarray(command, dtype=np.float32)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError("command must be a finite [vx, vy, wz] vector")

        quat, angular_velocity, _timestamp_ns = self.ros_node.get_imu_observation(self.contract.imu_source)
        projected_gravity = self.ros_node.project_gravity(quat)
        angular_velocity = np.asarray(angular_velocity, dtype=np.float32)
        projected_gravity = np.asarray(projected_gravity, dtype=np.float32)

        joint_pos = np.asarray(self.ros_node.joint_pos_, dtype=np.float32)[self._node_to_policy] * self._sign_policy
        joint_vel = np.asarray(self.ros_node.joint_vel_, dtype=np.float32)[self._node_to_policy] * self._sign_policy
        if exclusive_control:
            last_action = self._last_raw_action
        elif q_nominal_node is not None:
            nominal_policy = np.asarray(q_nominal_node, dtype=np.float32)[self._node_to_policy] * self._sign_policy
            last_action = (nominal_policy - self.contract.default_joint_pos) / self.contract.action_scale
        else:
            last_action = np.zeros(ACTION_DIM, dtype=np.float32)

        frame = np.concatenate((
            angular_velocity,
            projected_gravity,
            command,
            joint_pos - self.contract.default_joint_pos,
            joint_vel - self.contract.default_joint_vel,
            last_action,
        )).astype(np.float32)
        if frame.shape != (PROPRIO_FRAME_DIM,) or not np.isfinite(frame).all():
            raise RuntimeError("Constructed proprio frame has an invalid shape or non-finite values")
        if self._history_count == 0:
            self._history[:] = frame
            self._history_count = self.contract.proprio_history_length
        else:
            self._history[:-1] = self._history[1:]
            self._history[-1] = frame
            self._history_count = min(self._history_count + 1, self.contract.proprio_history_length)
        self._last_tick_id = tick_id

    def infer(self) -> TargetJointState:
        ready, reason = self.ready()
        if not ready:
            raise RuntimeError(reason)
        inputs = {"proprio_history": self._history.reshape(1, -1).astype(np.float32)}
        if self.contract.policy_type == "depth":
            frames = self.depth_history.sample(
                self.contract.depth_history_length, self.contract.depth_stride, self.contract.depth_sample_offsets
            )
            self.last_depth_frame = frames[0]
            self.last_depth_read_time_ns = time.time_ns()
            inputs["depth_history"] = build_d435_history(
                self.depth_history,
                output_size=self.contract.depth_output_size,
                history_length=self.contract.depth_history_length,
                stride=self.contract.depth_stride,
                min_depth_m=self.contract.depth_min_m,
                max_depth_m=self.contract.depth_max_m,
                norm_divisor=self.contract.depth_norm_divisor,
                frames=frames,
            )[None, ...]
        if self.contract.policy_type == "crouch":
            inputs["posture_command"] = self.posture_command
        action = np.asarray(self.session.run([self.contract.output_name], inputs)[0], dtype=np.float32).reshape(-1)
        if action.shape != (ACTION_DIM,) or not np.isfinite(action).all():
            raise RuntimeError("Policy output has an invalid shape or non-finite values")
        self._pending_raw_action = action.copy()
        executed_action = np.clip(action, -self.contract.action_clip, self.contract.action_clip)
        position_policy = self.contract.default_joint_pos + self.contract.action_scale * executed_action
        return TargetJointState(
            position=position_policy[self._policy_to_node] * self._sign_node,
            velocity=self.contract.default_joint_vel[self._policy_to_node] * self._sign_node,
            effort=np.zeros(ACTION_DIM, dtype=np.float32),
            kp=self.contract.stiffness[self._policy_to_node].copy(),
            kd=self.contract.damping[self._policy_to_node].copy(),
        )

    def commit_output(self, exclusive_control: bool) -> None:
        if exclusive_control and self._pending_raw_action is not None:
            self._last_raw_action = self._pending_raw_action
        self._pending_raw_action = None

    def step(self) -> tuple[TargetJointState, Any]:
        from instinct_onboard.agents.base import AgentStatus

        target = self.infer()
        self.commit_output(exclusive_control=True)
        return target, AgentStatus.Working

    def warmup(self) -> None:
        inputs = {name: np.zeros(shape, dtype=np.float32) for name, shape in self.contract.input_shapes.items()}
        output = np.asarray(self.session.run([self.contract.output_name], inputs)[0])
        if output.shape != (1, ACTION_DIM) or not np.isfinite(output).all():
            raise RuntimeError("Policy warmup produced an invalid output")
