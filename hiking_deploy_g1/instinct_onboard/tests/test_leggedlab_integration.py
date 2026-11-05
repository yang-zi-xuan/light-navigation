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

import tempfile
import time
import unittest
from unittest.mock import patch
from pathlib import Path

import numpy as np
import yaml
from instinct_onboard.agents.leggedlab_agent import LeggedLabAgent, joint_permutation
from instinct_onboard.agents.multi_policy import MultiPolicyController, MultiPolicyState
from instinct_onboard.ros_nodes.depth_history import (
    DepthFrame,
    DepthFrameHistory,
    build_d435_history,
    preprocess_d435_depth,
)
from instinct_onboard.target_joint_state import TargetJointState


class _ModelValue:
    def __init__(self, name, shape):
        self.name = name
        self.shape = shape


class _Session:
    def __init__(self, inputs, action=None):
        self._inputs = [_ModelValue(name, shape) for name, shape in inputs.items()]
        self._outputs = [_ModelValue("actions", [1, 29])]
        self.action = np.arange(29, dtype=np.float32)[None] if action is None else action
        self.last_inputs = None

    def get_inputs(self):
        return self._inputs

    def get_outputs(self):
        return self._outputs

    def run(self, _outputs, inputs):
        self.last_inputs = inputs
        return [self.action]


class _Node:
    def __init__(self, names):
        self.sim_joint_names = names
        self.joint_pos_ = np.arange(29, dtype=np.float32)
        self.joint_vel_ = np.arange(29, dtype=np.float32) + 100.0

    def get_imu_observation(self, source):
        assert source == "pelvis"
        return (
            np.array([1.0, 0.0, 0.0, 0.0]),
            np.array([1.0, 2.0, 3.0]),
            time.monotonic_ns(),
        )

    def project_gravity(self, _quaternion):
        return np.array([0.0, 0.0, -1.0], dtype=np.float32)

    def state_age_s(self):
        return 0.0


def _write_bundle(root: Path, policy_type="blind"):
    names = [f"joint_{index}" for index in range(29)]
    policy_names = list(reversed(names))
    model_path = root / "policy.onnx"
    model_path.write_bytes(b"fake")
    inputs = {"proprio_history": [1, 1920 if policy_type == "blind" else 960]}
    history_length = 20 if policy_type == "blind" else 10
    if policy_type == "depth":
        inputs["depth_history"] = [1, 4, 48, 85]
    config = {
        "schema_version": 1,
        "policy_type": policy_type,
        "model": {"file": "policy.onnx", "inputs": inputs, "output": "actions"},
        "joints": {
            "policy_order": policy_names,
            "node_order": names,
            "default_pos": [0.0] * 29,
            "default_vel": [0.0] * 29,
            "stiffness": [100.0] * 29,
            "damping": [2.0] * 29,
            "node_to_motor_sign": [1.0] * 29,
        },
        "action": {"scale": 0.25, "clip": 100.0},
        "proprio": {"history_length": history_length, "imu_source": "pelvis"},
    }
    if policy_type == "depth":
        config["camera"] = {
            "output_size": [85, 48],
            "history_length": 4,
            "stride": 3,
            "min_depth_m": 0.2,
            "max_depth_m": 5.0,
        }
    with (root / "deploy.yaml").open("w") as stream:
        yaml.safe_dump(config, stream)
    return names, policy_names, inputs


class DepthHistoryTests(unittest.TestCase):
    def test_temporal_offsets_after_ring_wrap(self):
        offsets = (0, 4, 8, 16, 32, 64)
        history = DepthFrameHistory(capacity=65)
        for index in range(140):
            history.append(DepthFrame(
                index, round(index / 60 * 1e9), 0,
                np.full((48, 85), index / 100, np.float32), "mujoco_sim_time",
            ))
        frames = history.sample(6, sample_offsets=offsets)
        self.assertEqual([frame.frame_id for frame in frames], [139, 135, 131, 123, 107, 75])
        self.assertTrue(history.is_ready(
            6, sample_offsets=offsets, capture_frequency_hz=60,
            max_age_s=0.1, now_ns=round(139 / 60 * 1e9),
        ))
        depth = build_d435_history(history, history_length=6, sample_offsets=offsets)
        np.testing.assert_allclose(depth[:, 0, 0], np.array([139, 135, 131, 123, 107, 75]) / 500)
        self.assertFalse(history.is_ready(
            6, sample_offsets=offsets, capture_frequency_hz=30,
        ))
        history._frames = type(history._frames)(
            (frame for frame in history._frames if frame.frame_id != 107), maxlen=65
        )
        history.append(DepthFrame(140, round(140 / 60 * 1e9), 0, np.ones((48, 85)), "mujoco_sim_time"))
        with self.assertRaises(RuntimeError):
            history.sample(6, sample_offsets=(0, 4, 8, 16, 33, 64))

    def test_preprocessed_history_reuses_frames_without_image_work(self):
        options = dict(output_size=(7, 1), min_depth_m=0.3, max_depth_m=3.0, norm_divisor=3.0)
        history = DepthFrameHistory(preprocess_options=options)
        for frame_id in range(10):
            depth = np.full((2, 14), 0.3 + frame_id * 0.1, dtype=np.float32)
            history.append(DepthFrame(frame_id, frame_id, time.monotonic_ns(), depth))
        frames = history.sample()
        expected = np.stack([preprocess_d435_depth(frame.depth_m, **options) for frame in frames])
        with patch("instinct_onboard.ros_nodes.depth_history.preprocess_d435_depth", side_effect=AssertionError):
            np.testing.assert_array_equal(build_d435_history(history, **options), expected)
            np.testing.assert_array_equal(build_d435_history(history, **options), expected)
        self.assertEqual(len(history), 10)
        self.assertEqual([frame.frame_id for frame in frames], [9, 6, 3, 0])
        self.assertFalse(frames[0].processed_depth.flags.writeable)

    def test_capture_age_is_checked_even_after_a_fresh_arrival(self):
        history = DepthFrameHistory()
        now = time.monotonic_ns()
        for i in range(10):
            history.append(
                DepthFrame(i, now - 10_000_000_000 + i * 16_666_667, now, np.ones((48, 85), dtype=np.float32))
            )
        self.assertFalse(history.is_ready(max_age_s=0.1, capture_frequency_hz=60))

    def test_sim_capture_age_uses_sim_clock_and_checks_history_spacing(self):
        history = DepthFrameHistory()
        for i in range(10):
            history.append(
                DepthFrame(
                    i, i * 16_666_667, time.monotonic_ns(), np.ones((48, 85), dtype=np.float32), "mujoco_sim_time"
                )
            )
        self.assertTrue(history.is_ready(max_age_s=0.1, now_ns=160_000_000, capture_frequency_hz=60))
        self.assertFalse(history.is_ready(max_age_s=0.1, now_ns=500_000_000, capture_frequency_hz=60))
        self.assertFalse(history.is_ready(max_age_s=0.1))
        self.assertFalse(history.is_ready(max_age_s=0.1, now_ns=160_000_000, capture_frequency_hz=30))

    def test_d435_boundaries_and_history_order(self):
        values = np.array([[0.0, -1.0, np.nan, np.inf, 0.2, 5.0, 5.1]], dtype=np.float32)
        output = preprocess_d435_depth(values, output_size=(7, 1))
        np.testing.assert_allclose(output, [[0.0, 0.0, 0.0, 0.0, 0.04, 1.0, 0.0]])

        history = DepthFrameHistory(capacity=10)
        for frame_id in range(10):
            frame = DepthFrame(
                frame_id=frame_id,
                capture_time_ns=frame_id,
                arrival_time_ns=time.monotonic_ns(),
                depth_m=np.full((48, 85), frame_id / 10.0, dtype=np.float32),
            )
            self.assertTrue(history.append(frame))
        sampled = build_d435_history(history)
        np.testing.assert_allclose(sampled[:, 0, 0], [0.18, 0.12, 0.06, 0.0])
        self.assertFalse(history.append(frame))
        self.assertEqual(history.duplicate_frames, 1)

        missing = DepthFrameHistory(capacity=10)
        for frame_id in (0, 1, 2, 3, 4, 5, 6, 8, 9, 10):
            missing.append(
                DepthFrame(
                    frame_id=frame_id,
                    capture_time_ns=frame_id,
                    arrival_time_ns=time.monotonic_ns(),
                    depth_m=np.ones((48, 85), dtype=np.float32),
                )
            )
        self.assertFalse(missing.is_ready())
        with self.assertRaisesRegex(RuntimeError, "missing required capture ids"):
            missing.sample()


class LeggedLabAgentTests(unittest.TestCase):
    def test_temporal_input_shapes_and_proprio_order(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            names, _, _ = _write_bundle(root, "depth")
            history = DepthFrameHistory()
            offsets = (0, 4, 8, 16, 32, 64)
            for index in range(65):
                history.append(DepthFrame(index, time.monotonic_ns(), 0, np.ones((48, 85))))
            session = _Session({"proprio_history": [1, 4800], "depth_history": [1, 6, 48, 85]})
            session._outputs += [_ModelValue("height_map", [1, 512]), _ModelValue("velocity", [1, 3])]
            agent = LeggedLabAgent(
                str(root), _Node(names), depth_history=history, session=session,
                proprio_history_length=50,
                depth_config={"history_length": 6, "sample_offsets": offsets},
            )
            for tick in range(55):
                agent.update_observation(tick, np.array([tick, 0, 0], np.float32))
            np.testing.assert_array_equal(agent._history[:, 6], np.arange(5, 55))
            now = time.monotonic_ns()
            for index, frame in enumerate(history._frames):
                object.__setattr__(frame, "capture_time_ns", now - round((64 - index) / 60 * 1e9))
            agent.infer()
            self.assertEqual(session.last_inputs["proprio_history"].shape, (1, 4800))
            self.assertEqual(session.last_inputs["depth_history"].shape, (1, 6, 48, 85))

    def test_target_joint_state_rejects_infinity(self):
        fields = [np.zeros(29, dtype=np.float32) for _ in range(5)]
        target = TargetJointState(*fields)
        self.assertTrue(target.isfinite_all)
        target.position[3] = np.inf
        self.assertFalse(target.isfinite_all)

    def test_name_mapping_observation_and_action(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            node_names, policy_names, inputs = _write_bundle(root)
            session = _Session(inputs)
            node = _Node(node_names)
            agent = LeggedLabAgent(str(root), node, session=session)
            agent.update_observation(1, np.array([0.4, -0.1, 0.2], dtype=np.float32))
            ready, _reason = agent.ready()
            self.assertTrue(ready)
            target = agent.infer()

            expected_policy_joint_pos = node.joint_pos_[::-1]
            frame = session.last_inputs["proprio_history"].reshape(20, 96)[-1]
            np.testing.assert_allclose(frame[:9], [1.0, 2.0, 3.0, 0.0, 0.0, -1.0, 0.4, -0.1, 0.2])
            np.testing.assert_allclose(frame[9:38], expected_policy_joint_pos)
            np.testing.assert_allclose(target.position, (np.arange(29, dtype=np.float32) * 0.25)[::-1])
            with self.assertRaises(RuntimeError):
                agent.update_observation(1, np.zeros(3, dtype=np.float32))

    def test_joint_mapping_rejects_non_bijection(self):
        with self.assertRaises(ValueError):
            joint_permutation(["a", "a"], ["a", "b"])

    def test_policy_to_node_joint_sign_applies_both_directions(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            node_names, _policy_names, inputs = _write_bundle(root)
            manifest_path = root / "deploy.yaml"
            manifest = yaml.safe_load(manifest_path.read_text())
            manifest["joints"]["node_to_motor_sign"][0] = -1.0
            manifest_path.write_text(yaml.safe_dump(manifest))
            node = _Node(node_names)
            node.joint_pos_ += 1.0
            session = _Session(inputs)
            agent = LeggedLabAgent(str(root), node, session=session)
            agent.update_observation(1, np.zeros(3, dtype=np.float32))
            target = agent.infer()

            frame = session.last_inputs["proprio_history"].reshape(20, 96)[-1]
            self.assertEqual(frame[37], -1.0)
            self.assertEqual(target.position[0], -7.0)


class _Policy:
    def __init__(self, value):
        self.value = value
        self.observed_ticks = []
        self.commits = []

    def ready(self):
        return True, "ready"

    def update_observation(self, tick_id, **_kwargs):
        self.observed_ticks.append(tick_id)

    def infer(self):
        values = np.full(29, self.value, dtype=np.float32)
        return TargetJointState(values, np.zeros(29), np.zeros(29), np.ones(29), np.ones(29))

    def commit_output(self, exclusive_control):
        self.commits.append(exclusive_control)


class MultiPolicyTests(unittest.TestCase):
    def test_blended_switch_preserves_observed_history(self):
        source, target = _Policy(0), _Policy(1)
        target.reset = lambda: target.observed_ticks.clear()
        controller = MultiPolicyController({"source": source, "target": target}, "source")
        controller.step(np.zeros(3))
        self.assertTrue(controller.request_switch("target"))
        self.assertEqual(target.observed_ticks, [0])
        controller.step(np.zeros(3))
        self.assertEqual(target.observed_ticks, [0, 1])

    def test_observation_failure_enters_fault(self):
        policy = _Policy(0)

        def fail_update(*_args, **_kwargs):
            raise RuntimeError("stale lowstate")

        policy.update_observation = fail_update
        controller = MultiPolicyController({"only": policy}, "only")
        with self.assertRaisesRegex(RuntimeError, "stale lowstate"):
            controller.step(np.zeros(3, dtype=np.float32))
        self.assertEqual(controller.state, MultiPolicyState.FAULT)
        self.assertEqual(controller.events[-1].kind, "fault")

    def test_all_twelve_directed_switches(self):
        names = ["hiking_stand", "hiking_parkour", "lsio", "d435_student"]
        for source in names:
            for target in names:
                if source == target:
                    continue
                policies = {name: _Policy(index) for index, name in enumerate(names)}
                controller = MultiPolicyController(
                    policies,
                    source,
                    transition_duration_s=0.04,
                    control_period_s=0.02,
                )
                self.assertTrue(controller.request_switch(target))
                first = controller.step(np.zeros(3, dtype=np.float32))
                second = controller.step(np.zeros(3, dtype=np.float32))
                self.assertEqual(controller.current_policy, target)
                self.assertEqual(controller.state, MultiPolicyState.ACTIVE)
                self.assertTrue(np.all(first.position >= min(names.index(source), names.index(target))))
                np.testing.assert_allclose(second.position, names.index(target))
                for policy in policies.values():
                    self.assertEqual(policy.observed_ticks, [0, 1])


if __name__ == "__main__":
    unittest.main()
