#!/usr/bin/env python3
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

"""Dry-run-by-default four-policy G1 deployment entry point."""

from __future__ import annotations

import argparse
import csv
import json
import time
from pathlib import Path

import numpy as np
import onnxruntime as ort
import rclpy
import yaml
from instinct_onboard.agents.base import AgentStatus, ColdStartAgent
from instinct_onboard.agents.leggedlab_agent import LeggedLabAgent
from instinct_onboard.agents.multi_policy import MultiPolicyController, MultiPolicyState
from instinct_onboard.agents.parkour_agent import ParkourAgent, ParkourStandAgent
from instinct_onboard.crouch import CrouchPosture, limit_posture_velocity
from instinct_onboard.joystick import UnitreeJoyStick
from instinct_onboard.policy_config import load_policy_config
from instinct_onboard.ros_nodes.unitree import UnitreeNode
from instinct_onboard.ros_nodes.zmq_camera import ZMQCamera
from std_msgs.msg import String
from unitree_api.msg import Request, Response

HIKING_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "configs/g1_four_policies.yaml"


def _resolve_path(value: str) -> str:
    path = Path(value)
    return str(path if path.is_absolute() else (HIKING_ROOT / path).resolve())


def _axis(value: float, deadband: float, scale: float) -> float:
    if abs(value) <= deadband:
        return 0.0
    return float(np.sign(value) * (abs(value) - deadband) / (1.0 - deadband) * scale)


def _call_motion_switcher(node, publisher, api_id: int) -> dict:
    request = Request()
    request.header.identity.id = time.monotonic_ns()
    request.header.identity.api_id = api_id
    response_box = {}

    def response_callback(response):
        if response.header.identity.id == request.header.identity.id:
            response_box["response"] = response

    subscription = node.create_subscription(
        Response,
        "/api/motion_switcher/response",
        response_callback,
        1,
    )
    publisher.publish(request)
    deadline = time.monotonic() + 5.0
    while "response" not in response_box and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_subscription(subscription)

    if "response" not in response_box:
        raise RuntimeError(f"MotionSwitcher API {api_id} timed out")
    response = response_box["response"]
    if response.header.status.code != 0:
        raise RuntimeError(
            f"MotionSwitcher API {api_id} failed with code {response.header.status.code}"
        )
    return json.loads(response.data) if response.data else {}


def _release_active_motion_mode():
    node = rclpy.create_node("hiking_motion_switcher")
    publisher = node.create_publisher(Request, "/api/motion_switcher/request", 1)
    try:
        discovery_deadline = time.monotonic() + 1.0
        while time.monotonic() < discovery_deadline:
            rclpy.spin_once(node, timeout_sec=0.1)

        mode = _call_motion_switcher(node, publisher, 1001)
        if not mode.get("name"):
            print("MotionSwitcher: motion service is already released")
            return

        print(f"MotionSwitcher: releasing active mode {mode['name']!r}")
        _call_motion_switcher(node, publisher, 1003)
        for _ in range(5):
            time.sleep(0.5)
            mode = _call_motion_switcher(node, publisher, 1001)
            if not mode.get("name"):
                print("MotionSwitcher: motion service released")
                return
        raise RuntimeError(f"MotionSwitcher still reports active mode {mode.get('name')!r}")
    finally:
        node.destroy_node()


class G1MultiPolicyNode(ZMQCamera, UnitreeNode):
    def __init__(self, config: dict, nodryrun: bool):
        self.config = config
        self.sim_step_sync = bool(config.get("sim_step_sync", False))
        self.sim_time_ns = 0
        self._pending_sim_step = None
        self._last_sim_tick = -1
        camera = config["camera"]
        robot = config["robot"]
        depth_policy = config["policies"]["d435_student"]
        with open(Path(_resolve_path(depth_policy["path"])) / "deploy.yaml", encoding="utf-8") as stream:
            depth_options = yaml.safe_load(stream).get("camera", {})
        depth_options.update(depth_policy.get("depth", {}))
        preprocess_options = {
            name: depth_options[name]
            for name in ("output_size", "min_depth_m", "max_depth_m", "norm_divisor")
            if name in depth_options
        }
        super().__init__(
            zmq_addr=camera["zmq_addr"],
            history_zmq_addr=camera.get("history_zmq_addr"),
            zmq_frame_shape=tuple(camera["raw_size"]),
            zmq_depth_scale=camera["depth_scale"],
            background_receive=True,
            depth_preprocess_options=preprocess_options,
            depth_resolution=tuple(camera["raw_size"]),
            depth_fps=camera["capture_frequency_hz"],
            low_state_topic=robot["low_state_topic"],
            low_cmd_topic=robot["low_cmd_topic"],
            imu_state_topic=robot["torso_imu_topic"],
            subscribe_secondary_imu=True,
            robot_class_name=robot["class_name"],
            joint_pos_protect_ratio=robot["joint_pos_protect_ratio"],
            computer_clip_torque=robot.get("computer_clip_torque", True),
            dryrun=not nodryrun,
        )
        self.base_velocity_cmd = np.zeros(3, dtype=np.float32)
        runtime = config.get("onnxruntime", {})
        self.session_options = ort.SessionOptions()
        self.session_options.intra_op_num_threads = int(runtime.get("intra_op_num_threads", 2))
        self.session_options.inter_op_num_threads = int(runtime.get("inter_op_num_threads", 1))
        self.session_options.execution_mode = ort.ExecutionMode.ORT_SEQUENTIAL
        self.joystick = UnitreeJoyStick(self, joy_stick_topic=robot["joystick_topic"])
        self._button_previous = {button: False for button in config["buttons"]}
        self.agents = self._load_agents()
        for agent in self.agents.values():
            if hasattr(agent, "warmup"):
                agent.warmup()
        self.controller = MultiPolicyController(
            self.agents,
            initial_policy=config["initial_policy"],
            transition_duration_s=config["transition_duration_s"],
            control_period_s=1.0 / config["control_frequency_hz"],
            event_sink=self._log_switch_event,
        )
        self.crouch_posture = CrouchPosture(config["policies"]["crouch"]["posture"]["ramp_duration_s"])
        self.crouch_exit = None
        self.policy_state_publisher = self.create_publisher(String, "/policy_state", 10)
        self.policy_io_publisher = self.create_publisher(String, "/policy_io", 10)
        self.sim_state_subscriber = self.create_subscription(String, "/sim/state", self._sim_state_callback, 10)
        self.policy_switch_subscriber = self.create_subscription(
            String, "/policy_switch_request", self._policy_switch_callback, 10
        )
        stand = self.agents[config["initial_policy"]]
        self.cold_start = ColdStartAgent(
            startup_step_size=0.2,
            ros_node=self,
            joint_target_pos=stand.default_joint_pos,
            action_terms=stand.action_terms,
            default_uncontrolled_joint_action=stand.default_uncontrolled_joint_action,
            p_gains=stand.p_gains * 2.0,
            d_gains=stand.d_gains * 2.0,
        )
        self.cold_start.reset()
        self.cold_start_complete = False
        self.latency_report_interval_s = float(config.get("latency_report_interval_s", -1))
        if self.latency_report_interval_s != -1 and self.latency_report_interval_s <= 0:
            raise ValueError("latency_report_interval_s must be positive or -1")
        self._latency_window_start = None
        self._latency_samples_ms = []

        log_dir = HIKING_ROOT / ".d435_validation"
        log_dir.mkdir(exist_ok=True)
        log_path = log_dir / f"torque_clipping_python_{time.time_ns()}.csv"
        self._torque_log = log_path.open("w", newline="", encoding="utf-8")
        self._torque_csv = csv.writer(self._torque_log)
        self._torque_csv.writerow(
            (
                "time_ns,command_index,policy,phase,dryrun,joint,node_index,motor_index,q_rad,dq_rad_s,"
                "target_before_rad,target_after_rad,kp,kd,dq_target_rad_s,tau_ff_nm,clip_tau_before_nm,"
                "clip_tau_after_nm,command_tau_before_nm,command_tau_after_nm,tau_est_nm,torque_limit_nm,"
                "joint_low_rad,joint_high_rad,target_before_outside_position_limits,"
                "target_after_outside_position_limits"
            ).split(",")
        )
        self._torque_log.flush()
        self._torque_flush_time = time.monotonic()
        self.get_logger().info(f"Torque clipping CSV: {log_path}; dryrun={self.dryrun}")

    def send_target_joint_state(self, target_joint_state):
        q, dq = self.joint_pos_.copy(), self.joint_vel_.copy()
        state = self.low_state_buffer
        send_ok = super().send_target_joint_state(target_joint_state)
        if not send_ok:
            return False
        if self.computer_clip_torque:
            before = target_joint_state.position.astype(np.float32)
            motors = [self.low_cmd_buffer.motor_cmd[m] for m in self.joint_map]
            after = np.asarray([m.q for m in motors], dtype=np.float32) * self.joint_signs
            timestamp = time.time_ns()
            phase = self.controller.state.value if self.cold_start_complete else "cold_start"
            for i in np.flatnonzero(before != after):
                motor = int(self.joint_map[i])
                kp, kd = motors[i].kp, motors[i].kd
                velocity = motors[i].dq * self.joint_signs[i]
                effort = motors[i].tau * self.joint_signs[i]
                # Match the clipper's zero-velocity, zero-feedforward torque estimate.
                tau_before = kp * (float(before[i]) - q[i]) - kd * dq[i]
                tau_after = kp * (float(after[i]) - q[i]) - kd * dq[i]
                low, high = self.joint_limits_low[i], self.joint_limits_high[i]
                self._torque_csv.writerow([
                    timestamp, self.sent_command_count, self.controller.current_policy, phase, int(self.dryrun),
                    self.sim_joint_names[i], int(i), motor, q[i], dq[i], before[i], after[i], kp, kd, velocity, effort,
                    tau_before, tau_after, tau_before + kd * velocity + effort, tau_after + kd * velocity + effort,
                    state.motor_state[motor].tau_est * self.joint_signs[i], self.torque_limits[i], low, high,
                    int(before[i] < low or before[i] > high), int(after[i] < low or after[i] > high),
                ])
        now = time.monotonic()
        if now - self._torque_flush_time >= 1.0:
            self._torque_log.flush()
            self._torque_flush_time = now
        return True


    def _load_agents(self) -> dict:
        agents = {}
        for name, policy in self.config["policies"].items():
            policy_path = _resolve_path(policy["path"])
            if policy["type"] == "hiking_stand":
                # Keep the native Hiking runtime unchanged. Its exported
                # models and timing were validated with ONNX Runtime defaults.
                agent = ParkourStandAgent(policy_path, self)
            elif policy["type"] == "hiking_parkour":
                agent = ParkourAgent(
                    policy_path,
                    self,
                    depth_vis=False,
                    pointcloud_vis=False,
                )
            elif policy["type"] == "leggedlab":
                agent = LeggedLabAgent(
                    policy_path,
                    self,
                    depth_history=self.depth_history,
                    providers=policy.get("providers"),
                    session_options=self.session_options,
                    model_path=_resolve_path(policy["model_path"]) if policy.get("model_path") else None,
                    depth_config=policy.get("depth"),
                    depth_capture_frequency_hz=self.config["camera"].get("stream_fps"),
                    backend=policy.get("backend", "onnxruntime"),
                    proprio_history_length=policy.get("proprio_history_length"),
                    engine_path=_resolve_path(policy["engine_path"]) if policy.get("engine_path") else None,
                )
                if agent.contract.imu_source != policy["imu_source"]:
                    raise ValueError(f"{name}: config and bundle IMU source differ")
            else:
                raise ValueError(f"Unknown policy type {policy['type']!r}")
            agents[name] = agent
        return agents

    def _log_switch_event(self, event):
        self.get_logger().info(json.dumps(event.__dict__, sort_keys=True))
        self._publish_policy_state({"event": event.__dict__})

    def _publish_policy_state(self, extra: dict):
        message = String()
        message.data = json.dumps(
            {
                **extra,
                "state": self.controller.state.value,
                "active": self.controller.current_policy,
                "target": self.controller.target_policy,
            },
            sort_keys=True,
        )
        self.policy_state_publisher.publish(message)

    def _request_switch(self, policy: str):
        if (self.controller.current_policy == "crouch"
                and self.controller.state == MultiPolicyState.ACTIVE
                and policy in self.agents and policy != "crouch"
                and not self.crouch_posture.upright):
            if self.controller._ready(self.agents[policy])[0]:
                self.crouch_exit = policy
            return
        source_type = self.config["policies"][self.controller.current_policy]["type"]
        target_config = self.config["policies"].get(policy)
        target_type = None if target_config is None else target_config["type"]
        native_hiking_switch = source_type.startswith("hiking_") and target_type and target_type.startswith("hiking_")
        self.controller.request_switch(policy, immediate=native_hiking_switch)

    def _policy_switch_callback(self, message: String):
        self._request_switch(message.data.strip())

    def check_buffers_ready(self):
        if not super().check_buffers_ready():
            return False
        if self.joystick.data.ly is None:
            return False
        if not self.has_received_depth_frame:
            self.refresh_camera_data()
            return False
        return True

    def start_ros_handlers(self):
        super().start_ros_handlers()
        period = 1.0 / self.config["control_frequency_hz"]
        if self.sim_step_sync:
            self.sim_step_subscriber = self.create_subscription(String, "/sim/policy_step", self._sim_step_request, 10)
            self.control_timer = self.create_timer(0.001, self._try_sim_step)
        else:
            self.control_timer = self.create_timer(period, self._control_tick)
        self.get_logger().info(
            f"Four-policy controller ready; dryrun={self.dryrun}, initial={self.config['initial_policy']}"
        )

    def _sim_step_request(self, message):
        step = json.loads(message.data)
        if step["tick"] > self._last_sim_tick:
            self._pending_sim_step = step

    def _sim_state_callback(self, message):
        if not self.sim_step_sync:
            self.sim_time_ns = round(json.loads(message.data)["sim_time_s"] * 1e9)

    def _try_sim_step(self):
        step = self._pending_sim_step
        if step is None:
            return
        if not hasattr(self, "low_state_buffer") or self.low_state_buffer.tick < step["tick"]:
            return
        self.refresh_camera_data()
        latest = self.depth_history.latest
        if latest is None or latest.frame_id < step["depth_frame_id"]:
            return
        self.sim_time_ns = step["sim_time_ns"]
        self._pending_sim_step = None
        self._last_sim_tick = step["tick"]
        self._control_tick()

    def _command(self) -> np.ndarray:
        data = self.joystick.data
        config = self.config["command"]
        policy_command = self.config["policies"][self.controller.current_policy].get("command", {})
        linear_scale = policy_command.get(
            "forward_scale" if data.ly >= 0 else "backward_scale", config["linear_scale"]
        )
        lateral_scale = policy_command.get("lateral_scale", config["lateral_scale"])
        yaw_scale = policy_command.get("yaw_scale", config["yaw_scale"])
        return np.asarray(
            [
                _axis(data.ly, config["deadband"], linear_scale),
                _axis(-data.lx, config["deadband"], lateral_scale),
                _axis(-data.rx, config["deadband"], yaw_scale),
            ],
            dtype=np.float32,
        )

    def _handle_switch_buttons(self):
        for button, policy in self.config["buttons"].items():
            pressed = bool(getattr(self.joystick.data, button))
            if pressed and not self._button_previous[button]:
                self._request_switch(policy)
            self._button_previous[button] = pressed

    def _record_control_latency(self, started: float):
        now = time.monotonic()
        elapsed_ms = (now - started) * 1000.0
        period_ms = 1000.0 / self.config["control_frequency_hz"]
        if elapsed_ms > period_ms:
            self.get_logger().warn(f"Control deadline missed: {elapsed_ms:.2f} ms")

        if self.latency_report_interval_s == -1:
            return
        if self._latency_window_start is None:
            self._latency_window_start = now
        self._latency_samples_ms.append(elapsed_ms)
        window_s = now - self._latency_window_start
        if window_s < self.latency_report_interval_s:
            return
        samples = np.asarray(self._latency_samples_ms)
        missed = int(np.count_nonzero(samples > period_ms))
        self.get_logger().info(
            f"Control latency ({window_s:.1f}s, n={len(samples)}): "
            f"mean={samples.mean():.2f} ms, p95={np.percentile(samples, 95):.2f} ms, "
            f"max={samples.max():.2f} ms, deadline_missed={missed}/{len(samples)}"
        )
        self._latency_samples_ms.clear()
        self._latency_window_start = now

    def _control_tick(self):
        started = time.monotonic()
        if not self.cold_start_complete:
            self.refresh_camera_data()
            target, status = self.cold_start.step()
            if not self.send_target_joint_state(target):
                raise RuntimeError("Cold-start command publish failed")
            self.controller.observe_only(np.zeros(3, dtype=np.float32), target)
            if status != AgentStatus.Working:
                self.cold_start_complete = True
                self.get_logger().info("Cold start complete; hiking_stand is active")
                self._publish_policy_state({"event": {"kind": "cold_start_complete"}})
            self._record_control_latency(started)
            return

        self._handle_switch_buttons()
        crouch = self.agents["crouch"]
        if self.controller.current_policy == "crouch" and self.controller.state == MultiPolicyState.ACTIVE:
            crouch.posture_command[0] = self.crouch_posture.step(
                self.crouch_exit is None, 1.0 / self.config["control_frequency_hz"]
            )
            if self.crouch_exit is not None and self.crouch_posture.upright:
                requested, self.crouch_exit = self.crouch_exit, None
                self._request_switch(requested)
        else:
            self.crouch_posture.reset()
            crouch.posture_command[:] = 0.0
        command = self._command()
        if self.crouch_exit is not None:
            command[:] = 0.0
        if self.controller.current_policy == "crouch":
            posture_config = self.config["policies"]["crouch"]["posture"]
            command = limit_posture_velocity(command, crouch.posture_command[0, 0],
                posture_config["low_speed_limit"], posture_config["low_yaw_limit"])
        if self.controller.state == MultiPolicyState.TRANSITION:
            command[:] = 0.0
        self.base_velocity_cmd = command
        active = self.controller.current_policy
        active_type = self.config["policies"][active]["type"]
        native_hiking_active = self.controller.state == MultiPolicyState.ACTIVE and active_type.startswith("hiking_")
        if native_hiking_active:
            if active_type == "hiking_stand":
                self.refresh_camera_data()
            target, _status = self.agents[active].step()
        else:
            self.refresh_camera_data()
            target = self.controller.step(command)
        if not self.send_target_joint_state(target):
            raise RuntimeError("Policy command publish failed")
        if self.config.get("record_policy_io"):
            agent = self.agents[self.controller.current_policy]
            latest = (
                agent.last_depth_frame
                if isinstance(agent, LeggedLabAgent) and agent.contract.policy_type == "depth"
                else self.depth_history.latest
            )
            payload = {
                "sim_time_ns": self.sim_time_ns,
                "active": self.controller.current_policy,
                "command": command.tolist(),
                "nominal_target": target.position.tolist(),
                "sent_target": [float(self.low_cmd_buffer.motor_cmd[i].q) for i in range(29)],
                "depth_frame_id": latest.frame_id if latest else None,
                "capture_time_ns": latest.capture_time_ns if latest else None,
            }
            if isinstance(agent, LeggedLabAgent):
                payload["proprio_frame"] = agent._history[-1].tolist()
                payload["raw_action"] = agent._last_raw_action.tolist()
            message = String()
            message.data = json.dumps(payload)
            self.policy_io_publisher.publish(message)
        if native_hiking_active:
            self.controller.observe_inactive(command, active, target)
        self._record_control_latency(started)

    def destroy_node(self):
        self._torque_log.close()
        super().destroy_node()
        for agent in self.agents.values():
            session = getattr(agent, "session", None)
            if hasattr(session, "close"):
                session.close()


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument(
        "--nodryrun",
        action="store_true",
        help="Publish commands to the configured real lowcmd topic",
    )
    return parser.parse_args()


def main():
    args = parse_args()
    config = load_policy_config(args.config)
    if config.get("schema_version") != 1:
        raise ValueError("Unsupported four-policy config schema")
    rclpy.init()
    if args.nodryrun:
        _release_active_motion_mode()
    node = G1MultiPolicyNode(config, nodryrun=args.nodryrun)
    try:
        node.start_ros_handlers()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
