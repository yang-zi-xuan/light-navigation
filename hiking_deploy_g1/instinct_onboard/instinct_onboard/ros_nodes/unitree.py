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

import time

import instinct_onboard.robot_cfgs as robot_cfgs
import numpy as np
import rclpy
from crc_module import get_crc
from instinct_onboard import utils
from instinct_onboard.ros_nodes.base import RealNode
from unitree_hg.msg import IMUState, LowCmd, LowState  # MotorState,; MotorCmd,


class UnitreeNode(RealNode):
    """This is the implementation of the Unitree robot ROS interface.

    .. note::
        Joystick / wireless-controller support is no longer built into this
        class.  Use :class:`~instinct_onboard.joystick.unitree.UnitreeJoyStick`
        in your entry script if you need joystick control.  The entry script
        should read ``joystick.data`` directly and write the derived velocity
        command into :attr:`RealNode.base_velocity_cmd` before each agent step.
    """

    def __init__(
        self,
        low_state_topic: str = "/lowstate",
        low_cmd_topic: str = "/lowcmd",
        imu_state_topic: str = "/secondary_imu",
        subscribe_secondary_imu: bool = True,
        **kwargs,
    ):
        super().__init__(node_name="unitree_node", **kwargs)
        self.low_state_topic = low_state_topic
        self.imu_state_topic = imu_state_topic if subscribe_secondary_imu else None
        # Generate a unique cmd topic so that the low_cmd will not send to the robot's motor.
        self.low_cmd_topic = (
            low_cmd_topic if not self.dryrun else low_cmd_topic + "_dryrun_" + str(np.random.randint(0, 65535))
        )

    def parse_config(self):
        super().parse_config()

        # load robot-specific configurations
        self.joint_map = getattr(robot_cfgs, self.robot_class_name).joint_map
        self.real_joint_names = getattr(robot_cfgs, self.robot_class_name).real_joint_names
        self.joint_signs = getattr(robot_cfgs, self.robot_class_name).joint_signs
        self.turn_on_motor_mode = getattr(robot_cfgs, self.robot_class_name).turn_on_motor_mode
        self.mode_pr = getattr(robot_cfgs, self.robot_class_name).mode_pr

    def start_ros_handlers(self):
        """After initializing the env and policy, register ros related callbacks and topics"""
        super().start_ros_handlers()
        self.low_cmd_publisher = self.create_publisher(LowCmd, self.low_cmd_topic, 10)
        self.low_cmd_buffer = LowCmd()
        self.low_cmd_buffer.mode_pr = self.mode_pr

        # ROS subscribers
        self.low_state_subscriber = self.create_subscription(
            LowState, self.low_state_topic, self._low_state_callback, 10
        )
        if self.imu_state_topic is not None:
            self.torso_imu_subscriber = self.create_subscription(
                IMUState, self.imu_state_topic, self._torso_imu_state_callback, 10
            )
        self.get_logger().info("ROS handlers started, waiting to receive critical low state messages.")
        if not self.dryrun:
            self.get_logger().warn(
                f"You are running the code in no-dryrun mode and publishing to '{self.low_cmd_topic}', Please keep"
                " safe."
            )
        else:
            self.get_logger().warn(
                f"You are publishing low cmd to '{self.low_cmd_topic}' because of dryrun mode, Please check and be"
                " safe."
            )
        while rclpy.ok():
            rclpy.spin_once(self)
            if self.check_buffers_ready():
                break
        self.get_logger().info("All necessary buffers received, the robot is ready to go.")

    def check_buffers_ready(self):
        """Check if all the necessary buffers are ready to use. Only used at the the end of the start_ros_handlers."""
        buffer_ready = hasattr(self, "low_state_buffer")
        if self.imu_state_topic is not None:
            buffer_ready = buffer_ready and hasattr(self, "torso_imu_buffer")
        return buffer_ready

    """
    ROS callbacks and handlers that update the buffer
    """

    def _low_state_callback(self, msg):
        """store and handle proprioception data"""
        self.get_logger().info("Low state data received.", once=True)
        self.low_state_buffer = msg  # keep the latest low state
        self.low_state_arrival_time_ns = time.monotonic_ns()
        self.pelvis_imu_arrival_time_ns = self.low_state_arrival_time_ns
        self.low_cmd_buffer.mode_machine = msg.mode_machine

        # refresh joint_pos and joint_vel
        for sim_idx in range(self.NUM_JOINTS):
            real_idx = self.joint_map[sim_idx]
            self.joint_pos_[sim_idx] = self.low_state_buffer.motor_state[real_idx].q * self.joint_signs[sim_idx]
        for sim_idx in range(self.NUM_JOINTS):
            real_idx = self.joint_map[sim_idx]
            self.joint_vel_[sim_idx] = self.low_state_buffer.motor_state[real_idx].dq * self.joint_signs[sim_idx]
        # automatic safety check
        for sim_idx in range(self.NUM_JOINTS):
            real_idx = self.joint_map[sim_idx]
            if (
                self.joint_pos_[sim_idx] > self.joint_pos_protect_high[sim_idx]
                or self.joint_pos_[sim_idx] < self.joint_pos_protect_low[sim_idx]
            ):
                self.get_logger().error(
                    f"Joint {sim_idx}(sim), {real_idx}(real) position out of range at"
                    f" {self.low_state_buffer.motor_state[real_idx].q}"
                )
                self.get_logger().error("The motors and this process shuts down.")
                self._turn_off_motors()
                raise SystemExit()

    def _torso_imu_state_callback(self, msg):
        """store and handle torso imu data"""
        self.get_logger().info("Torso IMU data received.", once=True)
        self.torso_imu_buffer = msg
        self.torso_imu_arrival_time_ns = time.monotonic_ns()

    """
    Refresh observation buffer and corresponding sub-functions
    NOTE: everything will be NON-batchwise. There is NO batch dimension in the observation.
    """

    def _get_quat_w_obs(self):
        """Get the quaternion in wxyz format from the torso IMU or low state buffer."""
        if hasattr(self, "torso_imu_buffer"):
            return np.array(self.torso_imu_buffer.quaternion, dtype=np.float32)
        else:
            return np.array(self.low_state_buffer.imu_state.quaternion, dtype=np.float32)

    def state_age_s(self) -> float:
        if not hasattr(self, "low_state_arrival_time_ns"):
            return float("inf")
        return (time.monotonic_ns() - self.low_state_arrival_time_ns) / 1e9

    def get_imu_observation(self, source: str):
        """Return ``(quaternion_wxyz, angular_velocity, arrival_time_ns)``."""
        if source == "pelvis":
            if not hasattr(self, "low_state_buffer"):
                raise RuntimeError("Pelvis IMU is not available")
            imu = self.low_state_buffer.imu_state
            timestamp_ns = self.pelvis_imu_arrival_time_ns
        elif source == "torso":
            if not hasattr(self, "torso_imu_buffer"):
                raise RuntimeError("Torso IMU is not available")
            imu = self.torso_imu_buffer
            timestamp_ns = self.torso_imu_arrival_time_ns
        else:
            raise ValueError(f"Unknown IMU source {source!r}; expected 'pelvis' or 'torso'")
        quaternion_wxyz = np.asarray(imu.quaternion, dtype=np.float32)
        angular_velocity = np.asarray(imu.gyroscope, dtype=np.float32)
        if quaternion_wxyz.shape != (4,) or angular_velocity.shape != (3,):
            raise RuntimeError(f"Invalid {source} IMU message shape")
        if not np.isfinite(quaternion_wxyz).all() or not np.isfinite(angular_velocity).all():
            raise RuntimeError(f"Non-finite {source} IMU message")
        return quaternion_wxyz, angular_velocity, timestamp_ns

    def project_gravity(self, quaternion_wxyz: np.ndarray) -> np.ndarray:
        quaternion_wxyz = np.asarray(quaternion_wxyz, dtype=np.float32)
        quaternion = np.quaternion(*quaternion_wxyz.tolist())
        return utils.quat_rotate_inverse(quaternion, self.gravity_vec).astype(np.float32)

    def _get_base_ang_vel_obs(self):
        if hasattr(self, "torso_imu_buffer"):
            return np.array(self.torso_imu_buffer.gyroscope, dtype=np.float32)
        else:
            return np.array(self.low_state_buffer.imu_state.gyroscope, dtype=np.float32)

    def _get_projected_gravity_obs(self):
        if hasattr(self, "torso_imu_buffer"):
            quat_wxyz = np.quaternion(
                self.torso_imu_buffer.quaternion[0],
                self.torso_imu_buffer.quaternion[1],
                self.torso_imu_buffer.quaternion[2],
                self.torso_imu_buffer.quaternion[3],
            )
        else:
            quat_wxyz = np.quaternion(
                self.low_state_buffer.imu_state.quaternion[0],
                self.low_state_buffer.imu_state.quaternion[1],
                self.low_state_buffer.imu_state.quaternion[2],
                self.low_state_buffer.imu_state.quaternion[3],
            )
        return utils.quat_rotate_inverse(
            quat_wxyz,
            self.gravity_vec,
        ).astype(np.float32)

    """
    Control related functions
    """

    """
    Functions that actually publish the commands and take effect
    """

    def _publish_motor_cmd(
        self,
        target_joint_pos: np.array,  # shape (NUM_JOINTS,), in simulation order
        target_joint_vel: np.array,  # shape (NUM_JOINTS,), in simulation order
        target_joint_effort: np.array,  # shape (NUM_JOINTS,), in simulation order
        p_gains: np.ndarray,  # In the order of simulation joints, not real joints
        d_gains: np.ndarray,  # In the order of simulation joints, not real joints
    ) -> bool:
        """Publish the joint commands to the robot motors in robot coordinates system.

        All arrays are in simulation order with shape (NUM_JOINTS,).
        Returns True on success, False on failure.
        """
        arrays = (target_joint_pos, target_joint_vel, target_joint_effort, p_gains, d_gains)
        if not all(np.isfinite(array).all() for array in arrays):
            self.get_logger().error("Motor command arrays contain NaN or Inf, skip sending command")
            return False

        for sim_idx in range(self.NUM_JOINTS):
            real_idx = self.joint_map[sim_idx]
            if not self.dryrun:
                self.low_cmd_buffer.motor_cmd[real_idx].mode = self.turn_on_motor_mode[sim_idx]
            self.low_cmd_buffer.motor_cmd[real_idx].q = (target_joint_pos[sim_idx] * self.joint_signs[sim_idx]).item()
            self.low_cmd_buffer.motor_cmd[real_idx].dq = (target_joint_vel[sim_idx] * self.joint_signs[sim_idx]).item()
            self.low_cmd_buffer.motor_cmd[real_idx].tau = (
                target_joint_effort[sim_idx] * self.joint_signs[sim_idx]
            ).item()
            self.low_cmd_buffer.motor_cmd[real_idx].kp = p_gains[sim_idx].item()
            self.low_cmd_buffer.motor_cmd[real_idx].kd = d_gains[sim_idx].item()

        self.low_cmd_buffer.crc = get_crc(self.low_cmd_buffer)
        self.low_cmd_publisher.publish(self.low_cmd_buffer)
        return True

    def _turn_off_motors(self):
        """Turn off the motors"""
        for sim_idx in range(self.NUM_JOINTS):
            real_idx = self.joint_map[sim_idx]
            self.low_cmd_buffer.motor_cmd[real_idx].mode = 0x00
            self.low_cmd_buffer.motor_cmd[real_idx].q = 0.0
            self.low_cmd_buffer.motor_cmd[real_idx].dq = 0.0
            self.low_cmd_buffer.motor_cmd[real_idx].tau = 0.0
            self.low_cmd_buffer.motor_cmd[real_idx].kp = 0.0
            self.low_cmd_buffer.motor_cmd[real_idx].kd = 0.0
        self.low_cmd_buffer.crc = get_crc(self.low_cmd_buffer)
        self.low_cmd_publisher.publish(self.low_cmd_buffer)
