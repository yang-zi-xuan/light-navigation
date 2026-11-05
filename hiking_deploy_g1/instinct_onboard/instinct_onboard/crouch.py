"""Posture command and velocity limits matching LeggedLab crouch training."""
import math

import numpy as np


class CrouchPosture:
    def __init__(self, duration):
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("Crouch ramp duration must be positive")
        self.duration = duration
        self.reset()

    def reset(self):
        self.elapsed = 0.0
        self.direction = 0
        self.command = np.zeros(2, dtype=np.float32)

    @property
    def upright(self):
        return self.direction == 0 and self.command[0] == 0

    def step(self, down, dt):
        if self.direction == 0:
            if down and self.command[0] == 0:
                self.direction = 1
            elif not down and self.command[0] == 1:
                self.direction = -1
            else:
                return self.command.copy()
            self.elapsed = 0.0
        self.elapsed = min(self.duration, self.elapsed + dt)
        if self.duration - self.elapsed < 1e-9:
            self.elapsed = self.duration
        phase = self.elapsed / self.duration
        smooth = phase * phase * (3 - 2 * phase)
        self.command[:] = (
            smooth if self.direction > 0 else 1 - smooth,
            self.direction * 6 * phase * (1 - phase) / self.duration,
        )
        if self.elapsed == self.duration:
            self.direction = 0
        return self.command.copy()


def limit_posture_velocity(command, posture, speed, yaw):
    low = np.array([np.clip(command[0], 0, speed), 0, np.clip(command[2], -yaw, yaw)], dtype=np.float32)
    return command + posture * (low - command)
