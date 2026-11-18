"""Isolated Unitree G1 IK worker with the project's trajectory admission checks."""

import argparse
from contextlib import contextmanager
import errno
import fcntl
from functools import lru_cache
import json
import logging
import os
from pathlib import Path
import signal
import socket
import socketserver
import stat
import sys
import threading
import time

import numpy as np

from .arm_kinematics import ArmModel
from .arm_plan import ArmPlanError, plan_arm_move, planning_deadline
from .official_arm_ik import BACKEND, DEFAULT_SOCKET, MAX_MESSAGE

_ASSETS = Path(__file__).resolve().parents[2] / ".runtime" / "unitree-arm-ik"
_DFQ_URDF = "g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf"
_LOG = logging.getLogger(__name__)


def _transform(rotation, position):
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = position
    return result


@lru_cache(maxsize=4)
def _solver(tool, motor_order):
    import pinocchio as pin

    sys.path.insert(0, str(_ASSETS / "source"))
    try:
        from teleop.robot_control.robot_arm_ik import G1_29_ArmIK
    finally:
        sys.path.pop(0)

    model = pin.buildModelFromUrdf(str(_ASSETS / "models" / _DFQ_URDF))
    arm_names = [name + "_joint" for name in motor_order[3:]]
    if any(not model.existJointName(name) for name in arm_names):
        raise ValueError("official URDF does not match the configured G1 arm joint names")
    hold_ids = [i for i, name in enumerate(model.names) if i and name not in arm_names]
    reduced = pin.buildReducedModel(model, hold_ids, pin.neutral(model))
    if reduced.nq != 14:
        raise ValueError("official URDF must yield exactly fourteen arm joints")

    for side, frame in (("left", "L_ee"), ("right", "R_ee")):
        wrist = reduced.getJointId(side + "_wrist_yaw_joint")
        reduced.addFrame(pin.Frame(frame, wrist, pin.SE3(np.eye(3), np.array(tool)),
                                   pin.FrameType.OP_FRAME))
    robot = pin.RobotWrapper()
    robot.model = reduced
    robot.data = reduced.createData()
    solver = G1_29_ArmIK(prepared_robot=robot)
    order = np.array([reduced.joints[reduced.getJointId(name)].idx_q for name in arm_names])
    return pin, solver, order


def solve_official(model, q, side, position, rotation):
    """Solve with Unitree IK in the nominal torso pose and hold the other arm fixed."""
    try:
        pin, solver, order = _solver(tuple(model.tool), tuple(model.motor_order))
    except (ImportError, OSError, ValueError, RuntimeError) as exc:
        raise ArmPlanError("official_ik_unavailable", str(exc)) from exc
    robot = solver.reduced_robot
    q = np.asarray(q, dtype=float)
    seed = np.empty(robot.model.nq)
    seed[order] = q[3:]
    lower = np.empty_like(seed)
    upper = np.empty_like(seed)
    lower[order] = model.lower[3:]
    upper[order] = model.upper[3:]
    lower = np.maximum(lower, robot.model.lowerPositionLimit)
    upper = np.minimum(upper, robot.model.upperPositionLimit)
    held = order[7:] if side == "left" else order[:7]
    lower[held] = seed[held]
    upper[held] = seed[held]

    pin.framesForwardKinematics(robot.model, robot.data, seed)
    frame_ids = (solver.L_hand_id, solver.R_hand_id)
    targets = [np.asarray(robot.data.oMf[i].homogeneous).copy() for i in frame_ids]
    active = 0 if side == "left" else 1
    pelvis_from_actual_torso = _transform(*model.torso(q))
    pelvis_from_nominal_torso = _transform(*model.torso(np.zeros_like(q)))
    nominal_from_actual = pelvis_from_nominal_torso @ np.linalg.inv(pelvis_from_actual_torso)
    targets[active][:3, 3] = nominal_from_actual[:3, :3] @ position + nominal_from_actual[:3, 3]
    if rotation is not None:
        targets[active][:3, :3] = nominal_from_actual[:3, :3] @ rotation

    opti = solver.opti
    opti.set_value(solver.param_lower, lower)
    opti.set_value(solver.param_upper, upper)
    opti.set_value(solver.param_orientation_weight, 1.0 if rotation is not None else 0.0)
    weights = np.ones_like(seed)
    if rotation is None:
        weights[order[[4, 5, 6, 11, 12, 13]]] = 3.0
    opti.set_value(solver.param_smooth_weights, weights)
    try:
        raw, _ = solver.solve_ik(*targets, current_lr_arm_motor_q=np.clip(seed, lower, upper))
    except RuntimeError:
        return q.copy()
    result = q.copy()
    index = model.arm_slice(side)
    mapped = raw[order]
    result[index] = mapped[:7] if side == "left" else mapped[7:]
    return result


def _plan(message):
    profile = message.get("end_effector")
    if profile not in {"rubber_hand", "dex3", "inspire_dfq"}:
        raise ArmPlanError("invalid_end_effector")
    if not isinstance(message.get("relative", False), bool) or not isinstance(message.get("correction", False), bool):
        raise ArmPlanError("invalid_arm_target")
    plan = plan_arm_move(ArmModel.load(profile), message["q_command"], message["side"], message["target"],
                         relative=message.get("relative", False), speed_m_s=message.get("speed_m_s"),
                         orientation_rpy_rad=message.get("orientation_rpy_rad"),
                         correction=message.get("correction", False))
    return {"ok": True, "plan": plan}


class _Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(1.0)
        try:
            raw = self.rfile.readline(MAX_MESSAGE + 1)
            if len(raw) > MAX_MESSAGE or not raw.endswith(b"\n"):
                return
            message = json.loads(raw)
            if not isinstance(message, dict):
                raise ValueError("expected JSON object")
            if message.get("op") == "health":
                result = {"ok": True, "backend": BACKEND}
            elif message.get("op") == "plan":
                seconds = 1.65 if message.get("correction") is True else 27.0
                token = planning_deadline.set(time.monotonic() + seconds)
                try:
                    if not self.server.planning.acquire(timeout=seconds):
                        raise ArmPlanError("arm_planning_timeout")
                    try:
                        result = _plan(message)
                    finally:
                        self.server.planning.release()
                finally:
                    planning_deadline.reset(token)
            else:
                result = {"ok": False, "error": "invalid_operation"}
        except (ConnectionError, TimeoutError):
            return
        except ArmPlanError as exc:
            result = {"ok": False, "error": exc.code, "detail": str(exc).partition(": ")[2], "facts": exc.facts}
        except (KeyError, TypeError, ValueError) as exc:
            result = {"ok": False, "error": "invalid_arm_target", "detail": str(exc)}
        try:
            self.wfile.write(json.dumps(result, allow_nan=False).encode() + b"\n")
        except (ConnectionError, TimeoutError):
            pass


class _Server(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True

    def __init__(self, path):
        self.planning = threading.Lock()
        super().__init__(path, _Handler)


@contextmanager
def _socket_lease(path):
    lock = os.open(str(path) + ".lock", os.O_CREAT | os.O_NOFOLLOW | os.O_RDWR, 0o600)
    try:
        info = os.fstat(lock)
        if info.st_uid != os.getuid() or not stat.S_ISREG(info.st_mode):
            raise RuntimeError("unexpected owner or type for Unitree IK lock")
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            stale = path.lstat()
        except FileNotFoundError:
            stale = None
        if stale is not None:
            if not stat.S_ISSOCK(stale.st_mode) or stale.st_uid != os.getuid():
                raise RuntimeError("Unitree IK socket path is occupied")
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as connection:
                connection.settimeout(0.5)
                if connection.connect_ex(str(path)) != errno.ECONNREFUSED or path.lstat() != stale:
                    raise RuntimeError("Unitree IK socket is in use")
            path.unlink()
        yield
    finally:
        os.close(lock)


def _terminate(_signum, _frame):
    raise SystemExit(0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--socket", default=os.environ.get("G1_ARM_IK_SOCKET", DEFAULT_SOCKET))
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO)
    model = ArmModel.load("inspire_dfq")
    probe = np.zeros(17)
    target = model.arm(probe, "left")
    solved = solve_official(model, probe, "left", target["tool"] + [0.005, 0.0, 0.0], None)
    if np.linalg.norm(model.arm(solved, "left")["tool"] - target["tool"] - [0.005, 0.0, 0.0]) > 0.002:
        raise RuntimeError("Unitree G1 IK startup solve failed")

    os.umask(0o077)
    signal.signal(signal.SIGTERM, _terminate)
    path = Path(args.socket)
    with _socket_lease(path), _Server(str(path)) as server:
        bound = path.lstat()
        try:
            _LOG.info("Unitree G1 IK listening on %s", path)
            server.serve_forever()
        finally:
            try:
                present = path.lstat()
                if (present.st_dev, present.st_ino) == (bound.st_dev, bound.st_ino):
                    path.unlink()
            except FileNotFoundError:
                pass


if __name__ == "__main__":
    main()
