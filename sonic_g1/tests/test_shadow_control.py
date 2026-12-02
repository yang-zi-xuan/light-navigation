import json
import math
import os
import socket
import subprocess
import sys
import tempfile
import time


def rpc(path, operation, **fields):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as client:
        client.settimeout(1)
        client.connect(path)
        client.sendall(json.dumps({"op": operation, **fields}).encode() + b"\n")
        with client.makefile("rb") as reply:
            return json.loads(reply.readline())


def wait_status(path, predicate, timeout_s):
    deadline = time.monotonic() + timeout_s
    last = None
    while time.monotonic() < deadline:
        try:
            last = rpc(path, "status")
            if predicate(last):
                return last
        except (ConnectionError, FileNotFoundError, TimeoutError):
            pass
        time.sleep(0.012)
    raise AssertionError(f"SONIC status did not reach expected state: {last}")


def check_transport(path):
    status = wait_status(path, lambda item: item["ready"] and "planner_input" in item, 45)
    assert status["shadow"] and status["qualification"] == "shadow_only", status
    assert status["planner_input"]["mode"] == 0, status
    # Stand through the recurrent policy warm-up. The simulated feedback
    # must evolve even before submitting a goal, and stay ready throughout.
    initial = status["q_rad"]
    changed = False
    until = time.monotonic() + 3.0
    while time.monotonic() < until:
        time.sleep(.05)
        status = rpc(path, "status")
        assert status["ready"], status
        changed |= any(abs(a-b) > 1e-4 for a, b in zip(initial, status["q_rad"]))
    assert changed, "G1 shadow joint feedback stayed frozen"
    epoch = status["motion_epoch"]
    assert rpc(path, "heartbeat", motion_epoch=epoch)["ready"]
    assert rpc(path, "velocity", vx=0.16, vy=0.09, wz=0.2, lease_ms=201,
               source="navigation", motion_epoch=epoch)["error"] == "invalid_velocity_or_lease"

    for side in ("left", "right"):
        point = status["hands"][side]["measured_pose"]
        reply = rpc(path, "arm_move", side=side, request_id=f"{side}-1",
                    position_m=point["position_m"], orientation_wxyz=point["orientation_wxyz"],
                    motion_epoch=epoch)
        assert reply["accepted"] and reply["status"] == "tracking", reply

    reply = rpc(path, "velocity", vx=0.16, vy=0.09, wz=0, lease_ms=200,
                source="navigation", motion_epoch=epoch)
    assert reply["accepted"], reply
    moving = wait_status(path, lambda item: item.get("planner_input", {}).get("mode") == 1, 0.17)
    command = moving["planner_input"]
    speed = math.hypot(0.16, 0.09)
    assert math.isclose(command["target_vel"], speed, abs_tol=1e-6), command
    direction = command["movement_direction"]
    facing = command["facing_direction"]
    # The simulated body may already have a small yaw relative to planner world.
    forward = direction[0]*facing[0] + direction[1]*facing[1]
    left = direction[1]*facing[0] - direction[0]*facing[1]
    assert math.isclose(forward, 0.16/speed, abs_tol=.005), command
    assert math.isclose(left, 0.09/speed, abs_tol=.005), command
    for side in ("left", "right"):
        hand = moving["hands"][side]
        assert hand["request_id"] == f"{side}-1" and hand["status"] == "tracking", hand
        assert hand["feedback_source"] == "synthetic", hand

    assert rpc(path, "velocity", vx=0.16, vy=0.09, wz=0.2, lease_ms=200,
               source="navigation", motion_epoch=epoch)["accepted"]
    def turned(item):
        current = item.get("planner_input", {}).get("facing_direction", [0, 0, 0])
        return item["ready"] and facing[0]*current[1] - facing[1]*current[0] > 1e-4
    wait_status(path, turned, .17)

    expired = wait_status(path, lambda item: item["motion_epoch"] != epoch and
                          item.get("planner_input", {}).get("mode") == 0, 1.2)
    assert expired["velocity_requested"] == [0, 0, 0], expired
    assert all(hand["status"] == "aborted" for hand in expired["hands"].values()), expired
    assert rpc(path, "velocity", vx=0.16, vy=0, wz=0, lease_ms=200,
               source="navigation", motion_epoch=epoch)["error"] == "stale_motion_epoch"

    epoch = expired["motion_epoch"]
    point = expired["hands"]["left"]["measured_pose"]
    arm = rpc(path, "arm_move", side="left", request_id="left-2", position_m=point["position_m"],
              motion_epoch=epoch)
    assert arm["accepted"], arm
    conflict = rpc(path, "arm_move", side="right", request_id="left-2",
                   position_m=point["position_m"], motion_epoch=epoch)
    assert conflict["error"] == "request_id_conflict", conflict
    release = rpc(path, "arm_release", request_id="release-1", motion_epoch=epoch)
    assert release["accepted"] and release["request_id"] == "release-1", release
    wait_status(path, lambda item: item["hands"]["left"]["status"] == "released", 1.5)

    stopped = rpc(path, "stop")
    assert stopped["accepted"] and stopped["motion_epoch"] > epoch, stopped


def main():
    executable, config_dir = sys.argv[1:]
    with tempfile.TemporaryDirectory(prefix="g1-sonic-test-") as root:
        path = os.path.join(root, "control.sock")
        log_path = os.path.join(root, "daemon.log")
        with open(log_path, "w+b") as log:
            worker = subprocess.Popen(
                [executable, "--shadow", "--control-socket", path, "--config-dir", config_dir],
                stdout=log, stderr=subprocess.STDOUT,
            )
            try:
                check_transport(path)
            except Exception:
                log.seek(0)
                print(log.read().decode(errors="replace"), file=sys.stderr)
                raise
            finally:
                if worker.poll() is None:
                    worker.terminate()
                    try:
                        worker.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        worker.kill()
                        worker.wait()


if __name__ == "__main__":
    main()
