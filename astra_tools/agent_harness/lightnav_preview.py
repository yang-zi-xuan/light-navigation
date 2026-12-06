"""Motorless LightNav previews from the chest phone or a single Insta360 lens."""
import argparse
import hashlib
import io
import json
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid

from .lightnav import LightNavSession
from .lightnav_round import RoundArchive


def fisheye_jpeg(paired_jpeg, lens):
    from PIL import Image

    with Image.open(io.BytesIO(paired_jpeg)) as frame:
        width, height = frame.size
        if frame.format != "JPEG" or width != height * 2 or lens not in ("left", "right"):
            raise ValueError("expected two square Insta360 fisheye views in one JPEG")
        offset = 0 if lens == "left" else height
        view = frame.crop((offset, 0, offset + height, height))
        encoded = io.BytesIO()
        view.save(encoded, format="JPEG", quality=95)
        return encoded.getvalue()


def fisheye_preview(instruction, limit, root, source, lens):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage
    from .config import Settings

    cfg = Settings()
    topic = cfg.insta360_image_topic if source == "insta360" else cfg.insta360_video_topic
    request = uuid.uuid4().hex
    started = time.time_ns()
    archive = RoundArchive(root)
    rclpy.init()
    node = rclpy.create_node("lightnav_fisheye_preview_" + request)
    latest = None

    def receive(message):
        nonlocal latest
        latest = message

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(CompressedImage, topic, receive, qos)
    try:
        with LightNavSession(camera="fisheye") as model:
            previous = 0
            seq = 0
            while limit is None or seq < limit:
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.25)
                    if latest is not None:
                        stamp = latest.header.stamp.sec * 1000000000 + latest.header.stamp.nanosec
                        if stamp > previous and 0 <= (time.time_ns() - stamp) / 1e6 <= cfg.insta360_freshness_ms:
                            break
                else:
                    raise RuntimeError("no fresh Insta360 JPEG on " + topic)
                previous = stamp
                raw = bytes(latest.data)
                jpeg = fisheye_jpeg(raw, lens)
                seq += 1
                sent = time.time_ns()
                pred = model.predict(instruction, seq, jpeg)
                returned = time.time_ns()
                record = dict(request_id=request, task_started_at_ns=started, seq=seq,
                              source=source, lens=lens, camera_model="fisheye", preview=True,
                              instruction=instruction, source_sha256=hashlib.sha256(raw).hexdigest(),
                              capture_frame_id=latest.header.frame_id, capture_stamp_ns=stamp,
                              clock_source="g1_preview_frame", sent_ns=sent, returned_ns=returned,
                              latency_ms=(returned - sent)/1e6, model_step=pred.response_metadata.get("step"),
                              stop=pred.stop, visible=pred.response_metadata.get("visible"),
                              pointing=pred.response_metadata.get("pointing"), waypoint_dt_s=pred.waypoint_dt_s,
                              waypoints=[[p.x, p.y, p.yaw] for p in pred.waypoints],
                              controller={"reason": "inference_only", "preview": True})
                archive(record, jpeg)
                print(json.dumps(record, ensure_ascii=False), flush=True)
                if pred.stop:
                    break
    finally:
        node.destroy_node()
        rclpy.shutdown()
        archive.close(timeout=15)


def preview(instruction, limit, root):
    import cv2
    import numpy as np
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from geometry_msgs.msg import Pose2D
    from nav_msgs.msg import Odometry
    from plan_interfaces.msg import LightNavTrajectory
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String

    cv2.setNumThreads(1)
    request = uuid.uuid4().hex
    namespace = "/lightnav/preview/p" + request
    ros_args = ["--ros-args", "-p", "preview:=true", "-r", "__node:=preview_tracker_" + request]
    for suffix in ("trajectory", "status", "cancel"):
        ros_args.extend(["-r", "/lightnav/preview/{0}:={1}/{0}".format(suffix, namespace)])
    exe = Path(get_package_prefix("mpc_tracking")) / "lib/mpc_tracking/forward_path_tracking"
    rclpy.init()
    node = rclpy.create_node("lightnav_preview_" + request)
    condition = threading.Condition()
    latest = {"frame": None, "stamp": 0, "odom": 0, "tracker_begin": 0}
    receipts = {}
    timing_by_stamp = {}
    odom_ticks = []
    region = time.time_ns()
    archive = RoundArchive(root)
    task = {"task_id": request, "request_id": request, "task_started_at_ns": region, "preview": True}

    def frame(message):
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        with condition:
            if stamp > latest["stamp"]:
                latest.update(frame=message, stamp=stamp)
                condition.notify_all()

    def odom(message):
        with condition:
            latest["odom"] = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
            odom_ticks.append(latest["odom"])
            del odom_ticks[:-8]
            condition.notify_all()

    def timing(message):
        try:
            item = json.loads(message.data)
            stamp = int(item["header_stamp_ns"])
            if item.get("state") != "mapped" or stamp <= 0 or item.get("capture_unix_ns") != stamp:
                return
        except (KeyError, ValueError, TypeError):
            return
        with condition:
            timing_by_stamp[stamp] = item
            condition.notify_all()
            if len(timing_by_stamp) > 64:
                del timing_by_stamp[next(iter(timing_by_stamp))]

    def status(message):
        try:
            rec = json.loads(message.data)
            seq = int(rec.get("inference_sequence", rec.get("sequence", 0)))
        except (ValueError, TypeError, AttributeError):
            return
        with condition:
            latest["tracker_begin"] = int(rec.get("odom_history_start_ns", 0) or 0)
            condition.notify_all()
        if seq <= 0:
            return
        with condition:
            first = seq not in receipts
            if first or rec.get("reason") in ("trajectory_accepted", "trajectory_replaced"):
                receipts[seq] = rec
                condition.notify_all()
        archive.emit("lightnav.preview.control", **task, controller=rec, inference_sequence=seq)

    node.create_subscription(Image, "/sensors/phone/image_raw", frame, qos_profile_sensor_data)
    node.create_subscription(String, "/sensors/phone/frame_timing", timing, qos_profile_sensor_data)
    node.create_subscription(Odometry, "/Odometry_to_base_link", odom, qos_profile_sensor_data)
    node.create_subscription(String, namespace + "/status", status, 30)
    publisher = node.create_publisher(LightNavTrajectory, namespace + "/trajectory", 5)
    worker = None
    proc = None
    previous = 0
    try:
        proc = subprocess.Popen([str(exe), *ros_args])
        worker = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
        worker.start()
        deadline = time.monotonic() + 25
        while publisher.get_subscription_count() != 1:
            if proc.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError("isolated preview tracker unavailable")
            time.sleep(.05)
        with condition:
            if not condition.wait_for(lambda: len(odom_ticks) >= 4 and latest["tracker_begin"] > 0, timeout=20):
                raise RuntimeError("Point-LIO is not publishing /Odometry_to_base_link")
        with LightNavSession() as model:
            with condition:
                previous = max(latest["stamp"], latest["tracker_begin"])
            seq = 0
            last_send = 0
            while limit is None or seq < limit:
                time.sleep(max(0, last_send + model.waypoint_dt_s - time.monotonic()))
                with condition:
                    if not condition.wait_for(lambda: (latest["stamp"] > max(previous, latest["tracker_begin"] - 1)
                            and timing_by_stamp.get(latest["stamp"], {}).get("state") == "mapped"), timeout=8):
                        raise RuntimeError("no fresh, clock-mapped chest phone frame")
                    msg, previous = latest["frame"], latest["stamp"]
                    timing_record = dict(timing_by_stamp[previous])
                if msg.encoding not in ("rgb8", "bgr8"):
                    raise ValueError("unsupported phone format: " + msg.encoding)
                pixels = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
                pixels = pixels[:, :msg.width*3].reshape(msg.height, msg.width, 3)
                if msg.encoding == "rgb8":
                    pixels = cv2.cvtColor(pixels, cv2.COLOR_RGB2BGR)
                ok, encoded = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 90])
                if not ok:
                    raise RuntimeError("JPEG encoding failed")
                jpeg = encoded.tobytes()
                seq += 1
                sent = time.time_ns()
                last_send = time.monotonic()
                pred = model.predict(instruction, seq, jpeg)
                returned = time.time_ns()
                points = [[p.x, p.y, p.yaw] for p in pred.waypoints]
                if not pred.stop:
                    result = LightNavTrajectory()
                    result.header.frame_id = "g1_base_link"
                    result.header.stamp = node.get_clock().now().to_msg()
                    result.navigation_session = request
                    result.navigation_generation = seq
                    result.inference_sequence = seq
                    result.goal_id = request
                    result.observation_capture_stamp_ns = previous
                    result.waypoint_dt_s = pred.waypoint_dt_s
                    result.waypoints = [Pose2D(x=x, y=y, theta=a) for x,y,a in points]
                    publisher.publish(result)
                    with condition:
                        condition.wait_for(lambda: seq in receipts, timeout=1.2)
                    outcome = receipts.get(seq, {"reason": "missing_controller_receipt"})
                else:
                    outcome = {"reason": "model_stop"}
                record = dict(task, seq=seq, instruction=instruction, capture_stamp_ns=previous,
                              sent_ns=sent, returned_ns=returned, latency_ms=(returned-sent)/1e6,
                              waypoint_dt_s=pred.waypoint_dt_s, waypoints=points, stop=pred.stop,
                              source="phone", capture_frame_id=msg.header.frame_id,
                              clock_source=timing_record.get("state") or "legacy_or_unverified_header",
                              frame_timing=timing_record,
                              model_step=pred.response_metadata.get("step"),
                              visible=pred.response_metadata.get("visible"),
                              pointing=pred.response_metadata.get("pointing"), controller=outcome)
                archive(record, jpeg)
                print(json.dumps({"request_id":request, "seq":seq, "stop":pred.stop,
                                  "switch":outcome.get("reason"), "step":record["model_step"],
                                  "latency_ms":round(record["latency_ms"],1),
                                  "input_sha256":hashlib.sha256(jpeg).hexdigest()}), flush=True)
                if pred.stop:
                    break
    finally:
        if proc and proc.poll() is None:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        rclpy.shutdown()
        if worker:
            worker.join(timeout=3)
        node.destroy_node()
        archive.close(timeout=15)
        print(json.dumps({"request_id": request, "journal":archive.status()}), flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--instruction")
    p.add_argument("--rounds", type=int)
    p.add_argument("--output", type=Path)
    p.add_argument("--source", choices=("phone", "insta360", "insta360_video"), default="phone")
    p.add_argument("--lens", choices=("left", "right"))
    args = p.parse_args()
    instruction = (args.instruction or input("lightnav preview> ")).strip()
    if not instruction or (args.rounds is not None and args.rounds < 1):
        p.error("a nonempty instruction and positive round count are required")
    if args.source == "phone":
        if args.lens:
            p.error("--lens requires an Insta360 source")
        preview(instruction, args.rounds, args.output)
    else:
        fisheye_preview(instruction, args.rounds, args.output, args.source, args.lens or "left")


if __name__ == "__main__":
    main()
