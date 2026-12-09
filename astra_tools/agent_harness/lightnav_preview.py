"""Run LightNav with a selected camera and odometry source on a private, motorless tracker."""
import argparse
from collections import OrderedDict
import hashlib
import json
from pathlib import Path
import queue
import signal
import subprocess
import threading
import time
import uuid

from .lightnav import ODOMETRY_SOURCES, configured_odometry_source
from .lightnav_ros import LightNavRosBridge
from .lightnav_round import RoundArchive


class TrackerReceipts:
    """Keep the first switch decision, including rejections, for each submitted curve."""
    def __init__(self):
        self.changed = threading.Condition()
        self.history = (0, 0)
        self.heartbeat = 0.
        self.revision = 0
        self.ready = False
        self.decisions = OrderedDict()
        self.previous_tick = None

    def observe(self, report):
        if not isinstance(report, dict) or report.get("preview") is not True:
            return
        with self.changed:
            start, end = report.get("odom_history_start_ns"), report.get("odom_history_end_ns")
            revision, ready = report.get("localization_revision_ns"), report.get("localization_ready")
            if (report.get("accepted") is True and type(revision) is int and revision > 0 and
                    revision >= self.revision and type(ready) is bool and
                    type(start) is int and type(end) is int and 0 <= start <= end and
                    (not ready or 0 < start < end) and
                    (revision > self.revision or not self.ready or (ready and end >= self.history[1]))):
                self.history = start, end
                self.revision, self.ready, self.heartbeat = revision, ready, time.monotonic()
                self.changed.notify_all()
            key = tuple(report.get(k) for k in ("session_id", "request_id", "generation", "sequence"))
            if (not all(isinstance(x, str) and x for x in key[:2]) or
                    not all(type(x) is int and x > 0 for x in key[2:])):
                return
            accepted = report.get("accepted")
            reason = report.get("reason")
            switch = accepted is True and reason in ("trajectory_accepted", "trajectory_replaced")
            if switch and (type(report.get("capture_stamp_ns")) is not int or report["capture_stamp_ns"] <= 0):
                return
            key += (report.get("capture_stamp_ns") if accepted is True else None,)
            if (switch or accepted is False) and key not in self.decisions:
                previous = self.previous_tick
                if (not previous or not report.get("replaced_generation") or
                        (previous["session_id"], previous["request_id"], previous["generation"]) !=
                        (report.get("session_id"), report.get("replaced_request_id"), report.get("replaced_generation"))):
                    previous = None
                self.decisions[key] = dict(report, prior_control_tick=previous)
                if len(self.decisions) > 128:
                    self.decisions.popitem(last=False)
                self.changed.notify_all()
            if accepted is True:
                self.previous_tick = {k: report.get(k) for k in (
                    "session_id", "request_id", "generation", "sequence", "current_pose",
                    "target_pose", "progress_index", "steering_yaw_rad", "lateral_intent",
                    "speed_limit_m_s", "yaw_rate_limit_rad_s", "command_vx_m_s", "command_vy_m_s",
                    "command_yaw_rad_s", "measured_vx_m_s", "measured_vy_m_s", "measured_yaw_rad_s")}

    def next_deadline(self, deadline, state):
        with self.changed:
            if state == "waiting_localization" and not self.ready and self.heartbeat:
                return max(deadline, self.heartbeat + 30)
            return deadline

    def wait(self, session, request, generation, sequence, capture_ns, timeout, revision=None):
        key = (session, request, generation, sequence)
        accepted, rejected = key + (capture_ns,), key + (None,)
        with self.changed:
            self.changed.wait_for(lambda: accepted in self.decisions or rejected in self.decisions or
                                  (revision is not None and self.revision > revision), timeout=timeout)
            for decision, report in self.decisions.items():
                if decision in (accepted, rejected):
                    return report
            mismatch = next((report for decision, report in self.decisions.items() if decision[:4] == key), None)
            if mismatch:
                return dict(accepted=False, reason="capture_receipt_mismatch", received=mismatch)
            if revision is not None and self.revision > revision:
                return dict(accepted=False, reason="localization_changed")
            return dict(accepted=False, reason="missing_controller_receipt",
                        expected_generation=generation, expected_sequence=sequence)


class PreviewBridge(LightNavRosBridge):
    def __init__(self, node, rounds, receipts, odometry_source):
        self.receipts = receipts
        super().__init__(node, preview=True, archive=rounds, odometry_source=odometry_source,
                         phone_navigation=attach_phone_navigation(node))

    def on_tracker_report(self, value):
        super().on_tracker_report(value)
        self.receipts.observe(value)


class PreviewRounds:
    """Move archiving/receipt waits off the inference worker, fence the final round."""
    def __init__(self, limit):
        self.limit = limit
        self.items = queue.Queue(maxsize=4)
        self.finished = threading.Event()
        self.changed = threading.Condition()
        self.reserved = 0
        self.accepted = 0

    def __call__(self, record, jpeg):
        candidate = record["outcome"] in ("published", "model_stop")
        if self.limit is not None and candidate:
            with self.changed:
                self.reserved += 1
        while not self.finished.is_set():
            try:
                self.items.put((record, jpeg), timeout=.25)
            except queue.Full:
                continue
            if self.limit is not None and candidate:
                with self.changed:
                    self.changed.wait_for(lambda: self.finished.is_set() or self.reserved < self.limit)
            return

    def resolve(self, record, controller):
        outcome = record["outcome"]
        if outcome in ("discarded_localization", "discarded_unbracketed_capture", "inference_timeout"):
            return False
        if outcome == "published" and controller.get("reason") in (
                "localization_reset", "localization_lost", "localization_unavailable", "localization_changed",
                "capture_pose_unavailable", "capture_outside_history"):
            if self.limit is not None:
                with self.changed:
                    self.reserved -= 1
                    self.changed.notify_all()
            return False
        if outcome not in ("published", "model_stop") or controller.get("accepted") is not True:
            raise RuntimeError("preview round %d failed: %s" % (record["seq"], controller))
        self.accepted += 1
        return outcome == "model_stop" or (self.limit is not None and self.accepted >= self.limit)

    def close(self):
        with self.changed:
            self.finished.set()
            self.changed.notify_all()


def motor_graph(node, tracker, namespace, node_not_found):
    # Restrict the assertion to the two nodes created by this invocation. Unrelated
    # production publishers may coexist on the same ROS domain.
    publishers = {}
    for name in (node.get_name(), tracker):
        try:
            topics = node.get_publisher_names_and_types_by_node(name, "/")
        except node_not_found:
            # Foxy can match DDS endpoints before it has discovered their ROS node.
            topics = ()
        publishers[name] = sorted(topic for topic, _ in topics)
    forbidden = {"/g1/cmd_vel_ori", "/lightnav/trajectory", namespace + "/unexpected_motor_command"}
    unsafe = [topic for topics in publishers.values() for topic in topics if topic in forbidden]
    if unsafe:
        raise RuntimeError("unexpected publisher in preview graph: " + ", ".join(unsafe))
    if (namespace + "/status" not in publishers[tracker] or
            namespace + "/trajectory" not in publishers[node.get_name()]):
        return None
    return dict(preview_motor_publishers=len(unsafe), publishers=publishers,
                domain_cmd_vel_ori_publishers=node.count_publishers("/g1/cmd_vel_ori"))


def attach_phone_navigation(node):
    from std_msgs.msg import String
    from .config import Settings
    from .phone_navigation import navigation_observation, navigation_record_from_message

    settings = Settings()
    topic = settings.phone_navigation_topic
    latest = None

    def receive(msg):
        nonlocal latest
        latest = navigation_record_from_message(msg, topic)

    node.create_subscription(String, topic, receive, 10)
    return lambda: navigation_observation(latest, topic, settings.phone_navigation_freshness_ms)


def attach_camera(node, bridge, source):
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage, Image
    from .config import Settings
    from .ros_subscribers import jpeg_from_ros_image
    from .lightnav_ros import panorama_frame

    cfg = Settings()
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    if source == "insta360":
        def accept(msg):
            bridge.add_frame(source, *panorama_frame(msg))
        topic, msg_type = cfg.insta360_video_topic, CompressedImage
    else:
        def accept(msg):
            jpeg, _, _ = jpeg_from_ros_image(msg.width, msg.height, msg.encoding, msg.step, msg.data,
                                             cfg.realsense_color_max_width, cfg.realsense_color_jpeg_quality)
            stamp = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
            bridge.add_frame(source, time.monotonic_ns(), jpeg, stamp)
        topic, msg_type = cfg.phone_image_topic, Image

    stats = dict(topic=topic, received_frames=0, validated_frames=0, invalid_frames=0,
                 last_header_ns=None, last_frame_error=None)

    def receive(msg):
        stats["received_frames"] += 1
        stats["last_header_ns"] = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
        try:
            accept(msg)
        except Exception as exc:
            error = str(exc)
            stats["invalid_frames"] += 1
            if stats["last_frame_error"] != error:
                node.get_logger().warning("LightNav rejected %s frame: %s" % (source, error))
            stats["last_frame_error"] = error
        else:
            stats["validated_frames"] += 1
    node.create_subscription(msg_type, topic, receive, qos)
    return stats


def preview(instruction, limit, root, source="phone", odometry_source=None):
    # Import the camera codec before rclpy on JetPack/Foxy (libgomp static TLS).
    from . import ros_subscribers
    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.impl.implementation_singleton import rclpy_implementation

    odometry_source = configured_odometry_source(odometry_source)
    token = uuid.uuid4().hex
    namespace = "/lightnav/preview/p" + token
    tracker_name = "preview_tracker_" + token
    remaps = []
    for suffix in ("trajectory", "status", "cancel"):
        remaps.extend(("-r", "/lightnav/preview/{0}:={1}/{0}".format(suffix, namespace)))
    tracker_args = ["--ros-args", "-p", "preview:=true", "-p", "odometry_source:=" + odometry_source,
                    "-r", "__node:=" + tracker_name,
                    "-r", "/g1/cmd_vel_ori:=" + namespace + "/unexpected_motor_command", *remaps]
    exe = Path(get_package_prefix("mpc_tracking")) / "lib/mpc_tracking/forward_path_tracking"
    rclpy.init(args=[])
    node = rclpy.create_node("lightnav_preview_" + token, cli_args=["--ros-args", *remaps])
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    archive = RoundArchive(root)
    rounds = PreviewRounds(limit)
    receipts = TrackerReceipts()
    bridge = proc = worker = request = None
    try:
        bridge = PreviewBridge(node, rounds, receipts, odometry_source)
        camera = attach_camera(node, bridge, source)
        proc = subprocess.Popen([str(exe), *tracker_args])
        worker = threading.Thread(target=executor.spin, daemon=True)
        worker.start()
        deadline = time.monotonic() + 25
        while True:
            if proc.poll() is not None:
                raise RuntimeError("preview tracker exited with code %d" % proc.returncode)
            if time.monotonic() >= deadline:
                topics = (("/Odometry_to_base_link", "/g1/localization/status") if odometry_source == "lidar"
                          else ("/g1/body_odom/tracking",))
                raise RuntimeError("private ROS graph, tracker, or timestamped odometry unavailable: " +
                                   json.dumps(dict(odometry_source=odometry_source, history_ns=receipts.history,
                                                   camera=camera.copy(),
                                                   publishers={t: node.count_publishers(t) for t in topics})))
            with receipts.changed:
                ready = receipts.ready
            graph = motor_graph(node, tracker_name, namespace, rclpy_implementation.NodeNameNonExistentError)
            if (graph is not None and ready and bridge.cancel.service_is_ready() and
                    bridge.trajectory.get_subscription_count() == 1):
                break
            with receipts.changed:
                receipts.changed.wait(min(.1, max(0, deadline - time.monotonic())))
        submit = bridge.request(dict(op="lightnav_navigate", owner_id=token, instruction=instruction,
                                     camera_source=source, source="lightnav_preview"))
        if not submit.get("accepted"):
            raise RuntimeError("preview submission failed: " + str(submit))
        request = submit["request_id"]
        deadline = time.monotonic() + 30
        while True:
            while True:
                try:
                    record, jpeg = rounds.items.get(timeout=.25)
                    break
                except queue.Empty:
                    state = bridge.request(dict(op="lightnav_query", owner_id=token, request_id=request))
                    deadline = receipts.next_deadline(deadline, state.get("state"))
                    if (proc.poll() is not None or state.get("state") in (
                            "interrupted", "execution_failed", "stop_unconfirmed", "stopped", "superseded") or
                            time.monotonic() >= deadline):
                        status = bridge.request(dict(op="lightnav_status", owner_id=token))
                        details = dict(odometry_source=odometry_source, camera=camera.copy(),
                                       camera_publishers=node.count_publishers(camera["topic"]),
                                       frame_sync=status.get("frame_sync"), history_ns=receipts.history,
                                       inference_phase=status.get("inference_phase"),
                                       tracker_exit_code=proc.poll(), request=state)
                        raise RuntimeError("no next preview round: " + json.dumps(details, ensure_ascii=False))
            seq = record["seq"]
            if record.get("outcome") == "published":
                with bridge.publish_lock:
                    generation = next((g for g, curve in reversed(bridge.generations.items())
                                       if curve.request_id == request and curve.inference_sequence == seq), None)
                outcome = receipts.wait(bridge.session_id, request, generation, seq, record["capture_stamp_ns"], 3,
                                        revision=record["localization_revision_ns"])
            elif record.get("outcome") == "model_stop":
                state = bridge.request(dict(op="lightnav_query", owner_id=token, request_id=request))
                outcome = dict(reason="model_stop", accepted=state.get("state") == "completed",
                               cancel_reply=state.get("cancel_reply"))
            else:
                outcome = dict(reason=record.get("outcome"), error=record.get("error"))
            record = dict(record, controller=outcome, preview=True, motor_graph=graph,
                          roundtrip_ms=(record["received_ns"] - record["sent_ns"]) * 1e-6)
            if not archive(record, jpeg):
                raise RuntimeError("preview archive could not enqueue round %d" % seq)
            print(json.dumps(dict(record, input_sha256=hashlib.sha256(jpeg).hexdigest()),
                             ensure_ascii=False), flush=True)
            if rounds.resolve(record, outcome):
                break
            if outcome.get("accepted") is True:
                deadline = time.monotonic() + 30
    finally:
        try:
            if request and bridge.request(dict(op="lightnav_status", owner_id=token)).get("active_request_id") == request:
                stopped = bridge.request(dict(op="lightnav_stop", owner_id=token, reason="preview_finished"))
                print(json.dumps(dict(request_id=request, cancel_reply=stopped)), flush=True)
                if not stopped.get("ok"):
                    raise RuntimeError("private tracker cancellation unconfirmed")
        finally:
            rounds.close()
            if bridge:
                bridge.close()
            if proc and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=4)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()
            executor.shutdown()
            if worker:
                worker.join(timeout=3)
            node.destroy_node()
            rclpy.shutdown()
            drained = archive.close(timeout=15)
            journal = archive.status()
            print(json.dumps(dict(request_id=request, journal=journal)), flush=True)
            if not drained or journal["dropped"] or journal["write_errors"]:
                raise RuntimeError("incomplete preview journal: " + str(journal))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--instruction")
    parser.add_argument("--rounds", type=int)
    parser.add_argument("--output", type=Path)
    parser.add_argument("--source", choices=("phone", "insta360"), default="phone")
    parser.add_argument("--odometry-source", choices=ODOMETRY_SOURCES)
    args = parser.parse_args()
    instruction = (args.instruction or input("lightnav preview> ")).strip()
    if not instruction or (args.rounds is not None and args.rounds < 1):
        parser.error("a nonempty instruction and positive round count are required")
    preview(instruction, args.rounds, args.output, args.source, args.odometry_source)


if __name__ == "__main__":
    main()
