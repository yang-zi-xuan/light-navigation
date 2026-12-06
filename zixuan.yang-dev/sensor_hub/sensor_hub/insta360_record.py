"""Write a timestamped H.264 MP4 from the active panoramic JPEG topic."""
import argparse
import math
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import gi
gi.require_version("Gst", "1.0")
from gi.repository import Gst
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage


def record(output, seconds):
    if output.exists():
        raise FileExistsError(output)
    Gst.init(None)
    pipe = Gst.parse_launch(
        "appsrc name=frames format=time caps=image/jpeg,framerate=6/1 "
        "! jpegparse ! jpegdec ! nvvidconv compute-hw=2 ! video/x-raw(memory:NVMM),format=NV12 "
        "! nvv4l2h264enc bitrate=6500000 insert-sps-pps=true ! h264parse ! mp4mux faststart=true "
        "! filesink name=file"
    )
    source = pipe.get_by_name("frames")
    bus = pipe.get_bus()
    first = last = None
    count = 0
    deadline = time.monotonic() + 8

    def receive(message):
        nonlocal first, last, count, deadline
        if message.header.frame_id != "insta360_panorama_optical":
            raise ValueError("expected a stitched Insta360 panorama")
        stamp = message.header.stamp.sec * 1000000000 + message.header.stamp.nanosec
        if stamp <= 0 or (last is not None and stamp <= last):
            return
        if first is None:
            first = stamp
        data = bytes(message.data)
        buffer = Gst.Buffer.new_wrapped(data)
        buffer.pts = stamp - first
        buffer.duration = Gst.SECOND // 6
        if source.emit("push-buffer", buffer) != Gst.FlowReturn.OK:
            raise RuntimeError("panorama encoder rejected a frame")
        last = stamp
        count += 1
        deadline = time.monotonic() + 8

    output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=output.parent) as tmp:
        partial = Path(tmp) / "clip.mp4"
        pipe.get_by_name("file").set_property("location", str(partial))
        rclpy.init()
        node = rclpy.create_node("astra_insta360_recorder_" + str(os.getpid()))
        try:
            node.create_subscription(CompressedImage, "/sensors/insta360/video/compressed", receive, qos_profile_sensor_data)
            if pipe.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError("could not start the Jetson video encoder")
            while first is None or (last - first) / Gst.SECOND < seconds:
                rclpy.spin_once(node, timeout_sec=0.2)
                error = bus.pop_filtered(Gst.MessageType.ERROR)
                if error:
                    raise RuntimeError(error.parse_error()[0].message)
                if time.monotonic() > deadline:
                    raise RuntimeError("no panorama video received; start ./astra insta360 video start")
            source.emit("end-of-stream")
            done = bus.timed_pop_filtered(10 * Gst.SECOND, Gst.MessageType.EOS | Gst.MessageType.ERROR)
            if done is None or done.type != Gst.MessageType.EOS:
                raise RuntimeError(done.parse_error()[0].message if done else "MP4 finalization timed out")
        finally:
            pipe.set_state(Gst.State.NULL)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        os.link(partial, output)
    print(f"{output} ({count} frames, {(last-first)/Gst.SECOND:.2f} s)")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seconds", type=float, default=10)
    args = parser.parse_args()
    if args.output.suffix.lower() != ".mp4" or not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error("specify an .mp4 output and a positive recording duration")
    record(args.output, args.seconds)


if __name__ == "__main__":
    main()
