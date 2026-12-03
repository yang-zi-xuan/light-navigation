#!/usr/bin/env python3
"""Read a live Android camera stream from scrcpy with OpenCV via GStreamer."""
from __future__ import annotations

import argparse
import math
import os
import selectors
import signal
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Iterator, Optional

import cv2

ROOT = Path(__file__).resolve().parents[1]
SCRCPY = ROOT / "bin" / "scrcpy"
SERVER = ROOT / "bin" / "scrcpy-server"


class ScrcpyCamera:
    """Expose scrcpy camera frames as OpenCV BGR arrays."""

    def __init__(
        self,
        *,
        serial: Optional[str] = None,
        facing: str = "back",
        camera_id: Optional[str] = None,
        width: int = 1280,
        height: int = 720,
        capture_width: Optional[int] = None,
        capture_height: Optional[int] = None,
        fps: int = 30,
        read_fps: Optional[int] = None,
        gst_debug: bool = False,
        startup_timeout_sec: float = 15.0,
        frame_timeout_sec: float = 5.0,
        stop_event: Optional[threading.Event] = None,
    ) -> None:
        capture_width = width if capture_width is None else capture_width
        capture_height = height if capture_height is None else capture_height
        for name, value in (("width", width), ("height", height),
                            ("capture_width", capture_width), ("capture_height", capture_height), ("fps", fps)):
            if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
                raise ValueError(name + " must be a positive integer")
        if read_fps is not None and (isinstance(read_fps, bool) or not isinstance(read_fps, int)
                                     or not 0 < read_fps <= fps):
            raise ValueError("read_fps must be a positive integer no greater than capture fps")
        for name, value in (("startup_timeout_sec", startup_timeout_sec),
                            ("frame_timeout_sec", frame_timeout_sec)):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + " must be finite and positive")
        if not SCRCPY.is_file() or not os.access(SCRCPY, os.X_OK):
            raise RuntimeError(f"scrcpy 客户端不存在或不可执行: {SCRCPY}")
        if not SERVER.is_file():
            raise RuntimeError(f"scrcpy-server 不存在: {SERVER}")
        self.serial = self._find_device(serial)
        self.facing = facing
        self.camera_id = camera_id
        self.width = width
        self.height = height
        self.capture_width = capture_width
        self.capture_height = capture_height
        self.fps = fps
        self.read_fps = read_fps
        self.gst_debug = gst_debug
        self.startup_timeout_sec = startup_timeout_sec
        self.frame_timeout_sec = frame_timeout_sec
        self._stop_event = stop_event
        self._closed = threading.Event()
        self._process_lock = threading.RLock()
        self._fifo: Optional[Path] = None
        self._tempdir: Optional[tempfile.TemporaryDirectory] = None
        self._scrcpy: Optional[subprocess.Popen] = None
        self._gst: Optional[subprocess.Popen] = None

    @staticmethod
    def _find_device(serial: Optional[str] = None) -> str:
        result = subprocess.run(["adb", "devices"], check=True, text=True, capture_output=True, timeout=3.0)
        devices = {}
        for line in result.stdout.splitlines():
            name, tab, state = line.partition("\t")
            if tab and (name == serial or not name.startswith("emulator-")):
                devices[name] = state.strip()
        if serial:
            if serial not in devices:
                raise RuntimeError(f"ADB 未发现指定手机 {serial}，请核对 serial 和 USB 连接。")
            devices = {serial: devices[serial]}

        ready = [name for name, state in devices.items() if state == "device"]
        if len(ready) == 1:
            return ready[0]
        if ready:
            raise RuntimeError("发现多台已授权的实体手机，请用 serial 指定一台：" + "、".join(ready))
        if not devices:
            raise RuntimeError("ADB 未发现实体手机，请检查 USB 数据线和手机的 USB 调试设置。")

        details = "、".join(f"{name} {state}" for name, state in devices.items())
        hints = []
        if "unauthorized" in devices.values():
            hints.append("请解锁对应手机，在手机上确认允许此主机进行 USB 调试。")
        if "offline" in devices.values():
            hints.append("请重新连接离线手机并检查 USB 连接。")
        if not hints:
            hints.append("请用 adb devices -l 核对设备状态。")
        raise RuntimeError("ADB 手机状态：" + details + "。" + "".join(hints))

    def __enter__(self) -> "ScrcpyCamera":
        self.start()
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def start(self) -> None:
        with self._process_lock:
            if self._stopping():
                raise RuntimeError("camera is closed")
            if self._scrcpy is not None:
                return
            try:
                self._start_processes()
            except BaseException:
                self.close()
                raise

    def _stopping(self) -> bool:
        return self._closed.is_set() or (self._stop_event is not None and self._stop_event.is_set())

    def _start_processes(self) -> None:
        self._tempdir = tempfile.TemporaryDirectory(prefix="scrcpy-camera-")
        fifo = Path(self._tempdir.name) / "camera.mkv"
        self._fifo = fifo
        os.mkfifo(fifo)
        env = os.environ.copy()
        env["SCRCPY_SERVER_PATH"] = str(SERVER)
        args = [
            str(SCRCPY), "-s", self.serial,
            "--video-source=camera", "--camera-size=%dx%d" % (self.capture_width, self.capture_height),
            f"--camera-fps={self.fps}", "--no-audio", "--no-playback", "--no-window", "--no-control",
            f"--record={fifo}",
        ]
        if self.camera_id is not None:
            args.append(f"--camera-id={self.camera_id}")
        else:
            args.append(f"--camera-facing={self.facing}")
        # Inherit stderr: an unread PIPE can itself stop a long-running capture.
        self._scrcpy = subprocess.Popen(args, env=env, stdout=subprocess.DEVNULL)
        gst = [
            "gst-launch-1.0", "-q", "filesrc", f"location={fifo}", "!", "matroskademux", "!", "h264parse", "!",
            "avdec_h264",
        ]
        if self.read_fps is not None:
            # Keep draining encoded input; only drop complete decoded frames.
            # drop-only prevents manufacturing duplicates when the input stalls.
            # scrcpy may omit the nominal rate in Matroska. Advertise the
            # requested capture rate without changing frame timestamps, so
            # drop-only negotiation works with the robot's GStreamer 1.16.
            gst += ["!", "capssetter", f"caps=video/x-raw,framerate={self.fps}/1",
                    "!", "videorate", "drop-only=true", "!", f"video/x-raw,framerate={self.read_fps}/1"]
        gst += ["!", "videoscale", "!", "videoconvert", "!",
                f"video/x-raw,format=BGR,width={self.width},height={self.height}",
                "!", "queue", "leaky=downstream", "max-size-buffers=1",
                "max-size-bytes=0", "max-size-time=0", "!", "fdsink", "fd=1", "sync=false"]
        gst_env = env.copy()
        if not self.gst_debug:
            gst_env["GST_DEBUG"] = "0"
        self._gst = subprocess.Popen(gst, env=gst_env, stdout=subprocess.PIPE, bufsize=0)

    def frames(self) -> Iterator["object"]:
        if self._stopping():
            return
        if self._gst is None or self._gst.stdout is None:
            self.start()
        with self._process_lock:
            gst, scrcpy = self._gst, self._scrcpy
            if self._stopping():
                return
            assert gst is not None and gst.stdout is not None
            descriptor = gst.stdout.fileno()
            os.set_blocking(descriptor, False)
        row_bytes = self.width * 3
        # GStreamer's packed BGR rows are aligned to four bytes. For widths
        # such as 641, treating padding as pixels would desynchronize frames.
        row_stride = (row_bytes + 3) & ~3
        frame_bytes = row_stride * self.height
        first_frame = True
        try:
            with selectors.DefaultSelector() as selector:
                selector.register(descriptor, selectors.EVENT_READ)
                while not self._stopping():
                    timeout = self.startup_timeout_sec if first_frame else self.frame_timeout_sec
                    deadline = time.monotonic() + timeout
                    data = bytearray()
                    while len(data) < frame_bytes:
                        if self._stopping():
                            return
                        for name, process in (("scrcpy", scrcpy), ("GStreamer", gst)):
                            if process is not None and process.poll() is not None:
                                raise RuntimeError("%s exited with code %s" % (name, process.returncode))
                        remaining = deadline - time.monotonic()
                        if remaining <= 0:
                            raise TimeoutError("timed out waiting for %s camera frame" %
                                               ("first" if first_frame else "next"))
                        if not selector.select(min(0.1, remaining)):
                            continue
                        if self._stopping():
                            return
                        try:
                            chunk = os.read(descriptor, frame_bytes - len(data))
                        except BlockingIOError:
                            continue
                        if not chunk:
                            return
                        data.extend(chunk)
                    first_frame = False
                    rows = __import__("numpy").frombuffer(data, dtype="uint8").reshape((self.height, row_stride))
                    frame = rows[:, :row_bytes].reshape((self.height, self.width, 3))
                    yield frame
        except (OSError, ValueError):
            # close() may close the descriptor while a selector is waiting.
            if not self._stopping():
                raise

    def close(self) -> None:
        self._closed.set()
        with self._process_lock:
            processes = [process for process in (self._gst, self._scrcpy) if process is not None]
            self._gst = None
            self._scrcpy = None
            errors = []
            for process in processes:
                if process.poll() is None:
                    try:
                        process.send_signal(signal.SIGINT)
                    except ProcessLookupError:
                        pass
                    except OSError as error:
                        errors.append(error)
            for process in processes:
                try:
                    process.wait(timeout=1.0)
                except subprocess.TimeoutExpired:
                    try:
                        try:
                            process.kill()
                        except ProcessLookupError:
                            pass
                        process.wait(timeout=1.0)
                    except (OSError, subprocess.TimeoutExpired) as error:
                        errors.append(error)
                except OSError as error:
                    errors.append(error)
                finally:
                    for stream in (process.stdin, process.stdout, process.stderr):
                        if stream is not None:
                            stream.close()
            if self._tempdir is not None:
                self._tempdir.cleanup()
                self._tempdir = None
            self._fifo = None
            if errors:
                raise RuntimeError("camera child cleanup failed: " + str(errors[0]))


def main() -> int:
    parser = argparse.ArgumentParser(description="用 scrcpy + GStreamer + OpenCV 读取手机摄像头")
    parser.add_argument("--serial")
    parser.add_argument("--facing", choices=["front", "back", "external", "any"], default="back")
    parser.add_argument("--camera-id")
    parser.add_argument("--width", type=int, default=1280)
    parser.add_argument("--height", type=int, default=720)
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--no-display", action="store_true", help="只读取帧，不打开 OpenCV 窗口")
    args = parser.parse_args()
    count = 0
    started = time.monotonic()
    try:
        with ScrcpyCamera(serial=args.serial, facing=args.facing, camera_id=args.camera_id, width=args.width, height=args.height, fps=args.fps) as camera:
            for frame in camera.frames():
                count += 1
                elapsed = time.monotonic() - started
                if count == 1 or count % 30 == 0:
                    print(f"frames={count} fps={count / max(elapsed, 1e-6):.1f} shape={frame.shape}", flush=True)
                if not args.no_display:
                    cv2.imshow("phone camera (q to quit)", frame)
                    if cv2.waitKey(1) & 0xFF == ord("q"):
                        break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    sys.exit(main())
