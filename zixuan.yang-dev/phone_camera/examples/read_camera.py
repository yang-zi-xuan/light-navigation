#!/usr/bin/env python3
"""Read a live Android camera stream from scrcpy with OpenCV via GStreamer."""
from __future__ import annotations

import argparse
from functools import lru_cache
import math
import os
import re
import selectors
import signal
import struct
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path
from typing import Iterator, Optional

import cv2

ROOT = Path(__file__).resolve().parents[1]
SCRCPY = ROOT.parents[1] / ".runtime" / "phone-camera" / "bin" / "scrcpy"
SERVER = ROOT / "bin" / "scrcpy-server"


def phone_clock_sample(serial):
    """Bound Android CLOCK_MONOTONIC -> host Unix time during one ADB round trip."""
    start = time.time_ns()
    mono = time.monotonic_ns()
    reply = subprocess.run(["adb", "-s", serial, "shell",
                            "dumpsys gfxinfo com.android.systemui 2>/dev/null | head -n 2"],
                           capture_output=True, text=True, check=True, timeout=2)
    end_mono = time.monotonic_ns()
    end = time.time_ns()
    match = re.search(r"(?m)^Uptime:\s*(\d+)\s+Realtime:", reply.stdout)
    if not match or abs((end-start)-(end_mono-mono))>2000000:
        raise ValueError("Android Uptime unavailable or host realtime clock stepped")
    android = int(match.group(1))*1000000
    # Android reports truncated milliseconds. Encoder surfaces use MONOTONIC
    # (Uptime), while /proc/uptime and SystemClock.elapsedRealtime include suspend.
    low, high = start-android-1000000, end-android
    return (low+high)//2, (high-low+1)//2, end_mono, end-end_mono


class MediaClock:
    def __init__(self,serial,closed):
        self.serial=serial
        self.closed=closed
        self.best=None
        self.thread=None

    def start(self):
        if self.thread is None:
            self.thread=threading.Thread(target=self._sync, name="phone-pts-clock", daemon=True)
            self.thread.start()

    def _sync(self):
        while not self.closed.is_set():
            observations=[]
            for _ in range(4):
                if self.closed.is_set():
                    return
                try:
                    observations.append(phone_clock_sample(self.serial))
                    self.best=min(observations, key=lambda item:item[1])
                except (OSError, ValueError, subprocess.SubprocessError):
                    continue
            if self.closed.wait(15 if observations else 2):
                return

    def map(self,pts_ns,sequence):
        received=time.time_ns()
        now=time.monotonic_ns()
        meta={"sequence":sequence, "device_pts_ns":pts_ns, "received_unix_ns":received,
              "source":"android_mediacodec_monotonic", "capture_unix_ns":None, "uncertainty_ns":None}
        sample=self.best
        if sample is None:
            meta["state"]="clock_unavailable"
            return meta
        offset,bound,sampled,wall_minus_mono=sample
        age=now-sampled
        if age>45000000000 or abs((received-now)-wall_minus_mono)>3000000:
            meta["state"]="clock_mapping_expired"
            return meta
        capture=pts_ns+offset
        # Include Matroska's millisecond quantization and drift between synchronizations.
        uncertainty=bound+1000000+max(0,age)//5000
        if capture>received+uncertainty or received-capture>5000000000:
            meta["state"]="encoder_clock_mismatch"
            return meta
        meta.update(state="mapped",capture_unix_ns=capture,uncertainty_ns=uncertainty)
        return meta


def gdp_header(raw):
    if len(raw)!=62 or raw[:2]!=b"\x01\x00":
        raise ValueError("invalid GStreamer GDP header")
    return struct.unpack_from(">HIQ",raw,4)


@lru_cache(maxsize=1)
def jetson_video_available():
    if not Path("/etc/nv_tegra_release").is_file():
        return False
    if not all(os.access(device, os.R_OK | os.W_OK) for device in ("/dev/nvhost-nvdec", "/dev/nvhost-vic")):
        return False
    try:
        return all(subprocess.run(["gst-inspect-1.0", element], stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL, timeout=3).returncode == 0
                   for element in ("nvv4l2decoder", "nvvidconv"))
    except (OSError, subprocess.TimeoutExpired):
        return False


def decoder_command(source, width, height, fps, read_fps, data_fd, *, hardware):
    # VIC on JetPack 5 can emit a correctly sized, corrupt BGRx buffer when
    # the 4:2:0 resize target has an odd dimension.
    hardware = hardware and not (width % 2 or height % 2)
    gst = ["gst-launch-1.0", "-q", "filesrc", f"location={source}", "!", "matroskademux",
           "!", "h264parse", "!", "nvv4l2decoder" if hardware else "avdec_h264"]
    memory_caps = "video/x-raw(memory:NVMM)" if hardware else "video/x-raw"
    if read_fps is not None:
        # scrcpy may omit Matroska's nominal rate. capssetter leaves PTS
        # intact and drop-only discards whole frames without inventing any.
        gst += ["!", "capssetter", f"caps={memory_caps},framerate={fps}/1", "!", "videorate",
                "drop-only=true", "!", f"{memory_caps},framerate={read_fps}/1"]
    if hardware:
        # VIC scales and converts in one pass, then exports to system memory.
        # The remaining CPU conversion just packs BGRx into OpenCV's 3-channel BGR.
        gst += ["!", "nvvidconv", "compute-hw=2", "!", f"video/x-raw,format=BGRx,width={width},height={height}"]
    else:
        gst += ["!", "videoscale"]
    return gst + ["!", "videoconvert", "!", f"video/x-raw,format=BGR,width={width},height={height}",
                  "!", "queue", "leaky=downstream", "max-size-buffers=1", "max-size-bytes=0", "max-size-time=0",
                  "!", "gdppay", "crc-header=false", "!", "fdsink", f"fd={data_fd}", "sync=false"]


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
        self._clock = MediaClock(self.serial,self._closed)
        self.last_frame_timing = None
        self._process_lock = threading.RLock()
        self._fifo: Optional[Path] = None
        self._tempdir: Optional[tempfile.TemporaryDirectory] = None
        self._scrcpy: Optional[subprocess.Popen] = None
        self._gst: Optional[subprocess.Popen] = None
        self._gdp_stream = None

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
        self._origin_file = fifo.with_suffix(".origin")
        env["ASTRA_SCRCPY_PTS_ORIGIN"] = str(self._origin_file)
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
        gst_env = env.copy()
        if not self.gst_debug:
            gst_env["GST_DEBUG"] = "0"
        # Some Jetson plugins print messages on stdout, including at EOS. Give
        # fdsink its own pipe; stdout/stderr are ordinary service diagnostics.
        reader, writer = os.pipe()
        self._gdp_stream = os.fdopen(reader, "rb", buffering=0)
        try:
            gst = decoder_command(fifo, self.width, self.height, self.fps, self.read_fps, writer,
                                  hardware=jetson_video_available())
            self._gst = subprocess.Popen(gst, env=gst_env, pass_fds=(writer,), stdout=sys.stderr)
        finally:
            os.close(writer)

    def frames(self) -> Iterator["object"]:
        if self._stopping():
            return
        if self._gst is None or self._gdp_stream is None:
            self.start()
        with self._process_lock:
            gst, scrcpy = self._gst, self._scrcpy
            if self._stopping():
                return
            assert gst is not None and self._gdp_stream is not None
            descriptor = self._gdp_stream.fileno()
            os.set_blocking(descriptor, False)
        row_bytes = self.width * 3
        # GStreamer's packed BGR rows are aligned to four bytes. For widths
        # such as 641, treating padding as pixels would desynchronize frames.
        row_stride = (row_bytes + 3) & ~3
        frame_bytes = row_stride * self.height
        first_frame = True
        sequence = 0
        origin_ns = None
        previous_pts = None
        self._clock.start()
        try:
            with selectors.DefaultSelector() as selector:
                selector.register(descriptor, selectors.EVENT_READ)
                def read_packet_bytes(size,deadline):
                    data = bytearray()
                    while len(data) < size:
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
                            chunk = os.read(descriptor, size - len(data))
                        except BlockingIOError:
                            continue
                        if not chunk:
                            return
                        data.extend(chunk)
                    return data

                deadline = time.monotonic() + self.startup_timeout_sec
                while not self._stopping():
                    header = read_packet_bytes(62,deadline)
                    if header is None:
                        return
                    kind,size,relative_pts = gdp_header(header)
                    if size>max(1024*1024,frame_bytes) or (kind==1 and size!=frame_bytes):
                        raise ValueError("unexpected GStreamer frame payload size")
                    data=read_packet_bytes(size,deadline)
                    if data is None:
                        return
                    if kind!=1:  # Stream-start, caps and segment records precede pixel buffers.
                        continue
                    if relative_pts>=2**63 or (previous_pts is not None and relative_pts<=previous_pts):
                        raise ValueError("missing or nonmonotonic camera PTS")
                    previous_pts=relative_pts
                    if origin_ns is None:
                        origin_ns=int(self._origin_file.read_text(encoding="ascii").strip())*1000
                    sequence+=1
                    self.last_frame_timing=self._clock.map(origin_ns+relative_pts,sequence)
                    first_frame = False
                    rows = __import__("numpy").frombuffer(data, dtype="uint8").reshape((self.height, row_stride))
                    frame = rows[:, :row_bytes].reshape((self.height, self.width, 3))
                    yield frame
                    deadline=time.monotonic()+self.frame_timeout_sec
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
            if self._gdp_stream is not None:
                self._gdp_stream.close()
                self._gdp_stream = None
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
