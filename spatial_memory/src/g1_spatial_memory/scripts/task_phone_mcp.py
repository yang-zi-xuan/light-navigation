#!/usr/bin/env python3
"""On-demand G1 chest phone observation. Run separately from the map and console."""
import asyncio
import base64
import json
import os
from pathlib import Path
import signal
import sys
import time

class Unavailable(RuntimeError):
    pass


def capture(resolution):
    """The worker runs in ROS system Python, which has cv2 and the camera driver."""
    import fcntl
    import re
    import subprocess
    import cv2
    import numpy as np
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image

    cv2.setNumThreads(1)
    hd = resolution == 'hd'
    width, height = (1280, 720) if hd else (640, 360)
    topic = '/sensors/phone/image_hd_raw' if hd else '/sensors/phone/image_raw'
    rclpy.init()
    node = rclpy.create_node('task_phone_observation_' + str(os.getpid()))
    latest = []

    def on_image(msg):
        latest[:] = [msg]

    def encode(image, stamp, path):
        ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 88])
        if not ok or jpeg.size > 2 * 1024 * 1024:
            raise Unavailable('jpeg_encode_failed')
        return dict(ok=True, source=path, stamp_ns=str(stamp), stamp_basis='host_video_ingest',
                    width=image.shape[1], height=image.shape[0], position_m=None,
                    topic=topic if path == 'existing_ros_publisher' else None,
                    jpeg_base64=base64.b64encode(jpeg).decode('ascii'))

    try:
        node.create_subscription(Image, topic, on_image, qos_profile_sensor_data)
        # Discover and reuse an existing publisher. Give a discovered 1 Hz source two periods.
        start = time.monotonic()
        deadline = start + 0.9
        saw_publisher = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.08)
            if node.count_publishers(topic):
                saw_publisher = True
                deadline = start + 2.8
            if latest:
                msg = latest.pop()
                stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                age = (node.get_clock().now().nanoseconds - stamp) / 1e6
                if not 0 <= age <= 2500:
                    continue
                if (msg.encoding not in ('rgb8', 'bgr8') or not 1 <= msg.width <= 1920 or
                        not 1 <= msg.height <= 1080 or not 3*msg.width <= msg.step <= 3*msg.width+1024 or
                        len(msg.data) != msg.height*msg.step):
                    raise Unavailable('unsupported_ros_image')
                frame = np.ndarray((msg.height,msg.width,3), np.uint8, buffer=msg.data, strides=(msg.step,3,1))
                if msg.encoding == 'rgb8':
                    frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
                return encode(frame, stamp, 'existing_ros_publisher')
        if saw_publisher or node.count_publishers(topic):
            raise Unavailable('existing_publisher_without_fresh_frame')
        # Serialize independent task readers and preserve acquisition already owned by an Android client.
        runtime = Path(os.getenv('XDG_RUNTIME_DIR') or Path.home()/'.cache'/'g1-task-vision')
        runtime.mkdir(mode=0o700, parents=True, exist_ok=True)
        with (runtime/'g1-task-phone.lock').open('a') as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                raise Unavailable('phone_in_use')
            other = '/sensors/phone/image_raw' if hd else '/sensors/phone/image_hd_raw'
            if node.count_publishers(topic) or node.count_publishers(other):
                raise Unavailable('existing_publisher_without_fresh_frame')
            driver_root = os.getenv('G1_TASK_PHONE_DRIVER_ROOT')
            if driver_root:
                sys.path.insert(0, driver_root)
            try:
                from phone_camera.examples.read_camera import ScrcpyCamera
            except ImportError as error:
                raise Unavailable('phone driver unavailable; set G1_TASK_PHONE_DRIVER_ROOT: '+str(error)) from error
            camera = ScrcpyCamera(width=width, height=height, capture_width=1280, capture_height=720,
                                  read_fps=1, startup_timeout_sec=8., frame_timeout_sec=2.)
            info = subprocess.run(['adb','-s',camera.serial,'shell','dumpsys','media.camera'],
                                  stdin=subprocess.DEVNULL, capture_output=True, timeout=3., text=True)
            if info.returncode != 0 or not re.search(r'Active Camera Clients:\s*\[\s*\]', info.stdout):
                raise Unavailable('camera_busy_or_ownership_unknown')
            with camera:
                frame = next(camera.frames(), None)
                stamp = time.time_ns()
                if frame is None:
                    raise Unavailable('no_decoded_frame')
                return encode(frame, stamp, 'on_demand_scrcpy')
    finally:
        node.destroy_node()
        rclpy.shutdown()


async def observation(resolution):
    # Own the whole worker group so timeout/cancellation also clears any children during setup.
    proc = await asyncio.create_subprocess_exec('/usr/bin/python3', __file__, '--capture-worker', resolution,
        stdin=asyncio.subprocess.DEVNULL, stdout=asyncio.subprocess.PIPE, start_new_session=True)
    try:
        data, _ = await asyncio.wait_for(proc.communicate(), 22.)
        if proc.returncode != 0 or len(data) > 3 * 1024 * 1024:
            raise Unavailable('capture_worker_failed')
        return json.loads(data)
    finally:
        if proc.returncode is None:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
                await asyncio.wait_for(proc.wait(), 3.)
            except asyncio.TimeoutError:
                try:
                    os.killpg(proc.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                await proc.wait()
            except ProcessLookupError:
                pass


async def serve():
    from mcp.server import Server
    from mcp.server.stdio import stdio_server
    from mcp.types import CallToolResult, ImageContent, ListToolsResult, TextContent, Tool

    async def tools(ctx, params):
        return ListToolsResult(tools=[Tool(name='get_task_phone_image', description='Read one current chest phone JPEG. '
            'Reuses an active ROS publisher or temporarily opens an idle phone. No calibrated 3D projection.',
            inputSchema=dict(type='object', properties=dict(resolution=dict(type='string',
            enum=['standard','hd'])), additionalProperties=False))])

    async def call(ctx, params):
        if params.name != 'get_task_phone_image':
            raise ValueError('unknown tool')
        args = params.arguments or {}
        resolution = args.get('resolution', 'standard')
        if set(args) - {'resolution'} or resolution not in ('standard','hd'):
            raise ValueError('invalid resolution')
        try:
            result = await observation(resolution)
        except (Unavailable, asyncio.TimeoutError, OSError, ValueError) as error:
            result = dict(ok=False, error=str(error) or type(error).__name__)
        pixels = result.pop('jpeg_base64', None)
        result['response_wall_ns'] = str(time.time_ns())
        content = [TextContent(type='text', text=json.dumps(result))]
        if result.get('ok') and pixels:
            content.append(ImageContent(type='image', mimeType='image/jpeg', data=pixels))
        return CallToolResult(content=content, isError=not bool(result.get('ok') and pixels))

    server = Server('g1-task-phone', on_list_tools=tools, on_call_tool=call)
    async with stdio_server() as (reader, writer):
        await server.run(reader, writer, server.create_initialization_options())


if __name__ == '__main__':
    if sys.argv[1:2] == ['--capture-worker']:
        try:
            if sys.argv[2:] not in (['standard'], ['hd']):
                raise Unavailable('invalid_resolution')
            record = capture(sys.argv[2])
        except Exception as error:
            record = dict(ok=False, error=str(error) if isinstance(error, Unavailable) else type(error).__name__)
        print(json.dumps(record))
    else:
        import importlib.util
        if importlib.util.find_spec('mcp') is None:
            venv_python = os.getenv('G1_TASK_PHONE_MCP_PYTHON')
            if not venv_python or os.path.realpath(venv_python) == os.path.realpath(sys.executable):
                sys.exit('MCP SDK unavailable; set G1_TASK_PHONE_MCP_PYTHON to the navigation MCP interpreter')
            os.execv(venv_python, [venv_python, __file__])
        asyncio.run(serve())
