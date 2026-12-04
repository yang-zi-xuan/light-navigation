"""Query independent task-camera and spatial MCP servers. Persist only numeric image metadata.

Run in the existing navigation MCP virtualenv with the ROS package overlay sourced.
The operator controls the existing camera publisher. This client only reads its bridge.
"""
import argparse
import asyncio
import base64
from contextlib import AsyncExitStack
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time

from mcp import ClientSession, stdio_client
from mcp.client.stdio import StdioServerParameters


async def connect(stack, params):
    reader, writer = await stack.enter_async_context(stdio_client(params))
    session = await stack.enter_async_context(ClientSession(reader, writer))
    await session.initialize()
    return session


async def read(session, name, args):
    started = time.time_ns()
    result = await session.call_tool(name, args)
    ended = time.time_ns()
    if getattr(result, 'is_error', False) or getattr(result, 'isError', False):
        raise RuntimeError('MCP call failed: ' + name)
    record = json.loads(result.content[0].text)
    return record, result.content[1:], [str(started), str(ended)]


async def fresh_phone(vision, tool):
    deadline = time.monotonic() + 18
    while time.monotonic() < deadline:
        arguments = {"sources": ["phone"]} if tool == "robot_observe" else {}
        try:
            meta, blocks, interval = await read(vision, tool, arguments)
        except RuntimeError:
            await asyncio.sleep(.25)
            continue
        if tool == "robot_observe":
            meta = next((item for item in meta.get("observations", []) if item.get("source") == "phone"), {})
        if meta.get('ok') and len(blocks) == 1 and blocks[0].type == 'image':
            block = blocks[0]
            mime = getattr(block, 'mime_type', None) or getattr(block, 'mimeType', None)
            pixels = base64.b64decode(block.data, validate=True)
            if mime != 'image/jpeg' or not pixels.startswith(b'\xff\xd8') or not pixels.endswith(b'\xff\xd9'):
                raise ValueError('invalid JPEG block')
            keys = ('sensor', 'topic', 'frame_id', 'width', 'height', 'jpeg_width', 'jpeg_height',
                    'stamp_basis', 'age_ms', 'freshness_limit_ms', 'response_wall_ns', 'source')
            if meta.get('age_ms', 0) > meta.get('freshness_limit_ms', 2500) or int(meta['stamp_ns']) <= 0:
                raise ValueError('invalid phone freshness or source time')
            return {**{k: meta.get(k) for k in keys}, 'stamp_ns': str(meta['stamp_ns']),
                    'mime': mime, 'jpeg_bytes': len(pixels), 'call_wall_interval_ns': interval}
        await asyncio.sleep(.25)
    raise TimeoutError('no fresh phone JPEG; check the task camera publisher and bridge endpoint')


def android_camera_idle():
    proc = subprocess.run(['adb','shell','dumpsys','media.camera'], check=True, timeout=4.,
                          stdin=subprocess.DEVNULL, capture_output=True, text=True)
    return bool(re.search(r'Active Camera Clients:\s*\[\s*\]', proc.stdout))


async def probe(args):
    env = os.environ.copy()
    if args.endpoint:
        env['VLN_SENSOR_BRIDGE_ENDPOINT'] = args.endpoint
    env['D435_AUTO_ACQUIRE'] = '0'
    tool = 'get_task_phone_image' if args.task_mcp else 'robot_observe'
    result = dict(passed=False, ros_domain_id=env.get('ROS_DOMAIN_ID', '0'),
                  phone_tool=tool, association='unresolved', regions=[])
    try:
        async with AsyncExitStack() as stack:
            # The ROS executable requires system Python; the Astra navigation server uses its own venv.
            spatial = await connect(stack, StdioServerParameters(command=str(args.spatial_mcp.resolve()), env=env))
            if args.task_mcp:
                vision = await connect(stack, StdioServerParameters(command=str(args.task_mcp.resolve()), env=env))
            else:
                vision = await connect(stack, StdioServerParameters(command=sys.executable,
                    args=['-m', 'agent_harness.codex_mcp'], cwd=args.harness_dir, env=env))
            names = {t.name for t in (await vision.list_tools()).tools}
            if args.task_mcp and names != {tool}:
                raise RuntimeError('independent server must expose only its image tool')
            if not args.task_mcp and tool not in names:
                raise RuntimeError('expected phone tools missing')
            result['phone_tools_present'] = sorted(names & {tool})
            if args.task_mcp:
                result['camera_idle_before_call'] = android_camera_idle()
                if not result['camera_idle_before_call']:
                    raise RuntimeError('cold-start test requires an idle phone')
            image = result['image'] = await fresh_phone(vision, tool)
            scene, blocks, interval = await read(spatial, 'get_scene_overview',
                {'limit': 8,'front_view': True} if args.task_mcp else {'limit': 8})
            if scene['status'] != 'ok' or not scene['fresh']:
                raise RuntimeError('spatial scene is unavailable or stale')
            result['scene'] = {k: scene[k] for k in ('frame','session','revision','pose_ns','cloud_ns','stored_points')}
            result['scene']['call_wall_interval_ns'] = interval
            result['scene']['pose_minus_phone_ingest_ms'] = (int(scene['pose_ns'])-int(image['stamp_ns']))/1e6
            if args.task_mcp:
                front = scene['front_view']
                if len(blocks) != 1 or blocks[0].type != 'image' or front['status'] != 'ok':
                    raise RuntimeError('missing virtual forward geometry image')
                png = base64.b64decode(blocks[0].data, validate=True)
                if not png.startswith(b'\x89PNG\r\n\x1a\n') or len(front['anchors']) < 2:
                    raise ValueError('invalid PNG or fewer than two measured anchors')
                result['front_view'] = {k:front[k] for k in ('kind','size','anchor_kind','visible_cells','source_points')}
                result['front_view'].update(png_bytes=len(png), count=len(front['anchors']))
                anchors = [front['anchors'][0], front['anchors'][-1]]
                result['front_view']['tested_anchors'] = anchors
                requests = [dict(frame=scene['frame'],center=a['map_xyz'],half_extent=[.18]*3) for a in anchors]
            else:
                requests = [dict(frame='g1_base_link',center=[1.55,side*.8,0.],
                                 half_extent=[1.45,.8,1.15]) for side in (1,-1)]
            for box in requests:
                query = dict(box, limit=12, expected_session=scene['session'])
                region, _, interval = await read(spatial, 'get_region', query)
                if region['status'] != 'ok' or not region['fresh'] or region['session'] != scene['session']:
                    raise RuntimeError('region is unavailable or belongs to a different map epoch')
                entry = {k: region[k] for k in ('frame','session','revision','pose_ns','truncated')}
                entry.update(request=query, count=len(region['points']), call_wall_interval_ns=interval)
                if region['points']:
                    point = region['points'][0]
                    entry['sample'] = {k: point[k] for k in ('id','position','last_direct_ns','visibility','position_basis')}
                result['regions'].append(entry)
            result['passed'] = all(r['count'] > 0 for r in result['regions'])
            if args.task_mcp:
                result['camera_idle_after_call'] = android_camera_idle()
                result['passed'] &= result['camera_idle_after_call'] and image['source'] == 'on_demand_scrcpy'
    finally:
        args.output.write_text(json.dumps(result, indent=2) + '\n', encoding='utf-8')
    if not result['passed']:
        raise RuntimeError('test requires at least one measured point in each region')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--endpoint', help='navigation sensor bridge IPC endpoint in harness mode')
    mode = parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--task-mcp', type=Path, help='independent MCP executable for a cold-start test')
    mode.add_argument('--harness-dir', type=Path, help='existing navigation MCP working directory')
    parser.add_argument('--spatial-mcp', type=Path, required=True)
    asyncio.run(probe(parser.parse_args()))
