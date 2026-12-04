"""Bounded workstation renderer for complete, frozen map chunks and pixel lookup.

The caller owns the map lock throughout render(). It supplies every live XYZ exactly
once, cloud_complete=True, and cloud_point_count for that frozen state. This module
never reads snapshot['points'], which is only a preview. Example:

    meta, images = views.render({'view': 'base_forward', 'depth': True},
                               snapshot, iter(full_xyz_chunks), marks)
    hit = views.sample(meta['view_ref'], [[320, 200]])

All returned positions are map metres. Image pixels have integer centres, origin at
top left. Numeric depth is optical +Z, not range. Enlarged display points and labels
never create valid measurement pixels. Official URDF visual triangles, when usable,
participate in the same depth test and carry an explicit body mask. Environment
geometry remains points. No robot commands, ROS imports, or network access occur.
Each chunk can instead be (xyz, corrected_mask), where every true boolean identifies
the committed surface estimate used for both color and numeric pixel lookup.
"""
import base64
from collections import OrderedDict
import copy
import io
import json
import math
from pathlib import Path
import struct
import threading
import time
import uuid

import numpy as np
from PIL import Image, ImageDraw, ImageFont

from body_kinematics import transform


def _vector(value, size=3):
    result = np.asarray(value, dtype=np.float64)
    if result.shape != (size,) or not np.isfinite(result).all():
        raise ValueError('invalid finite vector')
    return result


def _integer(value, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError('integer outside supported bounds')
    return value


def _number(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError('number outside supported bounds')
    return float(value)


def _pose(row):
    return transform(row['xyz'], row['quat_xyzw'])


def _body_usable(snapshot):
    body = snapshot.get('body') or {}
    try:
        return bool(snapshot.get('fresh') and body.get('fresh') and body.get('overlay_allowed') and
                    body.get('status') == 'ok' and body.get('frame') == snapshot.get('frame') == 'map' and
                    str(body['session']) == str(snapshot['session']) and
                    abs(int(body['pose_ns'])-int(snapshot['pose_ns'])) <= 200_000_000)
    except (KeyError, ValueError, TypeError):
        return False


def _camera(args, snapshot):
    view = args.get('view', 'overview')
    if view == 'depth':
        view = 'chest'
    if view not in ('overview', 'base_forward', 'chest', 'look_at', 'top'):
        raise ValueError('unsupported view')
    base = snapshot.get('base')
    if not snapshot.get('fresh') or not base:
        raise ValueError('fresh robot pose required')
    root = transform(base['position'], base['orientation'])
    centre = root[:3, 3]
    width = _integer(args.get('width', 640 if view == 'base_forward' else 960), 64, 1024)
    height = _integer(args.get('height', 400 if view == 'base_forward' else 640), 64, 768)
    hfov = _number(args.get('horizontal_fov_deg', 90 if view == 'base_forward' else 65), 15, 140)
    up = np.array([0., 0., 1.])
    forward = root[:3, 0]
    origin = centre.copy()
    if view == 'overview':
        target = np.array([*centre[:2], float(snapshot.get('sole_z_m', centre[2]-.8))+.8])
        origin = target + root[:3, :3] @ np.array([-3., -4., 2.7])
        forward = target-origin
    elif view == 'chest':
        if not _body_usable(snapshot):
            raise ValueError('aligned torso pose required for chest view')
        torso = next((v for v in snapshot['body'].get('links', []) if v['name'] == 'torso_link'), None)
        if torso is None:
            raise ValueError('torso_link unavailable')
        pose = _pose(torso)
        # Virtual view mount, deliberately unrelated to the uncalibrated phone.
        origin = pose[:3, 3] + pose[:3, :3] @ np.array([.18, 0., .20])
        forward, up = pose[:3, 0], pose[:3, 2]
    elif view == 'top':
        origin = centre + np.array([0., 0., 6.])
        forward, up = np.array([0., 0., -1.]), np.array([1., 0., 0.])
    if 'origin_m' in args:
        origin = _vector(args['origin_m'])
    if 'orientation' in args:
        pose = transform([0, 0, 0], _vector(args['orientation'], 4))
        forward, up = pose[:3, 0], pose[:3, 2]
    if 'look_at' in args:
        forward = _vector(args['look_at'])-origin
    elif view == 'look_at' and 'orientation' not in args:
        raise ValueError('look_at coordinate or orientation required')
    if 'up' in args:
        up = _vector(args['up'])
    length = np.linalg.norm(forward)
    if length < 1e-8:
        raise ValueError('camera target coincides with origin')
    forward = forward/length
    right = np.cross(forward, up)
    if np.linalg.norm(right) < 1e-8:
        raise ValueError('camera up is parallel to view direction')
    right /= np.linalg.norm(right)
    rotation = np.column_stack((right, np.cross(forward, right), forward))
    span = _number(args.get('span_m', 8.), .05, 30.)
    orthographic = view == 'top'
    fx = width/span if orthographic else width/(2*math.tan(math.radians(hfov)/2))
    matrix = np.eye(4)
    matrix[:3, :3], matrix[:3, 3] = rotation, origin
    projection = [[fx, 0., 0., (width-1)/2], [0., fx, 0., (height-1)/2], [0., 0., 0., 1.]] if orthographic else [
        [fx, 0., (width-1)/2, 0.], [0., fx, (height-1)/2, 0.], [0., 0., 1., 0.]]
    return dict(view=view, width=width, height=height, fx=fx, fy=fx, cx=(width-1)/2,
                cy=(height-1)/2, near=.03, far=30., orthographic=orthographic,
                horizontal_fov_deg=None if orthographic else hfov, span_m=span if orthographic else None,
                origin=origin, rotation=rotation, map_from_camera=matrix.tolist(),
                pixel_projection_matrix=projection, axes='x_right_y_down_z_forward')


def _project(world, camera):
    local = (world-camera['origin']) @ camera['rotation']
    divisor = np.ones(len(local)) if camera['orthographic'] else local[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        u = camera['cx'] + camera['fx']*local[:, 0]/divisor
        v = camera['cy'] + camera['fy']*local[:, 1]/divisor
    return local, u, v


def _commit(depth, xyz, kind, colors, pixels, distance, positions, source_kind, color=None):
    """One nearest actual hit per pixel. All submitted candidates are considered."""
    # A nearer hit from an earlier chunk already settles many pixels in a
    # dense map. Sort only candidates which could still change the z-buffer.
    candidates = np.flatnonzero(distance < depth[pixels])
    if not len(candidates):
        return
    order = candidates[np.lexsort((distance[candidates], pixels[candidates]))]
    ordered = pixels[order]
    first = np.r_[True, ordered[1:] != ordered[:-1]]
    chosen = order[first]
    dst = pixels[chosen]
    depth[dst], xyz[dst] = distance[chosen], positions[chosen]
    kind[dst] = source_kind if np.isscalar(source_kind) else source_kind[chosen]
    if color is not None:
        colors[dst] = color if np.ndim(color) == 1 else color[chosen]


class _OfficialBody:
    """Load the repo's packed GLB assets without a second geometry dependency."""
    def __init__(self, directory):
        self.directory = Path(directory).resolve()
        self.manifest = json.loads((self.directory/'manifest.json').read_text(encoding='utf8'))
        if self.manifest.get('schema') != 1 or self.manifest.get('meters_per_unit') != 1:
            raise ValueError('unsupported body manifest')
        self.meshes = {}

    def mesh(self, name):
        if name in self.meshes:
            return self.meshes[name]
        path = (self.directory/name).resolve()
        try:
            path.relative_to(self.directory)
        except ValueError:
            raise ValueError('invalid body asset path') from None
        if path.suffix != '.glb':
            raise ValueError('invalid body asset path')
        data = path.read_bytes()
        if len(data) > 16*1024*1024 or struct.unpack_from('<III', data) != (0x46546c67, 2, len(data)):
            raise ValueError('invalid GLB')
        size, tag = struct.unpack_from('<II', data, 12)
        if tag != 0x4e4f534a:
            raise ValueError('missing GLB JSON')
        doc = json.loads(data[20:20+size])
        count, tag = struct.unpack_from('<II', data, 20+size)
        if tag != 0x004e4942 or 28+size+count != len(data):
            raise ValueError('missing GLB binary')
        binary = memoryview(data)[28+size:]

        def accessor(index, expected):
            item = doc['accessors'][index]
            if item['type'] != expected or 'sparse' in item:
                raise ValueError('unsupported GLB accessor')
            view = doc['bufferViews'][item['bufferView']]
            dtype = {5123: '<u2', 5125: '<u4', 5126: '<f4'}[item['componentType']]
            columns = 3 if expected == 'VEC3' else 1
            stride = np.dtype(dtype).itemsize*columns
            if view.get('buffer', 0) != 0 or view.get('byteStride', stride) != stride:
                raise ValueError('unsupported interleaved body asset')
            return np.frombuffer(binary, dtype=dtype, count=item['count']*columns,
                                 offset=view.get('byteOffset', 0)+item.get('byteOffset', 0)).reshape(-1, columns)

        nodes = doc.get('nodes', [])
        if len(nodes) != 1 or set(nodes[0])-{'name', 'mesh'} or len(doc['meshes']) != 1:
            raise ValueError('unsupported transformed GLB nodes')
        primitives = doc['meshes'][0]['primitives']
        if len(primitives) != 1 or primitives[0].get('mode', 4) != 4:
            raise ValueError('unsupported body primitives')
        primitive = primitives[0]
        vertices = accessor(primitive['attributes']['POSITION'], 'VEC3')
        faces = accessor(primitive['indices'], 'SCALAR').reshape(-1, 3)
        if not np.isfinite(vertices).all() or np.max(faces, initial=0) >= len(vertices):
            raise ValueError('invalid body geometry')
        color = doc['materials'][primitive.get('material', 0)]['pbrMetallicRoughness']['baseColorFactor'][:3]
        self.meshes[name] = vertices, faces, np.clip(np.asarray(color)*255, 0, 255).astype(np.uint8)
        return self.meshes[name]

    def geometry(self, body):
        poses = {row['name']: _pose(row) for row in body.get('links', [])}
        # Fixed URDF attachments are exact model transforms. Missing finger feedback
        # does not invent a zero reference hand for measurement occlusion.
        joints = self.manifest['fixed_joints']
        for _ in joints:
            changed = False
            for joint in joints:
                if joint['child'] not in poses and joint['parent'] in poses:
                    poses[joint['child']] = poses[joint['parent']] @ _pose(joint)
                    changed = True
            if not changed:
                break
        self.missing_links = [name for name, visuals in self.manifest['links'].items() if visuals and name not in poses]
        for name, visuals in self.manifest['links'].items():
            if name not in poses:
                continue
            for visual in visuals:
                vertices, faces, color = self.mesh(visual['mesh'])
                pose = poses[name] @ _pose(visual)
                world = (vertices*_vector(visual['scale'])) @ pose[:3, :3].T + pose[:3, 3]
                yield world, faces, color


def _triangles(world, faces, color, camera, depth, xyz, kind, colors):
    """Perspective-correct triangle raster, bounded to 131072 candidates at a time."""
    local, u, v = _project(world, camera)
    z = local[:, 2]
    depths = z[faces]
    fully_inside = (depths >= camera['near']).all(axis=1) & (depths <= camera['far']).all(axis=1)
    crossing = ~fully_inside & (depths >= camera['near']).any(axis=1) & (depths <= camera['far']).any(axis=1)
    additions, triangles = [], []
    for face in faces[crossing]:
        polygon = [(world[index], z[index]) for index in face]
        for boundary, sign in ((camera['near'], 1.), (camera['far'], -1.)):
            output = []
            for index, current in enumerate(polygon):
                previous = polygon[index-1]
                old_inside = sign*(previous[1]-boundary) >= 0
                new_inside = sign*(current[1]-boundary) >= 0
                if old_inside != new_inside:
                    fraction = (boundary-previous[1])/(current[1]-previous[1])
                    output.append((previous[0]+fraction*(current[0]-previous[0]), boundary))
                if new_inside:
                    output.append(current)
            polygon = output
            if not polygon:
                break
        start = len(world)+len(additions)
        additions.extend(point for point, _ in polygon)
        triangles.extend((start, start+i, start+i+1) for i in range(1, len(polygon)-1))
    faces = faces[fully_inside]
    if triangles:
        world = np.vstack((world, additions))
        faces = np.vstack((faces, np.asarray(triangles, dtype=np.int64)))
        local, u, v = _project(world, camera)
        z = local[:, 2]
    screen = np.column_stack((u, v))
    if not len(faces):
        return 0
    triangles = screen[faces]
    low = np.maximum(np.ceil(triangles.min(axis=1)), [0, 0]).astype(np.int64)
    high = np.minimum(np.floor(triangles.max(axis=1)), [camera['width']-1, camera['height']-1]).astype(np.int64)
    a, b, c = triangles[:, 0], triangles[:, 1], triangles[:, 2]
    denominator = (b[:, 1]-c[:, 1])*(a[:, 0]-c[:, 0]) + (c[:, 0]-b[:, 0])*(a[:, 1]-c[:, 1])
    extent = np.maximum(0, high-low+1)
    areas = extent[:, 0]*extent[:, 1]
    active = (areas > 0) & (np.abs(denominator) > 1e-9)
    faces, triangles, low, extent, areas, denominator = [x[active] for x in (faces, triangles, low, extent, areas, denominator)]
    if not len(faces):
        return 0
    ends = np.cumsum(areas)
    starts = ends-areas
    normal = np.cross(world[faces[:, 1]]-world[faces[:, 0]], world[faces[:, 2]]-world[faces[:, 0]])
    normal /= np.maximum(np.linalg.norm(normal, axis=1)[:, None], 1e-15)
    light = np.array([.4, -.5, 1.])
    light /= np.linalg.norm(light)
    shaded = np.clip(np.asarray(color)*(0.45+0.55*np.abs(normal @ light))[:, None], 0, 255).astype(np.uint8)
    # Flat candidate indices can span many tiny triangles or a single large one.
    for offset in range(0, int(ends[-1]), 131072):
        indices = np.arange(offset, min(offset+131072, ends[-1]))
        ti = np.searchsorted(ends, indices, side='right')
        within = indices-starts[ti]
        px = low[ti, 0]+within % extent[ti, 0]
        py = low[ti, 1]+within // extent[ti, 0]
        a, b, c = triangles[ti, 0], triangles[ti, 1], triangles[ti, 2]
        wa = ((b[:, 1]-c[:, 1])*(px-c[:, 0])+(c[:, 0]-b[:, 0])*(py-c[:, 1]))/denominator[ti]
        wb = ((c[:, 1]-a[:, 1])*(px-c[:, 0])+(a[:, 0]-c[:, 0])*(py-c[:, 1]))/denominator[ti]
        weights = np.column_stack((wa, wb, 1-wa-wb))
        inside = (weights >= -1e-7).all(axis=1)
        ids, weights = faces[ti[inside]], weights[inside]
        if not camera['orthographic']:
            weights /= z[ids]
            weights /= weights.sum(axis=1)[:, None]
        distance = np.einsum('ij,ij->i', weights, z[ids])
        positions = np.einsum('ij,ijk->ik', weights, world[ids])
        _commit(depth, xyz, kind, colors, py[inside]*camera['width']+px[inside],
                distance, positions, 2, shaded[ti[inside]])
    return 0


# Near to far. The scale is optical Z, shared by the main and auxiliary images.
_DEPTH_RGB = np.array([[255, 231, 100], [255, 148, 52], [221, 76, 102],
                       [144, 77, 173], [65, 98, 184], [37, 135, 198]], dtype=np.uint8)
_VIEW_BACKGROUND = (23, 43, 54)


def _depth_limits(values, requested):
    if requested is not None:
        near, far = _vector(requested, 2)
        if not 0 <= near < far <= 30:
            raise ValueError('depth_range_m requires 0 <= near < far <= 30')
        return float(near), float(far)
    if not values.size:
        return 0., 1.
    # Sparse outliers should not consume most of the palette. Keep at least
    # 30 cm of contrast range so noise on a flat wall stays visually small.
    low, high = np.percentile(values, [2, 98])
    near = max(0., min(29.7, np.floor(min(low, (low+high-.30)/2)*10)/10))
    far = min(30., max(near+.30, np.ceil(high*10)/10))
    return float(near), float(round(far, 2))


def _depth_rgb(values, limits):
    stops = np.linspace(*limits, len(_DEPTH_RGB))
    return np.column_stack([np.interp(values, stops, channel) for channel in _DEPTH_RGB.T]).astype(np.uint8)


def _png(image):
    buffer = io.BytesIO()
    image.save(buffer, format='PNG')
    return buffer.getvalue()


def _font():
    for path in ('C:/Windows/Fonts/msyh.ttc', '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'):
        if Path(path).exists():
            return ImageFont.truetype(path, 13)
    return ImageFont.load_default()


def _draw_depth_key(image, hits, limits, font):
    """Draw the metric scale only over an unoccupied corner of the annotated image."""
    labels = (f'Near {limits[0]:g} m', f'Far {limits[1]:g} m')
    draw = ImageDraw.Draw(image)
    bounds = [draw.textbbox((0, 0), label, font=font) if hasattr(draw, 'textbbox') else
              (0, 0, *draw.textsize(label, font=font)) for label in labels]
    widths = [right-left for left, _, right, _ in bounds]
    padding, bar_height = 4, 6
    width = sum(widths) + 20 + 2*padding
    bar_top = padding + max(box[3]-box[1] for box in bounds) + 3
    height = bar_top + bar_height + padding
    if width + 2*padding > image.width or height + 2*padding > image.height:
        return None
    for y in (image.height-height-padding, padding):
        for x in (padding, image.width-width-padding):
            area = (x, y, x+width, y+height)
            if np.any(hits[y:y+height, x:x+width]) or np.any(np.asarray(image.crop(area)) != _VIEW_BACKGROUND):
                continue
            for i, left in enumerate((padding, width-padding-widths[1])):
                draw.text((x+left-bounds[i][0], y+padding-bounds[i][1]), labels[i],
                          fill=(245, 247, 249), font=font)
            gradient = _depth_rgb(np.linspace(*limits, width-2*padding), limits)
            bar = np.repeat(gradient[None, :, :], bar_height, axis=0)
            image.paste(Image.fromarray(bar), (x+padding, y+bar_top))
            return [x, y, x+width-1, y+height-1]
    return None


def _place_label(draw, name, font, x, y, width, height, occupied):
    def measure(text):
        if hasattr(draw,'textbbox'):
            left,top,right,bottom=draw.textbbox((0,0),text,font=font)
            return right-left,bottom-top
        return draw.textsize(text,font=font)
    shown=name
    while len(shown)>1 and measure(shown)[0]>min(220,width-8):
        shown=shown[:-2]+'…' if len(shown)>2 else '…'
    tw,th=measure(shown)
    tw,th=min(width-1,tw+8),min(height-1,th+8)
    candidates=[]
    for step in range(min(128,len(occupied)+2)):
        for dx,dy in ((9,-th-step*(th+2)),(9,4+step*(th+2)),
                      (-tw-9,-th-step*(th+2)),(-tw-9,4+step*(th+2))):
            l=max(0,min(width-tw-1,x+dx))
            t=max(0,min(height-th-1,y+dy))
            r,b=l+tw,t+th
            overlap=sum(max(0,min(r,old[2])-max(l,old[0]))*max(0,min(b,old[3])-max(t,old[1])) for old in occupied)
            candidates.append((overlap,step,l,t,r,b))
            if overlap==0:
                break
        if candidates[-1][0]==0:
            break
    _,_,l,t,r,b=min(candidates)
    occupied.append((l,t,r,b))
    return shown,(l,t,r,b)


_UNSCOPED = object()


class TaskViews:
    """Serial render jobs and immutable per-pixel snapshots with TTL/LRU limits."""
    def __init__(self, cache_bytes=64*1024*1024, ttl_s=120., model_dir=None, clock=time.monotonic,
                 max_points=16_777_216):
        self.cache_bytes = _integer(cache_bytes, 1024, 256*1024*1024)
        self.ttl_s = _number(ttl_s, .01, 3600.)
        self.max_points = _integer(max_points, 1, 33_554_432)
        self.clock, self.cache, self.bytes = clock, OrderedDict(), 0
        self.session = _UNSCOPED
        self.lock = threading.RLock()
        self.model_dir = model_dir or Path(__file__).resolve().parents[2]/'g1_console/web/public/g1-model'
        self.model = None

    def set_session(self, session):
        with self.lock:
            self.cache.clear()
            self.bytes = 0
            self.session = session

    def _expire(self):
        for key, row in list(self.cache.items()):
            if row['expires'] <= self.clock():
                self.bytes -= row['bytes']
                del self.cache[key]

    def render(self, args, snapshot, chunks, marks=()):
        """Return metadata and up to two MCP ImageContent dictionaries.

        Invalid inputs raise ValueError. Incomplete geometry returns loading with
        no view reference. The caller must keep its source cache frozen until this
        call returns; arrays are streamed and never retained by this object.
        """
        with self.lock:
            if self.session is not _UNSCOPED and snapshot.get('session') != self.session:
                return dict(status='map_session_changed'), []
            return self._render(args, snapshot, chunks, marks)

    def _render(self, args, snapshot, chunks, marks):
        if not isinstance(args, dict) or not isinstance(snapshot, dict):
            raise ValueError('render expects argument and snapshot objects')
        allowed = {'view', 'depth', 'depth_encoding', 'width', 'height', 'horizontal_fov_deg', 'origin_m', 'orientation',
                   'look_at', 'up', 'span_m', 'roi', 'environment_only', 'body', 'anchors', 'point_radius',
                   'color_by', 'depth_range_m'}
        if set(args)-allowed:
            raise ValueError('unsupported render arguments')
        for key in ('depth', 'environment_only', 'body', 'anchors'):
            if key in args and type(args[key]) is not bool:
                raise ValueError('render flags must be boolean')
        if snapshot.get('frame') != 'map' or not snapshot.get('session'):
            raise ValueError('map frame and session required')
        if snapshot.get('cloud_complete') is not True:
            return dict(status='loading', reason='complete_cloud_required'), []
        expected = _integer(snapshot.get('cloud_point_count'), 0, self.max_points)
        camera = _camera(args, snapshot)
        width, height = camera['width'], camera['height']
        radius = _integer(args.get('point_radius', 1), 0, 2)
        roi = args.get('roi')
        if roi is not None:
            if not isinstance(roi, dict) or set(roi) != {'center', 'half_extent'}:
                raise ValueError('roi needs center and half_extent in map metres')
            center, half = _vector(roi['center']), _vector(roi['half_extent'])
            if (half <= 0).any() or (half > 30).any():
                raise ValueError('invalid roi extent')
        depth = np.full(width*height, np.inf, dtype=np.float32)
        xyz = np.full((width*height, 3), np.nan, dtype=np.float32)
        kind = np.zeros(width*height, dtype=np.uint8)
        colors = np.zeros((width*height, 3), dtype=np.uint8)
        received = finite_count = selected = projected = refined_count = 0
        for chunk in chunks:
            mask = None
            if isinstance(chunk, tuple) and len(chunk) == 2:
                chunk, mask = chunk
                mask = np.asarray(mask)
            chunk = np.asarray(chunk)
            if chunk.ndim != 2 or chunk.shape[1] != 3 or chunk.dtype.kind != 'f':
                raise ValueError('cloud chunks must be floating Nx3 arrays')
            if mask is not None and (mask.shape != (len(chunk),) or mask.dtype != np.bool_):
                raise ValueError('corrected mask must be boolean with one value per input point')
            received += len(chunk)
            if received > expected:
                raise ValueError('cloud count exceeds frozen manifest')
            for offset in range(0, len(chunk), 65536):
                points = np.asarray(chunk[offset:offset+65536], dtype=np.float64)
                roles = np.ones(len(points), dtype=np.uint8)
                if mask is not None:
                    roles[mask[offset:offset+65536]] = 3
                valid = np.isfinite(points).all(axis=1)
                if not valid.all():
                    points, roles = points[valid], roles[valid]
                finite_count += len(points)
                if roi is not None:
                    keep = (np.abs(points-center) <= half).all(axis=1)
                    points, roles = points[keep], roles[keep]
                selected += len(points)
                refined_count += int(np.count_nonzero(roles == 3))
                local, u, v = _project(points, camera)
                inside = ((local[:, 2] >= camera['near']) & (local[:, 2] <= camera['far']) &
                          (u >= -.5) & (u < width-.5) & (v >= -.5) & (v < height-.5))
                points, local = points[inside], local[inside]
                u, v = np.floor(u[inside]+.5).astype(int), np.floor(v[inside]+.5).astype(int)
                projected += len(points)
                _commit(depth, xyz, kind, colors, v*width+u, local[:, 2], points, roles[inside])
        if received != expected:
            return dict(status='loading', reason='incomplete_chunk_stream', received_points=received,
                        expected_points=expected), []
        body_state = 'not_requested' if not args.get('body', True) else 'unavailable_alignment'
        crossing = 0
        if args.get('environment_only'):
            body_state = 'environment_only'
        elif args.get('body', True) and _body_usable(snapshot):
            try:
                if self.model is None:
                    self.model = _OfficialBody(self.model_dir)
                # Load/validate all used assets before mutating the measurement buffers.
                geometry = list(self.model.geometry(snapshot['body']))
                body_state = 'official_urdf_visual' if geometry else 'unavailable_links'
                for world, faces, color in geometry:
                    crossing += _triangles(world, faces, color, camera, depth, xyz, kind, colors)
                if crossing:
                    body_state = 'partial_near_clip'
            except (OSError, ValueError, KeyError, TypeError, struct.error) as error:
                body_state = 'unavailable_assets'
                body_error = type(error).__name__
        environment = (kind == 1) | (kind == 3)
        color_by = args.get('color_by', 'depth')
        env_depth = depth[environment]
        limits = _depth_limits(env_depth if env_depth.size else depth[kind != 0], args.get('depth_range_m'))
        if color_by == 'depth':
            colors[environment] = _depth_rgb(env_depth, limits)
        elif color_by == 'height':
            floor = float(snapshot.get('sole_z_m', 0.))
            tint = np.clip((xyz[environment, 2]-floor)/1.8, 0, 1)[:, None]
            colors[environment] = (np.array([68, 129, 141])*(1-tint)+np.array([206, 191, 155])*tint).astype(np.uint8)
        else:
            raise ValueError('unsupported color_by')
        display = colors.reshape(height, width, 3).copy()
        display[kind.reshape(height, width) == 0] = _VIEW_BACKGROUND
        # Display-only dilation into unknown pixels. Exact numeric hits never move.
        if radius:
            known = kind.reshape(height, width) != 0
            best = depth.reshape(height, width).copy()
            for dy in range(-radius, radius+1):
                for dx in range(-radius, radius+1):
                    ys, xs = slice(max(0, dy), min(height, height+dy)), slice(max(0, dx), min(width, width+dx))
                    sy, sx = slice(max(0, -dy), min(height, height-dy)), slice(max(0, -dx), min(width, width-dx))
                    candidate = depth.reshape(height, width)[sy, sx]
                    take = ~known[ys, xs] & (candidate < best[ys, xs])
                    best[ys, xs][take] = candidate[take]
                    display[ys, xs][take] = colors.reshape(height, width, 3)[sy, sx][take]
        image = Image.fromarray(display)
        draw, font = ImageDraw.Draw(image), _font()
        legend = (dict(near_m=limits[0], near_color='yellow', far_m=limits[1], far_color='blue',
                       gradient='yellow-orange-red-purple-blue', unit='optical_z_metres',
                       background='no_return', robot='model_material') if color_by == 'depth' else {})
        metadata = dict(status='ok', view_ref=uuid.uuid4().hex, color_by=color_by, color_key=legend,
                        frame='map', session=str(snapshot['session']),
                        geometry_version=snapshot.get('geometry_version', snapshot.get('revision')),
                        pose_ns=str(snapshot.get('pose_ns') or '0'), base=copy.deepcopy(snapshot.get('base')),
                        position_basis=snapshot.get('position_basis', 'committed_map_geometry'),
                        view=camera['view'], kind='virtual_base_forward' if camera['view']=='base_forward' else 'virtual_geometry',
                        size=[width, height], source_points=received, finite_points=finite_count,
                        submitted_points=selected, projected_points=projected, valid_pixels=int(np.count_nonzero(kind)),
                        refined_points=refined_count, raw_points=selected-refined_count,
                        body=dict(status=body_state, occlusion_available=body_state=='official_urdf_visual'),
                        scene_kind='historical_geometry', sampling='all_selected_points', anchors=[], marks=[],
                        depth_semantics='optical_z_metres', pixel_origin='top_left_integer_centres',
                        camera={k:v for k,v in camera.items() if k not in ('rotation', 'origin')},
                        roi=copy.deepcopy(roi), expires_after_s=self.ttl_s)
        if color_by == 'depth' or args.get('depth') or args.get('view') == 'depth':
            metadata['depth_scale_m'] = list(limits)
        if camera['view'] == 'base_forward':
            metadata.update(front_axis='+X', up_axis='+Z', horizontal_fov_deg=camera['horizontal_fov_deg'],
                            visible_cells=int(np.count_nonzero(environment)), anchor_kind='geometry_search_seeds')
        if body_state == 'unavailable_assets':
            metadata['body']['error'] = body_error
        if body_state == 'official_urdf_visual':
            metadata['body'].update(complete=not self.model.missing_links,
                                    missing_links=self.model.missing_links.copy())
        base = transform(snapshot['base']['position'], snapshot['base']['orientation'])
        if args.get('anchors', camera['view'] == 'base_forward'):
            for row in range(3):
                for col in range(4):
                    ids = np.flatnonzero(environment)
                    x, y = ids % width, ids // width
                    ids = ids[(x*4//width == col) & (y*3//height == row)]
                    if len(ids) < 3:
                        continue
                    dist = (ids % width-(col+.5)*width/4)**2+(ids//width-(row+.5)*height/3)**2
                    i = ids[np.argmin(dist)]
                    pixel = [int(i % width), int(i//width)]
                    label = str(len(metadata['anchors'])+1)
                    metadata['anchors'].append(dict(label=label, view_pixel=pixel, map_xyz=xyz[i].tolist(),
                        base_xyz=((xyz[i]-base[:3, 3]) @ base[:3, :3]).tolist()))
                    draw.text((pixel[0]+3, pixel[1]+3), label, fill=(255, 184, 90), font=font, stroke_width=1, stroke_fill=(0, 0, 0))
        if not isinstance(marks, (list, tuple)) or len(marks) > 128:
            raise ValueError('at most 128 map marks required')
        occupied_labels=[]
        for mark in marks:
            p = _vector(mark['position_m'])
            name = mark['name']
            if not isinstance(name, str) or not name or len(name) > 120:
                raise ValueError('invalid mark name')
            local, u, v = _project(p[None, :], camera)
            if not (camera['near'] <= local[0, 2] <= camera['far'] and 0 <= u[0] < width and 0 <= v[0] < height):
                metadata['marks'].append(dict(name=name, status='outside_view'))
                continue
            x, y = min(width-1, int(math.floor(u[0]+.5))), min(height-1, int(math.floor(v[0]+.5)))
            occluded = bool(depth[y*width+x] < local[0, 2]-.02)
            color = (255, 170, 72) if not occluded else (225, 142, 205)
            shown,box=_place_label(draw,name,font,x,y,width,height,occupied_labels)
            end=(max(box[0],min(box[2],x)),max(box[1],min(box[3],y)))
            draw.line(((x,y),end),fill=color)
            draw.rectangle(box,fill=(19,35,43))
            draw.text((box[0]+4,box[1]+1),shown,fill=color,font=font)
            draw.ellipse((x-3,y-3,x+3,y+3),outline=color,width=2)
            metadata['marks'].append(dict(name=name,view_pixel=[x,y],occluded=occluded,label_box=list(box)))
        if color_by == 'depth' and env_depth.size:
            box = _draw_depth_key(image, kind.reshape(height, width), limits, font)
            if box is not None:
                legend['legend_box'] = box
        pngs = [_png(image)]
        encoding = args.get('depth_encoding','color')
        if encoding not in ('color','millimetres_u16'):
            raise ValueError('unsupported depth_encoding')
        if encoding == 'millimetres_u16':
            valid = np.isfinite(depth)
            metric = np.zeros(width*height, dtype='<u2')
            metric[valid] = np.rint(depth[valid]*1000).astype('<u2')
            pngs.append(_png(Image.fromarray(metric.reshape(height,width))))
            metadata['depth_encoding'] = dict(format='uint16_png',unit_m=.001,unknown=0,labels=False)
        elif args.get('depth') or args.get('view') == 'depth':
            valid = np.isfinite(depth)
            tone = np.zeros((width*height, 3), dtype=np.uint8)
            tone[valid] = _depth_rgb(depth[valid], limits)
            depth_image = Image.fromarray(tone.reshape(height, width, 3))
            ImageDraw.Draw(depth_image).text((8, 8), f'Optical Z: yellow {limits[0]:g} m to blue {limits[1]:g} m; black = unknown',
                                           fill=(255, 255, 255), font=font, stroke_width=1, stroke_fill=(0, 0, 0))
            pngs.append(_png(depth_image))
        size = xyz.nbytes+depth.nbytes+kind.nbytes+sum(map(len, pngs))
        if size > self.cache_bytes:
            raise ValueError('view exceeds configured cache budget; request smaller image')
        self._expire()
        while self.cache and self.bytes+size > self.cache_bytes:
            _, old = self.cache.popitem(last=False)
            self.bytes -= old['bytes']
        self.cache[metadata['view_ref']] = dict(xyz=xyz, depth=depth, kind=kind, camera=camera,
            metadata=copy.deepcopy(metadata), bytes=size, pngs=pngs, expires=self.clock()+self.ttl_s)
        self.bytes += size
        return metadata, [dict(type='image', mimeType='image/png', data=base64.b64encode(p).decode('ascii')) for p in pngs]

    def region(self, view_ref, rect):
        """Summarize every measured pixel in an inclusive rectangle. Return actual hit positions."""
        with self.lock:
            self._expire()
            record = self.cache.get(view_ref)
            if record is None:
                return dict(status='view_expired',samples=[],action='request_new_view_and_select_again')
            camera = record['camera']
            width,height = camera['width'],camera['height']
            x0,y0,x1,y1 = [_integer(v,0,limit-1) for v,limit in zip(rect,(width,height,width,height))]
            if x0>x1 or y0>y1:
                raise ValueError('rectangle bounds must be increasing')
            kind=record['kind'].reshape(height,width)[y0:y1+1,x0:x1+1]
            ys,xs=np.nonzero((kind==1)|(kind==3))
            stats=dict(rect=rect,pixels=int(kind.size),environment_pixels=len(xs),
                       body_pixels=int((kind==2).sum()),unknown_pixels=int((kind==0).sum()))
            if len(xs):
                xs,ys=xs+x0,ys+y0
                depth=record['depth'][ys*width+xs]
                median=float(np.median(depth))
                stats['depth_m_min_median_max']=[float(depth.min()),median,float(depth.max())]
                chosen=(int(depth.argmin()),int(np.argmin(np.abs(depth-median))),int(depth.argmax()))
                points=[[int(xs[i]),int(ys[i])] for i in dict.fromkeys(chosen)]
                return dict(self.sample(view_ref,points),region=stats)
            return dict(status='ok',view_ref=view_ref,session=record['metadata']['session'],frame='map',samples=[],region=stats)

    def sample(self, view_ref, pixels):
        """Read only the original image's committed geometry; never refresh a view."""
        if not isinstance(view_ref, str) or not isinstance(pixels, list) or not 1 <= len(pixels) <= 128:
            raise ValueError('view reference and 1..128 pixels required')
        with self.lock:
            self._expire()
            record = self.cache.get(view_ref)
            if record is None:
                return dict(status='view_expired', samples=[], action='request_new_view_and_select_again')
            self.cache.move_to_end(view_ref)
            camera = record['camera']
            samples = []
            for pixel in pixels:
                if not isinstance(pixel, (list, tuple)) or len(pixel) != 2:
                    raise ValueError('pixel must be [u,v]')
                x = _integer(pixel[0], 0, camera['width']-1)
                y = _integer(pixel[1], 0, camera['height']-1)
                index = y*camera['width']+x
                kind = int(record['kind'][index])
                value = dict(pixel=[x, y], status='unknown' if kind == 0 else 'body' if kind == 2 else 'ok')
                if kind:
                    position = record['xyz'][index].astype(float)
                    value.update(position_m=position.tolist(), depth_m=float(record['depth'][index]),
                                 range_m=float(np.linalg.norm(position-camera['origin'])),
                                 selectable=kind in (1, 3), position_basis='official_urdf_visual' if kind == 2 else
                                 'bounded_surface_estimate' if kind == 3 else 'measured_return')
                samples.append(value)
            return dict(status='ok', view_ref=view_ref, frame='map', session=record['metadata']['session'],
                        geometry_version=record['metadata']['geometry_version'], samples=samples)
