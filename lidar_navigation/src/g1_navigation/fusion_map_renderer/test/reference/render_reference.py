"""Render the upstream ESDF display without turning it into observation evidence."""
import math
import struct
import zlib


BACKGROUND = (245, 245, 245)
UNKNOWN = (128, 128, 128)
OBSTACLE = (0, 0, 0)
TEXT = (35, 35, 35)


FONT = {
    '0': ('111', '101', '101', '101', '111'), '1': ('010', '110', '010', '010', '111'),
    '2': ('111', '001', '111', '100', '111'), '3': ('111', '001', '111', '001', '111'),
    '4': ('101', '101', '111', '001', '001'), '5': ('111', '100', '111', '001', '111'),
    '6': ('111', '100', '111', '101', '111'), '7': ('111', '001', '010', '010', '010'),
    '8': ('111', '101', '111', '101', '111'), '9': ('111', '101', '111', '001', '111'),
    'A': ('010', '101', '111', '101', '101'), 'B': ('110', '101', '110', '101', '110'),
    'C': ('111', '100', '100', '100', '111'), 'D': ('110', '101', '101', '101', '110'),
    'E': ('111', '100', '110', '100', '111'), 'F': ('111', '100', '110', '100', '100'),
    'G': ('111', '100', '101', '101', '111'), 'H': ('101', '101', '111', '101', '101'),
    'I': ('111', '010', '010', '010', '111'), 'J': ('001', '001', '001', '101', '111'),
    'K': ('101', '101', '110', '101', '101'), 'L': ('100', '100', '100', '100', '111'),
    'M': ('101', '111', '111', '101', '101'), 'N': ('101', '111', '111', '111', '101'),
    'O': ('111', '101', '101', '101', '111'), 'P': ('111', '101', '111', '100', '100'),
    'Q': ('111', '101', '101', '111', '001'), 'R': ('110', '101', '110', '101', '101'),
    'S': ('111', '100', '111', '001', '111'), 'T': ('111', '010', '010', '010', '010'),
    'U': ('101', '101', '101', '101', '111'), 'V': ('101', '101', '101', '101', '010'),
    'W': ('101', '101', '111', '111', '101'), 'X': ('101', '101', '010', '101', '101'),
    'Y': ('101', '101', '010', '010', '010'), 'Z': ('111', '001', '010', '100', '111'),
    '-': ('000', '000', '111', '000', '000'), '.': ('000', '000', '000', '000', '010'),
    ':': ('000', '010', '000', '010', '000'), '/': ('001', '001', '010', '100', '100'),
    '+': ('000', '010', '111', '010', '000'), '=': ('000', '111', '000', '111', '000'),
}


class Canvas:
    def __init__(self, width, height, color):
        self.width, self.height = width, height
        self.pixels = bytearray(bytes(color) * width * height)
        self.clip_rect = None

    def mask_circle(self, cx, cy, radius, rect, color):
        left, top, right, bottom = map(int, rect)
        for y in range(max(0, top), min(self.height, bottom)):
            dy = y+.5-cy
            if abs(dy) > radius:
                self.rect(left, y, right, y+1, color)
                continue
            span = math.sqrt(max(0, radius*radius-dy*dy))
            lo, hi = math.ceil(cx-span-.5), math.floor(cx+span-.5)+1
            self.rect(left, y, max(left, min(right, lo)), y+1, color)
            self.rect(max(left, min(right, hi)), y, right, y+1, color)

    def rect(self, x0, y0, x1, y1, color):
        if self.clip_rect is not None:
            left, top, right, bottom = self.clip_rect
            x0, y0, x1, y1 = max(left, x0), max(top, y0), min(right, x1), min(bottom, y1)
        x0, y0 = max(0, int(x0)), max(0, int(y0))
        x1, y1 = min(self.width, int(x1)), min(self.height, int(y1))
        if x1 <= x0 or y1 <= y0:
            return
        row = bytes(color) * (x1 - x0)
        for y in range(y0, y1):
            self.pixels[(y*self.width+x0)*3:(y*self.width+x1)*3] = row

    def line(self, x0, y0, x1, y1, color, thick=1):
        steps = max(abs(int(x1-x0)), abs(int(y1-y0)), 1)
        # Out-of-view long paths must not cause unbounded raster work.
        for i in range(min(steps, 3000) + 1):
            t = i / min(steps, 3000)
            x, y = x0 + t*(x1-x0), y0 + t*(y1-y0)
            self.rect(x-thick, y-thick, x+thick+1, y+thick+1, color)

    def text(self, x, y, text, color=TEXT, scale=2):
        for character in str(text).upper():
            for j, row in enumerate(FONT.get(character, ())):
                for i, value in enumerate(row):
                    if value == '1':
                        self.rect(x+i*scale, y+j*scale, x+(i+1)*scale, y+(j+1)*scale, color)
            x += 4*scale

    def png(self):
        def chunk(tag, data):
            return struct.pack('!I', len(data)) + tag + data + struct.pack('!I', zlib.crc32(tag+data)&0xffffffff)
        raw = b''.join(b'\0'+self.pixels[y*self.width*3:(y+1)*self.width*3] for y in range(self.height))
        return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!2I5B', self.width, self.height, 8, 2, 0, 0, 0)) +
                chunk(b'IDAT', zlib.compress(raw, 3)) + chunk(b'IEND', b''))


def _finite(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _grid(state, name='current_grid'):
    """The exact latest source footprint, including its unknown margins."""
    value = getattr(state, name, None)
    if not isinstance(value, dict):
        return None
    width, height = value.get('width'), value.get('height')
    if (not isinstance(width, int) or isinstance(width, bool) or width <= 0 or
            not isinstance(height, int) or isinstance(height, bool) or height <= 0 or
            not all(_finite(value.get(k)) for k in ('resolution', 'origin_x', 'origin_y')) or
            value['resolution'] <= 0 or len(value.get('data', [])) != width * height):
        return None
    return value


def _grid_bounds(grid):
    x, y, r = grid['origin_x'], grid['origin_y'], grid['resolution']
    return {'xmin': x, 'xmax': x + grid['width']*r,
            'ymin': y, 'ymax': y + grid['height']*r}


def _source_bounds(state, grid, view, pose, target, resolution, offset_x, offset_y):
    if view == 'local' and grid is not None:
        return _grid_bounds(grid)
    # The overview fits the current upstream planning window and annotations.
    # Previous local-grid windows do not create a second historical map here.
    points = [(pose['x'], pose['y'])]
    for bounds in (getattr(state, 'planning_bounds', None), _grid_bounds(grid) if grid else None):
        if isinstance(bounds, dict) and all(_finite(bounds.get(k)) for k in ('xmin', 'xmax', 'ymin', 'ymax')):
            points.extend(((bounds['xmin'], bounds['ymin']), (bounds['xmax'], bounds['ymax'])))
    if grid is None:
        for ix, iy in state.cells:
            x, y = (ix+.5)*resolution+offset_x, (iy+.5)*resolution+offset_y
            points.extend(((x-resolution/2, y-resolution/2), (x+resolution/2, y+resolution/2)))
    for x, y in getattr(state, 'history_points', ()):
        bounds = getattr(state, 'planning_bounds', None)
        # Every displayed historical cell already fits the planning footprint.
        if bounds:
            continue
        points.extend(((x-resolution/2, y-resolution/2), (x+resolution/2, y+resolution/2)))
    for path in (state.path, state.planned_path):
        points.extend((p[0], p[1]) for p in path)
    for point in (state.start, target):
        if point:
            points.append((point['x'], point['y']))
    return {'xmin': min(p[0] for p in points), 'xmax': max(p[0] for p in points),
            'ymin': min(p[1] for p in points), 'ymax': max(p[1] for p in points)}


def _visible_cells(state, grid, view, resolution, offset_x, offset_y, occupied_only=False):
    if grid is not None:
        for index, value in enumerate(grid['data']):
            if value < 0 or (occupied_only and value < 50):
                continue
            yield (grid['origin_x']+(index % grid['width']+.5)*grid['resolution'],
                   grid['origin_y']+(index // grid['width']+.5)*grid['resolution'],
                   value >= 50, grid['stamp_ns'], grid['resolution'])
    else:
        for (ix, iy), (value, stamp) in state.cells.items():
            if occupied_only and not value:
                continue
            yield ((ix+.5)*resolution+offset_x, (iy+.5)*resolution+offset_y,
                   value, stamp, resolution)


def _cell_runs(cells, occupied):
    """Merge adjacent same-row rectangles without changing their raster union."""
    run = None
    for x, y, value, stamp, resolution in cells:
        if bool(value) != occupied:
            continue
        if (run is not None and y == run[1] and stamp == run[3] and resolution == run[4]
                and abs(x-run[2]-resolution) <= resolution*1e-6):
            run = (run[0], y, x, stamp, resolution)
        else:
            if run is not None:
                yield run
            run = (x, y, x, stamp, resolution)
    if run is not None:
        yield run


def _esdf_runs(grid, xmin, xmax, ymin, ymax):
    """Keep raw ESDF values; a distance-field value is not an occupancy hit.

    Batch equal row values and visit only the visible window. A 100 m ESDF
    must not allocate a million temporary cell tuples for each 25 m view.
    """
    resolution, width = grid['resolution'], grid['width']
    ox, oy, data = grid['origin_x'], grid['origin_y'], grid['data']
    x0 = max(0, math.floor((xmin-ox)/resolution))
    x1 = min(width, math.ceil((xmax-ox)/resolution))
    y0 = max(0, math.floor((ymin-oy)/resolution))
    y1 = min(grid['height'], math.ceil((ymax-oy)/resolution))
    for row in range(y0, y1):
        start = x0
        while start < x1:
            value = data[row*width+start]
            end = start+1
            while end < x1 and data[row*width+end] == value:
                end += 1
            if value >= 0:
                yield (ox+(start+.5)*resolution, oy+(row+.5)*resolution,
                       ox+(end-.5)*resolution, value, resolution)
            start = end


def _esdf_color(value):
    # Port of jiarun g1_console/web/src/scene/decode.ts mapPixels(map):
    # /esdf_map encodes SDF clearance as 91..1, displayed near-black..white.
    gray = 255-(255*value//100)
    return (gray, gray, gray)


def _clip_line(a, b, xmin, xmax, ymin, ymax):
    """Clip annotations only; the source grid is always fitted in full."""
    dx, dy = b[0]-a[0], b[1]-a[1]
    low, high = 0.0, 1.0
    for p, q in ((-dx, a[0]-xmin), (dx, xmax-a[0]), (-dy, a[1]-ymin), (dy, ymax-a[1])):
        if abs(p) < 1e-12:
            if q < 0:
                return None
        elif p < 0:
            low = max(low, q/p)
        else:
            high = min(high, q/p)
        if low > high:
            return None
    return ((a[0]+low*dx, a[1]+low*dy), (a[0]+high*dx, a[1]+high*dy))


def render_map(state, view='overview', width=None, height=None, local_radius_m=None):
    if view not in ('overview', 'local'):
        raise ValueError('invalid map view')
    circular = view == 'local' and local_radius_m is not None
    if circular and (not _finite(local_radius_m) or local_radius_m <= 0):
        raise ValueError('local circle radius must be positive')
    adaptive = width is None or height is None
    max_width = 960 if width is None else width
    max_height = 960 if height is None else height
    if (not isinstance(max_width, int) or isinstance(max_width, bool) or max_width < 200 or
            not isinstance(max_height, int) or isinstance(max_height, bool) or max_height < 240):
        raise ValueError('map canvas is too small')
    pose = state.pose or {'x': 0, 'y': 0, 'yaw': 0}
    resolution = getattr(state, 'resolution', .1)
    offset_x = getattr(state, 'cell_offset_x', None) or 0
    offset_y = getattr(state, 'cell_offset_y', None) or 0
    target = state.records.get(state.pending_id or state.active_id or getattr(state, 'latest_goal_id', None))
    observation_grid = _grid(state)
    display_grid = _grid(state, 'display_grid')
    grid = display_grid if display_grid is not None else observation_grid
    source_bounds = None
    if circular:
        source_bounds = {'xmin': pose['x']-local_radius_m, 'xmax': pose['x']+local_radius_m,
                         'ymin': pose['y']-local_radius_m, 'ymax': pose['y']+local_radius_m}
    else:
        source_bounds = _source_bounds(state, grid, view, pose, target, resolution, offset_x, offset_y)
    # Pad outside the complete footprint, then fit with one uniform scale.
    # Expanding the display bounds preserves aspect ratio without cropping data.
    margin = 0 if circular else (resolution if view == 'local' and grid else 1.0)
    xmin, xmax = source_bounds['xmin']-margin, source_bounds['xmax']+margin
    ymin, ymax = source_bounds['ymin']-margin, source_bounds['ymax']+margin
    if adaptive:
        # Fit the complete footprint first, then size the canvas around it.
        # The lower bounds reserve room for captions, not a cropped map ROI.
        fit_scale = min((max_width-100)/max(xmax-xmin, 4),
                        (max_height-180)/max(ymax-ymin, 4))
        width = min(max_width, max(min(360, max_width), math.ceil(max(xmax-xmin, 4)*fit_scale)+100))
        height = min(max_height, max(min(300, max_height), math.ceil(max(ymax-ymin, 4)*fit_scale)+180))
    canvas = Canvas(width, height, BACKGROUND)
    available_width, available_height = width-100, height-180
    scale = min(available_width/max(xmax-xmin, 4), available_height/max(ymax-ymin, 4))
    cx, cy = (xmin+xmax)/2, (ymin+ymax)/2
    left, top = 60, 65
    xmin, xmax = cx-available_width/scale/2, cx+available_width/scale/2
    ymin, ymax = cy-available_height/scale/2, cy+available_height/scale/2
    def pixel(x, y):
        return left+(x-xmin)*scale, top+(ymax-y)*scale
    if circular:
        center_pixel = pixel(pose['x'], pose['y'])
        canvas.clip_rect = (left, top, left+available_width, top+available_height)
    canvas.rect(left, top, left+available_width, top+available_height, UNKNOWN)
    step = max(1, 10**math.floor(math.log10(max(xmax-xmin, ymax-ymin)/8)))
    if circular:
        rough = max(xmax-xmin, ymax-ymin)/8
        base = 10**math.floor(math.log10(rough))
        step = base*(5 if rough/base >= 5 else 2 if rough/base >= 2 else 1)
    # Draw the coordinate grid first: it must never overwrite obstacle cells.
    for axis in (0, 1):
        lower, upper = (xmin, xmax) if axis == 0 else (ymin, ymax)
        for value in range(math.ceil(lower/step), math.floor(upper/step)+1):
            coordinate = value*step
            a, b = (pixel(coordinate, ymin), pixel(coordinate, ymax)) if axis == 0 else (
                    pixel(xmin, coordinate), pixel(xmax, coordinate))
            if circular:
                canvas.rect(min(a[0],b[0]), min(a[1],b[1]), max(a[0],b[0])+1, max(a[1],b[1])+1, (185,185,185))
            else:
                canvas.line(*a, *b, (185, 185, 185), thick=0)
            clip_rect, canvas.clip_rect = canvas.clip_rect, None
            canvas.text(a[0]-10 if axis == 0 else left-48,
                        top+available_height+7 if axis == 0 else a[1], str(coordinate), scale=1)
            canvas.clip_rect = clip_rect
    current_cells = list(_visible_cells(state, observation_grid, view, resolution, offset_x, offset_y,
                                       occupied_only=display_grid is not None))
    # ESDF is display-only clearance, including regions without scan evidence.
    # Never overwrite its distances with local free cells or classify >=50 as
    # an observed hit. Authoritative XYZ history and actual current hits remain
    # black overlays; no two-dimensional history is accumulated here.
    def paint_cell(x, y, cell_resolution, color):
        if circular and math.hypot(x-pose['x'], y-pose['y']) > local_radius_m+cell_resolution:
            return
        px, py = pixel(x, y)
        radius = max(.5, cell_resolution*scale/2)
        canvas.rect(px-radius, py-radius, px+radius+1, py+radius+1, color)
    def paint_current(occupied):
        for start_x, y, end_x, stamp, cell_resolution in _cell_runs(current_cells, occupied):
            if circular and abs(y-pose['y']) > local_radius_m+cell_resolution:
                continue
            px0, py = pixel(start_x, y)
            px1, _ = pixel(end_x, y)
            radius = max(.5, cell_resolution*scale/2)
            color = OBSTACLE if occupied else (255, 255, 255)
            canvas.rect(px0-radius, py-radius, px1+radius+1, py+radius+1, color)
    if display_grid is not None:
        for start_x, y, end_x, value, cell_resolution in _esdf_runs(
                display_grid, xmin, xmax, ymin, ymax):
            px0, py = pixel(start_x, y)
            px1, _ = pixel(end_x, y)
            radius = max(.5, cell_resolution*scale/2)
            canvas.rect(px0-radius, py-radius, px1+radius+1, py+radius+1, _esdf_color(value))
    else:
        paint_current(False)
    history_resolution = getattr(state, 'planning_resolution', None) or resolution
    planning_bounds = getattr(state, 'planning_bounds', None)
    for x, y in getattr(state, 'history_points', ()):
        if planning_bounds and not (planning_bounds['xmin'] <= x < planning_bounds['xmax'] and
                                    planning_bounds['ymin'] <= y < planning_bounds['ymax']):
            continue
        paint_cell(x, y, history_resolution, OBSTACLE)
    paint_current(True)
    for path, color in [(state.planned_path, (235, 199, 67)), (state.path, (67, 173, 244))]:
        painted = set()
        previous = None
        for a, b in zip(path, path[1:]):
            # Most travelled segments are entirely inside the displayed map.
            # Reuse the shared endpoint and clip only boundary crossings.
            if xmin <= a[0] <= xmax and ymin <= a[1] <= ymax and xmin <= b[0] <= xmax and ymin <= b[1] <= ymax:
                x0, y0 = previous if previous is not None else pixel(a[0], a[1])
                x1, y1 = pixel(b[0], b[1])
                previous = (x1, y1)
            else:
                previous = None
                clipped = _clip_line(a, b, xmin, xmax, ymin, ymax)
                if not clipped:
                    continue
                x0, y0 = pixel(*clipped[0])
                x1, y1 = pixel(*clipped[1])
            if abs(x1-x0) < 1 and abs(y1-y0) < 1:
                # Subpixel segments paint only endpoint squares. Repeated
                # squares have the same colour and exact raster footprint.
                for x, y in ((x0, y0), (x1, y1)):
                    key = (int(x), int(y))
                    if key not in painted:
                        canvas.rect(x-1, y-1, x+2, y+2, color)
                        painted.add(key)
            else:
                canvas.line(x0, y0, x1, y1, color)
    for label, point, color in [('START', state.start, (87, 224, 156)),
                                ('GOAL', target, (246, 207, 73)), ('ROBOT', pose, (84, 191, 255))]:
        if point:
            if circular and math.hypot(point['x']-pose['x'], point['y']-pose['y']) > local_radius_m:
                continue
            px, py = pixel(point['x'], point['y'])
            if left <= px <= left+available_width and top <= py <= top+available_height:
                canvas.rect(px-4, py-4, px+5, py+5, color)
                canvas.text(px+7, py-13, label, color, scale=1)
                if label == 'ROBOT':
                    canvas.line(px, py, px+22*math.cos(pose['yaw']), py-22*math.sin(pose['yaw']), color, 2)
    canvas.clip_rect = None
    if circular:
        # One mask pass keeps the circular boundary exact without adding
        # clipping overhead to every cell, trajectory pixel or grid line.
        canvas.mask_circle(*center_pixel, local_radius_m*scale,
                           (left, top, left+available_width, top+available_height), BACKGROUND)
        for i in range(360):
            a, b = math.radians(i), math.radians(i+1)
            x, y = center_pixel
            canvas.line(x+local_radius_m*scale*math.cos(a), y+local_radius_m*scale*math.sin(a),
                        x+local_radius_m*scale*math.cos(b), y+local_radius_m*scale*math.sin(b), (90, 90, 90), 0)
    title = ('LIDAR ESDF ' if display_grid is not None else 'LIDAR OBSERVATION ')+view+(
        ' R %.0F M' % local_radius_m if circular else '')+'   MAP '+state.session_id[:10]
    canvas.text(25, 18, title, scale=2)
    canvas.text(25, height-94, 'X +RIGHT  Y +UP  METRES  YAW +CCW', scale=2)
    canvas.text(25, height-70, ('ESDF LIGHT=HIGH CLEARANCE / NOT OBSERVED FREE' if display_grid is not None else
                'WAITING ESDF / OBSERVATION ONLY / GREY UNKNOWN'), scale=1)
    canvas.text(25, height-50, 'BLUE TRAVELLED / YELLOW PLANNED / GREEN START', scale=1)
    canvas.text(25, height-28, 'POSE %.2F %.2F YAW %.1F DEG' % (pose['x'], pose['y'], math.degrees(pose['yaw'])), scale=2)
    return canvas.png(), {'xmin': xmin, 'xmax': xmax, 'ymin': ymin, 'ymax': ymax,
                         'pixels_per_metre': scale, 'x_right': True, 'y_up': True,
                         'width': width, 'height': height,
                         'plot_rect': [left, top, left+available_width, top+available_height],
                         'source_bounds': source_bounds,
                         'source_kind': (('circular_esdf_grid' if circular else
                            ('esdf_grid' if view == 'local' else 'esdf_active_window')) if display_grid is not None else
                            ('circular_upstream_layers' if circular else
                            ('current_grid' if view == 'local' and grid else 'upstream_active_window'))),
                         'source_grid_topic': '/esdf_map' if display_grid is not None else '/g1/navigation/local_grid',
                         'display_grid_available': display_grid is not None,
                         'display_stamp_semantics': ('publisher_time_not_sensor_observation' if display_grid is not None else
                            'sensor_observation_time'),
                         'display_semantics': 'planning_clearance_not_observed_free' if display_grid is not None else
                            'observed_occupancy_waiting_esdf',
                         'display_palette': 'jiarun_rviz_map_grayscale',
                         'obstacle_color': list(OBSTACLE),
                         'planning_bounds_m': dict(planning_bounds) if planning_bounds else None,
                         'planning_map_stamp_ns': getattr(state, 'planning_map_stamp_ns', 0),
                         'planning_geometry_source': '/sdf_map',
                         'history_source': '/static_history_obstacles',
                         'history_semantics': 'upstream_xyz_active_window_snapshot',
                         'history_stamp_ns': getattr(state, 'history_stamp_ns', 0),
                         'history_active_columns': len(getattr(state, 'history_points', ())),
                         'source_grid_available': grid is not None,
                         'source_grid_width': grid['width'] if grid else None,
                         'source_grid_height': grid['height'] if grid else None,
                         'source_grid_resolution': grid['resolution'] if grid else None,
                         'source_grid_origin_x': grid['origin_x'] if grid else None,
                         'source_grid_origin_y': grid['origin_y'] if grid else None,
                         'source_grid_stamp_ns': grid['stamp_ns'] if grid else None,
                         'source_grid_bounds': _grid_bounds(grid) if grid else None,
                         'observation_grid_topic': '/g1/navigation/local_grid',
                         'observation_grid_bounds': _grid_bounds(observation_grid) if observation_grid else None,
                         'observation_grid_stamp_ns': observation_grid['stamp_ns'] if observation_grid else None,
                         'view_shape': 'circle' if circular else 'rectangle',
                         'circle': {'x': pose['x'], 'y': pose['y'], 'radius_m': local_radius_m} if circular else None,
                         'crop_applied': circular, 'scaling': 'uniform_fit',
                         'canvas_layout': 'adaptive_aspect' if adaptive else 'fixed'}
