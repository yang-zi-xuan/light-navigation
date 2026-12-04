#!/usr/bin/env python3
"""Loopback service for complete scene images and session-bound named positions."""
import argparse
import json
import math
import os
import re
import signal
import socket
import stat
import tempfile
import threading
import time
import uuid
from contextlib import contextmanager, nullcontext
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlencode, urlsplit

import numpy as np

from task_marks import TaskMarks, map_transform
from task_scene_cache import BridgeClient, SceneMirror, aged_body
from task_tool_api import SCENE_SCHEMAS, validate_value
from task_views import TaskViews
from task_surface_map import SurfaceMap


ONBOARD_PORT = 9231
BOARD_SERIAL = '1421426022480'


def read_endpoint(path):
    try:
        info = path.lstat()
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_size > 4096:
            return {}
        record = json.loads(path.read_text(encoding='utf-8'))
    except (FileNotFoundError, ValueError):
        return {}
    return record if isinstance(record, dict) else {}


def workstation_record(record):
    nonce = record.get('nonce')
    updated = record.get('updated_unix_s')
    return (set(record) == {'url', 'nonce', 'serial', 'run_id', 'updated_unix_s'}
            and record['serial'] == BOARD_SERIAL
            and record['url'] in ['http://127.0.0.1:%d' % p for p in range(9228, ONBOARD_PORT)]
            and isinstance(nonce, str) and re.fullmatch('[0-9a-f]{32}', nonce) is not None
            and isinstance(record['run_id'], str) and re.fullmatch('[0-9a-f]{32}', record['run_id']) is not None
            and type(updated) in (int, float) and 0 < updated < math.inf)


def write_endpoint(path, record):
    fd, name = tempfile.mkstemp(prefix='endpoint-', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            os.fchmod(stream.fileno(), 0o600)
            json.dump(record, stream, allow_nan=False)
        os.replace(name, path)
    finally:
        Path(name).unlink(missing_ok=True)


@contextmanager
def onboard_endpoint(nonce):
    import fcntl

    directory = Path.home()/'.cache/g1-spatial-tasks'
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    path = directory/'endpoint.json'
    record = dict(url='http://127.0.0.1:%d' % ONBOARD_PORT, nonce=nonce, serial=BOARD_SERIAL,
                  run_id=nonce, updated_unix_s=time.time())
    # A busy renderer still owns the endpoint even if an HTTP probe times out.
    with (directory/'onboard.lock').open('a') as owner, (directory/'endpoint.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        write_endpoint(path, record)
        fcntl.flock(lock, fcntl.LOCK_UN)
        try:
            yield
        finally:
            fcntl.flock(lock, fcntl.LOCK_EX)
            if read_endpoint(path).get('nonce') == nonce:
                fallback = read_endpoint(directory/'workstation-endpoint.json')
                if workstation_record(fallback):
                    write_endpoint(path, fallback)
                else:
                    path.unlink()
            fcntl.flock(owner, fcntl.LOCK_UN)


def notify_ready():
    address = os.environ.get('NOTIFY_SOCKET')
    if address:
        if address.startswith('@'):
            address = '\0' + address[1:]
        with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as notification:
            notification.sendto(b'READY=1', address)


def content(result, images=()):
    return dict(content=[dict(type='text', text=json.dumps(result, ensure_ascii=False, allow_nan=False))] + list(images))


class SpatialTasks:
    def __init__(self, bridge, state_dir, onboard=False):
        self.deployment = 'onboard' if onboard else 'workstation'
        workstation_nonce = None if onboard else os.environ.get('G1_SPATIAL_TASK_NONCE')
        self.instance_nonce = workstation_nonce or uuid.uuid4().hex
        self.bridge = bridge
        self.mirror = SceneMirror(bridge, self.change_session)
        self.model_session = None
        self.marks = TaskMarks(Path(state_dir)/'marks.json')
        self.views = TaskViews()
        self.export_slot = threading.BoundedSemaphore(1)
        self.surfaces = SurfaceMap()
        self.model_lock = threading.RLock()
        self.observed = 0
        self.last_observed = 0.
        self.observation_status = 'waiting'
        self.observation_gaps = 0
        self.observation_resets = 0
        self.surface_models = 0
        self.last_surface_observed = 0.
        self.surface_reset_pending = True
        self.observation_deferred = 0
        self.surface_volume_skips = 0
        self.fusion_resets = 0
        self.observation_watermarks = {}
        self.observation_duplicates = 0
        self.workers = []

    def change_session(self, session):
        if self.model_session == session:
            return
        # The mirror holds its directory lock until these new-session boundaries
        # take effect. An outstanding render uses its own lock to finish or reject.
        self.views.set_session(session)
        with self.model_lock:
            self.model_session = session
            self.surfaces.clear(session)
            self.marks.clear_runtime()
            self.observation_watermarks.clear()
            self.surface_models = 0
            self.last_observed = self.last_surface_observed = 0.
            self.surface_reset_pending = True

    def start(self):
        for target in (self.mirror.run, self.read_observations):
            worker = threading.Thread(target=target, daemon=True)
            worker.start()
            self.workers.append(worker)

    def close(self):
        self.mirror.stop.set()
        for worker in self.workers:
            worker.join(5)
        self.mirror.clear()

    def read_observations(self):
        generation, sequence = None, 0
        reset_pending = True
        while not self.mirror.stop.is_set():
            try:
                query = dict(after=sequence)
                if generation:
                    query['generation'] = generation
                headers, payload = self.bridge.read('observation?'+urlencode(query))
                def field(key):
                    return headers['X-Spatial-'+key]
                status = field('Observation-Status')
                new_generation = field('Observation-Generation')
                seq = int(field('Observation-Sequence'))
                reset_pending |= new_generation != generation or status in ('reset','gap')
                if status == 'idle':
                    self.observation_status = headers.get('X-Spatial-Observation-Reason','idle')
                    if new_generation != generation:
                        generation, sequence = new_generation, 0
                    self.mirror.stop.wait(.045)
                    continue
                if status not in ('ok','reset','gap'):
                    raise ValueError('invalid_observation_status')
                self.observation_gaps += (status=='gap')
                self.observation_resets += (status=='reset')
                if self.accept_observation(headers, payload, reset_pending):
                    reset_pending = False
                generation, sequence = new_generation, seq
                self.observation_status = status
            except (OSError, KeyError, ValueError, TypeError, OverflowError) as exc:
                self.observation_status = str(exc)[:160]
                # A transient HTTP/directory failure is not a localization reset.
                # Retry this cursor; the bounded stream reports a real gap if it
                # cannot supply the skipped scans. Generation and session changes
                # remain explicit discontinuities at the next valid message.
                self.mirror.stop.wait(.35)

    def accept_observation(self, headers, payload, reset=False):
        """Admit authenticated source scans independently of geometry transfer age.

        The bridge already joins registered cloud, accepted MemoryPose, tracking
        health and the actual lidar origin at one source timestamp. A cached
        display directory becoming stale must not clear this independent stream.
        The directory still supplies identity and bounded work-volume metadata;
        unavailable volume metadata skips fitting, retaining the previous model.
        """
        def field(key):
            return headers['X-Spatial-' + key]
        count = int(field('Observation-Points'))
        if not 0 < count <= 90000 or len(payload) != count * 12:
            raise ValueError('invalid_observation_length')
        pts = np.frombuffer(payload, '<f4').reshape(-1, 3)
        origin = np.array([float(v) for v in field('Sensor-Origin').split(',')])
        stamp, session = int(field('Observation-Stamp-Ns')), field('Session')
        if stamp <= 0 or not np.isfinite(pts).all() or origin.shape != (3,) or not np.isfinite(origin).all():
            raise ValueError('invalid_observation_geometry')
        scene, _, _ = self.mirror.freeze()
        if scene.get('session') != session or field('Frame') != scene.get('frame'):
            self.observation_deferred += 1
            return False
        key = (session, field('Observation-Source'))
        volume = None
        try:
            base = np.asarray(scene['base']['position'], dtype=float)
            radius, sole, height = float(scene['horizontal_radius_m']), float(scene['sole_z_m']), float(scene['height_m'])
            pose_age = abs(stamp - int(scene['pose_ns'])) * 1e-9
            if (scene.get('sole_available') and scene.get('directory_age_s', float('inf')) <= 2.
                    and pose_age <= .35 and base.shape == (3,) and np.isfinite(base).all()
                    and np.isfinite([radius, sole, height]).all() and 0 < radius <= 10 and 0 < height <= 3):
                volume = (base, radius, sole, height)
        except (KeyError, TypeError, ValueError, OverflowError):
            pass
        with self.model_lock:
            if session != self.model_session or self.mirror.stop.is_set():
                self.observation_deferred += 1
                return False
            if reset:
                self.surface_reset_pending = True
                self.last_surface_observed = 0.
            if stamp <= self.observation_watermarks.get(key, 0):
                self.observation_duplicates += 1
                return False
            self.fusion_resets += bool(reset)
            if reset:
                self.last_surface_observed = 0.
            self.marks.observe(session, stamp, pts, origin, source_id=field('Observation-Source'),
                               frame=field('Frame'), reset=reset)
            if volume is not None:
                base, radius, sole, height = volume
                keep = ((pts[:, 0] - base[0])**2 + (pts[:, 1] - base[1])**2 <= radius**2)
                keep &= (pts[:, 2] >= sole) & (pts[:, 2] <= sole + height)
                status = self.surfaces.observe(session, stamp, pts[keep], origin, reset=self.surface_reset_pending)
                self.surface_models = status['model_count']
                if status['status'] == 'ok':
                    self.surface_reset_pending = False
                    self.last_surface_observed = time.monotonic()
                    if self.marks.active_regions(session):
                        self.marks.refine(self.surfaces.freeze(session))
            else:
                self.surface_volume_skips += 1
            self.observed += 1
            self.last_observed = time.monotonic()
            self.observation_watermarks[key] = stamp
            while len(self.observation_watermarks) > 16:
                del self.observation_watermarks[next(iter(self.observation_watermarks))]
        return True

    def health(self):
        scene, _, status = self.mirror.freeze()
        return dict(service='g1-spatial-task', deployment=self.deployment, instance_nonce=self.instance_nonce,
                    status=status,session=scene.get('session'),
                    loaded_chunks=scene['loaded_chunks'],total_chunks=scene['total_chunks'],
                    point_count=scene['cloud_point_count'],geometry_version=scene['geometry_version'],
                    observation_frames=self.observed,observation_status=self.observation_status,
                    observation_gaps=self.observation_gaps,observation_resets=self.observation_resets,
                    observation_deferred=self.observation_deferred,fusion_resets=self.fusion_resets,
                    observation_duplicates=self.observation_duplicates,
                    surface_volume_skips=self.surface_volume_skips,
                    surface_reset_pending=self.surface_reset_pending,
                    surface_age_s=round(time.monotonic()-self.last_surface_observed,2) if self.last_surface_observed else None,
                    surface_models=self.surface_models,delta_lag=scene['delta_lag'],
                    observation_age_s=round(time.monotonic()-self.last_observed,2) if self.last_observed else None,
                    upstream_error=self.mirror.error)

    def call(self, name, args):
        if name not in SCENE_SCHEMAS:
            raise ValueError('unknown tool')
        validate_value(SCENE_SCHEMAS[name], args)
        if name == 'sample_spatial_view':
            if ('rect' in args) == ('pixels' in args):
                raise ValueError('provide either pixels or rect')
            if 'rect' in args:
                return content(self.views.region(args['view_ref'],args['rect']))
            return content(self.views.sample(args['view_ref'],args['pixels']))
        if name == 'get_spatial_view':
            if not self.export_slot.acquire(blocking=False):
                return content(dict(status='render_busy'))
            try:
                return self.call_scene(name, args)
            finally:
                self.export_slot.release()
        return self.call_scene(name, args)

    def call_scene(self, name, args):
        scene, chunks, status = self.mirror.freeze(geometry=name=='get_spatial_view')
        needs_torso = name == 'get_spatial_view' and args.get('view') in ('chest', 'depth')
        required_frames = []
        basis = args.get('body_time_basis')
        if name == 'get_spatial_marks' and basis in ('scan_aligned', 'live_arm_held_shape'):
            if args.get('frame', '').startswith('body/'):
                required_frames.append(args['frame'])
            if 'contact_point' in args:
                link = args['contact_point']['link']
                required_frames.append(link if link.startswith('body/') else 'body/' + link)
        if name in ('get_spatial_view','set_spatial_marks','get_spatial_marks') and scene.get('session'):
            # Fetch a fresh pose/body pair before a new write or image. The bridge
            # refreshes at 4 Hz and one stale sample must not force an immediate
            # rejection. Wait at most 1.2 s, then execute a write once. Request
            # idempotency remains inside marks.set, including after epoch changes.
            deadline = time.monotonic() + (1.2 if name in ('get_spatial_view','set_spatial_marks') or required_frames else 0.)
            while True:
                try:
                    now = self.bridge.snapshot()
                except OSError:
                    now = {}
                    if name == 'get_spatial_marks' and args.get('body_time_basis','live') == 'live':
                        # Freeze again after the transport timeout. The cache's
                        # original receipt time includes the wait for this request.
                        cached, _, _ = self.mirror.freeze()
                        if (cached.get('session') == scene.get('session') and
                                cached.get('frame') == scene.get('frame') and cached.get('body')):
                            scene = dict(cached, fresh=False, base=None, status='directory_unavailable')
                            scene['body'] = aged_body(scene, 0.)
                            break
                except ValueError:
                    now = {}
                aligned = now.get('session') == scene.get('session') and now.get('frame') == scene.get('frame')
                if aligned:
                    # The newest directory is one pose/body sample. Missing fields
                    # must not inherit geometry or freshness from the earlier reply.
                    scene['body'] = now.get('body') or {}
                    for key in ('fresh','base','pose_ns','sole_z_m','sole_available','status'):
                        if key in now:
                            scene[key] = now[key]
                        else:
                            scene.pop(key, None)
                    if (now.get('fresh') and now.get('status') == 'ok' and
                            (not needs_torso or (now.get('body') or {}).get('overlay_allowed'))):
                        try:
                            # Both transforms must be valid in this exact snapshot.
                            # A fresh pelvis alone can coincide with an unpaired finger.
                            if required_frames:
                                measured = dict(now, body_time_basis=basis)
                                for frame in required_frames:
                                    map_transform(frame, measured)
                            break
                        except ValueError:
                            pass  # A newer measured link can arrive within this request's deadline.
                elif now.get('session'):
                    scene.update(fresh=False,body={},base=None,session=now['session'],cloud_complete=False,
                                 status='map_session_changed')
                    break
                if time.monotonic() >= deadline:
                    if not aligned:
                        scene.update(fresh=False,body={},base=None,status='pose_unavailable')
                    break
                time.sleep(.12)
        if name == 'get_spatial_view':
            # Geometry was pinned before the pose refresh. Its completeness and
            # current same-session pose decide renderability; the old directory's
            # loading label may solely reflect a then-stale pose.
            if not scene.get('cloud_complete') or not scene.get('fresh') or scene.get('status') != 'ok':
                return content(dict(self.health(),status='loading',reason='waiting_for_complete_cloud_and_pose'))
            if needs_torso and not (scene.get('body') or {}).get('overlay_allowed'):
                return content(dict(status='loading', reason='waiting_for_aligned_torso'))
            query = dict(task=args.get('task','default'),frame='map')
            with self.model_lock:
                batch = self.marks.get(query, scene)
                marks = batch['marks']
                model = (self.surfaces.freeze(scene['session'])
                         if args.get('geometry','refined')=='refined' and not self.surface_reset_pending
                         and time.monotonic()-self.last_surface_observed < 1.5 else None)
            marks = [m for m in marks if m.get('position_m') is not None]
            options = {key:value for key,value in args.items() if key not in ('task','marks','target','geometry')}
            if 'target' in args:
                target = next((m for m in marks if m['name']==args['target']),None)
                if target is None:
                    raise ValueError('target_mark_unavailable')
                options['look_at'] = target['position_m']
            if 'marks' in args:
                marks = [m for m in marks if m['name'] in args['marks']]
            if model is not None:
                chunks = model(chunks)
                scene['surface_model_version'] = str(model.version)
                scene['surface_model_count'] = model.model_count
            result, images = self.views.render(options, scene, chunks, marks)
            result.update(surface_model_count=scene.get('surface_model_count',0),
                          surface_model_version=scene.get('surface_model_version'),marks_revision=batch['revision'])
            return content(result, images)
        if name == 'get_spatial_marks':
            with self.model_lock:
                return content(self.marks.get(args, scene))
        if name == 'remove_spatial_marks':
            return content(self.marks.remove(args, scene))
        def resolve_pixel(mark):
            row = mark.copy()
            if not ('view_ref' in row and 'pixel' in row) or 'position_m' in row or row.get('frame','map') != 'map':
                raise ValueError('pixel_requires_view_and_map_frame')
            result = self.views.sample(row.pop('view_ref'),[row.pop('pixel')])
            if result['status']!='ok':
                raise ValueError(result['status'])
            if result['session']!=scene['session']:
                raise ValueError('map_session_changed')
            hit = result['samples'][0]
            if not hit.get('selectable'):
                raise ValueError('pixel_'+hit['status'])
            row['position_m'] = hit['position_m']
            return row
        return content(self.marks.set(args, scene, resolve_pixel=resolve_pixel))


def handler(service):
    class Handler(BaseHTTPRequestHandler):
        def send_json(self, status, value):
            data = json.dumps(value,separators=(',',':'),allow_nan=False).encode()
            self.send_response(status)
            self.send_header('Content-Type','application/json')
            self.send_header('Content-Length',str(len(data)))
            self.send_header('Cache-Control','no-store')
            self.send_header('X-Spatial-Instance',service.instance_nonce)
            self.end_headers()
            try:
                self.wfile.write(data)
            except (ConnectionError, TimeoutError):
                pass

        def do_GET(self):
            if self.path == '/health':
                self.send_json(200,service.health())
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path != '/tools/call':
                self.send_error(404)
                return
            requested = self.headers.get('X-Spatial-Instance')
            if requested is not None and requested != service.instance_nonce:
                self.send_json(409, dict(isError=True,content=[dict(type='text',text='task_instance_changed')]))
                return
            if self.headers.get_content_type() != 'application/json' or self.headers.get('Origin'):
                self.send_error(415)
                return
            try:
                self.connection.settimeout(5)
                size = int(self.headers.get('Content-Length','0'))
                if not 0 < size <= 65536:
                    raise ValueError('invalid_request_length')
                request = json.loads(self.rfile.read(size))
                if not isinstance(request,dict) or not isinstance(request.get('name'),str):
                    raise ValueError('invalid_request')
                result = service.call(request['name'],request.get('arguments',{}))
            except (ValueError, TypeError, KeyError, RuntimeError, OverflowError, OSError) as exc:
                result = dict(isError=True,content=[dict(type='text',text=str(exc))])
            self.send_json(200,result)

        def log_message(self, *args):
            pass
    return Handler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bridge',default='http://127.0.0.1:18765')
    parser.add_argument('--port',type=int,help='Loopback HTTP port, default 9228 on workstation or 9231 onboard')
    parser.add_argument('--onboard',action='store_true',help='Publish the G1-local query endpoint')
    parser.add_argument('--state-dir',type=Path,default=Path.home()/'.local/share/g1-spatial-tasks')
    args = parser.parse_args()
    if urlsplit(args.bridge).hostname not in ('127.0.0.1','localhost','::1'):
        parser.error('the scene bridge must be locally forwarded')
    if args.port is None:
        args.port = ONBOARD_PORT if args.onboard else 9228
    if args.onboard and (os.name != 'posix' or args.port != ONBOARD_PORT):
        parser.error('--onboard requires the G1 host and port 9231')
    service = SpatialTasks(BridgeClient(args.bridge),args.state_dir,onboard=args.onboard)
    if args.onboard:
        def stop_on_term(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGTERM, stop_on_term)
    with ThreadingHTTPServer(('127.0.0.1',args.port),handler(service)) as server:
        selection = onboard_endpoint(service.instance_nonce) if args.onboard else nullcontext()
        try:
            with selection:
                service.start()
                if args.onboard:
                    notify_ready()
                server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            service.close()


if __name__ == '__main__':
    main()

