"""Workstation mirror of the scene bridge's indexed blocks and bounded mutation journal."""
import json
import threading
import time
from urllib.request import ProxyHandler, build_opener

import numpy as np
from scene_data import FEEDBACK_HOLD_S, MAP_POSE_HOLD_S


CHUNK = 65536
MAX_SLOTS = 128 * CHUNK


def aged_body(scene, elapsed):
    """Age the immutable bridge reply once, including per-hand measurement clocks."""
    body = scene['body'].copy()
    receipt = float(body.get('receipt_age_s', 0.)) + elapsed
    body['receipt_age_s'] = receipt
    matching = (scene.get('session') and str(scene['session']) != '0' and
                str(body.get('session')) == str(scene['session']) and scene.get('frame') == body.get('frame') == 'map')
    joint_age = receipt + float(body.get('joint_age_ms', 0.)) / 1000.
    pose_age = receipt + float(body.get('pose_source_age_ms', 0.)) / 1000.
    within_hold = (matching and body.get('display_allowed') and body.get('links') and
                   body.get('status') in ('ok','held_joints') and
                   0 <= joint_age <= FEEDBACK_HOLD_S and 0 <= pose_age <= MAP_POSE_HOLD_S)
    fresh = bool(matching and scene.get('fresh') and body.get('fresh') and
                 not body.get('held') and body.get('overlay_allowed') and 0 <= receipt <= .8 and
                 0 <= joint_age <= .65 and 0 <= pose_age <= MAP_POSE_HOLD_S)
    if not fresh:
        body.update(fresh=False, overlay_allowed=False, held=bool(within_hold),
                    display_allowed=bool(within_hold), sole_z_m=None)
        if not within_hold:
            body.update(links=[], segments=[], sensors=[])
            if matching and 0 <= joint_age <= FEEDBACK_HOLD_S and body.get('joints_rad'):
                body['held'] = True
            else:
                body['joints_rad'] = {}
    if 'hands' in body:
        hands = {side:dict(row) for side,row in body['hands'].items()}
        for hand in hands.values():
            if not (hand.get('fresh') or hand.get('held')):
                continue
            # Bridge hand age already includes wait time on the robot. Only
            # residence since receipt on this workstation is additional.
            age_ms = hand.get('age_ms')
            if isinstance(age_ms,(int,float)):
                age_ms += elapsed * 1000
                hand['age_ms'] = age_ms
            if (not matching or not isinstance(age_ms,(int,float)) or not 0 <= age_ms <= FEEDBACK_HOLD_S*1000):
                hand.update(fresh=False, held=False, geometry_available=False, positions_raw=None, model_joints_rad={})
            elif not body.get('links'):
                hand.update(status='palm_unavailable',fresh=False,held=bool(hand.get('positions_raw')),
                            geometry_available=False)
            elif age_ms > 500 or not fresh:
                hand.update(fresh=False, held=bool(hand.get('geometry_available') and body.get('display_allowed')))
                hand['geometry_available'] = hand['held']
        body['hands'] = hands
        body['links'] = [link for link in body.get('links',[]) if not link.get('hand_side') or
                         hands.get(link['hand_side'],{}).get('geometry_available')]
    return body


class BridgeClient:
    def __init__(self, url):
        self.base = url.rstrip('/') + '/api/spatial-memory/'
        self.opener = build_opener(ProxyHandler({}))

    def read(self, route, maximum=2 * 1024 * 1024):
        with self.opener.open(self.base + route, timeout=4) as response:
            if response.status != 200:
                raise ValueError('bridge_busy')
            payload = response.read(maximum + 1)
            if len(payload) > maximum:
                raise ValueError('bridge_reply_too_large')
            return response.headers, payload

    def snapshot(self):
        _, data = self.read('task-snapshot')
        result = json.loads(data)
        if not isinstance(result, dict):
            raise ValueError('invalid_snapshot')
        return result


class SceneMirror:
    """One writer. Exports pin arrays; subsequent mutations copy only pinned blocks."""
    def __init__(self, client, session_changed=None):
        self.client = client
        self.session_changed = session_changed
        self.lock = threading.RLock()
        self.session = None
        self.blocks = {}
        self.counts = {}
        self.baselines = {}
        self.directory = {}
        self.received = 0.
        self.slots = 0
        self.cursor = None
        self.target = 0
        self.boot_checked = False
        self.caught_up_at = 0.
        self.error = None
        self.stop = threading.Event()

    def reset(self, session):
        self.blocks.clear()
        self.baselines.clear()
        self.counts.clear()
        self.session = session
        self.cursor = None
        self.slots = self.target = 0
        self.boot_checked = False
        self.caught_up_at = 0.

    def clear(self):
        with self.lock:
            self.reset(None)
            self.directory = {}
            self.received = 0.
            if self.session_changed:
                self.session_changed(None)

    def update_directory(self, scene):
        session = scene.get('session')
        with self.lock:
            if self.stop.is_set():
                return
            if not session or str(session) == '0' or 'allocated_slots' not in scene:
                self.reset(None)
                self.directory = scene
                self.received = 0.
                return
            slots = int(scene['allocated_slots'])
            if not 0 <= slots <= MAX_SLOTS:
                raise ValueError('invalid_directory_span')
            if session != self.session:
                self.reset(session)
                if self.session_changed:
                    self.session_changed(session)
            self.slots = max(slots, self.slots)
            self.target = max(self.target, int(scene['delta_head']))
            self.directory = scene
            self.received = time.monotonic()

    def apply_block(self, idx, h, payload):
        session = h['X-Spatial-Session']
        slots = int(h['X-Spatial-Slots'])
        n, extra = divmod(len(payload), 14)
        if (extra or n > CHUNK or idx != int(h['X-Spatial-Chunk']) or
                h['X-Spatial-Offsets'] != 'u16' or not 0 <= slots <= MAX_SLOTS):
            raise ValueError('invalid_chunk')
        xyz = np.frombuffer(payload, '<f4', 3*n).reshape(-1, 3)
        ix = np.frombuffer(payload, '<u2', n, n*12)
        if (not np.isfinite(xyz).all() or (n and (np.any(ix[1:] <= ix[:-1]) or
                idx*CHUNK + int(ix[-1]) >= slots))):
            raise ValueError('invalid_chunk_points')
        with self.lock:
            if session != self.session:
                raise ValueError('session_changed')
            self.slots = max(slots, self.slots)
            head = int(h['X-Spatial-Delta-Head'])
            if self.cursor is None:
                self.cursor = head
            if idx*CHUNK < slots:
                block = np.full((CHUNK, 3), np.nan, dtype='<f4')
                block[ix] = xyz
                self.blocks[idx] = block
                self.counts[idx] = n
                self.baselines[idx] = head

    def apply_delta(self, after, h, payload):
        with self.lock:
            if (h['X-Spatial-Delta-Status'] != 'ok' or h['X-Spatial-Session'] != self.session):
                # A bounded delta history gap only requires refetching chunks.
                # A different map also invalidates per-session images and fit support.
                if self.session_changed and (h['X-Spatial-Delta-Status'] == 'session_changed' or
                                             h['X-Spatial-Session'] != self.session):
                    self.session_changed(None)
                self.reset(None)
                self.received = 0.
                return False
            end, head = int(h['X-Spatial-Delta-Next']), int(h['X-Spatial-Delta-Head'])
            slots = int(h['X-Spatial-Slots'])
            n, extra = divmod(len(payload), 16)
            if (extra or not 0 <= slots <= MAX_SLOTS or not after <= end <= head or
                    (after == end and end < head) or n > min(32768, end-after)):
                raise ValueError('invalid_delta')
            words = np.frombuffer(payload, '<u4', n)
            xyz = np.frombuffer(payload, '<f4', 3*n, 4*n).reshape(-1, 3)
            positions = words & 0x7fffffff
            if n and (positions.max() >= slots or not np.isfinite(xyz).all()):
                raise ValueError('invalid_delta_points')
            self.slots = max(self.slots, slots)
            group = positions // CHUNK
            # Gather by block once. Individual pages contain at most one entry per slot.
            order = np.argsort(group, kind='stable')
            ordered = group[order]
            for rows in np.split(order, np.flatnonzero(ordered[1:] != ordered[:-1]) + 1):
                if not len(rows):
                    continue
                idx = int(group[rows[0]])
                if idx not in self.blocks or self.baselines[idx] >= end:
                    continue
                block = self.blocks[idx]
                if not block.flags.writeable:
                    block = self.blocks[idx] = block.copy()
                offsets = positions[rows] % CHUNK
                prev = int(np.count_nonzero(np.isfinite(block[offsets, 0])))
                removed = words[rows] >= 0x80000000
                block[offsets] = xyz[rows]
                block[offsets[removed]] = np.nan
                self.counts[idx] += len(rows) - int(removed.sum()) - prev
                self.baselines[idx] = end
            self.cursor = end
            return True

    def run(self):
        next_snapshot = 0.
        turns = 0
        while not self.stop.is_set():
            try:
                if time.monotonic() >= next_snapshot or not self.session:
                    self.update_directory(self.client.snapshot())
                    next_snapshot = time.monotonic() + .35
                if self.session is None:
                    self.stop.wait(.4)
                    continue
                total = (self.slots + CHUNK-1)//CHUNK
                missing = next((i for i in range(total) if i not in self.blocks), None)
                if self.cursor is None or (missing is not None and (turns % 3 == 0 or self.cursor >= self.target)):
                    idx = 0 if missing is None else missing
                    self.apply_block(idx, *self.client.read('points?indexed=1&chunk=%d' % idx))
                elif self.cursor < self.target:
                    after = self.cursor
                    self.apply_delta(after, *self.client.read('delta?session=%s&after=%d' % (self.session, after)))
                else:
                    with self.lock:
                        self.boot_checked = True
                        self.caught_up_at = time.monotonic()
                    self.stop.wait(.08)
                turns += 1
                self.error = None
                if (self.cursor is not None and len(self.blocks) == (self.slots + CHUNK-1)//CHUNK
                        and self.cursor >= self.target):
                    with self.lock:
                        self.boot_checked = True
                        self.caught_up_at = time.monotonic()
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.error = str(exc)[:180]
                next_snapshot = 0.
                self.stop.wait(.3)

    def freeze(self, geometry=False):
        with self.lock:
            scene = self.directory.copy()
            total = (self.slots + CHUNK-1)//CHUNK
            elapsed = max(0.,time.monotonic() - self.received)
            recent = elapsed < 2.0
            aligned = bool(self.session and self.session == scene.get('session'))
            complete = bool(aligned and self.boot_checked and len(self.blocks) == total
                            and time.monotonic()-self.caught_up_at < 2.0)
            if not recent or not aligned:
                scene['fresh'] = False
            if scene.get('body'):
                # A reset can leave an old directory until its replacement arrives.
                scene['body'] = aged_body(scene, elapsed) if aligned else {}
            scene.update(cloud_complete=complete and recent, cloud_point_count=sum(self.counts.values()),
                         directory_age_s=elapsed,
                         geometry_version=str(self.cursor), delta_lag=max(0,self.target-(self.cursor or 0)),
                         loaded_chunks=len(self.blocks), total_chunks=total)
            arrays = []
            if geometry and complete and recent:
                for idx in range(total):
                    block = self.blocks[idx]
                    block.flags.writeable = False
                    arrays.append((block, self.counts[idx]))
            status = ('upstream_unavailable' if not recent or not aligned else
                      'ready' if complete and scene.get('fresh') else 'loading')
            return scene, (a if n == CHUNK else a[np.isfinite(a[:, 0])] for a, n in arrays), status

