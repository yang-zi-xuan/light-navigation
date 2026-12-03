"""Read-only formats shared by the browser and model. All geometry is in metres."""
import json
import math
import time
from collections import deque


class BodyCache:
    """Store one published articulated model. Safety of map overlay is decided per query."""
    def __init__(self):
        self.latest = None
        self.received = 0.
        self.recent = deque(maxlen=12)

    def update(self, msg):
        if len(msg.data) > 128*1024:
            return
        try:
            body = json.loads(msg.data, parse_constant=invalid_number)
            if not (isinstance(body, dict) and body.get('schema_version') == 1 and
                    isinstance(body.get('links', []), list) and len(body.get('links', [])) <= 256):
                return
            if 'hands' in body:
                hands=body['hands']
                if not isinstance(hands,dict) or set(hands)-{'left','right'}:
                    return
                if any(not isinstance(row,dict) or (row.get('fresh') and
                        (type(row.get('age_ms')) not in (int,float) or
                         not math.isfinite(row['age_ms']) or row['age_ms']<0)) for row in hands.values()):
                    return
        except (ValueError, RecursionError):
            return
        if not self.latest or self.latest.get('session') != body.get('session') or body.get('status') != 'ok':
            self.recent.clear()
        self.latest, self.received = body, time.monotonic()
        if body.get('status')=='ok' and body.get('pose_ns') is not None:
            try:
                self.recent.append((int(body['pose_ns']),self.received,body))
            except (TypeError,ValueError):
                self.recent.clear()

    def view(self, scene=None):
        if self.latest is None:
            return dict(schema_version=1,status='body_unavailable',frame=None,fresh=False,
                        overlay_allowed=False,links=[],segments=[],sensors=[])
        now = time.monotonic()
        sample,received = self.latest,self.received
        if (scene and scene.get('fresh') and self.recent and self.latest.get('fresh') and
                str(scene.get('session'))==str(self.latest.get('session'))):
            try:
                stamp=int(scene['pose_ns'])
                _,received,sample=min(self.recent,key=lambda r:abs(r[0]-stamp))
            except (ValueError,TypeError,KeyError):
                pass
        body=sample.copy()
        age = max(0., now-received)
        body['receipt_age_s'] = round(age,3)
        body['fresh'] = age <= .8 and body.get('fresh') is True
        if 'hands' in body:
            # A cached body heartbeat must not extend the independent encoder sample lifetime.
            hands = {side:dict(row) for side,row in body['hands'].items()}
            for row in hands.values():
                if row.get('fresh'):
                    row['age_ms'] = round(row['age_ms']+age*1000,2)
                    if row['age_ms']>500 or not body['fresh']:
                        row.update(status='stale_feedback',fresh=False,geometry_available=False,
                                   positions_raw=None,model_joints_rad={})
            body['hands'] = hands
            body['links'] = [link for link in body.get('links',[]) if not link.get('hand_side') or
                             hands.get(link['hand_side'],{}).get('geometry_available')]
        try:
            pose_delta = abs(int(scene['pose_ns'])-int(body['pose_ns'])) if scene else None
        except (KeyError, TypeError, ValueError):
            pose_delta = None
        body['overlay_allowed'] = bool(body['fresh'] and scene and scene.get('fresh') and
            body.get('frame')==scene.get('frame') and body.get('session') is not None and
            str(body['session'])==str(scene.get('session')) and body.get('status')=='ok' and
            pose_delta is not None and pose_delta<=200000000)
        return body


def invalid_number(value):
    raise ValueError('non-finite body coordinate: '+value)


def scene_payload(response):
    coords = response.xyz
    position,rotation = response.base.position,response.base.orientation
    base = None
    if response.pose_ns > 0:
        base = dict(position=[position.x,position.y,position.z],
                    orientation=[rotation.x,rotation.y,rotation.z,rotation.w])
    result = dict(schema=1,status=response.status,frame=response.frame,session=str(response.session),
                source_kind=getattr(response,"source_kind",None),cloud_topic=getattr(response,"cloud_topic",None),
                inherited_centroid_cutoff_ns=str(getattr(response,"inherited_centroid_cutoff_ns",0)),
                revision=str(response.revision),pose_ns=str(response.pose_ns),cloud_ns=str(response.cloud_ns),
                fresh=bool(response.fresh),base=base,stored_points=response.stored_points,
                point_pool_limit=response.point_pool_limit,horizontal_radius_m=response.horizontal_radius_m,
                height_m=response.height_m,sole_available=bool(response.sole_available),
                bucket_cap=response.bucket_cap,truncated=response.truncated,
                points=[[round(x,5),round(y,5),round(z,5)] for x,y,z in zip(coords[::3],coords[1::3],coords[2::3])])
    if response.sole_available:
        result.update(sole_z_m=response.sole_z_m,sole_pose_ns=str(response.sole_pose_ns))
    if hasattr(response, 'delta_head'):
        result['delta_head'] = str(response.delta_head)
    if hasattr(response, 'chunk_revisions'):
        # uint64 versions must remain decimal strings through JSON and JavaScript.
        result.update(allocated_slots=response.allocated_slots,
                      chunk_revisions=[str(v) for v in response.chunk_revisions],
                      chunk_removal_revisions=[str(v) for v in response.chunk_removal_revisions])
    return result


def empty_scene():
    return dict(schema=1,status='memory_unavailable',frame=None,session=None,revision=None,
                source_kind=None,cloud_topic=None,pose_ns=None,cloud_ns=None,fresh=False,base=None,stored_points=0,
                point_pool_limit=None,horizontal_radius_m=None,height_m=None,sole_available=False,
                bucket_cap=None,truncated=False,points=[])
