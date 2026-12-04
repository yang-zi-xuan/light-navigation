"""Read-only formats shared by the browser and model. All geometry is in metres."""
import json
import math
import time
from collections import deque


# Histories are count-bounded. Extend only the lifetime of an actual measured
# joint/hand sample. A cached map pose keeps its independent ten-second limit.
FEEDBACK_HOLD_S = 24 * 60 * 60
MAP_POSE_HOLD_S = 10.0


class BodyCache:
    """Keep measured map geometry through short gaps, with its original sample age."""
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
                if any(not isinstance(row,dict) or ((row.get('fresh') or row.get('held')) and
                        (type(row.get('age_ms')) not in (int,float) or
                         not math.isfinite(row['age_ms']) or row['age_ms']<0)) for row in hands.values()):
                    return
        except (ValueError, RecursionError):
            return
        status = body.get('status')
        if self.recent and (body.get('session') is not None and
                            body['session'] != self.recent[-1][2].get('session') or
                            body.get('feedback_epoch') != self.recent[-1][2].get('feedback_epoch')):
            self.recent.clear()
        # A missing pose/TF or a delayed scan can separate two good map snapshots.
        if status not in ('ok','held_joints','stale_pose','pose_unavailable','mount_tf_unavailable','joint_pose_unaligned'):
            self.recent.clear()
        self.latest, self.received = body, time.monotonic()
        if status in ('ok','held_joints') and body.get('frame')=='map' and body.get('session') and body.get('pose_ns') is not None:
            try:
                stamp = int(body['pose_ns'])
                if self.recent and stamp < self.recent[-1][0]:
                    self.recent.clear()
                self.recent.append((stamp,self.received,body))
            except (TypeError,ValueError):
                self.recent.clear()

    def view(self, scene=None):
        if self.latest is None:
            return dict(schema_version=1,status='body_unavailable',frame=None,fresh=False,
                        overlay_allowed=False,display_allowed=False,links=[],segments=[],sensors=[])
        now = time.monotonic()
        sample,received = self.latest,self.received
        fallback = False
        if (scene and self.recent and scene.get('frame')=='map' and
                str(scene.get('session'))==str(self.recent[-1][2].get('session'))):
            try:
                stamp=int(scene['pose_ns'])
                if stamp > 0:
                    # For duplicate scan stamps prefer the latest feedback, including hand updates.
                    _,received,sample=min(reversed(self.recent),key=lambda r:abs(r[0]-stamp))
                    fallback = self.latest.get('frame') != 'map'
            except (ValueError,TypeError,KeyError):
                pass
        body=sample.copy()
        age = max(0., now-received)
        body['receipt_age_s'] = round(age,3)
        joint_age = age + body.get('joint_age_ms', 0.) / 1000.
        pose_age = age + body.get('pose_source_age_ms', 0.) / 1000.
        body['fresh'] = (not fallback and age <= .8 and body.get('fresh') is True
                         and 0 <= joint_age <= .65)
        try:
            pose_delta = abs(int(scene['pose_ns'])-int(body['pose_ns'])) if scene else None
        except (KeyError, TypeError, ValueError):
            pose_delta = None
        same_map = (scene and scene.get('frame') == body.get('frame') == 'map' and
                    body.get('session') is not None and str(body['session']) == str(scene.get('session')))
        body['overlay_allowed'] = bool(same_map and body['fresh'] and scene.get('fresh') and
            body.get('status')=='ok' and pose_delta is not None and pose_delta<=200000000)
        body['display_allowed'] = bool(body['overlay_allowed'] or (same_map and body.get('links') and
            body.get('status') in ('ok','held_joints') and 0<=joint_age<=FEEDBACK_HOLD_S and
            0<=pose_age<=MAP_POSE_HOLD_S and pose_delta is not None and pose_delta<=MAP_POSE_HOLD_S*1e9))
        body['held'] = bool(body.get('held') or body.get('status')=='held_joints' or
                            (body['display_allowed'] and not body['overlay_allowed']) or
                            (scene is None and not body['fresh'] and body.get('links') and joint_age<=FEEDBACK_HOLD_S))
        if body['held']:
            body['fresh'] = False
        if not body['fresh']:
            body['sole_z_m'] = None
        if joint_age > FEEDBACK_HOLD_S:
            body.update(held=False,fresh=False,overlay_allowed=False,display_allowed=False,
                        status='stale_joints',joints_rad={},links=[],segments=[],sensors=[])
        elif (body.get('frame')=='map' and pose_age>MAP_POSE_HOLD_S) or (fallback and not body['display_allowed']):
            # The last angles can still be reported independently. A stale map
            # pose cannot supply a hand/wrist XYZ even to a standalone reader.
            body.update(held=bool(body.get('joints_rad')),fresh=False,overlay_allowed=False,display_allowed=False,
                        status='stale_pose',links=[],segments=[],sensors=[])
        if 'hands' in body:
            # A cached body heartbeat must not extend the independent encoder sample lifetime.
            hands = {side:dict(row) for side,row in body['hands'].items()}
            for row in hands.values():
                if row.get('fresh') or row.get('held'):
                    row['age_ms'] = round(row['age_ms']+age*1000,2)
                    if row['age_ms']>FEEDBACK_HOLD_S*1000:
                        row.update(status='stale_feedback',fresh=False,held=False,geometry_available=False,
                                   positions_raw=None,model_joints_rad={})
                    elif not body.get('links'):
                        row.update(status='palm_unavailable',fresh=False,held=bool(row.get('positions_raw')),
                                   geometry_available=False)
                    elif row.get('geometry_available') and (row['age_ms']>500 or not body['fresh']):
                        row.update(fresh=False,held=True)
                    elif row['age_ms']>500:
                        row['fresh']=False
            body['hands'] = hands
            body['links'] = [link for link in body.get('links',[]) if not link.get('hand_side') or
                             hands.get(link['hand_side'],{}).get('geometry_available')]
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
