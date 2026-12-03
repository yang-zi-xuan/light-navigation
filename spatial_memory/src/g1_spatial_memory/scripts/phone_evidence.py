"""Bounded chest-camera evidence. The phone has no calibrated map projection."""
import base64
import collections
from dataclasses import dataclass
import math
import time
import uuid

import cv2
import numpy as np


def stamp_ns(header):
    return header.stamp.sec * 1000000000 + header.stamp.nanosec


@dataclass
class Frame:
    key: str
    stamp: int
    received: float
    width: int
    height: int
    jpeg: bytes
    pose: tuple = None
    pose_stamp: int = 0
    session: int = 0


class PhoneEvidence:
    def __init__(self):
        self.frames = collections.deque(maxlen=8)
        self.poses = collections.deque(maxlen=96)
        self.session = None
        self.epoch = uuid.uuid4().hex[:12]
        self.last_stamp = 0
        cv2.setNumThreads(1)

    def pose(self, msg):
        # Only the geometry node can identify the session of a pose it accepted.
        stamp = stamp_ns(msg.header)
        if msg.header.frame_id != 'map' or stamp <= 0 or not msg.session:
            return
        p, q = msg.pose.position, msg.pose.orientation
        vec = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in vec) or abs(sum(v*v for v in vec[3:]) - 1) >= .002:
            return
        if self.session is not None and self.session != msg.session:
            self.frames.clear()
            self.poses.clear()
            self.epoch = uuid.uuid4().hex[:12]
        self.session = msg.session
        if self.poses and stamp <= self.poses[-1][0]:
            return
        self.poses.append((stamp, vec))
        for frame in self.frames:
            self._bind(frame)

    def _bind(self, frame):
        if frame.pose is not None or not self.poses or self.poses[-1][0] < frame.stamp:
            return
        # Freeze a measured preceding pose. A same-session upper sample establishes that
        # capture did not cross a reset. Both sides must be within 200 ms of the image.
        before = next((p for p in reversed(self.poses) if p[0] <= frame.stamp), None)
        after = next((p for p in self.poses if p[0] >= frame.stamp), None)
        if (before and after and frame.stamp-before[0] <= 200000000 and
                after[0]-frame.stamp <= 200000000):
            frame.pose_stamp, frame.pose = before
            frame.session = self.session

    def image(self, msg):
        stamp = stamp_ns(msg.header)
        if stamp <= 0 or stamp == self.last_stamp:
            return
        w, h = msg.width, msg.height
        if (msg.encoding not in ('rgb8', 'bgr8') or not 1 <= w <= 1920 or
                not 1 <= h <= 1080 or not w*3 <= msg.step <= w*3+8192 or
                len(msg.data) != h*msg.step or len(msg.data) > 8*1024*1024):
            return
        frame = np.ndarray((h,w,3), np.uint8, buffer=msg.data, strides=(msg.step,3,1))
        if msg.encoding == 'rgb8':
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        scale = min(1., 640./w, 480./h)
        if scale < 1.:
            frame = cv2.resize(frame, (max(1,round(w*scale)),max(1,round(h*scale))),
                               interpolation=cv2.INTER_AREA)
        ok, data = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if not ok or len(data) > 196608:
            return
        if stamp < self.last_stamp:
            self.frames.clear()
            self.poses.clear()
            self.epoch = uuid.uuid4().hex[:12]
        self.last_stamp = stamp
        item = Frame(self.epoch + '-' + str(stamp), stamp, time.monotonic(), w, h, data.tobytes())
        self._bind(item)
        self.frames.append(item)

    def get(self, arguments):
        now = time.monotonic()
        while self.frames and now - self.frames[0].received > 10:
            self.frames.popleft()
        key = arguments.get('image_id')
        found = next((f for f in reversed(self.frames) if key is None or f.key == key), None)
        if found is None:
            return {'status':'image_unavailable','position_m':None}, None
        if key is None and arguments.get('nearby_geometry') and not found.pose:
            # Use the newest confirmed image if it is within 250 ms of the newest image.
            found = next((f for f in reversed(self.frames) if f.pose and
                          found.stamp-f.stamp <= 250000000), found)
        jpeg = found.jpeg
        roi = arguments.get('roi', [0, 0, 1, 1])
        if not (0 <= roi[0] < roi[2] <= 1 and 0 <= roi[1] < roi[3] <= 1):
            raise ValueError('roi must be an ordered normalized xyxy rectangle')
        if roi != [0, 0, 1, 1]:
            img = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
            ih, iw = img.shape[:2]
            sub = img[int(roi[1]*ih):math.ceil(roi[3]*ih),int(roi[0]*iw):math.ceil(roi[2]*iw)]
            ok, data = cv2.imencode('.jpg', sub, [cv2.IMWRITE_JPEG_QUALITY, 75])
            if not ok:
                raise ValueError('crop encode failed')
            jpeg = data.tobytes()
        meta = dict(status='image_only', image_id=found.key, source_stamp_ns=str(found.stamp),
                    timestamp_kind='robot_host_decode', receipt_age_s=round(now-found.received,3),
                    source_size=[found.width,found.height], roi_xyxy=roi, position_m=None,
                    base_pose_map=list(found.pose) if found.pose else None,
                    pose_stamp_ns=str(found.pose_stamp) if found.pose else None,
                    pose_session=str(found.session) if found.pose else None,
                    projection='unvalidated_camera_extrinsics')
        payload = dict(type='image', mimeType='image/jpeg', data=base64.b64encode(jpeg).decode('ascii'))
        return meta, payload
