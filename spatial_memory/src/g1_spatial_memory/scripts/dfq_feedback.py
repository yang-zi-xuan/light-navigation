"""Timestamp RH56DFQ read-only position samples and estimate finger geometry."""
from collections import deque
import json
import threading
import time

from body_kinematics import pose_json, rotation, transform
from dfq_serial import DFQReadError, read_positions
import numpy as np


SIDES = ('left', 'right')
AXES = ('pinky', 'ring', 'middle', 'index', 'thumb_bend', 'thumb_rotation')
MAX_AGE_NS = 500_000_000
PAIR_NS = 130_000_000
FEEDBACK_HOLD_NS = 24 * 60 * 60 * 1_000_000_000
# These outcomes supply no new sample but leave the last measured angles usable for display.
TRANSIENT_READ_STATUS = {'serial_busy', 'serial_timeout', 'serial_disconnected',
                         'serial_open_failed', 'serial_io_failed', 'serial_unexpected_input'}
INACTIVE_STATUS = {'hand_port_unconfigured', 'serial_reads_disabled'}


class FingerModel:
    def __init__(self, filename, urdf_sha256):
        with open(filename, encoding='utf8') as stream:
            data = json.load(stream)
        if data['source_sha256'] != urdf_sha256:
            raise ValueError('hand and body URDF hashes differ')
        self.model_tip_m = data.get('model_tip_m', {})
        self.rows = {side: [] for side in SIDES}
        for joint in data['joints']:
            name = joint['name']
            side = 'left' if name.startswith('L_') else 'right'
            roll, pitch, yaw = joint['rpy']
            rest = np.eye(4)
            rest[:3,:3] = rotation((0,0,1), yaw) @ rotation((0,1,0), pitch) @ rotation((1,0,0), roll)
            rest[:3,3] = joint['xyz']
            self.rows[side].append((joint, rest))

    def chain(self, side, positions, palm):
        prefix = 'L_' if side == 'left' else 'R_'
        # Same drive map as Unitree's Inspire simulation; encoder units are not radians.
        direct = {prefix+finger+'_proximal_joint': (1-value/1000)*1.7
                  for finger, value in zip(AXES[:4], positions[:4])}
        direct[prefix+'thumb_proximal_pitch_joint'] = (1-positions[4]/1000)*.5
        direct[prefix+'thumb_proximal_yaw_joint'] = (1-positions[5]/1000)*1.4-.1
        angles, links = {}, []
        poses = {palm['name']: transform(palm['xyz'], palm['quat_xyzw'])}
        for joint, rest in self.rows[side]:
            name = joint['name']
            mimic = joint.get('mimic')
            angle = (angles[mimic['joint']]*float(mimic['multiplier'])+float(mimic.get('offset',0))
                     if mimic else direct[name])
            lo, hi = joint['limits']
            angle = max(lo, min(hi, angle))
            angles[name] = angle
            pose = poses[joint['parent']] @ rest
            pose[:3,:3] = pose[:3,:3] @ rotation(joint['axis'], angle)
            poses[joint['child']] = pose
            links.append(dict(name=joint['child'], parent=joint['parent'], hand_side=side,
                              position_basis='uncalibrated_encoder_fk', **pose_json(pose)))
        return {k:round(v,7) for k,v in angles.items()}, links


class HandFeedback:
    """Only validated serial measurements enter the pose-pairing history."""
    def __init__(self):
        self.samples = {side: deque(maxlen=16) for side in SIDES}
        self.status = {side: 'waiting_for_hand' for side in SIDES}
        self.lock = threading.Lock()
        self.reset_steady_ns = -1

    def reset(self, steady_ns):
        with self.lock:
            self.reset_steady_ns = steady_ns
            for side in SIDES:
                self.samples[side].clear()
                if self.status[side] not in INACTIVE_STATUS:
                    self.status[side] = 'waiting_for_hand'

    def observe(self, side, source, data, begin_ns, end_ns, received, started=None):
        status = data.get('status','ok')
        positions = data.get('positions')
        if status == 'ok':
            if (not isinstance(positions, (tuple, list)) or len(positions) != 6 or
                    any(type(v) is not int or not 0 <= v <= 1000 for v in positions)):
                status = 'invalid_feedback'
            elif not 0 <= end_ns-begin_ns <= 250_000_000:
                status = 'read_time_unbounded'
        with self.lock:
            if (received if started is None else started) < self.reset_steady_ns:
                return
            self.status[side] = status
            history = self.samples[side]
            if history and (begin_ns < history[-1][0] or received < history[-1][1]):
                history.clear()
            if status != 'ok':
                if status not in TRANSIENT_READ_STATUS:
                    history.clear()
                return
            history.append(((begin_ns+end_ns)//2, received, source, list(positions), end_ns-begin_ns))

    def attach(self, body, model, now_ns, steady_ns):
        target = int(body.get('joint_ns') or 0)
        palms = {v['name']:v for v in body['links'] if v['name'].endswith('_hand_base_link')}
        hands = {}
        for side, prefix in zip(SIDES, ('L_', 'R_')):
            with self.lock:
                status = self.status[side]
                history = list(self.samples[side])
            hand = hands[side] = dict(status=status, fresh=False, held=False, geometry_available=False, model='RH56DFQ',
                                      axis_order=AXES, positions_raw=None, model_joints_rad={},
                                      mapping='unitree_sim_uncalibrated', tactile_array_available=False)
            if not history:
                continue
            retained = [v for v in history if 0<=steady_ns-v[1]<=FEEDBACK_HOLD_NS
                        and 0<=now_ns-v[0]<=FEEDBACK_HOLD_NS]
            if not retained:
                if status=='ok':
                    hand['status'] = 'stale_feedback'
                continue
            # Prefer a fresh, aligned measurement. For gaps use only preceding
            # measurements, re-solving the finger chain from this snapshot's palm.
            aligned = [v for v in retained if abs(v[0]-target)+v[4]//2<=PAIR_NS] if target else []
            if aligned:
                sample = min(aligned,key=lambda v:abs(v[0]-target))
            else:
                sample = next((v for v in reversed(retained) if v[0]<=target), None) if target else retained[-1]
                if sample is None:
                    hand['status']='hand_pose_unaligned'
                    continue
            stamp, received, source, positions, span = sample
            measured_age = max(now_ns-stamp, steady_ns-received)
            within_age = measured_age<=MAX_AGE_NS
            hand.update(source=source, sample_ns=str(stamp), age_ms=round(measured_age/1e6,2),
                        read_span_ms=round(span/1e6,2), positions_raw=positions)
            palm = palms.get(prefix+'hand_base_link')
            if not palm or not target:
                hand['fresh'] = status=='ok' and within_age
                hand['held'] = not hand['fresh']
                hand['status'] = 'palm_unavailable'
                continue
            hand['pose_offset_ms'] = round((stamp-target)/1e6,2)
            hand['fresh'] = bool(aligned) and within_age and status=='ok' and body.get('status')!='held_joints'
            hand['held'] = not hand['fresh']
            if hand['held']:
                hand.update(status='held_feedback',read_status=status)
            hand['model_joints_rad'], links = model.chain(side, positions, palm)
            hand['geometry_available'] = True
            body['links'].extend(links)
        body['hands'] = hands
        body['sources']['finger_state'] = 'per_hand_feedback'


class HandObserver:
    """Poll one idle serial port per explicitly enabled hand."""

    def __init__(self, feedback, ports, idle_serial, ros_now):
        self.feedback = feedback
        self.ros_now = ros_now
        self.stop = threading.Event()
        self.threads = []
        for side in SIDES:
            if not ports[side]:
                feedback.status[side] = 'hand_port_unconfigured'
                continue
            if not idle_serial:
                feedback.status[side] = 'serial_reads_disabled'
                continue
            feedback.status[side] = 'waiting_for_hand'
            thread = threading.Thread(target=self.run, args=(side, ports[side]),
                                      name='dfq-feedback-' + side, daemon=True)
            self.threads.append(thread)
            thread.start()

    def run(self, side, port):
        while not self.stop.is_set():
            started = time.monotonic_ns()
            begin = self.ros_now()
            try:
                sample = {'positions': read_positions(port)}
            except DFQReadError as error:
                sample = {'status': error.code}
            self.feedback.observe(side, 'dfq_fc03_1546', sample, begin, self.ros_now(),
                                  time.monotonic_ns(), started)
            self.stop.wait(.15 if self.feedback.status[side] == 'ok' else .4)

    def close(self):
        self.stop.set()
        for thread in self.threads:
            thread.join(1.)
