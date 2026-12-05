"""Frame-chain, joint provenance and freshness regressions; no robot connection."""
from pathlib import Path
import math
import sys
import unittest

import numpy as np

PACKAGE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PACKAGE/'scripts'))
from body_kinematics import G1Model, quaternion, rotation, transform
from g1_body_model import BodyState
from dfq_feedback import FingerModel, HandFeedback, HandObserver
from unittest.mock import Mock


class BodyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=G1Model(PACKAGE/'config/g1_body_29dof.json')

    def test_catalogued_local_body_geometry(self):
        angles = np.linspace(-.3, .4, 29)
        local = self.model.forward(angles)
        self.assertEqual(len(local), 34)
        self.assertEqual(self.model.names[13], 'waist_roll_joint')
        self.assertEqual(self.model.names[28], 'right_wrist_yaw_joint')
        packet = self.model.geometry(angles)
        for link in packet['links']:
            pose = transform(link['xyz'], link['quat_xyzw'])
            np.testing.assert_allclose(pose, local[link['name']], atol=.000001)
        self.assertEqual([sensor['name'] for sensor in packet['sensors']], ['D435i'])
        self.assertEqual(len(packet['joints_rad']), 29)
        self.assertGreater(len(packet['segments']), 25)

    def test_independent_hand_feedback_and_mimic_chain(self):
        fingers=FingerModel(PACKAGE/'config/g1_dfq_fingers.json',self.model.checksum)
        feedback=HandFeedback()
        now=1_000_000_000
        def snapshot(t):
            row=self.model.geometry([0.]*29)
            row.update(joint_ns=str(t),sources={})
            feedback.attach(row,fingers,t,t)
            return row
        for side,values in [('left',[0]*6),('right',[1000]*6)]:
            feedback.observe(side,'dfq_fc03_1546',dict(positions=values),now-10_000_000,now,now)
        body=snapshot(now)
        self.assertEqual(len([link for link in body['links'] if link.get('hand_side')]),24)
        left,right=body['hands']['left'],body['hands']['right']
        self.assertEqual(left['model_joints_rad']['L_index_proximal_joint'],1.7)
        self.assertEqual(left['model_joints_rad']['L_thumb_distal_joint'],1.2)
        self.assertEqual(right['model_joints_rad']['R_thumb_proximal_yaw_joint'],-.1)
        feedback.observe('left','dfq_broker_state',dict(cached=True,positions=[0]*6),now,now,now)
        newer=snapshot(now+50_000_000)
        self.assertEqual(newer['hands']['left']['status'],'held_feedback')
        self.assertEqual(newer['hands']['left']['read_status'],'cached_feedback')
        self.assertFalse(newer['hands']['left']['fresh'])
        self.assertTrue(newer['hands']['left']['held'])
        self.assertEqual(newer['hands']['left']['sample_ns'],left['sample_ns'])
        self.assertTrue(newer['hands']['right']['geometry_available'])
        self.assertEqual(sum(x.get('hand_side')=='left' for x in newer['links']),12)
        self.assertTrue(snapshot(now+200_000_000)['hands']['right']['held'])
        held=snapshot(now+12*3600_000_000_000)['hands']['right']
        self.assertEqual(held['positions_raw'],[1000]*6)
        self.assertEqual(held['age_ms'],12*3600_000+5)
        self.assertFalse(held['fresh'])
        self.assertTrue(held['geometry_available'])
        self.assertEqual(snapshot(now+24*3600_000_000_000+1)['hands']['right']['status'],'stale_feedback')
        feedback.observe('left','dfq_fc03_1546',dict(positions=[1001]*6),now,now,now)
        self.assertEqual(snapshot(now)['hands']['left']['status'],'invalid_feedback')
        feedback.observe('left','dfq_feedback',dict(status='serial_busy'),now,now,now)
        self.assertFalse(snapshot(now)['hands']['left']['geometry_available'])
        feedback.observe('left','dfq_fc03_1546',dict(positions=[400]*6),now,now,now)
        self.assertEqual(snapshot(now)['hands']['left']['positions_raw'],[400]*6)
        self.assertTrue(snapshot(now)['hands']['left']['fresh'])
        feedback.reset(now+2)
        feedback.observe('right','dfq_fc03_1546',dict(positions=[10]*6),now,now+3,now+3,started=now)
        self.assertFalse(snapshot(now+3)['hands']['right']['geometry_available'])

    def test_hand_observer_respects_existing_owner_and_releases_failed_read(self):
        observer=object.__new__(HandObserver)
        observer.broker_read=Mock(return_value={'positions':[20]*6})
        observer.transport=Mock()
        observer.protocol=Mock()
        observer.ports={'left':'if02','right':'if01'}
        observer.idle_serial=True
        self.assertEqual(observer.read('left')[0],'dfq_broker_state')
        observer.transport.assert_not_called()
        observer.broker_read.return_value=None
        observer.protocol.return_value.read_positions.side_effect=OSError('unplugged')
        with self.assertRaises(OSError):
            observer.read('right')
        observer.transport.return_value.close.assert_called_once()
        observer.idle_serial=False
        observer.transport.reset_mock()
        self.assertEqual(observer.read('right')[1]['status'],'broker_unavailable')
        observer.transport.assert_not_called()

    def test_quaternion_pi(self):
        for axis in np.vstack((np.eye(3),[1./np.sqrt(3)]*3)):
            r=rotation(axis,math.pi)
            np.testing.assert_allclose(transform([0,0,0],quaternion(r))[:3,:3],r,atol=1e-7)

    def test_latest_sample_uses_local_geometry_without_external_pose(self):
        state = BodyState(self.model, 350, hold_ns=1000)
        self.assertEqual(state.snapshot(100, 100)['status'], 'waiting_for_joints')
        state.joints(100, 100, 5, 0, 1, [.2] * 29)
        initial = state.snapshot(100, 100)
        self.assertEqual((initial['status'], initial['frame']), ('ok', 'pelvis'))
        self.assertTrue(initial['fresh'])
        state.joints(110, 110, 5, 0, 1, [.4] * 29)
        self.assertEqual(state.snapshot(200, 200)['joint_ns'], '100')
        held = state.snapshot(1100, 1100)
        self.assertEqual((held['status'], held['fresh']), ('held_joints', False))
        self.assertEqual(held['joints_rad'], initial['joints_rad'])
        self.assertEqual(state.snapshot(1101, 1101)['status'], 'stale_joints')
        state.joints(1102, 1102, 6, 0, 1, [.4] * 29)
        self.assertTrue(state.snapshot(1102, 1102)['fresh'])

    def test_clock_reset_and_invalid_joint_modes_clear_geometry(self):
        state = BodyState(self.model, 350)
        state.joints(100, 100, 5, 0, 1, [0.] * 29)
        reset = state.snapshot(99, 100)
        self.assertEqual(reset['status'], 'joint_clock_reset')
        self.assertFalse(reset['links'])
        state.joints(101, 101, 6, 1, 1, [0.] * 29)
        bad_mode = state.snapshot(101, 101)
        self.assertEqual(bad_mode['status'], 'unsupported_joint_mode')
        self.assertFalse(bad_mode['links'])


if __name__=='__main__':
    unittest.main()
