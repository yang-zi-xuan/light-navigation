"""Frame-chain, joint provenance and freshness regressions; no robot connection."""
from pathlib import Path
import math
import sys
import unittest

import numpy as np

PACKAGE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PACKAGE/'scripts'))
from body_kinematics import G1Model, inverse, quaternion, rotation, transform
from g1_body_model import BodyState
from dfq_feedback import FingerModel, HandFeedback, HandObserver
from unittest.mock import Mock


class BodyTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model=G1Model(PACKAGE/'config/g1_body_29dof.json')
        cls.mount=transform([0,0,.30],[1,0,0,0])

    def test_model_and_mount(self):
        q=np.linspace(-.3,.4,29)
        local=self.model.forward(q)
        self.assertEqual(len(local),35)
        self.assertEqual(self.model.names[13],'waist_roll_joint')
        self.assertEqual(self.model.names[28],'right_wrist_yaw_joint')
        # These fixed torso transforms are directly read from the on-board URDF.
        np.testing.assert_allclose((inverse(local['torso_link'])@local['mid360_link'])[:3,3],
                                   [.0002835,.00003,.428434],atol=1e-12)
        packet=self.model.geometry(q,self.mount)
        by_name={l['name']:l for l in packet['links']}
        np.testing.assert_allclose(by_name['mid360_link']['xyz'],[0,0,.30],atol=1e-6)
        for link in packet['links']:
            p=transform(link['xyz'],link['quat_xyzw'])
            np.testing.assert_allclose(p,self.mount@inverse(local['mid360_link'])@local[link['name']],atol=.000001)
        self.assertEqual([s['name'] for s in packet['sensors']],['Mid-360','D435i'])
        self.assertEqual(len(packet['joints_rad']),29)
        self.assertGreater(len(packet['segments']),25)

    def test_moving_waist_leaves_head_fixed_in_lidar_frame(self):
        angles=np.zeros(29)
        def get():
            return {l['name']:l for l in self.model.geometry(angles,self.mount)['links']}
        a=get()
        angles[12:15]=[.4,-.25,.25]
        b=get()
        np.testing.assert_allclose(a['left_wrist_yaw_link']['xyz'],b['left_wrist_yaw_link']['xyz'],atol=1e-6)
        self.assertGreater(np.linalg.norm(np.asarray(a['left_ankle_roll_link']['xyz'])-b['left_ankle_roll_link']['xyz']),.05)

    def test_independent_hand_feedback_and_mimic_chain(self):
        fingers=FingerModel(PACKAGE/'config/g1_dfq_fingers.json',self.model.checksum)
        feedback=HandFeedback()
        now=1_000_000_000
        def snapshot(t):
            row=self.model.geometry([0.]*29,self.mount)
            row.update(pose_ns=str(t),sources={})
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

    def test_sole_bottom_uses_world_vertical(self):
        q=np.linspace(-.4,.25,29)
        packet=self.model.geometry(q,self.mount)
        links={v['name']:transform(v['xyz'],v['quat_xyzw']) for v in packet['links']}
        heights=[]
        for side in ('left','right'):
            foot=links[side+'_ankle_roll_link']
            heights.extend((foot[:3,:3]@np.array(self.model.soles[side]).T+foot[:3,3:4])[2]-.005)
        self.assertAlmostEqual(packet['sole_z_m'],min(heights),places=5)
        self.assertIsNone(self.model.geometry(q)['sole_z_m'])

    def test_ages_and_receipt_pairing(self):
        model=BodyState(self.model,350,350,100)
        pose=np.eye(4)
        def snap(n=200,tf=None):
            return model.snapshot(n,n,tf)
        self.assertEqual(snap()['status'],'waiting_for_joints')
        model.joints(100,100,10000,0,5,[0.]*29)
        model.accept_pose(120,125,2,pose)
        model.joints(150,150,10050,0,5,[.1]*29)
        self.assertEqual(snap()['frame'],'pelvis')
        data=snap(tf=self.mount)
        self.assertEqual((data['status'],data['session'],data['joint_tick']),('ok','2',10000))
        self.assertEqual(data['joint_ns'],'100')
        self.assertFalse(snap(501,self.mount)['fresh'])
        model.joints(502,502,10400,0,5,[0.]*29)
        self.assertEqual(snap(520,self.mount)['status'],'stale_pose')
        model.accept_pose(611,611,3,pose)
        self.assertEqual(snap(612,self.mount)['status'],'waiting_for_joints')
        self.assertFalse(model.snapshot(612,612,self.mount,True)['links'])
        model.joints(612,612,10500,1,5,[0.]*29)
        self.assertEqual(snap(612,self.mount)['status'],'unsupported_joint_mode')
        self.assertEqual(snap(612,self.mount)['joints_rad'],{})

    def test_scan_delivered_after_live_joint_deadline(self):
        state=BodyState(self.model,350,350,100,pose_history_ns=650,hold_ns=1000)
        for t in range(800,1601,2):
            state.joints(t,t,t,0,5,[t/2000.]*29)
        state.accept_pose(1200,1600,7,np.eye(4))
        row=state.snapshot(1601,1601,self.mount)
        self.assertEqual((row['status'],row['joint_ns'],row['pose_ns']),('ok','1200','1200'))
        self.assertAlmostEqual(row['joints_rad'][self.model.names[0]],.6)
        self.assertEqual(state.snapshot(1851,1851,self.mount)['status'],'stale_pose')
        state.joints(2010,2010,2010,0,5,[0.]*29)
        state.accept_pose(1630,1650,7,np.eye(4))
        self.assertEqual(state.snapshot(2010,2010,self.mount)['status'],'stale_pose')
        self.assertEqual(state.snapshot(2500,2500,self.mount)['status'],'held_joints')
        self.assertEqual(state.snapshot(3011,3011,self.mount)['status'],'stale_joints')

    def test_held_joints_follow_current_base_and_recover_from_dropout(self):
        # These time units are intentionally scaled down to test the exact cutoff.
        state=BodyState(self.model,350,350,100,hold_ns=10000)
        state.joints(100,100,5,0,1,[.2]*29)
        state.accept_pose(100,100,7,np.eye(4))
        initial=state.snapshot(100,100,self.mount)
        translated=transform([.35,0,0],[0,0,0,1])
        state.accept_pose(10099,10099,7,translated)
        held=state.snapshot(10100,10100,self.mount)
        self.assertEqual((held['status'],held['fresh'],held['joint_ns'],held['pose_ns']),
                         ('held_joints',False,'100','10099'))
        self.assertEqual(held['joints_rad'],initial['joints_rad'])
        hand=lambda body: next(l['xyz'] for l in body['links'] if l['name']=='R_hand_base_link')
        np.testing.assert_allclose(np.subtract(hand(held),hand(initial)),[.35,0,0],atol=1e-6)
        self.assertFalse(state.snapshot(10101,10101,self.mount)['links'])
        state.joints(10102,10102,6,0,1,[.4]*29)
        new=state.snapshot(10102,10102,self.mount)
        self.assertTrue(new['fresh'])
        self.assertEqual(new['joint_ns'],'10102')
        self.assertNotEqual(held['joints_rad'],new['joints_rad'])
        self.assertFalse(state.snapshot(10103,10103,self.mount,True)['links'])
        self.assertFalse(state.snapshot(10104,10104,self.mount)['links'])
        state.joints(10200,10200,7,0,1,[.1]*29)
        self.assertEqual(state.snapshot(10199,10201,self.mount)['status'],'joint_clock_reset')
        self.assertFalse(state.snapshot(10202,10202,self.mount)['links'])

    def test_new_pose_publication_and_delayed_lio_pair(self):
        pending=BodyState(self.model,350,350,100,pose_history_ns=650,hold_ns=10000)
        pending.joints(100,100,1,0,5,[.1]*29)
        unbound_epoch=pending.epoch
        pending.accept_pose(2500,2500,7,np.eye(4))
        self.assertFalse(pending.snapshot(2500,2500,self.mount)['links'])
        self.assertNotEqual(unbound_epoch,pending.epoch)
        state=BodyState(self.model,350,350,100)
        for t in range(800,1251,25):
            state.joints(t,t,t,0,5,[0.]*29)
        # A valid health-paired pose arrives late but has a measured joint sample.
        self.assertTrue(state.accept_pose(1000,1260,7,np.eye(4)))
        immediate=state.snapshot(1260,1260,self.mount)
        self.assertEqual(immediate['status'],'ok')
        self.assertEqual(immediate['joint_ns'],'1000')
        self.assertEqual(state.snapshot(1360,1360,self.mount)['status'],'stale_pose')
        self.assertFalse(state.accept_pose(1000,1361,7,np.eye(4)))
        self.assertFalse(state.accept_pose(900,1362,7,np.eye(4)))
        self.assertTrue(state.accept_pose(1200,1460,7,np.eye(4)))
        self.assertTrue(state.accept_pose(1000,1461,8,np.eye(4)))
        self.assertFalse(state.accept_pose(0,1462,8,np.eye(4)))
        self.assertIsNone(state.pose)

if __name__=='__main__':
    unittest.main()
