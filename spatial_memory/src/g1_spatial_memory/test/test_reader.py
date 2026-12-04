"""Body model and MCP regressions. With a sourced ROS workspace also run real Foxy timeout recovery.

For the middleware test set ROS_LOCALHOST_ONLY=1 and a separate nonzero ROS_DOMAIN_ID.
Without ROS, only the pure Python tests and the mocked transport exercise run.
"""
import io
from array import array
import json
import math
import os
from pathlib import Path
import sys
import struct
import threading
import types
import unittest
from unittest.mock import Mock, patch

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    HAVE_ROS = True
except ModuleNotFoundError:
    HAVE_ROS = False
    # Provide only type names required at import. These tests never create a synthetic ROS node.
    for name, names in (
            ('rclpy', []), ('rclpy.node', ['Node']), ('rclpy.qos', ['qos_profile_sensor_data']),
            ('std_msgs.msg', ['String']),
            ('g1_spatial_memory.srv', ['GetRegion', 'GetHistory', 'GetScene', 'GetSceneChunk', 'GetSceneDelta', 'Locate']),
            ('sensor_msgs.msg', ['Image'])):
        module = types.ModuleType(name)
        for item in names:
            setattr(module, item, type(item, (), {'Request': type('Request', (), {})}))
        sys.modules[name] = module

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
import spatial_memory_mcp as mcp
from spatial_scene_bridge import Bridge
from scene_data import BodyCache, scene_payload

NS = types.SimpleNamespace
class ReaderTests(unittest.TestCase):
    def setUp(self):
        self.reader = object.__new__(mcp.Reader)
        self.reader.body = BodyCache()
        self.reader.lock = threading.Lock()

    def test_scene_advertises_gravity_window_and_missing_foot(self):
        pos=NS(x=0.,y=0.,z=0.,w=1.)
        scene=NS(status='ok',frame='map',session=1,revision=4,pose_ns=30,cloud_ns=30,
                 xyz=[0.,0.,1.],base=NS(position=pos,orientation=pos),stored_points=1,
                 point_pool_limit=8388608,horizontal_radius_m=4.,height_m=1.8,
                 bucket_cap=20,truncated=False,fresh=True,sole_available=True,
                 sole_z_m=-.93,sole_pose_ns=30)
        current=scene_payload(scene)
        self.assertNotIn('delta_head',current)
        self.assertEqual((current['point_pool_limit'],current['horizontal_radius_m'],current['height_m'],
                          current['sole_z_m'],current['sole_pose_ns']), (8388608,4.,1.8,-.93,'30'))
        scene.sole_available=scene.fresh=False
        scene.status='waiting_for_measured_sole'
        waiting=scene_payload(scene)
        self.assertFalse(waiting['fresh'])
        self.assertNotIn('sole_z_m',waiting)
        self.assertNotIn('sole_pose_ns',waiting)
        self.assertEqual(waiting['points'],[[0.,0.,1.]])
        scene.allocated_slots=65536
        scene.chunk_revisions=[18446744073709551615]
        scene.chunk_removal_revisions=[123]
        scene.delta_head=18446744073709551614
        directory=scene_payload(scene)
        self.assertEqual(directory['chunk_revisions'],['18446744073709551615'])
        self.assertEqual(directory['chunk_removal_revisions'],['123'])
        self.assertEqual(directory['allocated_slots'],65536)
        self.assertEqual(directory['delta_head'],'18446744073709551614')

    def test_optional_fit_is_mcp_only(self):
        samples = [dict(position=dict(x=i*.03,y=j*.03,z=.4)) for i in range(5) for j in range(5)]
        self.reader.call_ros = Mock(side_effect=lambda n, a: dict(status='ok',frame='map',points=samples))
        base = dict(center=[0,0,0],half_extent=[1,1,1])
        for flag in (True, False):
            reply = self.reader.call('get_region', dict(base, fit_plane=flag))
            body = json.loads(reply['content'][0]['text'])
            self.reader.call_ros.assert_called_with('get_region', base)
            self.assertEqual('plane_fit' in body, flag)
            if flag:
                self.assertEqual(body['plane_fit']['status'], 'ok')

    def test_surface_layers_returns_original_ids_and_bounds_output(self):
        import numpy as np
        rng=np.random.default_rng(32)
        xy=rng.uniform(-.08,.08,(3600,2))
        points=[dict(id=str(i+1),position=dict(x=float(x),y=float(y),z=.42+float(rng.normal(0,.003))),
                     last_evidence='hit',visibility='unknown',last_direct_ns=str(1230000000000+(i//150)*100000000))
                for i,(x,y) in enumerate(xy)]
        self.reader.call_ros=Mock(return_value=dict(status='ok',frame='map',truncated=False,points=points))
        request=dict(center=[0,0,.42],half_extent=[.1,.1,.06],limit=7,surface_layers=True)
        result=json.loads(self.reader.call('get_region',request)['content'][0]['text'])
        self.assertEqual(self.reader.call_ros.call_args[0][1]['limit'],4096)
        self.assertEqual(result['points'],points[:7])
        self.assertTrue(result['truncated'])
        subset=result['surface_layers']
        self.assertEqual(subset['status'],'ok')
        self.assertEqual(len(subset['representatives']),7)
        for p in subset['representatives']:
            self.assertEqual(p,points[int(p['id'])-1])

    def test_bridge_preserves_slot_order_width_and_tombstone(self):
        node = Mock()
        scene = NS(status='ok', session=4, revision=19, stored_points=100, allocated_slots=130010,
                   chunk=1, chunk_revision=18, delta_head=300, xyz=array('f', [2, 3, 4, 5, 6, 7]),
                   slot_offsets=array('H', [0, 64473]))
        node.read_binary_service.return_value = scene
        headers, payload = Bridge.point_bytes(node, 1, indexed=True)
        request = node.read_binary_service.call_args[0][1]
        self.assertTrue(request.include_slot_offsets)
        self.assertEqual(headers['Delta-Head'], 300)
        self.assertEqual(payload, struct.pack('<6f2H', 2, 3, 4, 5, 6, 7, 0, 64473))
        self.assertEqual(Bridge.point_bytes(node, 1)[1], payload[:24])
        scene.slots = array('I', [65536, 0x80000000 | 130009])
        scene.xyz = array('f', [2, 3, 4, 0, 0, 0])
        scene.next = scene.head = 300
        headers, payload = Bridge.delta_bytes(node, 4, 297)
        request = node.read_binary_service.call_args[0][1]
        self.assertEqual((request.session, request.after, request.limit), (4, 297, 32768))
        self.assertEqual(headers['Delta-Status'], 'ok')
        self.assertEqual(payload, struct.pack('<2I6f', 65536, 0x80000000 | 130009, 2, 3, 4, 0, 0, 0))
        scene.xyz.pop()
        self.assertIsNone(Bridge.delta_bytes(node, 4, 297))
        scene.xyz = array('f')
        scene.slots = array('I')
        for status in ('history_gap', 'session_changed'):
            scene.status = status
            headers, payload = Bridge.delta_bytes(node, 4, 0)
            self.assertEqual((headers['Delta-Status'], payload), (status, b''))

    def test_body_alignment_and_no_camera(self):
        self.assertNotIn('get_phone_evidence',mcp.SCHEMAS)
        self.reader.body.update(NS(data=json.dumps(dict(schema_version=1,status='ok',session='4',fresh=True,
            pose_ns='1200000000',frame='map',links=[dict(name='wrist',xyz=[.1,.2,.3])],joints_rad={'j':1}))))
        row=json.loads(self.reader.call('get_body_model',{'link':'wrist'})['content'][0]['text'])
        self.assertEqual(row['link']['xyz'],[.1,.2,.3])
        self.assertNotIn('joints_rad',row)
        self.assertTrue(self.reader.body.view(dict(frame='map',fresh=True,session='4',pose_ns='1200000000'))['overlay_allowed'])
        self.assertFalse(self.reader.body.view(dict(frame='map',fresh=True,session='7',pose_ns='1200000000'))['overlay_allowed'])
        self.assertFalse(self.reader.body.view(dict(frame='map',fresh=True,session='4',pose_ns='1800000000'))['overlay_allowed'])

    def test_invalid_protocol(self):
        out = io.StringIO()
        src = io.BytesIO(b'{"jsonrpc":"2.0","method":"ping","id":NaN}\n'
                         b'{"jsonrpc":"2.0","method":"ping","id":1}\n')
        mcp.serve(self.reader,src,out)
        failed, success = [json.loads(line) for line in out.getvalue().splitlines()]
        self.assertEqual(failed['error']['code'],-32600)
        self.assertEqual(success['id'],1)

    def test_cached_body_holds_then_expires_each_hand_geometry(self):
        clock=100.
        hand=dict(status='ok',fresh=True,geometry_available=True,age_ms=450.,positions_raw=[0]*6,
                  model_joints_rad={'L_index_proximal_joint':1.7})
        with patch('scene_data.time.monotonic',side_effect=[clock,clock+.1,clock+86_399.6]):
            self.reader.body.update(NS(data=json.dumps(dict(schema_version=1,status='ok',fresh=True,
                session='1',frame='map',pose_ns='2',hands={'left':hand},
                links=[dict(name='L_index_proximal',hand_side='left'),dict(name='L_hand_base_link')]))))
            result=self.reader.body.view()
            expired=self.reader.body.view()
        self.assertTrue(result['fresh'])
        self.assertTrue(result['hands']['left']['held'])
        self.assertFalse(result['hands']['left']['fresh'])
        self.assertEqual(result['hands']['left']['positions_raw'],[0]*6)
        self.assertEqual(len(result['links']),2)
        self.assertEqual(expired['hands']['left']['status'],'stale_feedback')
        self.assertEqual(expired['links'],[])  # A cached map pose also expired.

    def test_lost_map_pose_keeps_raw_measurements_without_map_links(self):
        cache = self.reader.body
        row=dict(schema_version=1,status='ok',fresh=True,session='7',frame='map',pose_ns='1000',
                 joint_ns='1000',joint_tick=17,joint_age_ms=2.,joints_rad={'j':.17},links=[dict(name='wrist')],
                 hands={'left':dict(fresh=True,held=False,age_ms=3.,positions_raw=[0]*6,geometry_available=True)})
        with patch('scene_data.time.monotonic',side_effect=[100.,100.+12*3600]):
            cache.update(NS(data=json.dumps(row)))
            held=cache.view()
        self.assertEqual((held['joint_tick'],held['joints_rad']), (17,{'j':.17}))
        self.assertTrue(held['held'])
        self.assertFalse(held['fresh'] or held['display_allowed'] or held['links'])
        self.assertTrue(held['hands']['left']['held'])
        self.assertEqual(held['hands']['left']['positions_raw'],[0]*6)
        self.assertFalse(held['hands']['left']['geometry_available'])

    def test_map_hold_tracks_source_age_session_and_recovery(self):
        cache = self.reader.body
        scene = dict(session='4', frame='map', pose_ns='5000000000', fresh=True)
        good = dict(scene, schema_version=1, status='ok', feedback_epoch='a', joint_age_ms=90.,
                    links=[dict(name='R_hand_base_link', xyz=[.4,-.2,1.])], joint_tick=12)
        gap = dict(good, status='stale_pose', frame='pelvis', session=None, links=[])
        with patch('scene_data.time.monotonic') as clock:
            clock.return_value=5.
            cache.update(NS(data=json.dumps(good)))
            self.assertTrue(cache.view(scene)['overlay_allowed'])
            clock.return_value=9.
            cache.update(NS(data=json.dumps(gap)))
            retained=cache.view(scene)
            self.assertEqual(retained['links'],good['links'])
            self.assertEqual(retained['joint_tick'],12)
            self.assertTrue(retained['held'] and retained['display_allowed'])
            self.assertFalse(retained['fresh'] or retained['overlay_allowed'])
            self.assertFalse(cache.view(dict(scene,session='5'))['display_allowed'])
            clock.return_value=15.01
            cache.update(NS(data=json.dumps(gap)))
            self.assertFalse(cache.view(scene)['display_allowed'])
            cache.update(NS(data=json.dumps(dict(good,joint_tick=13))))
            self.assertTrue(cache.view(scene)['overlay_allowed'])
            cache.update(NS(data=json.dumps(dict(gap,feedback_epoch='b'))))
            self.assertFalse(cache.view(scene)['display_allowed'])

    def test_locate_body_frames(self):
        stamp=2000000000
        arm=dict(schema_version=1,status='ok',session='4',fresh=True,frame='map',pose_ns=str(stamp),
                 joint_ns=str(stamp+10000000),joint_age_ms=18.,joint_tick=11,
                 links=[dict(name='wrist',xyz=[1,2,3],quat_xyzw=[0,0,.5**.5,.5**.5])])
        point=dict(id='9',position=dict(x=1.,y=3.,z=3.),last_direct_ns='1400000000',
                   position_basis='historical_only',visibility='occluded')
        row=dict(status='ok',frame='map',session='4',revision='55',pose_ns=str(stamp),fresh=True,point=point)
        self.reader.call_ros=Mock(return_value=row)

        def query(**updates):
            args=dict(frame='body/wrist',session='4',id='9')
            args.update(updates)
            return json.loads(self.reader.call('locate',args)['content'][0]['text'])

        def publish(**updates):
            self.reader.body=BodyCache()
            self.reader.body.update(NS(data=json.dumps(dict(arm,**updates))))

        publish()
        result=query(expected_revision='55')
        self.reader.call_ros.assert_called_with('locate',dict(frame='',session='4',id='9',expected_revision='55'))
        self.assertEqual(result['status'],'ok')
        self.assertEqual(result['frame'],'body/wrist')
        self.assertAlmostEqual(result['point']['position']['x'],1.)
        self.assertAlmostEqual(result['point']['position']['y'],0.)
        self.assertEqual(result['point']['last_direct_ns'],point['last_direct_ns'])
        self.assertEqual(result['point']['position_basis'],'historical_only')
        self.assertEqual(result['body_transform']['joint_ns'],str(stamp+10000000))
        finger=dict(arm['links'][0],hand_side='left',position_basis='uncalibrated_encoder_fk')
        feedback=dict(fresh=True,geometry_available=True,sample_ns=str(stamp),read_span_ms=24.,age_ms=90.,
                      source='dfq_fc03_1546',mapping='unitree_sim_uncalibrated')
        publish(links=[finger],hands={'left':feedback})
        self.assertEqual(query()['body_transform']['hand']['sample_ns'],str(stamp))
        publish(links=[finger],hands={'left':dict(feedback,sample_ns=str(stamp-120000000))})
        self.assertEqual(query()['status'],'hand_time_unaligned')
        for updates,status in [
                (dict(fresh=False),'stale_body'),(dict(session='6'),'body_session_mismatch'),
                (dict(frame='pelvis'),'body_frame_unaligned'),(dict(joint_age_ms=351.),'stale_joint_sample'),
                (dict(joint_ns=str(stamp+100000001)),'body_time_unaligned'),(dict(links=[]),'link_unavailable'),
                (dict(links=[dict(name='wrist',xyz=[0,0,0],quat_xyzw=[0,0,0,0])]),'invalid_link_transform')]:
            publish(**updates)
            answer=query()
            self.assertEqual(answer['status'],status)
            self.assertIsNone(answer['point'])
        publish(pose_ns=str(stamp-50000000))
        self.assertEqual(query()['status'],'ok')
        self.assertEqual(query(expected_revision='55')['status'],'body_time_unaligned')
        self.reader.call_ros.return_value=dict(row,status='snapshot_expired')
        self.assertIsNone(query(expected_revision='54')['point'])
        self.assertEqual(query(expected_revision='54')['status'],'snapshot_expired')
        self.reader.call_ros.return_value=row
        self.assertEqual(query(frame='g1_base_link'),row)
        self.reader.call_ros.assert_called_with('locate',dict(frame='g1_base_link',session='4',id='9'))

    def test_timeout_drops_pending_request(self):
        client = Mock()
        self.reader.services = {'get_history': NS(Request=NS)}
        self.reader.clients = {'get_history':client}
        future = client.call_async.return_value
        with patch.object(mcp.threading,'Event') as make_event:
            make_event.return_value.wait.return_value = False
            with self.assertRaisesRegex(ValueError,'service_timeout'):
                self.reader.call_ros('get_history',{})
        client.remove_pending_request.assert_called_once_with(future)
        future.cancel.assert_called_once_with()


@unittest.skipUnless(HAVE_ROS and os.getenv('ROS_LOCALHOST_ONLY')=='1' and
                     os.getenv('ROS_DOMAIN_ID','0')!='0', 'requires an isolated sourced ROS environment')
class MiddlewareTests(unittest.TestCase):
    def test_real_late_reply_then_success(self):
        import uuid
        from g1_spatial_memory.srv import GetHistory
        rclpy.init()
        client_node = rclpy.create_node('test_reader_timeout_client')
        server_node = rclpy.create_node('test_reader_timeout_server')
        service = '/test_timeout_' + uuid.uuid4().hex[:12]
        def respond(_, response):
            response.status = 'ok'
            response.point_available = False
            return response
        server_node.create_service(GetHistory, service, respond)
        client = client_node.create_client(GetHistory, service)
        reader = object.__new__(mcp.Reader)
        reader.services = {'get_history':GetHistory}
        reader.clients = {'get_history':client}
        executors = [SingleThreadedExecutor(), SingleThreadedExecutor()]
        workers = []
        try:
            for executor, node in zip(executors,(client_node,server_node)):
                executor.add_node(node)
            self.assertTrue(client.wait_for_service(timeout_sec=5))
            # The unspun server advertises the service but cannot answer the first call.
            for executor in executors:
                thread = threading.Thread(target=executor.spin,daemon=True)
                thread.start()
                workers.append(thread)
                if len(workers)==1:
                    with self.assertRaisesRegex(ValueError,'service_timeout'):
                        reader.call_ros('get_history',{})
                    self.assertFalse(client._pending_requests)  # inspect actual Foxy bookkeeping
            result = reader.call_ros('get_history',{})
            self.assertEqual(result['status'],'ok')
            self.assertIsNone(result['last_direct_ns'])
        finally:
            for executor in executors:
                executor.shutdown()
            for thread in workers:
                thread.join(2)
            client_node.destroy_node()
            server_node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
