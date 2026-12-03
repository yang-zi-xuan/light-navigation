"""Verify installed production parameters and the explicit dense profile on an isolated ROS domain."""
from array import array
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import sys
import tempfile

import yaml

import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField

from g1_spatial_memory.srv import GetScene, GetSceneChunk
from probe_session import Probe, require, set_stamp


def check(node, name, exe, config):
    native_mode = name == 'native'
    use_support = name == 'dense_filtered'
    probe = Probe(node, sole_z=-.5)
    native = node.create_publisher(PointCloud2, '/cloud_accumulated', qos_profile_sensor_data)
    scene_cli = node.create_client(GetScene, '/spatial_memory/get_scene')
    chunk_cli = node.create_client(GetSceneChunk, '/spatial_memory/get_scene_chunk')
    # Foxy's node-scoped YAML takes precedence over wildcard CLI parameter overrides.
    # Exercise the installed dense input verbatim, then change only the option under test.
    dense_config = tempfile.NamedTemporaryFile(mode='w', suffix='.yaml')
    source = 'lio_accumulated_centroid' if native_mode else 'lio_registered_return'
    proc = None
    try:
        profile = yaml.safe_load(config.read_text())
        params = profile['spatial_memory']['ros__parameters']
        require(params['cloud_topic'] == '/cloud_registered' and params['lio_surface_support_enabled'] is False,
                'installed high-density profile changed')
        require((params['capacity'],params['bucket_limit'],params['radius_m'],params['height_m']) ==
                (8388608,20,4.0,1.8), 'installed cylinder/pool profile changed')
        if native_mode:
            params['cloud_topic'] = '/cloud_accumulated'
        if use_support:
            params['lio_surface_support_enabled'] = True
        if name != 'dense':
            yaml.safe_dump(profile, dense_config)
            dense_config.flush()
        path = str(config) if name == 'dense' else dense_config.name
        proc = subprocess.Popen([str(exe), '--ros-args', '--params-file', path])
        probe.wait(lambda: scene_cli.service_is_ready() or proc.poll() is not None,
                   'process launch did not register scene service', 10.)
        require(proc.poll() is None, 'geometry node failed to start')
        subscriptions = [probe.odom, probe.info, probe.cloud]
        if native_mode or use_support:
            subscriptions.append(native)
        probe.wait(lambda: all(q.get_subscription_count() for q in subscriptions), 'missing subscriptions', 12.)
        if name == 'dense':
            require(native.get_subscription_count() == 0, 'default should not subscribe to auxiliary centroids')
        require(scene_cli.wait_for_service(timeout_sec=3.) and chunk_cli.wait_for_service(timeout_sec=3.),
                'missing scene services')
        topic = '/cloud_accumulated' if native_mode else '/cloud_registered'
        primary, other = (native, probe.cloud) if native_mode else (probe.cloud, native)
        # The publisher-side match can precede reciprocal Fast DDS discovery on the
        # subscriber. Wait for a status sample from this specific input profile.
        probe.wait(lambda: any(d.get('source_kind') == source for d in probe.diags),
                   'missing startup diagnostics for '+source, 8.)
        t0 = node.get_clock().now().nanoseconds - 150000000
        t1 = t0 + 100000000
        def first_pose_ready():
            if probe.region().pose_ns == t0:
                return True
            probe.pair(t0)
            return False
        probe.wait(first_pose_ready, 'missing first confirmed pose for '+source)
        probe.point(t0, (3., 3., 3.), other)
        probe.spin(.04)
        require(not probe.region().points, 'secondary source inserted geometry')
        if native_mode:
            probe.pair(t1)
            probe.wait(lambda: probe.region().pose_ns == t1, 'next pose not accepted')
        probe.point(t0, (1., 2., .5), primary)
        probe.wait(lambda: len(probe.region().points) == 1, 'first point missing')
        region = probe.region()
        require(region.pose_ns == (t1 if native_mode else t0), 'map pose rewound')
        first = region.points[0]
        require(first.first_ns == first.last_direct_ns == t0, 'source stamp changed')
        q = probe.locate((region.session, first.id))
        pos = q.point.position
        require((pos.x, pos.y, pos.z) == (1., 2., .5), 'output position changed')
        basis = 'historical_only' if native_mode else 'measured'
        require(q.point.position_basis == basis, 'incorrect direct observation claim')
        scene = probe.call(scene_cli, GetScene.Request())
        chunk = probe.call(chunk_cli, GetSceneChunk.Request())
        for reply in (region, q, scene, chunk):
            require(reply.source_kind == source and reply.cloud_topic == topic, 'provenance mismatch')
        require(scene.cloud_ns == t0 and list(chunk.xyz) == [1., 2., .5], 'chunk or native source stamp incorrect')
        probe.point(t0, (2., 2., 2.), primary)
        t2 = max(t1 + 100000000, node.get_clock().now().nanoseconds)
        probe.point(t2-1, (4., 4., 4.), primary)
        probe.pair(t2)
        probe.point(t2, (1.5, 2., .5), primary)
        probe.wait(lambda: len(probe.region().points) == 2, 'next batch failed')
        latest = max(probe.region().points, key=lambda row: row.first_ns)
        require(latest.first_ns == t2 and latest.position_basis == ('lio_batch_centroid' if native_mode else 'measured'),
                'missing current source basis')
        t3 = t2 + 100000000
        probe.pair(t3, valid=False)
        probe.point(t3, (3., 3., 3.), primary)
        probe.wait(lambda: not probe.region().fresh, 'invalid tracking accepted')
        require(len(probe.region().points) == 2, 'invalid tracking inserted geometry')
        probe.wait(lambda: any(d.get('source_kind') == source and d.get('cloud_topic') == topic
                               and int(d.get('paired_frames',0)) == 2 for d in probe.diags), 'missing source diagnostics')
        diag = probe.diags[-1]
        require(diag['lio_surface_support_enabled'] == ('1' if use_support else '0'), 'wrong surface support profile')
        if native_mode:
            require(int(diag['lagged_native_frames']) == 1, 'late batch not accounted')
        full_scan = None
        if name == 'dense':
            # Endpoints occupy distinct 2 cm cells. 131072 XYZ float32 points
            # fill the whole permitted 1.5 MiB payload with no row padding.
            n = 131072
            points = array('f')
            for k in range(n):
                points.extend(((k % 64)*.02-1.5, (k//64 % 64)*.02-.8, (k//4096)*.02-.5))
            cloud = PointCloud2()
            t4 = max(t3+100000000,node.get_clock().now().nanoseconds)
            set_stamp(cloud,t4)
            cloud.width,cloud.height=n,1
            cloud.fields=[PointField(name=axis,offset=4*i,datatype=PointField.FLOAT32,count=1)
                          for i,axis in enumerate('xyz')]
            cloud.point_step,cloud.row_step=12,12*n
            cloud.data=array('B',points.tobytes())
            probe.pair(t4)
            probe.wait(lambda: probe.region().pose_ns == t4, 'missing recovered pose')
            observed = []
            tap = node.create_subscription(PointCloud2,topic,lambda msg: observed.append(len(msg.data)),qos_profile_sensor_data)
            for attempt in range(6):
                primary.publish(cloud)
                probe.spin(.30)
                if probe.region().stored_points == n+2:
                    break
            require(probe.region().stored_points == n+2, 'full frame not delivered/accepted; independent probe bytes '+str(observed))
            row=probe.region()
            require(row.input_budget_skipped == 0, 'registered input was decimated')
            # One extra float32 triple exceeds the verified layout bound.
            t5=max(t4+100000000,node.get_clock().now().nanoseconds)
            set_stamp(cloud,t5);cloud.width+=1;cloud.row_step+=12;cloud.data.extend(array('B',struct.pack('<3f',2.9,0.,0.)))
            probe.wait(lambda: any(int(v.get('frame_ns','0')) == t4 for v in probe.diags),
                       'missing diagnostics for accepted full packet')
            bad_before=int(probe.diags[-1]['bad_input'])
            probe.pair(t5)
            probe.wait(lambda: probe.region().pose_ns == t5,'missing next pose')
            # Wait for the memory node's explicit layout-rejection counter. Missing
            # best-effort fragments alone must never pass this negative check.
            for attempt in range(10):
                primary.publish(cloud)
                probe.spin(.30)
                if int(probe.diags[-1]['bad_input'])>bad_before:
                    break
            bad_after=int(probe.diags[-1]['bad_input'])
            require(bad_after>bad_before and probe.region().stored_points==n+2,
                    'no source-confirmed oversized input rejection')
            node.destroy_subscription(tap)
            full_scan=dict(input_points=n,retained_after_scan=row.stored_points,input_budget_skipped=0,
                           payload_bytes=12*n,oversize_points_rejected=n+1,
                           bad_input_before_oversize=bad_before,bad_input_after_oversize=bad_after)
        return dict(profile=name,full_scan=full_scan,topic=topic, source_kind=source, initial_observation_ns=t0,
                    initial_query_pose_ns=region.pose_ns, initial_basis=basis,
                    current_basis=latest.position_basis, retained_points=2, passed=True)
    except Exception:
        print('last diagnostics in failing profile:', source, probe.diags[-1:], flush=True)
        raise
    finally:
        try:
            if proc is not None and proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=10)
        finally:
            dense_config.close()


def main():
    require(os.getenv('ROS_DOMAIN_ID') == '183' and os.getenv('ROS_LOCALHOST_ONLY') == '1' and
            os.getenv('RMW_IMPLEMENTATION') == 'rmw_fastrtps_cpp', 'requires isolated loopback Fast RTPS domain 183')
    prefix = Path(get_package_prefix('g1_spatial_memory'))
    config = prefix / 'share/g1_spatial_memory/config/memory.yaml'
    exe = prefix / 'lib/g1_spatial_memory/spatial_memory_node'
    dest = Path(sys.argv[1])
    if len(sys.argv) == 3:
        rclpy.init()
        node = rclpy.create_node('spatial_input_fixture_'+sys.argv[2])
        try:
            row = check(node, sys.argv[2], exe, config)
            dest.write_text(json.dumps(row, indent=2)+'\n', encoding='utf8')
        finally:
            node.destroy_node()
            rclpy.shutdown()
        return
    result = dict(domain=183, config=str(config), profiles=[])
    for name in ('dense','native','dense_filtered'):
        part = dest.with_name(dest.stem+'-'+name+'.json')
        env=os.environ.copy()
        env.setdefault('FASTRTPS_DEFAULT_PROFILES_FILE',
                       str(Path(__file__).resolve().with_name('fastdds_test_loopback.xml')))
        subprocess.run([sys.executable, __file__, str(part), name], env=env, check=True)
        result['profiles'].append(json.loads(part.read_text()))
    dest.write_text(json.dumps(result, indent=2)+'\n', encoding='utf8')
    print(json.dumps(result))


if __name__ == '__main__':
    main()

