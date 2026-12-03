"""Cross-check actual MCP wrist queries against a separately subscribed same-stamp body."""
import argparse
from collections import Counter, deque
import hashlib
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from probe_live import StdioClient


def vector(position):
    return np.array([position[k] for k in 'xyz'])


def check_point(world, wrist, body, link):
    # Independent forward transform. The MCP uses the inverse rotation matrix.
    xyzw = np.asarray(link['quat_xyzw'])
    q = xyzw / np.linalg.norm(xyzw)
    relative = vector(wrist['point']['position'])
    in_map = (np.asarray(link['xyz']) + relative +
              2 * np.cross(q[:3], np.cross(q[:3], relative) + q[3] * relative))
    error = float(np.linalg.norm(in_map - vector(world['point']['position'])))
    transform = wrist['body_transform']
    stamps = [int(wrist['pose_ns']), int(transform['pose_ns']), int(transform['joint_ns'])]
    assert max(stamps)-min(stamps) <= 100_000_000
    assert transform['joint_age_ms'] <= 350 and wrist['fresh'] and wrist['map_fresh']
    assert wrist['map_frame'] == world['frame'] == body['frame']
    assert wrist['session'] == world['session'] == body['session']
    assert wrist['point']['id'] == world['point']['id']
    assert wrist['point']['first_ns'] == world['point']['first_ns']
    assert int(wrist['point']['last_direct_ns']) >= int(wrist['point']['first_ns'])
    assert error < 1e-6, error
    return error


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    exe = Path(get_package_prefix('g1_spatial_memory'))/'lib/g1_spatial_memory/spatial_memory_mcp'
    observed = deque(maxlen=100)
    rclpy.init()
    node = rclpy.create_node('wrist_locate_crosscheck')
    node.create_subscription(String, '/spatial_memory/body',
                             lambda msg: observed.append(json.loads(msg.data)), qos_profile_sensor_data)
    client = StdioClient(exe)
    traces, samples, negatives = Counter(), [], {}
    data = dict(method='Wired G1-15 live stdio MCP; independent body-topic forward transform.',
                binary_sha256=hashlib.sha256(exe.read_bytes()).hexdigest(), samples=samples,
                negative=negatives, attempts=traces, passed=False)
    try:
        scene = client.tool('get_scene_overview', limit=1)[0]
        assert scene['status'] == 'ok' and scene['fresh'] and scene['base'], scene
        request = dict(center=scene['base']['position'], half_extent=[4.,4.,4.], limit=12)
        region = client.tool('get_region', **request)[0]
        assert region['status'] == 'ok' and region['fresh'] and len(region['points']) >= 3
        data['region'] = dict(request=request, session=region['session'], revision=region['revision'],
                              frame=region['frame'], points=region['points'])
        points = region['points']
        frames = ['right_wrist_yaw_link', 'left_wrist_yaw_link']
        end = time.monotonic()+60
        while len(samples) < 6 and time.monotonic() < end:
            index = len(samples)
            point, link_name = points[index % 3], frames[index % 2]
            query = dict(id=point['id'], session=region['session'])
            world = client.tool('locate', **query)[0]
            assert world['status'] == 'ok' and world['point']['id'] == point['id'], world
            target = dict(query, frame='body/'+link_name)
            if index >= 3:
                target['expected_revision'] = world['revision']
            wrist = client.tool('locate', **target)[0]
            mode = 'pinned' if index >= 3 else 'latest'
            traces[mode+'/'+wrist['status']] += 1
            if wrist['status'] != 'ok':
                assert wrist['point'] is None and not wrist['fresh'], wrist
                assert wrist['status'] in ('body_time_unaligned','snapshot_expired','stale_joint_sample',
                                            'body_unavailable','stale_body','stale_map_pose'), wrist
                time.sleep(.033)
                continue
            tr = wrist['body_transform']
            if index >= 3:
                assert wrist['revision'] == target['expected_revision'] and tr['pose_ns'] == wrist['pose_ns']
            key = (wrist['session'],tr['pose_ns'],tr['joint_ns'])
            match = None
            deadline = time.monotonic()+.25
            while match is None and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.01)
                match = next((b for b in reversed(observed) if
                              (b['session'],b['pose_ns'],b['joint_ns']) == key), None)
            if match is None:
                traces['separate_subscriber_missing_packet'] += 1
                continue
            link = next(l for l in match['links'] if l['name'] == link_name)
            error = check_point(world, wrist, match, link)
            samples.append(dict(query=target, map_locate=world, body_locate=wrist, body_topic_link=link,
                                body_topic_pose_ns=match['pose_ns'], body_topic_joint_ns=match['joint_ns'],
                                map_roundtrip_error_m=error))
        assert len(samples)==6, traces
        query = dict(id=points[0]['id'], session=region['session'], frame='body/'+frames[0])
        invalid = [ ('expired_revision',dict(query,expected_revision='1'),'snapshot_expired'),
                    ('wrong_session',dict(query,session=str(int(query['session'])+1)),'session_mismatch'),
                    ('unknown_link',dict(query,frame='body/missing_probe_link'),'link_unavailable') ]
        for label, test, expected in invalid:
            deadline = time.monotonic()+25
            negative_counts = Counter()
            while time.monotonic() < deadline:
                response = client.tool('locate', **test)[0]
                negative_counts[response['status']] += 1
                if response['status'] == expected:
                    break
                assert response['point'] is None and response['status'] in ('body_time_unaligned','stale_joint_sample'), response
                time.sleep(.067)
            negatives[label] = dict(query=test,result=response,attempts=negative_counts)
            assert response['status'] == expected and response['point'] is None and not response['fresh'], negatives[label]
        data['passed'] = True
    finally:
        client.close()
        node.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(data,indent=2)+'\n')
    print(json.dumps(dict(passed=data['passed'], probes=len(samples), attempts=traces,
                          max_error_m=max(s['map_roundtrip_error_m'] for s in samples))))


if __name__ == '__main__':
    main()
