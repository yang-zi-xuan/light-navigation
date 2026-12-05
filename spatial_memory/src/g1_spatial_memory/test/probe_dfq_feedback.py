"""Summarize the existing pelvis-frame hand feedback topic without opening serial ports."""
import argparse
from collections import Counter
import json
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--seconds', type=float, default=6.)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('spatial_dfq_readonly_probe')
    sides = ('left', 'right')
    body_states = Counter()
    hand_states = {side: Counter() for side in sides}
    last_sample = {}

    def body_sample(message):
        body = json.loads(message.data)
        body_states[body['status']] += 1
        if body.get('frame') != 'pelvis':
            return
        for side in sides:
            hand = body.get('hands', {}).get(side)
            if hand is None:
                continue
            hand_states[side][hand['status']] += 1
            if hand.get('sample_ns'):
                last_sample[side] = {field: hand.get(field) for field in (
                    'source', 'sample_ns', 'age_ms', 'positions_raw', 'geometry_available')}

    node.create_subscription(String, '/spatial_memory/body', body_sample, qos_profile_sensor_data)
    start = time.monotonic()
    try:
        while time.monotonic() - start < args.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(dict(seconds=time.monotonic() - start, body_status=body_states,
                          hand_status=hand_states, last_hand_sample=last_sample)))


if __name__ == '__main__':
    main()
