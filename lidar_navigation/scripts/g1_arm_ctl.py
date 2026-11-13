#!/usr/bin/env python3
"""Operator access to the arm outlet: show its state or hand the arms back.

Talks to the outlet's local socket only (JSON datagrams); it creates no DDS or
ROS participant. ``release`` is the operator's way to give the arms back to the
official controller whatever a model session left behind.
"""
import argparse
import json
import socket
import sys
import time

DEFAULT_SOCKET = '/tmp/g1_arm_outlet.sock'


def call(path, request, timeout_s=1.0):
    """One request to the outlet; None when no outlet is listening."""
    message = dict(request, v=1, seq=int(time.time() * 1000) % 1000000000)
    client = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    try:
        client.bind('')  # abstract autobound address for the reply
        try:
            client.connect(path)
            client.send(json.dumps(message, separators=(',', ':')).encode('utf-8'))
        except OSError:
            return None
        client.settimeout(timeout_s)
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            try:
                reply = json.loads(client.recv(65536).decode('utf-8'))
            except (OSError, ValueError):
                return {'ok': False, 'error': 'arm_outlet_timeout'}
            if isinstance(reply, dict) and reply.get('seq') == message['seq']:
                return reply
        return {'ok': False, 'error': 'arm_outlet_timeout'}
    finally:
        client.close()


def release(path, wait_s=3.0):
    """Ask for the arms back and wait until the outlet reports them released."""
    reply = call(path, {'op': 'release', 'owner': 'operator', 'reason': 'operator_release', 'force': True})
    if reply is None:
        return None
    deadline = time.monotonic() + wait_s
    while time.monotonic() < deadline:
        state = call(path, {'op': 'status'})
        if state is None:
            return {'ok': False, 'error': 'arm_outlet_lost'}
        if isinstance(state.get('arm'), dict) and state['arm'].get('state') == 'released':
            return {'ok': True, 'arm': state['arm']}
        time.sleep(0.05)
    return {'ok': False, 'error': 'arm_release_not_confirmed', 'arm': (call(path, {'op': 'status'}) or {}).get('arm')}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=('status', 'release'))
    parser.add_argument('--socket', default=DEFAULT_SOCKET)
    args = parser.parse_args(argv)
    reply = call(args.socket, {'op': 'status'}) if args.action == 'status' else release(args.socket)
    if reply is None:
        print('手臂出口没有运行：' + args.socket, file=sys.stderr)
        return 3
    print(json.dumps(reply.get('arm', reply), ensure_ascii=False, indent=1))
    return 0 if reply.get('ok') else 1


if __name__ == '__main__':
    raise SystemExit(main())
