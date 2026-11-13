"""Operator arm command against a fake outlet socket; no DDS, no robot."""
import importlib.util
import json
from pathlib import Path
import socket
import tempfile
import threading
import unittest

spec = importlib.util.spec_from_file_location('g1_arm_ctl', Path(__file__).with_name('g1_arm_ctl.py'))
ctl = importlib.util.module_from_spec(spec)
spec.loader.exec_module(ctl)


class FakeOutlet:
    """Answers like the arm outlet; a release takes `ticks` status queries to finish."""

    def __init__(self, directory, state='holding', ticks=2, answer=True):
        self.path = str(Path(directory) / 'arm.sock')
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.server.bind(self.path)
        self.server.settimeout(0.05)
        self.state, self.ticks, self.answer = state, ticks, answer
        self.requests = []
        self.running = True
        self.thread = threading.Thread(target=self.serve, daemon=True)
        self.thread.start()

    def serve(self):
        while self.running:
            try:
                data, peer = self.server.recvfrom(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            request = json.loads(data.decode('utf-8'))
            self.requests.append(request)
            if not self.answer:
                continue
            if request['op'] == 'release' and self.state != 'released':
                self.state = 'releasing'
            elif request['op'] == 'status' and self.state == 'releasing':
                self.ticks -= 1
                if self.ticks <= 0:
                    self.state = 'released'
            reply = {'v': 1, 'seq': request['seq'], 'op': request['op'], 'ok': True, 'accepted': True,
                     'arm': {'state': self.state, 'engaged': self.state in ('holding', 'moving'), 'weight': 0.0}}
            self.server.sendto(json.dumps(reply).encode('utf-8'), peer)

    def close(self):
        self.running = False
        self.thread.join(timeout=1)
        self.server.close()


class ArmCtlTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory(prefix='arm_ctl_test_')
        self.addCleanup(self.temporary.cleanup)

    def outlet(self, **arguments):
        outlet = FakeOutlet(self.temporary.name, **arguments)
        self.addCleanup(outlet.close)
        return outlet

    def test_no_outlet_is_reported_with_its_own_exit_code(self):
        path = str(Path(self.temporary.name) / 'absent.sock')
        self.assertIsNone(ctl.call(path, {'op': 'status'}))
        self.assertIsNone(ctl.release(path))
        self.assertEqual(ctl.main(['status', '--socket', path]), 3)
        self.assertEqual(ctl.main(['release', '--socket', path]), 3)

    def test_status_shows_the_outlets_arm_state(self):
        outlet = self.outlet(state='holding')
        reply = ctl.call(outlet.path, {'op': 'status'})
        self.assertEqual(reply['arm']['state'], 'holding')
        self.assertEqual((outlet.requests[0]['v'], outlet.requests[0]['op']), (1, 'status'))
        self.assertEqual(ctl.main(['status', '--socket', outlet.path]), 0)

    def test_release_is_forced_as_the_operator_and_waits_for_the_arms_to_be_back(self):
        outlet = self.outlet(state='moving', ticks=3)
        result = ctl.release(outlet.path)
        self.assertTrue(result['ok'], result)
        self.assertEqual(result['arm']['state'], 'released')
        first = outlet.requests[0]
        self.assertEqual((first['op'], first['owner'], first['force']), ('release', 'operator', True))
        self.assertGreaterEqual(sum(request['op'] == 'status' for request in outlet.requests), 3)

    def test_release_that_is_not_confirmed_fails(self):
        outlet = self.outlet(state='moving', ticks=10 ** 6)
        result = ctl.release(outlet.path, wait_s=0.3)
        self.assertFalse(result['ok'])
        self.assertEqual(result['error'], 'arm_release_not_confirmed')
        self.assertEqual(result['arm']['state'], 'releasing')

    def test_a_silent_outlet_times_out(self):
        outlet = self.outlet(answer=False)
        self.assertEqual(ctl.call(outlet.path, {'op': 'status'}, timeout_s=0.2)['error'], 'arm_outlet_timeout')


if __name__ == '__main__':
    unittest.main()
