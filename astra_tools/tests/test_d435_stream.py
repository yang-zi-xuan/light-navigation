import json
import time
import unittest
import uuid
import numpy as np
try:
    import zmq
    HAVE_ZMQ = True
except ModuleNotFoundError:
    HAVE_ZMQ = False
if HAVE_ZMQ:
    from agent_harness.d435 import D435Subscriber
else:
    D435Subscriber = None

class D435StreamTests(unittest.TestCase):
    @unittest.skipUnless(HAVE_ZMQ, "pyzmq is installed in the Agent environment")
    def test_versioned_z16_frame_is_decoded_and_kept_fresh(self):
        context = zmq.Context.instance()
        endpoint = "inproc://vln-d435-test-" + uuid.uuid4().hex
        publisher = context.socket(zmq.PUB)
        publisher.setsockopt(zmq.LINGER, 0)
        publisher.bind(endpoint)
        subscriber = D435Subscriber(endpoint, 4, 2, grid_width=2, grid_height=1)
        try:
            time.sleep(0.15)  # PUB/SUB subscription handshake
            header = {"version": 1, "dtype": "uint16", "width": 4, "height": 2,
                      "frame_id": 123, "capture_time_ns": 456, "depth_scale": 0.001}
            values = np.array([[1000, 0, 2000, 3000], [4000, 5000, 6000, 0]], dtype=np.uint16)
            publisher.send_multipart([json.dumps(header).encode(), values.tobytes()])
            deadline = time.monotonic() + 2.0
            observation = None
            while time.monotonic() < deadline:
                observation = subscriber.latest()
                if observation is not None:
                    break
                time.sleep(0.01)
            self.assertIsNotNone(observation)
            self.assertEqual(observation["frame_id"], 123)
            self.assertEqual(observation["capture_time_ns"], 456)
            self.assertAlmostEqual(observation["min_m"], 1.0)
            self.assertAlmostEqual(observation["max_m"], 6.0, places=5)
            self.assertEqual(observation["grid_width"], 2)
            self.assertEqual(observation["grid_height"], 1)
            self.assertAlmostEqual(observation["depth_grid_m"][0], 1.0, places=5)
            self.assertAlmostEqual(observation["depth_grid_m"][1], 3.0, places=5)
            self.assertGreaterEqual(observation["age_ms"], 0.0)
        finally:
            subscriber.close()
            publisher.close(0)

if __name__ == "__main__":
    unittest.main()
