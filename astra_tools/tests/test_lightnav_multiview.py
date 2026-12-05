import base64
from contextlib import contextmanager
from http import HTTPStatus
import json
from pathlib import Path
import tempfile
import threading
import unittest

from agent_harness.lightnav_multiview import LightNavMultiviewClient

try:
    from websockets.sync.server import serve
except ImportError:
    serve = None


def rig():
    return {
        "sources": ["phone", "pocket4"],
        "max_sync_skew_ms": 35,
        "camera": {
            "model": "multiview", "hfov_deg": 110, "yaws_deg": [-45, 45],
            "radius_m": 0.10, "height_m": 0.88, "pitch_deg": 0,
        },
    }


class RigTests(unittest.TestCase):
    def test_url_without_calibrated_rig_keeps_multiview_disabled(self):
        self.assertIsNone(LightNavMultiviewClient.from_environment({}))
        self.assertIsNone(LightNavMultiviewClient.from_environment(
            {"LIGHTNAV_MULTIVIEW_URL": "ws://127.0.0.1:18050"}))

    def test_loads_rig_file_in_calibrated_order(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "actual rig.json"
            path.write_text(json.dumps(rig()), encoding="utf-8")
            env = {"LIGHTNAV_MULTIVIEW_RIG_FILE": str(path)}
            with self.assertRaisesRegex(ValueError, "LIGHTNAV_MULTIVIEW_URL"):
                LightNavMultiviewClient.from_environment(env)
            env["LIGHTNAV_MULTIVIEW_URL"] = "ws://127.0.0.1:18050"
            client = LightNavMultiviewClient.from_environment(env)
        self.assertEqual(client.sources, ("phone", "pocket4"))
        self.assertEqual(client.max_sync_skew_ns, 35_000_000)

    def test_rejects_invalid_sources_and_geometry(self):
        for invalid in (["phone"], ["phone", "phone"], ["phone", "depth"]):
            with self.subTest(invalid=invalid), self.assertRaisesRegex(ValueError, "distinct RGB"):
                LightNavMultiviewClient(url="ws://127.0.0.1", rig={**rig(), "sources": invalid})
        invalid_camera = {"yaws_deg": [-45], "hfov_deg": 180, "pitch_deg": float("nan"), "radius_m": -0.1}
        for name, invalid in invalid_camera.items():
            with self.subTest(name=name), self.assertRaises(ValueError):
                config = rig()
                config["camera"][name] = invalid
                LightNavMultiviewClient(url="ws://127.0.0.1", rig=config)

    def test_limits_cleartext_to_loopback_without_credentials(self):
        with self.assertRaisesRegex(ValueError, "requires wss"):
            LightNavMultiviewClient(url="ws://198.51.100.1", rig=rig())
        with self.assertRaisesRegex(ValueError, "credentials require wss"):
            LightNavMultiviewClient(url="ws://127.0.0.1", rig=rig(), api_key_file="private.txt")
        with self.assertRaisesRegex(ValueError, "Invalid .* URL"):
            LightNavMultiviewClient(url="wss://robot:token@example.com", rig=rig())
        self.assertIsInstance(LightNavMultiviewClient(url="wss://robot.example.com", rig=rig()),
                              LightNavMultiviewClient)

    def test_requires_all_calibrated_views_before_opening_a_connection(self):
        client = LightNavMultiviewClient(url="ws://127.0.0.1", rig=rig())
        with self.assertRaisesRegex(ValueError, "one image per calibrated source"):
            client.predict("walk forward", [b"front-view"])


@unittest.skipUnless(serve is not None, "requires websockets with the synchronous server")
class WebSocketTests(unittest.TestCase):
    @contextmanager
    def server(self, handler, **kwargs):
        with serve(handler, "127.0.0.1", 0, **kwargs) as server:
            thread = threading.Thread(target=server.serve_forever)
            thread.start()
            try:
                yield "ws://127.0.0.1:{}".format(server.socket.getsockname()[1])
            finally:
                server.shutdown()
                thread.join(timeout=2)
                self.assertFalse(thread.is_alive())

    def prediction_server(self, received, sequence=1):
        def respond(connection):
            for action in ("login", "reset", "next"):
                request = json.loads(connection.recv(timeout=2))
                received.append(request)
                data = {"rc": 0}
                if action == "next":
                    data.update(seq=sequence, actions={"step": 1, "actions": [[0.5, -0.2, 0.1]] * 10},
                                waypoint_dt_s=0.1, stop=False)
                connection.send(json.dumps({"action": action, "data": data}))
        return respond

    def test_groups_images_in_calibrated_order_using_native_protocol(self):
        received = []
        with self.server(self.prediction_server(received)) as url:
            client = LightNavMultiviewClient(url=url, rig=rig())
            result = client.predict("walk forward", [b"camera A", b"camera B"])
        self.assertEqual([request["action"] for request in received], ["login", "reset", "next"])
        self.assertEqual(received[1]["data"]["camera"], rig()["camera"])
        observation = received[2]["data"]
        self.assertNotIn("image", observation)
        self.assertEqual([base64.b64decode(value) for value in observation["images"]],
                         [b"camera A", b"camera B"])
        self.assertEqual(observation["instruction"], "walk forward")
        self.assertEqual(len(result.waypoints), 10)
        self.assertEqual(result.waypoint_dt_s, 0.1)
        self.assertEqual((result.waypoints[0].x, result.waypoints[0].y), (0.5, -0.2))

    def test_prediction_with_wrong_sequence_is_rejected(self):
        with self.server(self.prediction_server([], sequence=2)) as url:
            client = LightNavMultiviewClient(url=url, rig=rig())
            with self.assertRaisesRegex(RuntimeError, "prediction envelope"):
                client.predict("walk forward", [b"camera A", b"camera B"])

    def test_redirect_is_never_followed(self):
        received = []

        def would_receive(connection):
            received.append(connection.recv(timeout=2))

        with self.server(would_receive) as target:
            def redirect(connection, _request):
                response = connection.protocol.reject(HTTPStatus.FOUND, "Redirect")
                response.headers["Location"] = target
                return response

            with self.server(would_receive, process_request=redirect) as url:
                client = LightNavMultiviewClient(url=url, rig=rig())
                with self.assertRaisesRegex(Exception, "302|redirect"):
                    client.predict("walk forward", [b"camera A", b"camera B"])
        self.assertEqual(received, [])


if __name__ == "__main__":
    unittest.main()
