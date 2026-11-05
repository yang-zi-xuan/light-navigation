"""Validate shared-depth freshness with memory publishers, never live ROS."""
import json
import threading
from types import SimpleNamespace

import numpy as np
import pytest

from sensor_hub.depth_stream import StaleDepthCaptureError, decode_depth_packet, validate_depth_capture
from sensor_hub.latest_frame import LatestFrame


NOW = 1_798_000_000_000_000_000


def metadata(**changes):
    header = {
        "version": 1, "frame_id": 7, "capture_time_ns": NOW,
        "clock": "unix_time", "width": 2, "height": 2, "dtype": "uint16",
        "depth_scale": 0.001, "fx": 600.0, "fy": 600.0, "ppx": 1.0, "ppy": 1.0,
    }
    header.update(changes)
    return header


@pytest.mark.parametrize("version", [None, 1.9, float("inf"), float("nan"), True])
def test_malformed_version_is_a_recoverable_packet_error(version):
    with pytest.raises(ValueError):
        decode_depth_packet([json.dumps(metadata(version=version)).encode(), bytes(8)])


@pytest.mark.parametrize("changes", [{"capture_time_ns": 2_147_483_648_000_000_000},
                                       {"width": 2.5}, {"frame_id": True}])
def test_invalid_integer_metadata_is_rejected(changes):
    with pytest.raises(ValueError):
        decode_depth_packet([json.dumps(metadata(**changes)).encode(), bytes(8)])


def check(header, **history):
    validate_depth_capture(header, now_ns=NOW, max_age_sec=2.0,
                           future_tolerance_sec=0.25, **history)


@pytest.mark.parametrize("stamp,reason", [(NOW - 3_000_000_000, "old"),
                                           (NOW + 300_000_000, "future")])
def test_stale_and_future_captures_rejected(stamp, reason):
    with pytest.raises(ValueError, match=reason):
        check(metadata(capture_time_ns=stamp))


@pytest.mark.parametrize("changes", [{"capture_time_ns": NOW - 1},
                                       {"capture_time_ns": NOW - 2}, {"frame_id": 6}])
def test_captures_must_advance_timestamp_and_frame_counter(changes):
    with pytest.raises(ValueError):
        check(metadata(**changes), last_capture_time_ns=NOW - 1,
              last_frame_id=6)


def test_counter_restart_recovers_immediately_but_replay_does_not():
    check(metadata(frame_id=1), last_capture_time_ns=NOW - 1,
          last_frame_id=100)
    with pytest.raises(ValueError, match="advance"):
        check(metadata(frame_id=1), last_capture_time_ns=NOW,
              last_frame_id=100)


def memory_node(monkeypatch):
    pytest.importorskip("rclpy")
    import sensor_hub.realsense_node as module

    monkeypatch.setattr(module.time, "time_ns", lambda: NOW)
    monkeypatch.setattr(module.time, "monotonic", lambda: 100.0)
    images, statuses = [], []
    node = SimpleNamespace(
        _stop=threading.Event(), _shared_lock=threading.Lock(), source="pihai_zmq",
        _shared_pending=LatestFrame(), _shared_reconnect=threading.Event(),
        shared_endpoint="mock", shared_stale_after=2.0, shared_max_capture_age=2.0,
        shared_color_endpoint="", shared_imu_endpoint="", _auxiliary_threads=[],
        _auxiliary_state={}, _auxiliary_fresh=lambda _: False,
        shared_future_tolerance=0.25, depth_frame_id="depth",
        depth_pub=SimpleNamespace(publish=images.append),
        depth_info_pub=SimpleNamespace(publish=lambda message: None),
        status=SimpleNamespace(set=lambda *args: statuses.append(args), publish=lambda: None),
        _shared_state={"last_receive_monotonic": None, "last_receive_hz": 0.0,
                       "received_count": 0, "invalid_packet_count": 0,
                       "stale_reconnect_count": 0, "suppressed_warning_count": 0,
                       "last_warning_monotonic": None,
                       "last_capture_time_ns": None, "last_frame_id": None,
                       "width": None, "height": None, "depth_scale_m": None, "last_error": ""},
    )
    return module, node, images, statuses


def test_rejected_capture_does_not_publish_or_refresh_health(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    module.RealSenseNode._publish_shared_depth(node, metadata(), np.zeros((2, 2), dtype=np.uint16))
    for invalid in (metadata(), metadata(frame_id=8, capture_time_ns=NOW - 3_000_000_000),
                    metadata(frame_id=8, capture_time_ns=NOW + 300_000_000)):
        with pytest.raises(ValueError):
            module.RealSenseNode._publish_shared_depth(node, invalid, np.zeros((2, 2), dtype=np.uint16))
    assert len(images) == 1
    assert node._shared_state["received_count"] == 1
    assert node._shared_state["last_receive_monotonic"] == 100.0


def test_status_expires_by_capture_age_even_with_recent_arrival(monkeypatch):
    module, node, _, statuses = memory_node(monkeypatch)
    from diagnostic_msgs.msg import DiagnosticStatus

    module.RealSenseNode._publish_shared_depth(node, metadata(), np.zeros((2, 2), dtype=np.uint16))
    module.RealSenseNode._publish_status(node)
    assert statuses[-1][1] == DiagnosticStatus.OK
    monkeypatch.setattr(module.time, "time_ns", lambda: NOW + 3_000_000_000)
    module.RealSenseNode._publish_status(node)
    assert statuses[-1][1] == DiagnosticStatus.ERROR
    node._shared_state["last_error"] = "repeated frame"
    module.RealSenseNode._publish_status(node)
    assert "repeated frame" in statuses[-1][0]


def test_capture_that_expires_during_serialization_is_not_published(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    times = iter([NOW, NOW + 3_000_000_000])
    monkeypatch.setattr(module.time, "time_ns", lambda: next(times))
    with pytest.raises(StaleDepthCaptureError):
        module.RealSenseNode._publish_shared_depth(node, metadata(), np.zeros((2, 2), dtype=np.uint16))
    assert images == []
    assert node._shared_state["received_count"] == 0
    assert node._shared_state["last_capture_time_ns"] is None


class RecordingStop(threading.Event):
    def __init__(self):
        super().__init__()
        self.delays = []

    def wait(self, timeout=None):
        self.delays.append(timeout)
        return self.is_set()


def packet(**changes):
    return [json.dumps(metadata(**changes)).encode(), bytes(8)]


def subscriber_mock(monkeypatch, module, node, connections, stop_on_close=False,
                    stop_on_receive=False):
    """Model packets still in TCP, invisible to the zero-time local drain."""
    contexts, histories, warnings = [], [], []
    node._stop = RecordingStop()
    node.shared_rcv_hwm, node.reconnect_seconds = 2, 5.0
    node.get_logger = lambda: SimpleNamespace(warning=warnings.append)
    node._publish_shared_depth = lambda header, image: module.RealSenseNode._publish_shared_depth(node, header, image)
    node._note_shared_packet_error = lambda error, stale=False: module.RealSenseNode._note_shared_packet_error(node, error, stale)

    class Socket:
        def __init__(self, packets):
            self.packets, self.closed, self.options = list(packets), False, {}
            self.zero_polls = 0

        def setsockopt(self, key, value):
            self.options[key] = value

        def connect(self, endpoint):
            histories.append((node._shared_state["last_frame_id"],
                              node._shared_state["last_capture_time_ns"]))

        def poll(self, timeout, flags):
            if timeout == 0:
                self.zero_polls += 1
                return False
            if self.packets:
                return True
            node._stop.set()
            return False

        def recv_multipart(self):
            if stop_on_receive:
                node._stop.set()
            return self.packets.pop(0)

        def close(self, linger):
            assert linger == 0
            self.closed = True
            if stop_on_close:
                node._stop.set()

    class Context:
        def __init__(self):
            self.socket_value = Socket(connections[len(contexts)])
            self.terminated = False
            contexts.append(self)

        def socket(self, kind):
            return self.socket_value

        def term(self):
            self.terminated = True

    zmq = SimpleNamespace(Context=Context, SUB="SUB", LINGER="LINGER", RCVHWM="RCVHWM",
                          SUBSCRIBE="SUBSCRIBE", POLLIN="POLLIN")
    monkeypatch.setattr(module, "_import_zmq", lambda: zmq)
    return contexts, histories, warnings


def test_stale_backlog_reconnects_without_long_backoff_and_preserves_history(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    node._shared_state.update(last_frame_id=6, last_capture_time_ns=NOW - 1,
                              last_receive_monotonic=99.0, received_count=3)
    contexts, histories, warnings = subscriber_mock(
        monkeypatch, module, node,
        [[packet(frame_id=7, capture_time_ns=NOW - 3_000_000_000)], [packet(frame_id=8)]],
    )
    module.RealSenseNode._shared_receive_loop(node)
    assert len(contexts) == 2
    assert histories == [(6, NOW - 1), (6, NOW - 1)]
    assert all(context.terminated and context.socket_value.closed for context in contexts)
    assert all(context.socket_value.options["LINGER"] == 0 for context in contexts)
    assert node._stop.delays == [0.1]
    assert images == []  # Receive never blocks on ROS conversion/publication.
    assert node._shared_pending.take(0)[0]["frame_id"] == 8
    assert node._shared_state["received_count"] == 3
    assert node._shared_state["last_frame_id"] == 6
    assert node._shared_state["stale_reconnect_count"] == 1
    assert "old" in node._shared_state["last_error"]  # Clear only after actual publication.
    assert len(warnings) == 1 and "reconnecting subscriber" in warnings[0]


def test_nonstale_invalid_packets_do_not_reconnect_or_flood_warnings(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    contexts, _, warnings = subscriber_mock(
        monkeypatch, module, node,
        [[[b"bad", b"bad"], packet(capture_time_ns=NOW + 300_000_000), packet()]],
    )
    module.RealSenseNode._shared_receive_loop(node)
    assert len(contexts) == 1 and images == []
    assert node._shared_pending.take(0)[0]["frame_id"] == 7
    assert node._stop.delays == []
    assert node._shared_state["invalid_packet_count"] == 2
    assert node._shared_state["stale_reconnect_count"] == 0
    assert node._shared_state["suppressed_warning_count"] == 1
    assert len(warnings) == 1


def test_stop_cancels_stale_reconnect_and_closes_owned_connection(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    contexts, _, _ = subscriber_mock(
        monkeypatch, module, node,
        [[packet(capture_time_ns=NOW - 3_000_000_000)]], stop_on_close=True,
    )
    module.RealSenseNode._shared_receive_loop(node)
    assert len(contexts) == 1
    assert contexts[0].terminated and contexts[0].socket_value.closed
    assert images == []
    assert node._shared_state["received_count"] == 0
    assert node._shared_state["stale_reconnect_count"] == 1


def test_stop_during_receive_skips_drain_and_closes_owned_connection(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    contexts, _, _ = subscriber_mock(
        monkeypatch, module, node, [[packet()]], stop_on_receive=True,
    )
    module.RealSenseNode._shared_receive_loop(node)
    assert len(contexts) == 1
    assert contexts[0].socket_value.zero_polls == 0
    assert contexts[0].terminated and contexts[0].socket_value.closed
    assert images == []
    assert node._shared_state["received_count"] == 0


def test_slow_publication_keeps_only_the_latest_pending_frame(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    entered, release, finished = threading.Event(), threading.Event(), threading.Event()
    node._note_shared_packet_error = lambda error, stale=False: module.RealSenseNode._note_shared_packet_error(node, error, stale)
    node.get_logger = lambda: SimpleNamespace(warning=lambda _: None)

    def publish(header, image):
        if header["frame_id"] == 1:
            entered.set()
            assert release.wait(2)
        module.RealSenseNode._publish_shared_depth(node, header, image)
        if header["frame_id"] == 9:
            finished.set()

    node._publish_shared_depth = publish
    worker = threading.Thread(target=lambda: module.RealSenseNode._shared_publish_loop(node))
    image = np.zeros((2, 2), dtype=np.uint16)
    node._shared_pending.put((metadata(frame_id=1, capture_time_ns=NOW - 100), image))
    worker.start()
    try:
        assert entered.wait(2)
        # The receiver can continue placing frames while serialization is blocked.
        for index in range(2, 10):
            node._shared_pending.put((metadata(frame_id=index, capture_time_ns=NOW - 100 + index), image))
        assert node._shared_pending.replaced_count == 7
        release.set()
        assert finished.wait(2)
    finally:
        release.set()
        node._stop.set()
        node._shared_pending.close()
        worker.join(2)
    assert not worker.is_alive()
    assert len(images) == 2
    assert node._shared_state["last_frame_id"] == 9
    assert node._shared_state["received_count"] == 2


def test_expiry_during_publication_requests_receive_thread_reconnect(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    node.get_logger = lambda: SimpleNamespace(warning=lambda _: None)
    node._note_shared_packet_error = lambda error, stale=False: module.RealSenseNode._note_shared_packet_error(node, error, stale)
    node._publish_shared_depth = lambda *args: module.RealSenseNode._publish_shared_depth(node, *args)
    node._shared_pending.put((metadata(capture_time_ns=NOW - 3_000_000_000), np.zeros((2, 2), dtype=np.uint16)))
    worker = threading.Thread(target=lambda: module.RealSenseNode._shared_publish_loop(node))
    worker.start()
    try:
        assert node._shared_reconnect.wait(2)
    finally:
        node._stop.set()
        node._shared_pending.close()
        worker.join(2)
    assert not worker.is_alive() and images == []
    assert node._shared_state["stale_reconnect_count"] == 1


def test_capture_worker_failure_closes_handoff_and_publisher(monkeypatch):
    module, node, _, _ = memory_node(monkeypatch)
    done = threading.Event()

    def publish_loop():
        try:
            module.RealSenseNode._shared_publish_loop(node)
        finally:
            done.set()

    node._shared_publish_loop = publish_loop
    node._shared_receive_loop = lambda: (_ for _ in ()).throw(RuntimeError("receive failure"))
    with pytest.raises(RuntimeError, match="receive failure"):
        module.RealSenseNode._shared_capture_loop(node)
    assert node._shared_pending.closed and done.is_set()


def test_latest_frame_close_wakes_waiter_and_rejects_new_work():
    handoff = LatestFrame()
    result = []
    worker = threading.Thread(target=lambda: result.append(handoff.take(20)))
    worker.start()
    handoff.close()
    worker.join(2)
    assert not worker.is_alive() and result == [None]
    assert not handoff.put(("metadata", "image"))


def test_latest_frame_is_consumed_once_and_clear_discards_pending():
    handoff = LatestFrame()
    handoff.put(1)
    assert handoff.take(0) == 1
    assert handoff.take(0) is None
    handoff.put(2)
    handoff.clear()
    assert handoff.take(0) is None


def test_publish_thread_reconnect_request_is_handled_by_socket_owner(monkeypatch):
    module, node, images, _ = memory_node(monkeypatch)
    contexts, _, _ = subscriber_mock(monkeypatch, module, node, [[], [packet()]])
    node._shared_pending.put((metadata(frame_id=6), np.zeros((2, 2), dtype=np.uint16)))
    node._shared_reconnect.set()
    module.RealSenseNode._shared_receive_loop(node)
    assert len(contexts) == 2
    assert all(context.terminated and context.socket_value.closed for context in contexts)
    assert not node._shared_reconnect.is_set()
    assert node._stop.delays == [0.1]
    assert node._shared_pending.take(0)[0]["frame_id"] == 7
    assert images == []
