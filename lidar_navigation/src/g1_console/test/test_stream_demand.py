"""Visible demand, shared wire limits and lossless large-grid transport."""

import asyncio
import base64
from array import array
from pathlib import Path
import time
import zlib

import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2

from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.display import display_json
from g1_console.ros_gateway import DisplayGateway
from g1_console.stream_flow import StreamShares, priority_displays
from test_server import make_client, StreamDisplays, receive_displays, acknowledge_frames, Plots


def test_active_views_share_one_wire_limit_and_hidden_views_return_their_share():
    shares = StreamShares(120000)
    for owner, view in [(1, "map"), (2, "processed"), (3, "raw")]:
        shares.select(owner, {view}, 0)
    assert [shares.rate(owner) for owner in (1, 2, 3)] == [80000, 30000, 10000]
    assert shares.delay(3, 1000, 0) == pytest.approx(0.1)
    assert shares.delay(3, 1000, 0.1) == 0
    shares.select(1, set(), 0.1)
    assert shares.rate(2) == 90000 and shares.rate(3) == 30000
    shares.select(2, set(), 0.1)
    assert shares.rate(3) == 120000
    shares.select(3, set(), 0.1)
    assert shares.delay(3, 1, 0.1) is None


def test_map_precedes_processed_and_raw_and_only_the_latest_demanded_frame_survives():
    frames = [{"layer_id": key, "revision": rev} for key, rev in
              [("raw", 1), ("processed", 2), ("map", 3), ("raw", 4), ("hidden", 5)]]
    layers = {key: {"view": key} for key in ("raw", "processed", "map")}
    output = priority_displays(frames, set(layers), layers, after="map", latest=True)
    assert [(item["layer_id"], item["revision"]) for item in output] == [
        ("map", 3), ("processed", 2), ("raw", 4)]


def test_projected_obstacles_share_map_priority_and_hidden_frames_are_excluded():
    layers = {"dynamic_obstacles": {"view": "map"}, "cloud": {"view": "processed"},
              "raw_cloud": {"view": "raw"}}
    frames = [{"layer_id": key, "revision": rev} for key, rev in
              [("raw_cloud", 1), ("cloud", 1), ("dynamic_obstacles", 1), ("dynamic_obstacles", 2)]]
    assert [(item["layer_id"], item["revision"]) for item in
            priority_displays(frames, set(layers), layers, latest=True)] == [
                ("dynamic_obstacles", 2), ("cloud", 1), ("raw_cloud", 1)]
    assert all(item["layer_id"] != "dynamic_obstacles" for item in
               priority_displays(frames, {"cloud", "raw_cloud"}, layers, latest=True))


@pytest.mark.parametrize("side", [600, 1000, 6000])
def test_large_grid_keeps_every_signed_cell_geometry_stamp_and_low_wire_size(side):
    grid = OccupancyGrid()
    grid.header.frame_id = "map"
    grid.header.stamp.sec = 42
    grid.header.stamp.nanosec = 1234
    grid.info.width = grid.info.height = side
    grid.info.resolution = 0.1
    grid.info.origin.position.x = -side * 0.05
    grid.info.origin.orientation.w = 1.0
    grid.data = array("b", b"\x01" * (side * side))
    grid.data[0], grid.data[-1] = -1, 100
    budgets = {**BUDGET_DEFAULTS, "max_map_cells": 36000000}
    output, sampled = display_json(grid, "nav_msgs/msg/OccupancyGrid", budgets)
    assert output["data_encoding"] == "zlib-int8-base64" and sampled == 0
    packed = base64.b64decode(output["data"])
    assert len(packed) < side * side // 100
    assert zlib.decompress(packed) == grid.data.tobytes()
    assert output["header"]["stamp"] == {"sec": 42, "nanosec": 1234}
    assert output["info"]["width"] == output["info"]["height"] == side
    assert output["info"]["origin"]["position"]["x"] == -side * 0.05
    assert len(grid.data) == side * side


@pytest.mark.parametrize("layer_id,view,topic,persistent", [
    ("cloud", "processed", "/g1/test/demand_cloud", False),
    ("dynamic_obstacles", "map", "/dynamic_obstacles", False),
    ("static_history_obstacles", "map", "/static_history_obstacles", True),
])
def test_ros_demand_union_owns_subscriptions_and_hidden_callbacks_do_no_conversion(layer_id, view, topic, persistent):
    layer = {"id": layer_id, "view": view, "topic": topic,
             "type": "sensor_msgs/msg/PointCloud2"}
    if persistent:
        layer["durability"] = "transient_local"
    rclpy.init()
    node = DisplayGateway({"fixed_frame": "map", "layers": [layer], "budgets": BUDGET_DEFAULTS})
    try:
        assert node.subscriptions_by_id[layer_id].qos_profile.depth == 1
        qos = node.subscriptions_by_id[layer_id].qos_profile
        assert qos.reliability == (ReliabilityPolicy.RELIABLE if persistent else ReliabilityPolicy.BEST_EFFORT)
        assert qos.durability == (DurabilityPolicy.TRANSIENT_LOCAL if persistent else DurabilityPolicy.VOLATILE)
        node.enable_demand()
        node.apply_demand()
        assert not node.subscriptions_by_id
        node.receive(layer, PointCloud2())
        assert not node.stats and not node.pending and not node.cloud_pending.frames
        node.set_demand("a", {layer_id})
        node.set_demand("b", {layer_id})
        node.apply_demand()
        assert set(node.subscriptions_by_id) == {layer_id}
        assert node.subscriptions_by_id[layer_id].qos_profile.depth == 1
        node.set_demand("a", set())
        node.apply_demand()
        assert layer_id in node.subscriptions_by_id
        node.release_demand("b")
        node.apply_demand()
        assert not node.subscriptions_by_id and not node.active_layers
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()


def test_explicit_stream_starts_empty_switches_on_one_socket_and_hides_without_frames():
    async def check():
        client, _, server = await make_client()
        displays = server.displays = StreamDisplays()
        # A map and raw stream compete through the same socket and can switch
        # without recreating its page identity or plot subscriptions.
        try:
            displays.append("raw_cloud", 1)
            response = await client.get("/api/v1/session")
            session = await response.json()
            ws = await client.ws_connect(
                "/api/v1/stream?demand=explicit&client_id=" + session["page_id"],
                headers={"Cookie": "g1_session=" + response.cookies["g1_session"].value})
            initial = await ws.receive_json(timeout=1)
            assert initial["state"]["stream"]["selected_layer_ids"] == []
            assert initial["state"]["stream"]["wire_bytes_per_second"] == 0
            with pytest.raises(asyncio.TimeoutError):
                await ws.receive(timeout=0.08)
            for revision in (2, 3, 4):
                displays.append("raw_cloud", revision)
            await ws.send_json({"kind": "display_layers", "layer_ids": ["raw_cloud"]})
            frames, _ = await receive_displays(ws)
            assert [item["revision"] for item in frames] == [4]
            await acknowledge_frames(ws, frames)
            await ws.send_json({"kind": "display_layers", "layer_ids": []})
            await asyncio.sleep(0.02)
            displays.append("raw_cloud", 5)
            with pytest.raises(asyncio.TimeoutError):
                await ws.receive(timeout=0.08)
            assert not server.bandwidth.clients
            displays.append("navigation_body", 1, type="nav_msgs/msg/Odometry", message={"pose": {}})
            await ws.send_json({"kind": "display_layers", "layer_ids": ["navigation_body"]})
            frames, _ = await receive_displays(ws)
            assert [item["layer_id"] for item in frames] == ["navigation_body"]
            await acknowledge_frames(ws, frames)
            await ws.close()
            await asyncio.sleep(0.03)
            assert not server.bandwidth.clients
        finally:
            await client.close()
    asyncio.run(check())


def test_hiding_cancels_a_paced_packet_without_consuming_its_revision():
    async def check():
        client, _, server = await make_client()
        displays = server.displays = StreamDisplays()
        server.bandwidth.maximum = 1000
        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            ws = await client.ws_connect(
                "/api/v1/stream?demand=explicit&client_id=" + session["page_id"],
                headers={"Cookie": "g1_session=" + response.cookies["g1_session"].value})
            await ws.receive_json(timeout=1)
            displays.append("raw_cloud", 1)
            await ws.send_json({"kind": "display_layers", "layer_ids": ["raw_cloud"]})
            await asyncio.sleep(0.03)
            await ws.send_json({"kind": "display_layers", "layer_ids": []})
            await asyncio.sleep(0.03)
            with pytest.raises(asyncio.TimeoutError):
                await ws.receive(timeout=0.08)
            server.bandwidth.maximum = 1000000
            await ws.send_json({"kind": "display_layers", "layer_ids": ["raw_cloud"]})
            frames, _ = await receive_displays(ws)
            assert [item["revision"] for item in frames] == [1]
            assert frames[0]["stream_sequence"] == 1
            await acknowledge_frames(ws, frames)
            await ws.close()
        finally:
            await client.close()
    asyncio.run(check())


@pytest.mark.parametrize("disconnect_during", ["body", "ros_future"])
def test_disconnected_plot_request_cannot_reacquire_or_keep_a_topic(disconnect_during):
    from concurrent.futures import Future

    class DelayedPlots(Plots):
        def __init__(self):
            super().__init__()
            self.future = Future()

        def subscribe(self, topic, page_id):
            self.calls.append(("subscribe", topic, page_id))
            return self.future

    async def check():
        client, _, server = await make_client()
        plots = server.plots = DelayedPlots()
        body_started, finish_body = asyncio.Event(), asyncio.Event()

        async def body():
            yield b'{"topic":'
            body_started.set()
            await finish_body.wait()
            yield b'"/a"}'

        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            headers = {"Cookie": "g1_session=" + response.cookies["g1_session"].value,
                       "X-G1-Token": session["session_token"], "X-G1-Page": session["page_id"],
                       "Content-Type": "application/json"}
            ws = await client.ws_connect(
                "/api/v1/stream?demand=explicit&client_id=" + session["page_id"],
                headers={"Cookie": headers["Cookie"]})
            await ws.receive_json(timeout=1)
            options = {"data": body()} if disconnect_during == "body" else {"json": {"topic": "/a"}}
            request = asyncio.ensure_future(client.post("/api/v1/plots/subscribe", headers=headers, **options))
            if disconnect_during == "body":
                await body_started.wait()
                await asyncio.sleep(0.03)
            else:
                for _ in range(100):
                    if any(call[0] == "subscribe" for call in plots.calls):
                        break
                    await asyncio.sleep(0.005)
                assert any(call[0] == "subscribe" for call in plots.calls)
            await ws.close()
            for _ in range(100):
                if ("release", session["page_id"]) in plots.calls:
                    break
                await asyncio.sleep(0.005)
            assert ("release", session["page_id"]) in plots.calls
            if disconnect_during == "body":
                finish_body.set()
            else:
                plots.future.set_result({"topic": "/a"})
            result = await request
            assert result.status == 409
            if disconnect_during == "body":
                assert not any(call[0] == "subscribe" for call in plots.calls)
            else:
                assert plots.calls.count(("release", session["page_id"])) == 2
        finally:
            await client.close()
    asyncio.run(check())


def test_timed_out_plot_subscribe_queues_only_its_topic_and_page_for_release():
    from concurrent.futures import Future
    from aiohttp import web

    class WaitingPlots(Plots):
        def __init__(self):
            super().__init__()
            self.future = Future()

        def subscribe(self, topic, page_id):
            self.calls.append(("subscribe", topic, page_id))
            return self.future

    async def check():
        client, _, server = await make_client()
        plots = server.plots = WaitingPlots()

        async def timeout_result(future):
            try:
                return await asyncio.wait_for(asyncio.wrap_future(future), 0.02)
            except asyncio.TimeoutError:
                raise web.HTTPGatewayTimeout(reason="plot gateway did not answer in time")

        server.plot_result = timeout_result
        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            headers = {"Cookie": "g1_session=" + response.cookies["g1_session"].value,
                       "X-G1-Token": session["session_token"], "X-G1-Page": session["page_id"]}
            ws = await client.ws_connect(
                "/api/v1/stream?demand=explicit&client_id=" + session["page_id"],
                headers={"Cookie": headers["Cookie"]})
            await ws.receive_json(timeout=1)
            response = await client.post("/api/v1/plots/subscribe", json={"topic": "/a"}, headers=headers)
            assert response.status == 504 and plots.future.cancelled()
            assert plots.calls == [("subscribe", "/a", session["page_id"]),
                                   ("unsubscribe", "/a", session["page_id"])]
            assert session["page_id"] in server.live_pages
            await ws.close()
        finally:
            await client.close()
    asyncio.run(check())
