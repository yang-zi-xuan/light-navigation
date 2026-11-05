# HTTP 边界校验：同源、页面身份、原授权、目标去重与会话过期。
import asyncio
from pathlib import Path

import pytest
from aiohttp.test_utils import TestClient, TestServer
from g1_console.configuration import load_profile
from g1_console.server import ConsoleServer


class Gateway:
    # 为 HTTP 测试记录目标发布次数，避免建立真实 ROS 节点。
    def __init__(self):
        self.published = 0

    # 返回与调用 owner 对应的有效授权测试替身，供服务器写入口校验。
    def snapshot(self, owner=None):
        return {
            "available": True,
            "mode": "observe",
            "owner": owner,
            "lease_id": "lease",
            "session_id": "session",
            "stopped": False,
        }

    # 测试替身不产生控制事件，WebSocket 因此只发送状态。
    def events_after(self, sequence):
        return []

    # 累计发布计数并返回坐标，供目标去重断言判断实际调用次数。
    def publish_goal(self, x, y, z, yaw):
        self.published += 1
        return {"x": x, "y": y, "z": z, "yaw": yaw}


class Displays:
    # 为 HTTP 会话测试返回空图层列表，使检查集中在连接与身份逻辑。
    def displays(self, revisions=None):
        return []

    def add_listener(self, notify):
        pass

    def remove_listener(self, notify):
        pass


# 建立 aiohttp 测试服务器，将动态端口加入 allowed_hosts，再返回客户端与网关替身。
async def make_client():
    profile = load_profile(Path(__file__).parents[1] / "config" / "observe.yaml")
    # 内存测试条件显式启用受限目标与控制校验，不创建可启动的演示配置。
    profile["goals"]["enabled"] = True
    gateway = Gateway()
    server = ConsoleServer(gateway, Displays(), profile, "/missing/web")
    client = TestClient(TestServer(server.app))
    await client.start_server()
    profile["allowed_hosts"].append(client.host + ":" + str(client.port))
    return client, gateway, server


# 执行身份、同源、目标去重和错误请求检查，并在退出时关闭本地测试服务器。
def test_token_origin_and_goal_replay():
    # 先建立页面会话，再逐项核对无 token、跨源、旧授权及错误 frame 请求的 HTTP 状态码。
    async def check():
        client, gateway, server = await make_client()
        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            cookie = response.cookies["g1_session"].value
            headers = {
                "Cookie": "g1_session=" + cookie,
                "X-G1-Token": session["session_token"],
                "X-G1-Page": session["page_id"],
            }
            body = {"request_id": "goal-1", "frame": "map", "x": 1.0, "y": 2.0, "yaw": 0.3}
            denied = await client.post(
                "/api/v1/goals",
                json=body,
                headers={"Cookie": headers["Cookie"], "X-G1-Page": session["page_id"]},
            )
            assert denied.status == 403
            foreign = await client.post(
                "/api/v1/goals", json=body, headers={**headers, "Origin": "http://other.example"}
            )
            assert foreign.status == 403
            for _ in range(2):
                response = await client.post("/api/v1/goals", json=body, headers=headers)
                assert response.status == 202
                assert (await response.json())["navigation_result"] == "not_evaluated"
            assert gateway.published == 1
            second = await client.get("/api/v1/session", headers={"Cookie": headers["Cookie"]})
            second_page = await second.json()
            assert second_page["page_id"] != session["page_id"]
            assert second_page["owner"] != session["owner"]
            wrong_token = await client.post(
                "/api/v1/goals",
                json=body,
                headers={**headers, "X-G1-Page": second_page["page_id"]},
            )
            assert wrong_token.status == 403
            for endpoint in ("/api/v1/control/input", "/api/v1/control/acquire", "/api/v1/actions"):
                response = await client.post(endpoint, json={}, headers=headers)
                assert response.status in (404, 405)
            server.profile["goals"]["enabled"] = False
            denied_goal = await client.post("/api/v1/goals", json=body, headers=headers)
            assert denied_goal.status == 403
            server.profile["goals"]["enabled"] = True
            bad_frame = await client.post(
                "/api/v1/goals",
                json={**body, "request_id": "goal-2", "frame": "unknown"},
                headers=headers,
            )
            assert bad_frame.status == 400
        finally:
            await client.close()

    asyncio.run(check())


class StreamDisplays:
    """按真实网关的最新帧与逐层历史语义供给本机 WS 测试。"""

    def __init__(self):
        self.frames, self.listeners = [], set()
        self.failure = None

    def add_listener(self, notify):
        self.listeners.add(notify)

    def remove_listener(self, notify):
        self.listeners.discard(notify)

    def displays(self, revisions=None):
        if self.failure:
            raise self.failure
        latest = {frame["layer_id"]: frame for frame in self.frames}
        if revisions is None:
            return [dict(frame) for frame in latest.values()]
        return [dict(frame) for layer, frame in latest.items() if layer not in revisions] + [
            dict(frame)
            for frame in self.frames
            if frame["layer_id"] in revisions and frame["revision"] > revisions[frame["layer_id"]]
        ]

    def append(self, layer, revision, **overrides):
        import time

        self.frames.append(
            {
                "kind": "display",
                "layer_id": layer,
                "topic": "/" + layer,
                "frame": "map",
                "type": "sensor_msgs/msg/PointCloud2",
                "revision": revision,
                "received_at": time.monotonic(),
                "message": {
                    "width": 1,
                    "height": 1,
                    "point_step": 32,
                    "row_step": 32,
                    "data": b"0" * 32,
                },
                **overrides,
            }
        )
        for notify in self.listeners:
            notify()


# 仅连接本机 aiohttp 替身，避免这些边界测试接触 Jetson 或传感器。
async def open_test_stream(client, view):
    response = await client.get("/api/v1/session")
    session = await response.json()
    ws = await client.ws_connect(
        "/api/v1/stream?view=" + view + "&client_id=" + session["page_id"],
        headers={"Cookie": "g1_session=" + response.cookies["g1_session"].value},
    )
    assert (await ws.receive_json(timeout=2))["kind"] == "state"
    return ws


# 兼容单帧 JSON、BPXC 与 BPXB，跳过独立状态包，返回显示内容和完整编码大小。
async def receive_displays(ws):
    import json
    import struct

    while True:
        response = await ws.receive(timeout=1)
        if isinstance(response.data, str):
            packet = json.loads(response.data)
            size = len(response.data.encode("utf-8"))
        else:
            assert isinstance(response.data, bytes), response
            header = struct.unpack_from("<I", response.data, 4)[0]
            packet = json.loads(response.data[8 : 8 + header])
            size = len(response.data)
        if packet["kind"] == "display_batch":
            return packet["displays"], size
        if packet["kind"] == "display":
            return [packet], size


async def acknowledge_frames(ws, frames):
    await ws.send_json(
        {"kind": "display_ack", "sequence": max(frame["stream_sequence"] for frame in frames)}
    )


def test_batch_admission_counts_a_sequence_gap_only_once_after_packet_boundary():
    async def check():
        client, _, server = await make_client()
        displays = server.displays = StreamDisplays()
        server.profile["budgets"]["max_cloud_batch_bytes"] = 32
        try:
            ws = await open_test_stream(client, "raw")
            displays.append("raw_cloud", 1)
            frames, _ = await receive_displays(ws)
            await acknowledge_frames(ws, frames)
            for revision in (4, 7, 8):
                displays.append("raw_cloud", revision)
            observed = []
            for _ in range(3):
                frames, _ = await receive_displays(ws)
                assert len(frames) == 1
                observed.append((frames[0]["revision"], frames[0]["stream_dropped_frames"]))
                await acknowledge_frames(ws, frames)
            assert observed == [(4, 2), (7, 4), (8, 4)]
            await ws.close()
        finally:
            await client.close()

    asyncio.run(check())


def test_metadata_splits_batches_and_bad_candidates_report_errors_then_recover():
    async def check():
        client, _, server = await make_client()
        displays = server.displays = StreamDisplays()
        server.profile["budgets"]["max_message_bytes"] = 1500
        try:
            ws = await open_test_stream(client, "raw")
            displays.append("raw_cloud", 1)
            frames, _ = await receive_displays(ws)
            await acknowledge_frames(ws, frames)
            for revision in (2, 3):
                displays.append("raw_cloud", revision, padding="x" * 650)
            displays.append("raw_cloud", 4, padding="x" * 4000)
            displays.append("raw_cloud", 5)
            displays.append("raw_cloud", 6, transform={"translation": {"x": float("nan")}})
            displays.append("raw_cloud", 7)
            observed = []
            while len(observed) < 6:
                frames, size = await receive_displays(ws)
                assert size <= 1500
                observed.extend(frames)
                await acknowledge_frames(ws, frames)
            assert [frame["revision"] for frame in observed] == list(range(2, 8))
            assert all(frame["stream_dropped_frames"] == 0 for frame in observed)
            assert "byte budget" in observed[2]["error"] and observed[2]["message"] is None
            assert "encoding failed" in observed[4]["error"] and observed[4]["message"] is None
            assert "error" not in observed[3] and "error" not in observed[5]
            assert observed[2]["received_at"] == displays.frames[3]["received_at"]
            assert not ws.closed
            await ws.close()
        finally:
            await client.close()

    asyncio.run(check())


def test_static_snapshot_survives_hide_enable_without_duplicate_ack_or_history_replay():
    async def check():
        client, _, server = await make_client()
        displays = server.displays = StreamDisplays()
        server.profile["layers"] = [{"id": "prior", "view": "processed",
                                     "type": "sensor_msgs/msg/PointCloud2",
                                     "style": {"decay_seconds": 0}}]
        server.profile["budgets"].update(max_cloud_batch_bytes=8192, client_ack_seconds=0.05)
        message = {
            "width": 10000,
            "height": 1,
            "point_step": 4,
            "row_step": 40000,
            "data": b"0" * 40000,
        }
        try:
            ws = await open_test_stream(client, "processed")
            displays.append("prior", 1, message=message)
            frames, _ = await receive_displays(ws)
            assert frames[0]["message"]["width"] == 2048
            assert frames[0]["stream_sampled_points"] == 7952
            assert "stream_bytes_per_second" not in frames[0]
            await acknowledge_frames(ws, frames)
            await ws.send_json({"kind": "display_layers", "layer_ids": []})
            await ws.send_json({"kind": "display_layers", "layer_ids": ["prior"]})
            with pytest.raises(asyncio.TimeoutError):
                await asyncio.wait_for(receive_displays(ws), timeout=0.15)
            displays.append("prior", 2)
            frames, _ = await receive_displays(ws)
            assert [frame["revision"] for frame in frames] == [2]
            await acknowledge_frames(ws, frames)
            await ws.send_json({"kind": "display_layers", "layer_ids": []})
            await asyncio.sleep(0.02)
            displays.append("prior", 3)
            displays.append("prior", 4)
            await ws.send_json({"kind": "display_layers", "layer_ids": ["prior"]})
            frames, _ = await receive_displays(ws)
            assert [frame["revision"] for frame in frames] == [4]
            assert frames[0]["stream_dropped_frames"] == 0
            await acknowledge_frames(ws, frames)
            await ws.close()
        finally:
            await client.close()

    asyncio.run(check())


def test_unexpected_transmit_failure_logs_context_and_closes_websocket(capfd):
    from aiohttp import WSMsgType

    async def check():
        client, _, server = await make_client()
        displays = server.displays = StreamDisplays()
        try:
            ws = await open_test_stream(client, "raw")
            displays.failure = RuntimeError("fixture stream failure")
            for notify in displays.listeners:
                notify()
            response = await ws.receive(timeout=1)
            assert response.type == WSMsgType.CLOSE and response.data == 1011
            logged = capfd.readouterr().err
            assert "telemetry sender failed page=" in logged
            assert "view=raw" in logged and "fixture stream failure" in logged
            await ws.close()
        finally:
            await client.close()

    asyncio.run(check())


# 用本地事件循环验证已连接的遥测 WebSocket 也受页面寿命限制。
def test_existing_websocket_closes_when_page_session_expires():
    from aiohttp import WSMsgType

    # 建立流并收到首条状态后，将会话起点提前 3601 s，等待服务端关闭连接。
    async def check():
        client, _, server = await make_client()
        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            sid = response.cookies["g1_session"].value
            ws = await client.ws_connect(
                "/api/v1/stream?client_id=" + session["page_id"],
                headers={"Cookie": "g1_session=" + sid},
            )
            initial = await ws.receive_json(timeout=2)
            assert initial["kind"] == "state"
            server.pages[session["page_id"]]["created"] -= 3601
            message = await ws.receive(timeout=2)
            assert message.type in (WSMsgType.CLOSE, WSMsgType.CLOSED)
            await ws.close()
        finally:
            await client.close()

    asyncio.run(check())


class Plots:
    # 记录订阅调用的曲线网关替身；返回已完成的 Future，覆盖 HTTP 层的路由和错误映射。
    def __init__(self):
        self.calls = []

    def subscribe(self, topic, page_id):
        from concurrent.futures import Future

        future = Future()
        self.calls.append(("subscribe", topic, page_id))
        if topic == "/bad":
            future.set_exception(ValueError("topic is not present in the ROS graph"))
        else:
            future.set_result({"topic": topic, "fields": []})
        return future

    def unsubscribe(self, topic, page_id):
        from concurrent.futures import Future

        self.calls.append(("unsubscribe", topic, page_id))
        future = Future()
        future.set_result({"topic": topic})
        return future

    def release(self, page_id):
        self.calls.append(("release", page_id))

    def drain(self, page_id, cursors):
        return []

    def info(self, page_id):
        return {"topics": [], "limits": {"max_topics": 12}}


# 曲线订阅要求页面持有活动遥测流；校验错误映射为 400，WS 断开后释放页面持有。
def test_plot_routes_require_live_stream_and_release_on_disconnect():
    async def check():
        client, _, server = await make_client()
        plots = server.plots = Plots()
        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            sid = response.cookies["g1_session"].value
            headers = {
                "Cookie": "g1_session=" + sid,
                "X-G1-Token": session["session_token"],
                "X-G1-Page": session["page_id"],
            }
            info = await client.get("/api/v1/plots", headers=headers)
            assert info.status == 200 and (await info.json())["limits"]["max_topics"] == 12
            # 没有活动遥测流时订阅被拒绝，不会进入曲线网关。
            early = await client.post(
                "/api/v1/plots/subscribe", json={"topic": "/a"}, headers=headers
            )
            assert early.status == 409 and not plots.calls
            ws = await client.ws_connect(
                "/api/v1/stream?client_id=" + session["page_id"],
                headers={"Cookie": "g1_session=" + sid},
            )
            await ws.receive_json(timeout=2)
            ok = await client.post("/api/v1/plots/subscribe", json={"topic": "/a"}, headers=headers)
            assert ok.status == 200
            bad = await client.post(
                "/api/v1/plots/subscribe", json={"topic": "/bad"}, headers=headers
            )
            assert bad.status == 400
            wrong = await client.post("/api/v1/plots/subscribe", json={"topic": 5}, headers=headers)
            assert wrong.status == 400
            no_token = await client.post(
                "/api/v1/plots/subscribe",
                json={"topic": "/a"},
                headers={k: v for k, v in headers.items() if k != "X-G1-Token"},
            )
            assert no_token.status == 403
            await ws.close()
            for _ in range(50):
                if ("release", session["page_id"]) in plots.calls:
                    break
                await asyncio.sleep(0.05)
            assert ("release", session["page_id"]) in plots.calls
            assert ("subscribe", "/a", session["page_id"]) in plots.calls
        finally:
            await client.close()

    asyncio.run(check())


# 没有曲线网关时路由返回 503，页面据此隐藏曲线入口。
def test_plot_routes_report_unavailable_without_gateway():
    async def check():
        client, _, _ = await make_client()
        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            sid = response.cookies["g1_session"].value
            result = await client.get(
                "/api/v1/plots",
                headers={"Cookie": "g1_session=" + sid, "X-G1-Page": session["page_id"]},
            )
            assert result.status == 503
        finally:
            await client.close()

    asyncio.run(check())


# 点云独立唤醒；消费暂停保留连接，恢复确认后继续传输，超龄错误仍可诊断。
def test_cloud_stream_wakes_without_state_tick_and_bounds_unconsumed_frames():
    import time

    class BurstDisplays:
        def __init__(self):
            self.frames, self.listeners = [], set()

        def add_listener(self, notify):
            self.listeners.add(notify)

        def remove_listener(self, notify):
            self.listeners.discard(notify)

        def displays(self, revisions=None):
            return [
                dict(frame)
                for frame in self.frames
                if frame["revision"] > (revisions or {}).get(frame["layer_id"], 0)
            ]

        def append(self, layer, revision, **overrides):
            self.frames.append(
                {
                    "kind": "display",
                    "layer_id": layer,
                    "revision": revision,
                    "type": "sensor_msgs/msg/PointCloud2",
                    "received_at": time.monotonic(),
                    "message": {"width": 1, "height": 1},
                    **overrides,
                }
            )
            for notify in self.listeners:
                notify()

    async def check():
        client, _, server = await make_client()
        displays = server.displays = BurstDisplays()
        server.profile["budgets"].update(
            display_hz=1, client_ack_seconds=0.1, max_unacked_displays=4
        )
        try:
            response = await client.get("/api/v1/session")
            session = await response.json()
            headers = {"Cookie": "g1_session=" + response.cookies["g1_session"].value}
            ws = await client.ws_connect(
                "/api/v1/stream?view=raw&client_id=" + session["page_id"], headers=headers
            )
            assert (await ws.receive_json(timeout=2))["kind"] == "state"
            displays.append("cloud", 1)  # processed 数据不进入 raw 连接。
            for revision in range(1, 4):
                displays.append("raw_cloud", revision)
            import json
            import struct

            async def receive_batch():
                response = await ws.receive(timeout=0.5)
                if isinstance(response.data, str):
                    return [json.loads(response.data)]
                size = struct.unpack_from("<I", response.data, 4)[0]
                return json.loads(response.data[8 : 8 + size])["displays"]

            frames = await receive_batch()
            assert [item["revision"] for item in frames] == [1, 2, 3]
            assert all(item["layer_id"] == "raw_cloud" for item in frames)
            await ws.send_json({"kind": "display_ack", "sequence": 1})
            await asyncio.sleep(0.15)
            displays.append("raw_cloud", 4)
            assert (await ws.receive_json(timeout=0.5))["revision"] == 4
            await asyncio.sleep(0.15)
            displays.append("raw_cloud", 5)
            # 未确认消息超时仅暂停发送，避免浏览器场景因短时卡顿反复重建。
            with pytest.raises(asyncio.TimeoutError):
                await ws.receive(timeout=0.1)
            assert not ws.closed
            await ws.send_json({"kind": "display_ack", "sequence": 2})
            displays.append("raw_cloud", 6)
            resumed = await receive_batch()
            assert [item["revision"] for item in resumed] == [5, 6]
            assert all(item["stream_dropped_frames"] == 0 for item in resumed)
            await ws.send_json({"kind": "display_ack", "sequence": 3})
            displays.append(
                "raw_cloud",
                7,
                received_at=time.monotonic() - 2,
                error="missing_sensor TF missing",
                message=None,
            )
            assert (await ws.receive_json(timeout=0.5))["error"] == "missing_sensor TF missing"
            await ws.send_json({"kind": "display_ack", "sequence": 4})
            displays.append(
                "raw_cloud", 8, received_at=time.monotonic() - 0.4, converted_at=time.monotonic()
            )
            assert (await ws.receive_json(timeout=0.5))["revision"] == 8
            await ws.close()
        finally:
            await client.close()

    asyncio.run(check())


class QueueGateway(Gateway):
    """记录队列编辑并按预设回执结束 Future，不建立 ROS 节点。"""

    def __init__(self):
        super().__init__()
        self.calls = []
        self.accept = True
        self.failure = None

    def manage_queue(self, operation, waypoint_id="", pose=None, ids=()):
        import concurrent.futures

        self.calls.append((operation, waypoint_id, pose, list(ids)))
        future = concurrent.futures.Future()
        if self.failure:
            future.set_exception(self.failure)
        else:
            future.set_result(
                {
                    "accepted": self.accept,
                    "reason": "intermediate_added" if self.accept else "intermediate_capacity",
                    "state": {"revision": len(self.calls), "intermediates": [], "final": None},
                }
            )
        return future


# 建立带队列替身的服务器和一个有效页面会话，返回客户端、网关与请求头。
async def make_queue_client():
    profile = load_profile(Path(__file__).parents[1] / "config" / "observe.yaml")
    profile["goals"]["enabled"] = True
    gateway = QueueGateway()
    server = ConsoleServer(gateway, Displays(), profile, "/missing/web")
    client = TestClient(TestServer(server.app))
    await client.start_server()
    profile["allowed_hosts"].append(client.host + ":" + str(client.port))
    response = await client.get("/api/v1/session")
    session = await response.json()
    headers = {
        "Cookie": "g1_session=" + response.cookies["g1_session"].value,
        "X-G1-Token": session["session_token"],
        "X-G1-Page": session["page_id"],
    }
    return client, gateway, server, headers


# 校验点位参数、去重重放、队列拒绝与服务不可用的 HTTP 语义。
def test_waypoint_queue_requests_are_validated_replayed_and_reported():
    async def check():
        client, gateway, server, headers = await make_queue_client()
        try:
            point = {
                "request_id": "q-1", "operation": "add_intermediate", "waypoint_id": "P1",
                "frame": "map", "x": 3.0, "y": -2.0, "z": 0.0, "yaw": 0.5,
            }
            for _ in range(2):
                response = await client.post("/api/v1/queue", json=point, headers=headers)
                assert response.status == 200
                reply = await response.json()
                assert reply["accepted"] is True and reply["reason"] == "intermediate_added"
            assert gateway.calls == [("add_intermediate", "P1", (3.0, -2.0, 0.0, 0.5), [])]

            invalid = [
                {**point, "request_id": "q-2", "operation": "teleport"},
                {**point, "request_id": "q-3", "waypoint_id": "bad id"},
                {**point, "request_id": "q-4", "waypoint_id": ""},
                {**point, "request_id": "q-5", "frame": "odom"},
                {**point, "request_id": "q-6", "x": float("nan")},
                {**point, "request_id": "q-7", "x": 1e9},
                {**point, "request_id": "q-8", "y": True},
                {"request_id": "q-9", "operation": "remove", "ids": []},
                {"request_id": "q-10", "operation": "remove", "ids": ["a", "a"]},
                {"request_id": "q-11", "operation": "remove", "ids": ["a b"]},
                {"request_id": "q-12", "operation": "remove", "ids": list("abcdef")},
                {"operation": "clear"},
            ]
            for body in invalid:
                response = await client.post("/api/v1/queue", data=__import__("json").dumps(body),
                                             headers={**headers, "Content-Type": "application/json"})
                assert response.status == 400, body
            assert len(gateway.calls) == 1

            response = await client.post(
                "/api/v1/queue", json={"request_id": "q-13", "operation": "remove", "ids": ["P1"]},
                headers=headers)
            assert response.status == 200
            response = await client.post(
                "/api/v1/queue", json={"request_id": "q-14", "operation": "clear"}, headers=headers)
            assert response.status == 200
            assert gateway.calls[-2:] == [("remove", "", None, ["P1"]), ("clear", "", None, [])]

            gateway.accept = False
            rejected = await client.post(
                "/api/v1/queue", json={**point, "request_id": "q-15", "waypoint_id": "P2"}, headers=headers)
            assert rejected.status == 409
            assert (await rejected.json())["reason"] == "intermediate_capacity"

            gateway.failure = RuntimeError("waypoint queue service is not available")
            unavailable = await client.post(
                "/api/v1/queue", json={**point, "request_id": "q-16", "waypoint_id": "P3"}, headers=headers)
            assert unavailable.status == 503

            denied = await client.post(
                "/api/v1/queue", json=point, headers={k: v for k, v in headers.items() if k != "X-G1-Token"})
            assert denied.status == 403
            server.profile["goals"]["queue"]["enabled"] = False
            disabled = await client.post(
                "/api/v1/queue", json={**point, "request_id": "q-17"}, headers=headers)
            assert disabled.status == 403
        finally:
            await client.close()

    asyncio.run(check())
