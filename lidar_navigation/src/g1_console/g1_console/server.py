# 同源 HTTP/WS 适配：页面身份与写请求在 HTTP 检查，目标发布通过 ROS 网关执行。
"""Same-origin HTTP/WS adapter. ROS owns localization and navigation processing."""

import argparse
import asyncio
from collections import OrderedDict
import concurrent.futures
import json
import logging
import math
import os
from pathlib import Path
import re
import secrets
import threading
import time
from urllib.parse import urlsplit

from aiohttp import web
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.executors import SingleThreadedExecutor
from .configuration import load_profile
from .plot import PlotGateway, is_denied
from .ros_gateway import RosGateway, DisplayGateway
from .stream_flow import DisplayFlow, display_selection, StreamShares, priority_displays
from .stream_packet import DisplayBatch, encode_display
from .cloud_delivery import CloudDelivery

# Foxy 的发行版 aiohttp 使用字符串 request key。
SESSION_KEY = "g1_session"
LOGGER = logging.getLogger(__name__)


# 失败帧只保留来源及时间契约，超大消息体或非法元数据不能阻止后续显示输入。
def display_error(envelope, reason):
    fields = (
        "kind",
        "layer_id",
        "topic",
        "type",
        "source_type",
        "frame",
        "received_at",
        "revision",
        "source_sequence",
        "converted_at",
        "age_seconds",
        "stream_dropped_frames",
    )
    return {
        **{key: envelope[key] for key in fields if key in envelope},
        "message": None,
        "transform": None,
        "error": reason,
    }


class ConsoleServer:
    # 保存 ROS 网关和页面会话缓存，注册固定 API 路由及静态页面入口。
    def __init__(self, gateway, displays, profile, web_root, plots=None):
        self.gateway, self.displays, self.profile = gateway, displays, profile
        self.plots = plots
        if hasattr(displays, "enable_demand"):
            displays.enable_demand()
        # 持有活动遥测流的页面，曲线订阅只允许这些页面创建，WS 断开时统一释放。
        self.live_pages = set()
        self.web_root = Path(web_root)
        # 浏览器 cookie 归属会话；每个标签页再使用独立 owner 与 token。
        self.sessions = OrderedDict()
        self.pages = OrderedDict()
        self.goals = OrderedDict()
        self.queue_requests = OrderedDict()
        self.clients = set()
        self.bandwidth = StreamShares(profile["budgets"]["cloud_stream_bytes_per_second"])
        self.access_token = os.getenv("G1_CONSOLE_ACCESS_TOKEN", "")

        # HTTP 仅注册固定写入口，WebSocket 专门发送只读遥测。
        self.app = web.Application(client_max_size=32768, middlewares=[self.guard])
        routes = [
            web.get("/api/v1/session", self.session),
            web.get("/api/v1/config", self.config),
            web.get("/api/v1/clock", self.clock),
            web.get("/api/v1/state", self.state),
            web.get("/api/v1/capabilities", self.capabilities),
            web.get("/api/v1/topics", self.topics),
            web.get("/api/v1/stream", self.stream),
            web.get("/api/v1/tf", self.tf_tree),
            web.get("/api/v1/plots", self.plot_info),
            web.post("/api/v1/plots/subscribe", self.plot_subscribe),
            web.post("/api/v1/plots/unsubscribe", self.plot_unsubscribe),
            web.post("/api/v1/goals", self.goal),
            web.post("/api/v1/queue", self.queue),
            web.get("/{path:.*}", self.static_file),
        ]
        self.app.add_routes(routes)

    # 先检查 Host/Origin，再校验 cookie 与页面归属；写请求另查 token 和 JSON 类型，异常转为 JSON。
    @web.middleware
    async def guard(self, request, handler):
        try:
            if request.host not in self.profile["allowed_hosts"]:
                raise web.HTTPForbidden(reason="Host is not allowed")
            origin = request.headers.get("Origin")
            if origin and (
                urlsplit(origin).scheme not in ("http", "https")
                or urlsplit(origin).netloc != request.host
            ):
                raise web.HTTPForbidden(reason="Origin must match Host")

            # 同源检查后再验证 cookie、页面归属和写请求 token。
            if request.path.startswith("/api/") and request.path != "/api/v1/session":
                sid = request.cookies.get("g1_session", "")
                session = self.sessions.get(sid)
                page_id = (
                    request.query.get("client_id")
                    if request.path.endswith("/stream")
                    else request.headers.get("X-G1-Page")
                )
                page = self.pages.get(page_id)
                if (
                    not session
                    or not page
                    or page["sid"] != sid
                    or time.monotonic() - session["created"] > 3600
                ):
                    raise web.HTTPUnauthorized(reason="console page session required")
                request[SESSION_KEY] = page
                if request.method == "POST":
                    if not secrets.compare_digest(
                        request.headers.get("X-G1-Token", ""), page["token"]
                    ):
                        raise web.HTTPForbidden(reason="invalid session token")
                    if request.content_type != "application/json":
                        raise web.HTTPUnsupportedMediaType(reason="application/json required")
            response = await handler(request)
            response.headers["Cache-Control"] = "no-store"
            response.headers["X-Content-Type-Options"] = "nosniff"
            return response
        except web.HTTPException as exc:
            return web.json_response({"error": exc.reason}, status=exc.status)
        except (ValueError, TypeError, KeyError) as exc:
            return web.json_response({"error": str(exc)}, status=400)

    # 验证可选访问凭据，复用有效 cookie 会话，为当前页面生成独立 owner、写 token 和 page_id。
    async def session(self, request):
        if self.access_token and not secrets.compare_digest(
            request.headers.get("X-G1-Access-Token", ""), self.access_token
        ):
            raise web.HTTPUnauthorized(reason="access token required")
        sid = request.cookies.get("g1_session", "")
        session = self.sessions.get(sid)
        if session is None or time.monotonic() - session["created"] > 3600:
            sid = secrets.token_urlsafe(24)
            session = {"created": time.monotonic()}
            self.sessions[sid] = session
            while len(self.sessions) > 32:
                self.sessions.popitem(last=False)

        # 同一 cookie 下新建标签页仍获得新的控制身份。
        page_id = secrets.token_urlsafe(18)
        page = {
            "token": secrets.token_urlsafe(32),
            "owner": "web:" + page_id,
            "sid": sid,
            "created": session["created"],
            "page_id": page_id,
        }
        self.pages[page_id] = page
        while len(self.pages) > 128:
            self.pages.popitem(last=False)
        response = web.json_response(
            {"session_token": page["token"], "owner": page["owner"], "page_id": page_id}
        )
        response.set_cookie(
            "g1_session",
            sid,
            httponly=True,
            samesite="Strict",
            secure=request.secure,
            max_age=3600,
        )
        return response

    # 返回当前 profile，使页面取得模式、显示图层、预算和目标发布配置。
    async def config(self, request):
        return web.json_response(self.profile)

    # 页面以请求往返时间校准单调时钟差，用于计算包含传输和主线程等待的链路年龄。
    async def clock(self, request):
        return web.json_response({"monotonic_seconds": time.monotonic()})

    # 按当前页面 owner 生成控制快照，使 can_control 反映该页是否可操作机身。
    async def state(self, request):
        return web.json_response(self.gateway.snapshot(request[SESSION_KEY]["owner"]))

    # 返回 ROS 动作目录，表单参数从目录中已解析的 schema 生成。
    async def capabilities(self, request):
        return web.json_response({"capabilities": self.gateway.capabilities()})

    # 读取当前 ROS 图的 Topic 名称、类型和发布端数量，作为只读数据检查列表。
    async def topics(self, request):
        topics = self.gateway.get_topic_names_and_types()
        return web.json_response(
            {
                "topics": [
                    {
                        "name": name,
                        "types": types,
                        "publishers": self.gateway.count_publishers(name),
                        # 点云、图像等大消息通过图层显示，页面据此禁用曲线订阅入口。
                        "plottable": not all(is_denied(item) for item in types),
                    }
                    for name, types in topics
                ]
            }
        )

    # 返回显示节点 TF Buffer 中的 frame 树；没有任何 TF 时为空列表。
    async def tf_tree(self, request):
        return web.json_response(
            {"fixed_frame": self.profile["fixed_frame"], "frames": self.displays.tf_tree()}
        )

    # 确认曲线网关已启用，返回它以便调用方提交订阅请求。
    def require_plots(self):
        if self.plots is None:
            raise web.HTTPServiceUnavailable(reason="plot gateway is not running")
        return self.plots

    # 返回当前页面持有的曲线话题、字段与限额。
    async def plot_info(self, request):
        return web.json_response(self.require_plots().info(request[SESSION_KEY]["page_id"]))

    # 等待 executor 线程处理订阅请求；超过期限按网关超时报告。
    @staticmethod
    async def plot_result(future):
        try:
            return await asyncio.wait_for(asyncio.wrap_future(future), timeout=3.0)
        except asyncio.TimeoutError:
            raise web.HTTPGatewayTimeout(reason="plot gateway did not answer in time")

    # 为拥有活动遥测流的页面持有一个只读话题；校验、限额和类型检查在曲线网关内完成。
    async def plot_subscribe(self, request):
        plots, page_id = self.require_plots(), request[SESSION_KEY]["page_id"]
        if page_id not in self.live_pages:
            raise web.HTTPConflict(reason="open the telemetry stream before subscribing")
        body = await request.json()
        if not isinstance(body, dict) or not isinstance(body.get("topic"), str):
            raise ValueError("topic must be a string")
        # Body upload and the ROS future both yield to WS cleanup. A departed
        # page must not recreate a subscription after its release was queued.
        if page_id not in self.live_pages:
            raise web.HTTPConflict(reason="telemetry stream closed while reading plot request")
        try:
            result = await self.plot_result(plots.subscribe(body["topic"], page_id))
        except (web.HTTPGatewayTimeout, asyncio.CancelledError):
            # The executor can already be running the subscribe. Queue an
            # ordered release for this page/topic without touching its peers.
            plots.unsubscribe(body["topic"], page_id)
            raise
        if page_id not in self.live_pages:
            plots.release(page_id)
            raise web.HTTPConflict(reason="telemetry stream closed while subscribing")
        return web.json_response(result)

    # 释放当前页面对一个曲线话题的持有。
    async def plot_unsubscribe(self, request):
        plots, page_id = self.require_plots(), request[SESSION_KEY]["page_id"]
        body = await request.json()
        if not isinstance(body, dict) or not isinstance(body.get("topic"), str):
            raise ValueError("topic must be a string")
        return web.json_response(await self.plot_result(plots.unsubscribe(body["topic"], page_id)))

    # 从 JSON 对象中提取 1 至 128 字符的有限标识，供 ROS 回执关联和请求去重。
    @staticmethod
    def request_id(body):
        if not isinstance(body, dict):
            raise ValueError("JSON body must be an object")
        request_id = body.get("request_id", "")
        if not isinstance(request_id, str) or not re.fullmatch(
            r"[A-Za-z0-9_.:-]{1,128}", request_id
        ):
            raise ValueError("request_id must contain 1..128 identifier characters")
        return request_id

    # 检查开关、坐标系、有限坐标和范围，按页面与 request_id 去重后发布一次目标并缓存回执。
    async def goal(self, request):
        config = self.profile["goals"]
        if not config["enabled"]:
            raise web.HTTPForbidden(reason="goal publishing is disabled by profile")
        body = await request.json()
        request_id = self.request_id(body)
        if body.get("frame", body.get("frame_id")) != config["frame"]:
            raise ValueError("goal frame must match configured frame")
        coordinates = [body.get(key, 0.0) for key in ("x", "y", "z", "yaw")]
        if any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in coordinates
        ):
            raise ValueError("goal coordinates must be finite numbers")
        if any(abs(v) > config.get("max_abs_position_m", 100.0) for v in coordinates[:3]):
            raise ValueError("goal is outside configured display bounds")

        # 目标按页面与 request_id 去重，回执仅表示 Topic 已发布。
        identity = (request[SESSION_KEY]["owner"], request_id)
        if identity not in self.goals:
            message = self.gateway.publish_goal(*map(float, coordinates))
            self.goals[identity] = {
                "status": "published",
                "request_id": request_id,
                "topic": config["topic"],
                "message": message,
                "navigation_result": "not_evaluated",
            }
            # 每个目标只保留发布结果，不创建到达判定；跨页面请求由 owner 区分。
            while len(self.goals) > 200:
                self.goals.popitem(last=False)
        return web.json_response(self.goals[identity], status=202)

    # 把页面提交的 map 位姿检查为有限数；范围沿用目标入口，窗口越界由规划器拒绝。
    def waypoint_pose(self, body, config):
        if body.get("frame", body.get("frame_id")) != config["frame"]:
            raise ValueError("waypoint frame must match configured frame")
        coordinates = [body.get(key, 0.0) for key in ("x", "y", "z", "yaw")]
        if any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in coordinates
        ):
            raise ValueError("waypoint coordinates must be finite numbers")
        if any(abs(v) > config.get("max_abs_position_m", 100.0) for v in coordinates[:3]):
            raise ValueError("waypoint is outside configured display bounds")
        return tuple(float(v) for v in coordinates)

    # 中间点与终点队列编辑：添加中间点、设置终点、按 ID 删除、清空；回执含队列状态。
    async def queue(self, request):
        config = self.profile["goals"]
        queue_config = config.get("queue", {})
        if not config["enabled"] or not queue_config.get("enabled"):
            raise web.HTTPForbidden(reason="waypoint queue is disabled by profile")
        body = await request.json()
        request_id = self.request_id(body)
        operation = body.get("operation")
        if operation not in ("add_intermediate", "set_final", "remove", "clear"):
            raise ValueError("operation must be add_intermediate, set_final, remove or clear")
        identifier = r"[A-Za-z0-9_.:-]{1,64}"
        waypoint_id, pose, ids = "", None, []
        if operation in ("add_intermediate", "set_final"):
            waypoint_id = body.get("waypoint_id", "")
            if not isinstance(waypoint_id, str) or not re.fullmatch(identifier, waypoint_id):
                raise ValueError("waypoint_id must contain 1..64 identifier characters")
            pose = self.waypoint_pose(body, config)
        elif operation == "remove":
            ids = body.get("ids")
            if (
                not isinstance(ids, list)
                or not 1 <= len(ids) <= 5
                or len(set(ids)) != len(ids)
                or any(not isinstance(item, str) or not re.fullmatch(identifier, item) for item in ids)
            ):
                raise ValueError("ids must be 1..5 unique identifiers")

        # 同一页面与 request_id 只提交一次，重复请求返回原回执。
        identity = (request[SESSION_KEY]["owner"], request_id)
        if identity in self.queue_requests:
            reply, status = self.queue_requests[identity]
            return web.json_response(reply, status=status)
        try:
            future = self.gateway.manage_queue(operation, waypoint_id, pose, ids)
            result = await asyncio.wait_for(asyncio.wrap_future(future), timeout=3.0)
        except asyncio.TimeoutError:
            raise web.HTTPGatewayTimeout(reason="waypoint queue did not answer in time")
        except (ValueError, RuntimeError) as error:
            raise web.HTTPServiceUnavailable(reason=str(error))
        reply = {
            "request_id": request_id,
            "operation": operation,
            "accepted": result["accepted"],
            "reason": result["reason"],
            "state": result["state"],
        }
        status = 200 if result["accepted"] else 409
        self.queue_requests[identity] = (reply, status)
        while len(self.queue_requests) > 200:
            self.queue_requests.popitem(last=False)
        return web.json_response(reply, status=status)

    # 建立只读 WebSocket，为每个客户端分别追踪已发送的事件序号和图层 revision。
    async def stream(self, request):
        if len(self.clients) >= self.profile["budgets"]["max_clients"]:
            raise web.HTTPServiceUnavailable(reason="telemetry client limit reached")
        view = request.query.get("view")
        if view and view not in {item["id"] for item in self.profile.get("views", [])}:
            raise ValueError("unknown display view")
        selected = {
            layer["id"] for layer in self.profile["layers"] if not view or layer.get("view") == view
        }
        allowed_layers = set(selected)
        explicit = request.query.get("demand") == "explicit"
        if explicit:
            selected.clear()
        layers_by_id = {layer["id"]: layer for layer in self.profile["layers"]}
        continuous = {
            layer["id"]
            for layer in self.profile["layers"]
            if layer["type"] in ("livox_ros_driver2/msg/CustomMsg", "sensor_msgs/msg/PointCloud2")
            and (layer.get("style", {}).get("decay_seconds", 1.5) > 0
                 or layer["id"] in {"raw_cloud", "cloud"})
        }
        ws = web.WebSocketResponse(heartbeat=20, max_msg_size=1024, compress=True)
        self.clients.add(ws)
        page_id = request[SESSION_KEY]["page_id"]
        self.live_pages.add(page_id)
        try:
            await ws.prepare(request)
        except Exception:
            # 浏览器在握手中离开时释放预留名额，避免后续连接一直被客户端上限拒绝。
            self.clients.discard(ws)
            self.live_pages.discard(page_id)
            raise
        revisions, sequence, cursors = {}, 0, {}
        timeout = self.profile["budgets"]["client_timeout_seconds"]
        wake = asyncio.Event()
        loop = asyncio.get_running_loop()
        notify = lambda: loop.call_soon_threadsafe(wake.set)
        self.displays.add_listener(notify)
        stream_dropped = {}
        last_layer = None
        flow = DisplayFlow(
            self.profile["budgets"]["max_unacked_displays"],
            self.profile["budgets"]["client_ack_seconds"],
        )
        delivery = CloudDelivery(self.profile["budgets"]["cloud_stream_bytes_per_second"])
        stream_owner = id(ws)
        demand_generation = 0
        wire = {"bytes": 0, "packets": 0}

        def update_demand():
            views = {layers_by_id[key].get("view", "raw") for key in selected}
            self.bandwidth.select(stream_owner, views, time.monotonic())
            if hasattr(self.displays, "set_demand"):
                self.displays.set_demand(stream_owner, selected)

        update_demand()

        # 每次发送都有期限，慢客户端不会持续占用显示通路。
        # 点云采用二进制包，其他信封采用 JSON；编码拒绝非法浮点负载。
        async def send(payload, paced=False, layer_ids=None, generation=None):
            packet = payload if isinstance(payload, (bytes, str)) else encode_display(payload)
            if paced and generation != demand_generation:
                return False
            if paced and explicit:
                size = len(packet) if isinstance(packet, bytes) else len(packet.encode("utf-8"))
                while not ws.closed:
                    if generation != demand_generation or not layer_ids <= selected:
                        return False
                    delay = self.bandwidth.delay(stream_owner, size, time.monotonic())
                    if delay is None:
                        return False
                    if delay == 0:
                        break
                    await asyncio.sleep(min(0.02, delay))
            if paced:
                sent_at = time.monotonic()
                sequence_id = flow.sent(sent_at)
                delivery.sent(sequence_id, sent_at)
            operation = ws.send_bytes(packet) if isinstance(packet, bytes) else ws.send_str(packet)
            await asyncio.wait_for(operation, timeout=timeout)
            wire["bytes"] += len(packet) if isinstance(packet, bytes) else len(packet.encode("utf-8"))
            wire["packets"] += 1
            return True

        # 每周期先验证会话寿命，再发送状态、新事件和 revision 更新的图层，避免重复发送未变数据。
        async def transmit():
            nonlocal sequence, last_layer
            period = 1.0 / self.profile["budgets"]["display_hz"]
            deadline = 0.0
            initial = True
            state_deadline = 0.0
            while not ws.closed:
                wake.clear()
                page = request[SESSION_KEY]
                if (
                    page["page_id"] not in self.pages
                    or page["sid"] not in self.sessions
                    or time.monotonic() - page["created"] > 3600
                ):
                    await ws.close(code=1008, message=b"console session expired")
                    return
                now = time.monotonic()
                # 消费变慢时暂停当前连接，保留浏览器场景；确认恢复后追赶有界的新数据。
                if flow.full or flow.expired(now):
                    try:
                        await asyncio.wait_for(wake.wait(), timeout=period)
                    except asyncio.TimeoutError:
                        pass
                    continue
                if now >= deadline:
                    deadline = now + period
                    if (selected or initial or not explicit) and (initial or now >= state_deadline):
                        state_deadline = now + (1.0 if explicit else period)
                        initial = False
                        state = self.gateway.snapshot(request[SESSION_KEY]["owner"])
                        state["stream"] = {
                            "selected_layer_ids": sorted(selected),
                            "wire_bytes_per_second": int(self.bandwidth.rate(stream_owner)),
                            "gateway_wire_bytes_per_second": self.bandwidth.maximum,
                            "active_display_clients": len(self.bandwidth.clients),
                            "sent_bytes": wire["bytes"], "sent_packets": wire["packets"],
                            "view_weights": StreamShares.WEIGHTS,
                        }
                        await send({"kind": "state", "state": state})
                    for event in self.gateway.events_after(sequence):
                        await send({"kind": "event", "event": event})
                        sequence = event["sequence"]
                    if self.plots is not None:
                        for batch in self.plots.drain(page_id, cursors):
                            await send(batch)
                batch = DisplayBatch(
                    flow.sequence + 1, self.profile["budgets"]["max_message_bytes"]
                )
                batch_generation = demand_generation
                batch_revisions, batch_dropped = dict(revisions), dict(stream_dropped)
                batch_layers, batch_last_layer = set(), last_layer
                cloud_layers = max(1, len(selected & continuous))
                for display in priority_displays(
                    self.displays.displays(revisions) if selected else [], selected,
                    layers_by_id, last_layer, latest=explicit
                ):
                    if display["layer_id"] not in selected:
                        continue
                    if (
                        not display.get("error")
                        and display["layer_id"] in continuous
                        and time.monotonic() - display.get("converted_at", display["received_at"])
                        > self.profile["budgets"]["max_cloud_queue_seconds"]
                    ):
                        continue
                    if display["revision"] > batch_revisions.get(display["layer_id"], 0):
                        layer_id = display["layer_id"]
                        missed = 0
                        if (
                            display["type"] == "sensor_msgs/msg/PointCloud2"
                            and layer_id in batch_revisions
                        ):
                            missed = max(0, display["revision"] - batch_revisions[layer_id] - 1)
                        display["stream_dropped_frames"] = batch_dropped.get(layer_id, 0) + missed
                        display["age_seconds"] = max(0.0, time.monotonic() - display["received_at"])
                        remaining = (
                            self.profile["budgets"]["max_cloud_batch_bytes"] - batch.point_bytes
                        )
                        message = display.get("message") or {}
                        try:
                            if isinstance(message.get("data"), bytes):
                                if (
                                    message["width"] * message["height"]
                                    and remaining < message["point_step"]
                                ):
                                    if batch:
                                        break
                                    raise ValueError("point_step exceeds display batch byte budget")
                                display = delivery.sample(
                                    display,
                                    cloud_layers,
                                    remaining,
                                    rate_limited=layer_id in continuous,
                                    rate_budget=(self.bandwidth.rate(stream_owner) if explicit else None),
                                )
                            admitted = batch.append(display)
                        except (ValueError, TypeError, OverflowError) as exc:
                            display = display_error(display, "display encoding failed: " + str(exc))
                            admitted = batch.append(display)
                        if not admitted:
                            if batch:
                                break
                            display = display_error(
                                display, "encoded display exceeds message byte budget"
                            )
                            if not batch.append(display):
                                raise ValueError(
                                    "message byte budget cannot contain a display error"
                                )
                        # 所有预算通过后才提交游标及缺帧统计，未入批候选在下轮原样重试。
                        batch_dropped[layer_id] = batch_dropped.get(layer_id, 0) + missed
                        batch_revisions[layer_id] = display["revision"]
                        batch_layers.add(layer_id)
                        batch_last_layer = layer_id
                        if len(batch) >= self.profile["budgets"]["max_cloud_batch_frames"]:
                            break
                if batch:
                    if await send(batch.encode(), paced=True, layer_ids=batch_layers,
                                  generation=batch_generation):
                        # Demand can change while pacing. Commit only packets
                        # actually sent, so cancellation never consumes revisions.
                        for layer_id in batch_layers:
                            revisions[layer_id] = batch_revisions[layer_id]
                            stream_dropped[layer_id] = batch_dropped[layer_id]
                        last_layer = batch_last_layer
                # 点云新帧立即唤醒；超时只推进低频状态和曲线，不限制点云速率。
                try:
                    await asyncio.wait_for(
                        wake.wait(), timeout=max(period, deadline - time.monotonic())
                    )
                except asyncio.TimeoutError:
                    pass

        # 发送任务失败必须终止对应 WS，浏览器才能恢复，禁止活连接保留已停止的发送器。
        async def guarded_transmit():
            try:
                await transmit()
            except (asyncio.TimeoutError, ConnectionError) as exc:
                LOGGER.warning("telemetry send failed page=%s view=%s: %s", page_id, view, exc)
                await ws.close(code=1013, message=b"telemetry client is too slow")
            except Exception:
                LOGGER.exception(
                    "telemetry sender failed page=%s view=%s last_layer=%s",
                    page_id,
                    view,
                    last_layer,
                )
                await ws.close(code=1011, message=b"telemetry sender failed")

        task = asyncio.create_task(guarded_transmit())
        try:
            async for message in ws:
                # 仅接受固定的消费确认与只读图层选择，非法文本及命令关闭连接。
                if message.type == web.WSMsgType.TEXT:
                    try:
                        value = json.loads(message.data)
                        if isinstance(value, dict) and value.get("kind") == "display_layers":
                            wanted = display_selection(value, allowed_layers)
                            # 隐藏仍保留已发送游标；重新启用只从变化后的当前帧开始。
                            enabled = wanted - selected
                            for display in self.displays.displays({}):
                                layer_id = display["layer_id"]
                                if layer_id in enabled and layer_id in revisions:
                                    revisions[layer_id] = max(
                                        revisions[layer_id], display["revision"] - 1
                                    )
                            if wanted != selected:
                                demand_generation += 1
                            selected.clear()
                            selected.update(wanted)
                            update_demand()
                        else:
                            flow.acknowledge(value)
                            delivery.acknowledge(value["sequence"], time.monotonic())
                        wake.set()
                    except (ValueError, TypeError):
                        await ws.close(
                            code=1008, message=b"invalid display acknowledgement or layer selection"
                        )
        finally:
            # 接收循环结束后停止对应发送任务，避免断开的页面仍占用客户端名额。
            self.clients.discard(ws)
            self.bandwidth.select(stream_owner, set(), time.monotonic())
            if hasattr(self.displays, "release_demand"):
                self.displays.release_demand(stream_owner)
            self.displays.remove_listener(notify)
            self.live_pages.discard(page_id)
            if self.plots is not None:
                self.plots.release(page_id)
            task.cancel()
            try:
                await task
            except (asyncio.CancelledError, asyncio.TimeoutError, ConnectionError):
                pass
            await ws.close()
        return ws

    # 将 URL 路径解析到 web_root 内；没有扩展名的页面路由回退到 index.html，越界路径拒绝。
    async def static_file(self, request):
        relative = request.match_info["path"] or "index.html"
        path = (self.web_root / relative).resolve()
        try:
            path.relative_to(self.web_root.resolve())
        except ValueError:
            raise web.HTTPForbidden(reason="invalid static path")
        if not path.is_file():
            if "." not in relative:
                path = self.web_root / "index.html"
            if not path.is_file():
                raise web.HTTPNotFound(reason="build web/dist first or use Vite development server")
        return web.FileResponse(path)


# 解析服务器参数，启动控制与显示两个 ROS executor 线程，再运行 HTTP；退出时依次回收线程和节点。
def main(args=None):
    parser = argparse.ArgumentParser()
    share = Path(get_package_share_directory("g1_console"))
    parser.add_argument("--profile", default=str(share / "config" / "observe.yaml"))
    parser.add_argument("--web-root", default=str((share / "web" / "dist" / "index.html").resolve().parent))
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", default=8875, type=int)
    goal_mode = parser.add_mutually_exclusive_group()
    goal_mode.add_argument("--enable-goals", action="store_true", help="Enable planning goal publication only")
    goal_mode.add_argument("--disable-goals", action="store_true", help="Force read-only observation, overriding profile goals")
    options, ros_args = parser.parse_known_args(args)
    profile = load_profile(options.profile)
    if options.disable_goals:
        profile["goals"]["enabled"] = False
    elif options.enable_goals:
        profile["goals"]["enabled"] = True
    # 显式监听端口同时加入本机允许来源，保持开发端口配置一致。
    for hostname in ("localhost", "127.0.0.1"):
        host = f"{hostname}:{options.port}"
        if host not in profile["allowed_hosts"]:
            profile["allowed_hosts"].append(host)
    rclpy.init(args=ros_args)
    gateway, displays = RosGateway(profile), DisplayGateway(profile)
    plots = PlotGateway(profile)
    # ROS 目标发布、显示与曲线订阅分别 spin；HTTP 由 aiohttp 事件循环处理。
    executors = [SingleThreadedExecutor(), SingleThreadedExecutor()]
    executors[0].add_node(gateway)
    executors[1].add_node(displays)
    executors[1].add_node(plots)
    threads = [threading.Thread(target=executor.spin, daemon=True) for executor in executors]
    for thread in threads:
        thread.start()
    try:
        server = ConsoleServer(gateway, displays, profile, options.web_root, plots)
        web.run_app(server.app, host=options.host, port=options.port, print=None)
    finally:
        displays.close()
        for executor in executors:
            executor.shutdown(timeout_sec=2)
        for thread in threads:
            thread.join(timeout=2)
        plots.destroy_node()
        displays.destroy_node()
        gateway.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
