"""Navigation receipt changes shown to the operator during a running task."""

import asyncio
from dataclasses import dataclass


END_MESSAGES = {
    "completed": "任务已完成，LightNav 已请求停车，执行器已确认停止",
    "stopped": "任务已停止",
    "superseded": "任务已被新指令替换",
    "interrupted": "任务已中断",
    "execution_failed": "任务执行失败",
    "prediction_failed": "任务推理失败",
    "stop_unconfirmed": "任务停车未确认",
}


def notice_condition(receipt):
    state = receipt.get("state")
    reason = receipt.get("reason")
    if state == "waiting_amap":
        return "amap"
    if state == "waiting_localization":
        return "localization"
    if state == "waiting_frame" and reason in {"inference_timeout", "inference_disconnected"}:
        return reason
    if state == "waiting_trajectory" and reason and reason != "trajectory_exhausted":
        return "trajectory"
    if state == "tracking":
        return "tracking"
    return None


def with_reason(message, *reasons):
    details = "，".join(dict.fromkeys(str(reason) for reason in reasons if reason))
    return f"{message}（{details}）" if details else message


@dataclass
class _Watch:
    instruction: str
    preview: bool = False
    last_event: int = 0
    issue: tuple = ()
    localization_lost: bool = False
    query_unavailable: bool = False


class TaskNotices:
    def __init__(self, runtime, output):
        self.runtime = runtime
        self.output = output
        self.pending = {}
        self.worker = None

    def track(self, request_id, instruction, *, preview=False):
        self.pending.setdefault(request_id, _Watch(instruction, preview))
        if self.worker is None or self.worker.done():
            self.worker = asyncio.create_task(self.poll())

    def _show(self, request_id, message):
        watch = self.pending[request_id]
        self.output(f"{message} · {watch.instruction}（请求 {request_id}）")

    def _transition(self, request_id, receipt):
        watch = self.pending[request_id]
        condition = notice_condition(receipt)
        reason = receipt.get("reason")
        if condition == "tracking":
            if watch.issue:
                message = "定位已恢复，已接入新轨迹" if watch.localization_lost else "已恢复跟踪，已接入新轨迹"
                self._show(request_id, message)
            watch.issue = ()
            watch.localization_lost = False
        elif condition == "amap":
            # While paused, a fix can alternate between missing and stale on consecutive frames.
            if watch.issue and watch.issue[0] == "amap" and (reason != "amap_model_stop" or watch.issue[1] == reason):
                return
            watch.issue = (condition, reason)
            if reason == "amap_model_stop":
                stopped = "LightNav 已请求暂停预览" if watch.preview else "LightNav 已请求停车，执行器已确认停止"
                message = stopped + "。高德尚未确认到达，已保留任务，等待有效指引和新画面"
            elif reason == "waiting_heading":
                message = "等待手机更新机身朝向，已保留当前高德导航任务"
            else:
                message = with_reason("等待当前目的地的有效高德步行指引，已保留任务", reason)
            self._show(request_id, message)
        elif condition:
            issue = (condition, reason if condition == "trajectory" else receipt.get("odometry_source"))
            if watch.issue == issue:
                return
            watch.issue = issue
            if condition == "localization":
                watch.localization_lost = True
                source = {"lidar": "雷达定位", "body": "机身里程计"}.get(receipt.get("odometry_source"), "定位")
                message = f"等待{source}恢复，已保留任务"
            elif condition == "inference_timeout":
                message = "LightNav 推理超时，正在重连"
            elif condition == "inference_disconnected":
                message = "LightNav 连接中断，已保留任务，正在重连"
            elif reason in {"capture_pose_unavailable", "capture_outside_history"}:
                message = "未找到与拍摄时刻匹配的位姿，正在等待新轨迹"
            else:
                message = "本轮轨迹未能接入，正在等待新轨迹"
            self._show(request_id, with_reason(message, reason))

    def observe(self, request_id, receipt):
        watch = self.pending.get(request_id)
        if watch is None:
            return
        if not receipt.get("ok"):
            error = receipt.get("error") or receipt.get("reason")
            if error == "request_id_unknown":
                self._show(request_id, "已无法查询此任务的最终状态")
                del self.pending[request_id]
            elif not watch.query_unavailable:
                watch.query_unavailable = True
                self._show(request_id, with_reason("暂时无法查询导航状态，正在重试", error))
            return
        if receipt.get("request_id") != request_id:
            return
        if watch.query_unavailable:
            watch.query_unavailable = False
            self._show(request_id, "导航状态查询已恢复")
        for event in receipt.get("notice_events", ()):
            event_id = event["id"]
            if event_id <= watch.last_event:
                continue
            if event_id > watch.last_event + 1:
                self._show(request_id, "部分较早的导航状态已无法补读")
            watch.last_event = event_id
            self._transition(request_id, event)
        self._transition(request_id, receipt)
        state = receipt.get("state")
        message = END_MESSAGES.get(state)
        if message:
            reason = receipt.get("reason")
            if state == "completed" and reason == "amap_arrived":
                message = ("高德已确认到达目的地，航点预览已完成" if watch.preview else
                           "高德已确认到达目的地，执行器已确认停止，任务已完成")
            elif state == "completed" and watch.preview:
                message = "航点预览已完成，LightNav 已请求停车"
            elif state == "stopped" and reason == "manual_takeover":
                message = "任务已停止，手柄已接管"
            elif state in {"execution_failed", "interrupted", "prediction_failed", "stop_unconfirmed", "stopped"}:
                cancel_reason = (receipt.get("cancel_reply") or {}).get("reason") if state == "stop_unconfirmed" else None
                message = with_reason(message, reason, cancel_reason)
            self._show(request_id, message)
            del self.pending[request_id]

    async def poll(self):
        while self.pending:
            await asyncio.sleep(0.5)
            for request_id in tuple(self.pending):
                try:
                    receipt = await self.runtime.query(request_id, quiet=True)
                except Exception as exc:
                    receipt = {"ok": False, "error": type(exc).__name__}
                self.observe(request_id, receipt)

    async def close(self):
        if self.worker is not None:
            self.worker.cancel()
            await asyncio.gather(self.worker, return_exceptions=True)
        self.pending.clear()
