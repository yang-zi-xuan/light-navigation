"""Fixed camera mounting reference and a legacy explicit state-only helper."""
from __future__ import annotations

import asyncio
import json
import time


STATE_MARKER = "[Pocket 3 初始云台状态]"
MOUNTING_CONTEXT = """[Pocket 3 安装与方向参考]
相机离地约 1550 毫米（1.55 米，用户提供的安装高度）。Pocket 3 有独立云台，转动相机不会转动机器人身体。
在当前安装下，pan_deg=0、tilt_deg=0 可作为大致水平的相机朝向参考；pan=0 是否严格对齐机器人正前方尚未做外参标定。这是固定的安装与角度基准，不表示相机当前恰好处于该方向，也不表示程序会自动归零。
按当前安装和返回画面的实拍对比：pan_deg 增大，视野向右；减小，视野向左。tilt_deg 增大，镜头抬头、视野向上；减小，镜头低头、视野向下，可查看更多近处地面。固定景物在图像中的移动方向相反：向右看时景物向左移，抬头时景物向下移。
例如 tilt_deg≈20 表示相对上述近似水平参考抬头约 20°，不能当作水平前视；看近处地面可考虑负俯仰角，仍须遵守本轮实时可写范围。
相对于机器人机身的粗略空间概念：
这里只为描述方向，约定机身前方为 +x、左方为 +y、上方为 +z，因此右方是 -y；这是机身相对方向，不是地图的东南西北，也不要与摇杆 lx、ly 的命名混为一谈。以下例子假设机器人近似直立，暂把 pan=0 当作机身前方附近、tilt=0 当作水平附近；当前仍有未知安装零偏，不能当作已标定的相机到机身坐标变换。
水平 pan 的直观含义：约 -30° 看左前方，0° 看前方附近，+30° 看右前方，+60° 更偏向右侧，+90° 看右侧，+135° 看右后方，+180° 看后方附近。角度增加是沿右转方向扫视；这些是解释例子，是否可到达仍以本次实时 controls 的范围为准。
俯仰 tilt 的直观含义：约 0° 看接近地平线，+20° 在当前水平朝向上抬头约 20°，-20° 斜向下看地面，-45° 明显低头看更近的地面，接近 -90° 看相机正下方附近。只有同一水平朝向、直立且近似平地时，低头更多才通常看到更近的地面；不能据角度直接给任意物体估出米制距离。接近正上方或正下方时，pan 对图像中心视线的水平朝向已不再有明确意义。
组合理解：pan≈+90°、tilt≈0° 时，图像中心大致朝机器人右侧；pan≈+90°、tilt≈-30° 时，大致朝右下方；pan≈+180°、tilt≈0° 时，大致朝后方。它们描述的是图像中心光轴，目标偏离图像中心时还需要结合画面判断；目标位于侧向图的中心不代表它在机身正前方。
这些参数是绝对目标角：例如从 pan=30° 改到 60°，是大致再向右转 30°，不是再转 60°；从 tilt=-20° 改到 -45°，是大致再低头 25°。解释当前画面时使用与该新图相对应的实际回读角度，不能把请求角、旧回读或旧图当作已实现的当前方向；回读本身也不是独立的物理位姿测量。
横滚 roll 主要表示画面绕视线侧倾，不能把画面里的上、下、左、右直接当作机身方向。前面景物向左移、向下移的例子主要针对近水平画面；明显横滚或机身倾斜时，景物变化可能同时落在图像两个轴上。roll 当前只读，未提供横滚/俯仰联合补偿；不要假定正负 roll 对应某个未经确认的画面旋转方向，也不要声称程序已经完成这种补偿。机器人机身转动或倾斜后，这些视线对应的世界方向也可能改变，应结合新图和新回读重新判断，不把旧图和旧角度继续当作当前世界方向。
转动范围与接口限制（角度单位均为度，2026-11-01 核对）：
当前机器人 USB/MCP 接口报告：水平 pan_deg 为 -35°～215°，俯仰 tilt_deg 为 -90°～90°，两者命令步长均为 1°。横滚 roll_deg 的只读回读范围为 -30°～30°、分辨率 1°；这是读取接口报告范围，不是横滚机械极限。当前接入没有横滚控制参数，不能通过 observe_pocket3_at 或 set_pocket3_control 设置横滚。
以上本机范围用于安装参考。observe_pocket3_at 内部会读取新鲜 controls 并检查 minimum、maximum、step、writable，不要求模型先单独调用 observe_pocket3_state；需要当前角度或独立控制时可按需查询状态。实时接口与静态说明不一致时遵守实时接口，状态缺失或无效时不能用官网范围代替。
DJI 官方标注的可控范围：水平 Pan -235°～58°，俯仰 Tilt -120°～70°，横滚 Roll -45°～45°。官方机械范围：Pan -240°～63°，Tilt -180°～98°，Roll -220°～63°。这些是厂商口径的能力与结构行程参考，与本机 USB 角度口径不能直接混用、平移换算或作为指令上限；机械范围不代表当前工具可以控制到该位置。
官方参数来源：https://www.dji.com/osmo-pocket-3/specs
需要知道当前实际朝向时，按需调用 observe_pocket3_state 读取新鲜状态中的 controls；不自动把逐时云台状态追加到每轮上下文。角度是设备绝对目标，不是相对增量；相对转动需用当前角度加上增量。安装高度与方向参考用于粗略理解画面，不能代替精确相机标定、米制深度或机器人机身位姿；重新安装后需重新确认方向。
[/Pocket 3 安装与方向参考]"""
_FIELDS = ("ok", "available", "connected", "valid", "fresh", "stamp_ns", "receive_time_ns",
           "age_ms", "source_age_ms", "angle_reference", "timestamp_source", "roll_deg",
           "zoom_ratio", "error")


async def pocket3_initial_context(sensor_server) -> str:
    try:
        result = await asyncio.wait_for(sensor_server.call_tool("observe_pocket3_state", {}), timeout=2.0)
        blocks = getattr(result, "content", None)
        if blocks is None and isinstance(result, dict):
            blocks = result.get("content", [])
        state = None
        for block in blocks or []:
            text = block.get("text") if isinstance(block, dict) else getattr(block, "text", None)
            if not text:
                continue
            candidate = json.loads(text)
            if isinstance(candidate, dict):
                state = candidate
                break
        if state is None:
            raise ValueError("Pocket 3 state tool returned no state object")
        compact = {key: state[key] for key in _FIELDS if key in state}
        compact.setdefault("ok", False)
        compact["controls"] = {
            axis: {key: descriptor[key] for key in ("value", "minimum", "maximum", "step", "unit", "writable")
                   if key in descriptor}
            for axis in ("pan_deg", "tilt_deg", "zoom_ratio", "zoom_raw")
            if isinstance((descriptor := (state.get("controls") or {}).get(axis)), dict)}
        if getattr(result, "is_error", getattr(result, "isError", False)) or isinstance(result, dict) and result.get("isError"):
            compact.update(ok=False, error=state.get("error") or "Pocket 3 state tool failed")
        # Validate the bounded state projection before adding it to a prompt.
        json.dumps(compact, allow_nan=False)
    except asyncio.CancelledError:
        raise
    except Exception as exc:
        compact = {"ok": False, "available": False, "fresh": False,
                   "error": "Pocket 3 state unavailable: " + type(exc).__name__}
    compact.update(prefetched_at_unix_ns=time.time_ns(), prefetched_at_monotonic_ns=time.monotonic_ns())
    return (STATE_MARKER + "\n" + json.dumps(compact, ensure_ascii=False, separators=(",", ":"), allow_nan=False)
            + "\n[/Pocket 3 初始云台状态]\n以上仅为云台状态，尚未提供 Pocket 3 图像；需要画面时指定方向调用 observe_pocket3_at。")
