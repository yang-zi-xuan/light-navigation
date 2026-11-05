# 真实数据工作台浏览器回归。只改变显示，不发布控制、导航目标或 ROS 测试数据。
"""Read-only browser regression for the raw, processed and 2D map views."""

import argparse
import base64
import json
import math
from pathlib import Path
import re
import struct

from playwright.sync_api import expect, sync_playwright


# 读取场景渲染后记录的图层身份、元素数、相机与错误，作为实际显示证据。
def scene_snapshot(page):
    # 一次 JS 求值保证点数、历史帧与速率来自同一时刻。
    return page.get_by_test_id("scene-canvas").evaluate(
        """canvas => ({
            layers: (canvas.dataset.layers || '').split(','),
            counts: JSON.parse(canvas.dataset.counts || '{}'),
            errors: JSON.parse(canvas.dataset.errors || '{}'),
            frame: canvas.dataset.frame, camera: canvas.dataset.camera,
            histories: JSON.parse(canvas.dataset.histories || '{}'),
            render_fps: Number(canvas.dataset.renderFps || 0),
            geometries: Number(canvas.dataset.geometries || 0)
        })"""
    )


# 切换主视图后等待 React 和场景使用对应 frame，核对面板中仅含此视图的图层。
def select_source(page, config, view_id):
    view = next(item for item in config["views"] if item["id"] == view_id)
    page.locator(".source-tabs").get_by_role(
        "tab", name=re.compile("^" + re.escape(view["title"]))
    ).click()
    canvas = page.get_by_test_id("scene-canvas")
    expect(canvas).to_have_attribute("data-frame", view["fixed_frame"])
    expected_topics = [layer["topic"] for layer in config["layers"] if layer["view"] == view_id]
    expect(page.locator(".layer-topic")).to_have_count(len(expected_topics))
    assert sorted(page.locator(".layer-topic").all_text_contents()) == sorted(expected_topics)
    selected = page.locator('.source-tabs [aria-selected="true"]')
    expect(selected).to_have_count(1)
    expect(selected).to_contain_text(view["title"])
    return canvas


# 有真实生产者时要求点云至少渲染一个点；无数据模式仅检查显示契约与空态。
def require_cloud(page, layer_id, enabled):
    if enabled:
        page.wait_for_function(
            """id => {
                const canvas = document.querySelector('[data-testid="scene-canvas"]');
                return canvas && JSON.parse(canvas.dataset.counts || '{}')[id] > 0;
            }""",
            arg=layer_id,
            timeout=45000,
        )
        assert not scene_snapshot(page)["errors"], scene_snapshot(page)


# 在独立浏览器上下文中检查数据分视图、显隐偏好、曲线与诊断入口及手机布局。
def run(url, output, require_live=False, require_raw_only=False):
    output.mkdir(parents=True, exist_ok=True)
    results, errors, snapshots = [], [], {}
    with sync_playwright() as playwright:
        browser = playwright.chromium.launch(headless=True, args=["--enable-unsafe-swiftshader"])
        context = browser.new_context(viewport={"width": 1440, "height": 960})
        # 仅丢弃当前浏览器的显示输入，用于核对断流遗忘；服务器与 ROS 订阅持续运行。
        context.add_init_script(
            """(() => {
                const NativeSocket = window.WebSocket;
                window.__displaySockets = [];
                window.WebSocket = class extends NativeSocket {
                    constructor(...args) { super(...args); window.__displaySockets.push(this); }
                    send(value) {
                        if (window.__pauseDisplayAcks && JSON.parse(value).kind === 'display_ack') {
                            window.__lastHeldAck = value;
                            return;
                        }
                        super.send(value);
                    }
                    set onmessage(handler) {
                        super.onmessage = event => {
                            let data;
                            if (typeof event.data === 'string') data = JSON.parse(event.data);
                            else {
                                const packet = event.data;
                                const length = new DataView(packet).getUint32(4, true);
                                data = JSON.parse(new TextDecoder().decode(new Uint8Array(packet, 8, length)));
                                if (data.kind === 'display_batch') {
                                    for (const item of data.displays)
                                        if (item.data_length !== undefined)
                                            item.message.data = new Uint8Array(packet, 8+length+item.data_offset,item.data_length);
                                } else data.message.data = new Uint8Array(packet, 8 + length);
                            }
                            const items = data.kind === 'display_batch' ? data.displays : [data];
                            if (window.__pauseDisplayFrames && items[0]?.kind === 'display') {
                                const sequence = Math.max(...items.map(item=>item.stream_sequence || 0));
                                if (sequence) this.send(JSON.stringify({kind:'display_ack',sequence}));
                                return;
                            }
                            for (const item of items)
                                if (item.kind === 'display' && item.layer_id === 'raw_cloud') window.__lastRawDisplay = item;
                            handler?.call(this, event);
                        };
                    }
                };
            })();"""
        )
        page = context.new_page()
        page.on("pageerror", lambda error: errors.append(str(error)))
        with page.expect_response(
            lambda response: response.url.endswith("/api/v1/config")
        ) as received:
            page.goto(url, wait_until="networkidle")
        config = received.value.json()
        assert config["mode"] == "observe", "Requires an observe gateway."
        assert {view["id"] for view in config["views"]} == {"raw", "processed", "map"}
        expect(page.get_by_text("网页已连接", exact=True)).to_be_visible(timeout=30000)
        expect(page.get_by_role("button", name="软件停止", exact=True)).to_have_count(0)
        expect(page.get_by_role("button", name="动作库", exact=True)).to_have_count(0)
        assert not re.search(r"演示|模拟|室内场景", page.locator("body").inner_text())

        # 旧的全局显隐记录不会覆盖新的真实来源作用域。
        page.evaluate(
            "value => localStorage.setItem('g1.console.layerVisible.v1', JSON.stringify(value))",
            {layer["id"]: False for layer in config["layers"]},
        )
        page.reload(wait_until="networkidle")
        expect(page.get_by_text("网页已连接", exact=True)).to_be_visible(timeout=30000)
        select_source(page, config, "raw")
        expect(page.locator(".layer-main input").first).to_be_checked()
        require_raw = require_live or require_raw_only
        require_cloud(page, "raw_cloud", require_raw)
        snapshots["raw"] = scene_snapshot(page)
        page.screenshot(path=str(output / "01-raw-lidar.png"))
        results.append("原始雷达独立使用 livox_frame，旧全局显隐记录未隐藏点云")

        # 样式从服务端 profile 读取；此处只打开表单，不向 ROS 写入。
        raw_layer = next(layer for layer in config["layers"] if layer["id"] == "raw_cloud")
        page.get_by_role("button", name=raw_layer["label"] + " 样式设置", exact=True).click()
        expect(
            page.get_by_role("group", name=raw_layer["label"] + " 样式").get_by_label("着色")
        ).to_have_value(raw_layer["style"]["colorBy"])
        raw_style = page.get_by_role("group", name=raw_layer["label"] + " 样式")
        expect(raw_style.get_by_label("点大小单位")).to_have_value(raw_layer["style"]["size_mode"])
        size_key = "size_pixels" if raw_layer["style"]["size_mode"] == "pixels" else "size"
        expect(raw_style.get_by_role("slider", name="点大小", exact=True)).to_have_value(
            str(raw_layer["style"][size_key])
        )
        expect(raw_style.get_by_label("保留时长")).to_have_value(
            str(raw_layer["style"]["decay_seconds"])
        )
        if require_raw:
            # G1 无线调试默认持续显示最后有效帧，验证实际坐标和暂停期间画面保留。
            snapshots["raw_coordinate_summary"] = coordinate_summary(
                page.evaluate(
                    "({...window.__lastRawDisplay.message, data: Array.from(window.__lastRawDisplay.message.data)})"
                )
            )
            before = scene_snapshot(page)
            page.evaluate("window.__pauseDisplayFrames = true")
            page.wait_for_timeout(1000)
            retained = scene_snapshot(page)
            assert retained["counts"].get("raw_cloud", 0) > 0
            assert not retained["errors"]
            snapshots["raw_input_paused"] = retained
            page.evaluate("window.__pauseDisplayFrames = false")
            require_cloud(page, "raw_cloud", True)
            results.append("原始点云按真实坐标显示，暂停浏览器输入1秒仍保留有效画面")
        page.locator(".layer-bulk").get_by_role("button", name="全部隐藏", exact=True).click()
        expect(page.get_by_text("当前图层全部隐藏", exact=True)).to_be_visible()

        select_source(page, config, "processed")
        cloud_layer = next(layer for layer in config["layers"] if layer["id"] == "cloud")
        page.get_by_role("button", name=cloud_layer["label"] + " 样式设置", exact=True).click()
        expect(
            page.get_by_role("group", name=cloud_layer["label"] + " 样式").get_by_label("着色")
        ).to_have_value(cloud_layer["style"]["colorBy"])
        require_cloud(page, "cloud", require_live)
        snapshots["processed"] = scene_snapshot(page)
        assert "raw_cloud" not in snapshots["processed"]["layers"]
        page.screenshot(path=str(output / "02-processed-cloud.png"))
        row = page.locator(".layer-row").filter(
            has=page.get_by_text(cloud_layer["topic"], exact=True)
        )
        row.locator('input[type="checkbox"]').uncheck()

        select_source(page, config, "raw")
        expect(page.locator(".layer-main input").first).not_to_be_checked()
        page.locator(".layer-bulk").get_by_role("button", name="恢复默认图层", exact=True).click()
        expect(page.locator(".layer-main input").first).to_be_checked()
        if require_raw:
            # 回切后先经过完整历史寿命，再检查持续提交，排除旧缓存造成的短暂假通过。
            require_cloud(page, "raw_cloud", True)
            page.wait_for_timeout((raw_layer["style"]["decay_seconds"] + 0.5) * 1000)
            require_cloud(page, "raw_cloud", True)
            previous = scene_snapshot(page)["histories"]["raw_cloud"]["scene_count"]
            page.wait_for_function(
                """count => {
                    const canvas = document.querySelector('[data-testid="scene-canvas"]');
                    const h = JSON.parse(canvas.dataset.histories || '{}').raw_cloud;
                    return h && h.count > 0 && h.scene_count > count + 3;
                }""",
                arg=previous,
                timeout=15000,
            )
            snapshots["raw_after_view_return"] = scene_snapshot(page)
            results.append("raw 切换 processed 再回 raw 后，历史过期边界之后仍持续消费新帧")
        select_source(page, config, "processed")
        row = page.locator(".layer-row").filter(
            has=page.get_by_text(cloud_layer["topic"], exact=True)
        )
        expect(row.locator('input[type="checkbox"]')).not_to_be_checked()
        page.locator(".layer-bulk").get_by_role("button", name="恢复默认图层", exact=True).click()
        expect(row.locator('input[type="checkbox"]')).to_be_checked()
        results.append("原始和处理点云样式正确，各视图独立保存显隐，恢复默认图层生效")

        canvas = select_source(page, config, "map")
        expect(page.get_by_role("button", name="俯视图", exact=True)).to_have_attribute(
            "aria-pressed", "true"
        )
        expect(canvas).to_have_attribute("data-camera", "OrthographicCamera")
        snapshots["map"] = scene_snapshot(page)
        assert not {"raw_cloud", "cloud"}.intersection(snapshots["map"]["layers"])
        page.screenshot(path=str(output / "03-map-orthographic.png"))
        results.append("实时二维地图使用正交相机，图层与两个点云视图互斥")

        page.get_by_role("button", name="数据", exact=True).click()
        expect(page.get_by_role("heading", name="数据与话题", exact=True)).to_be_visible()
        page.get_by_role("tab", name=re.compile("^坐标系")).click()
        expect(page.locator(".tf-section")).to_be_visible()
        page.screenshot(path=str(output / "04-tf-tree.png"))
        page.get_by_role("button", name="曲线", exact=True).click()
        expect(page.get_by_role("button", name="暂停", exact=True)).to_be_visible()
        page.get_by_role("button", name="设置", exact=True).click()
        expect(page.get_by_role("heading", name="连接与设置", exact=True)).to_be_visible()
        results.append("话题、TF 树、曲线和连接设置均可访问")

        page.set_viewport_size({"width": 390, "height": 844})
        page.get_by_role("button", name="工作台", exact=True).click()
        select_source(page, config, "raw")
        page.wait_for_timeout(500)
        require_cloud(page, "raw_cloud", require_raw)
        assert page.evaluate(
            "document.documentElement.scrollWidth <= innerWidth + 1"
        ), "Mobile horizontal overflow."
        page.screenshot(path=str(output / "05-mobile.png"), full_page=True)
        results.append("390 px 手机视口无横向溢出")
        assert not errors, errors
        results.append("无未捕获 JavaScript 错误")
        context.close()
        browser.close()

    result = {
        "url": url,
        "require_live": require_live,
        "require_raw_only": require_raw_only,
        "visual_acceptance": (
            "只验证传输与渲染管线，场景可读性需有效空间坐标数据"
            if require_raw_only
            else "按实际接收数据记录，生产数据质量单独判定"
        ),
        "checks": results,
        "scenes": snapshots,
        "javascript_errors": errors,
    }
    (output / "browser-real-results.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=False, indent=2))


def coordinate_summary(message):
    """记录浏览器实际收到的 xyz 统计，计数可渲染不代表坐标包含真实空间信息。"""
    data = (
        base64.b64decode(message["data"])
        if isinstance(message["data"], str)
        else bytes(message["data"])
    )
    fields = [
        next(field for field in message["fields"] if field["name"] == name)
        for name in ("x", "y", "z")
    ]
    assert all(field["datatype"] == 7 for field in fields), "Raw xyz must use float32."
    endian = ">" if message["is_bigendian"] else "<"
    finite = nonzero = 0
    maximum = 0.0
    for index in range(message["width"] * message["height"]):
        offset = (
            index // message["width"] * message["row_step"]
            + index % message["width"] * message["point_step"]
        )
        xyz = [
            struct.unpack_from(endian + "f", data, offset + field["offset"])[0] for field in fields
        ]
        if all(math.isfinite(value) for value in xyz):
            finite += 1
            nonzero += any(value != 0 for value in xyz)
            maximum = max(maximum, *(abs(value) for value in xyz))
    return {"finite_points": finite, "nonzero_xyz_points": nonzero, "max_abs_xyz_m": maximum}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8875")
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument(
        "--require-live",
        action="store_true",
        help="Require actual raw and processed point clouds to render.",
    )
    parser.add_argument(
        "--require-raw-only",
        action="store_true",
        help="Require only raw sensor frames; processed data may be absent. Does not certify scene data quality.",
    )
    args = parser.parse_args()
    run(args.url, args.output, args.require_live, args.require_raw_only)


if __name__ == "__main__":
    main()
