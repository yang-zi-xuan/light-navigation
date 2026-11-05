# 使用本地浏览器输入验证 RViz 显示契约，测试数据只在浏览器内传递，不发布 ROS 消息。
"""Exercise the built console with deterministic display envelopes and inspect rendered pixels."""

import argparse
import base64
from collections import Counter
from io import BytesIO
import json
from pathlib import Path
import re
import struct
import time

from PIL import Image
from playwright.sync_api import expect, sync_playwright
import yaml


IDENTITY = {"translation": {"x": 0, "y": 0, "z": 0}, "rotation": {"x": 0, "y": 0, "z": 0, "w": 1}}
POSE = {"position": {"x": 0, "y": 0, "z": 0}, "orientation": IDENTITY["rotation"]}


# 点布局与真实 PointCloud2 一致，强度为独立 float32 字段；XYZ 格中心不附带强度。
def cloud(points, intensity=False):
    names = ["x", "y", "z"] + (["intensity"] if intensity else [])
    stride = 4 * len(names)
    return {
        "header": {"frame_id": "map", "stamp": {"sec": 0, "nanosec": 0}},
        "height": 1,
        "width": len(points),
        "fields": [
            {"name": name, "offset": i * 4, "datatype": 7, "count": 1}
            for i, name in enumerate(names)
        ],
        "point_step": stride,
        "row_step": stride * len(points),
        "is_bigendian": False,
        "data": base64.b64encode(
            b"".join(struct.pack("<" + "f" * len(names), *p) for p in points)
        ).decode(),
    }


def marker(ns, color, width, y):
    return {
        "header": {"frame_id": "map"},
        "ns": ns,
        "id": 0,
        "type": 4,
        "action": 0,
        "pose": POSE,
        "scale": {"x": width, "y": 0, "z": 0},
        "color": dict(zip(("r", "g", "b", "a"), color)),
        "points": [
            {"x": -2, "y": y, "z": 0.4},
            {"x": 0, "y": y + 0.4, "z": 0.4},
            {"x": 2, "y": y, "z": 0.4},
        ],
        "colors": [],
        "lifetime": {"sec": 0, "nanosec": 0},
    }


# 使用同一组空间边界比较配色、层开关、相机与米制尺寸，形状仅是测试夹具。
def fixtures(config):
    room = [
        (x / 20, y / 20, z / 10, float((x + y + z) % 100))
        for x in range(-80, 81, 4)
        for y in range(-60, 61, 4)
        for z in (0, 10)
        if abs(x) == 80 or abs(y) == 60 or z == 0
    ]
    static = [(x / 20, y / 20, 0.1) for x in range(-80, 81) for y in (-60, -59, 59, 60)]
    static += [(x / 20, y / 20, 0.1) for x in (-80, -79, 79, 80) for y in range(-60, 61)]
    dynamic = [(x / 20, y / 20, 0.2) for x in range(30, 45) for y in range(25, 40)]
    tf = {
        "header": {"frame_id": "map", "stamp": {"sec": 0, "nanosec": 0}},
        "child_frame_id": "base_link",
        "transform": IDENTITY,
    }
    messages = {
        "raw_cloud": cloud(room, True),
        "cloud": cloud(room, True),
        "occupancy": cloud([point[:3] for point in room]),
        "path": {"header": {"frame_id": "map"}, "poses": [{"pose": POSE}]},
        "static_map": cloud(static),
        "dynamic_obstacles": cloud(dynamic),
        "prior_free": cloud(
            [(x / 10, y / 10, 0.05) for x in range(-30, 31) for y in range(-20, 21)]
        ),
        "robot": {"header": {"frame_id": "map"}, "pose": {"pose": POSE, "covariance": [0] * 36}},
        "tf": {"transforms": [tf]},
        "navigation_tf": {"transforms": [tf]},
        "esdf": {
            "header": {"frame_id": "map"},
            "info": {
                "width": 100,
                "height": 80,
                "resolution": 0.1,
                "origin": {
                    "position": {"x": -5, "y": -4, "z": 0},
                    "orientation": IDENTITY["rotation"],
                },
            },
            "data": [int(91 * abs(x - 50) / 50) for y in range(80) for x in range(100)],
        },
        "trajectory": {
            "markers": [
                marker("trajectory", (0, 0.5, 1, 1), 0.1, 1),
                marker("trajectory_pre", (0.6, 0.2, 1, 1), 0.1, 1.5),
            ]
        },
        "planned_trajectory": {"markers": [marker("planned_trajectory", (1, 0, 0, 1), 0.3, -1.8)]},
        "expected_trajectory": {
            "markers": [marker("mpc_expected_trajectory", (0, 1, 0, 1), 0.2, -1)]
        },
    }
    spheres = marker("waypoints", (1, 0, 0, 1), 0.35, 0)
    spheres.update(type=7, scale={"x": 0.35, "y": 0.35, "z": 0.1})
    spheres["points"] = [{"x": -3, "y": -2, "z": 0.3}, {"x": 3, "y": 2, "z": 0.3}]
    spheres["colors"] = [
        {"r": 1, "g": 0.4, "b": 0.2, "a": 0.5},
        {"r": 0.2, "g": 0.4, "b": 1, "a": 0.8},
    ]
    messages["waypoints"] = {"markers": [spheres]}
    single_sphere = marker("StartGoal", (1, 0, 0, 1), 0.5, 0)
    single_sphere.update(
        type=2,
        scale={"x": 0.5, "y": 0.5, "z": 0.5},
        pose={"position": {"x": -2, "y": 0, "z": 0.3}, "orientation": IDENTITY["rotation"]},
    )
    messages["spheres"] = {"markers": [single_sphere]}
    segments = marker("route", (1, 0, 0, 0.5), 0.1, 0)
    segments["type"] = 5
    segments["points"] = [{"x": -3, "y": -2.5, "z": 0.4}, {"x": -1, "y": -2.5, "z": 0.4}]
    segments["colors"] = [
        {"r": 0.2, "g": 0.8, "b": 0.6, "a": 0.3},
        {"r": 0.2, "g": 0.8, "b": 0.6, "a": 0.7},
    ]
    messages["route"] = {"markers": [segments]}
    output = []
    for layer in config["layers"]:
        if layer["id"] not in messages:
            continue
        item = {
            "kind": "display",
            "layer_id": layer["id"],
            "topic": layer["topic"],
            "type": layer["type"],
            "frame": "livox_frame" if layer["view"] == "raw" else "map",
            "transform": IDENTITY,
            "view": layer["view"],
            "message": messages[layer["id"]],
            "age_seconds": 0,
            "rate_hz": 20,
        }
        if layer["id"] == "raw_cloud":
            item["type"] = "sensor_msgs/msg/PointCloud2"
            item["message"]["header"]["frame_id"] = "livox_frame"
        if layer["id"] in ("tf", "navigation_tf"):
            item["frame_transforms"] = [{**tf, "source_transform": tf, "age_seconds": None}]
        output.append(item)
    return output


# 替换当前测试页面的 WS，仍让真实 React 解码、队列、场景和表单完成整个显示流程。
def install_fixture(context, config, single_point=False, age_seconds=0):
    def route(request):
        path = request.request.url.split("/api/v1", 1)[-1].split("?", 1)[0]
        values = {
            "/session": {"session_token": "test", "owner": "fixture", "page_id": "fixture"},
            "/config": config,
            "/clock": {"monotonic_seconds": time.time()},
        }
        request.fulfill(json=values.get(path, {}))

    context.route("**/api/v1/**", route)
    inputs = fixtures(config)
    if single_point:
        for item in inputs:
            if item["layer_id"] == "cloud":
                item["message"] = cloud([(0, 0, 1, 10)], True)
    payload = json.dumps(inputs)
    context.add_init_script(
        """(() => {
      const frames = FRAMES;
      window.__fixturePaused = false;
      window.__fixtureAgeSeconds = AGE_SECONDS;
      window.WebSocket = class {
        static OPEN = 1; static CLOSED = 3;
        constructor(url) {
          this.view = new URL(url).searchParams.get('view'); this.readyState = 0;
          this.ids = new Set(); this.sequence = 0;
          setTimeout(() => { this.readyState = 1; this.onopen?.({}); }, 10);
          this.timer = setInterval(() => {
            if(this.readyState !== 1 || window.__fixturePaused) return;
            for(const frame of frames) if(frame.view === this.view && this.ids.has(frame.layer_id))
              this.onmessage?.({data:JSON.stringify({...frame,
                received_at:Date.now()/1000-window.__fixtureAgeSeconds,
                age_seconds:window.__fixtureAgeSeconds,
                source_sequence:++this.sequence, stream_sequence:this.sequence, revision:this.sequence})});
          }, 50);
        }
        send(text) { const msg=JSON.parse(text); if(msg.kind === 'display_layers') this.ids=new Set(msg.layer_ids); }
        close() { clearInterval(this.timer); this.readyState=3; this.onclose?.({}); }
      };
    })();""".replace(
            "FRAMES", payload
        ).replace(
            "AGE_SECONDS", str(age_seconds)
        )
    )


# 用原生 range 输入事件驱动 React，覆盖实际表单参数更新路径。
def set_slider(control, value):
    control.evaluate(
        """(input, value) => {
            Object.getOwnPropertyDescriptor(HTMLInputElement.prototype, 'value').set.call(input, value);
            input.dispatchEvent(new Event('input', {bubbles:true}));
        }""",
        value,
    )


# 到达前的链路年龄保持真实，显示寿命从新样本抵达浏览器起计算。
def verify_delayed_decay(browser, url, config, output, errors):
    context = browser.new_context(viewport={"width": 1440, "height": 960})
    install_fixture(context, config, age_seconds=0.987)
    page = context.new_page()
    page.on("pageerror", lambda error: errors.append(str(error)))
    page.on(
        "console", lambda message: errors.append(message.text) if message.type == "error" else None
    )
    page.goto(url, wait_until="networkidle")
    expect(page.get_by_text("网页已连接", exact=True)).to_be_visible()
    layer = next(layer for layer in config["layers"] if layer["id"] == "raw_cloud")
    row = page.locator(".layer-row").filter(has=page.get_by_text(layer["topic"], exact=True))
    row.get_by_role("button", name=layer["label"] + " 样式设置", exact=True).click()
    style = page.get_by_role("group", name=layer["label"] + " 样式", exact=True)
    style.get_by_label("保留时长").fill("0.5")
    style.get_by_label("着色").select_option("flat")
    style.get_by_label("颜色", exact=True).fill("#00ffff")
    canvas = page.get_by_test_id("scene-canvas")
    page.wait_for_function(
        "() => JSON.parse(document.querySelector('canvas').dataset.counts || '{}').raw_cloud > 0"
    )
    page.get_by_role("button", name="适配视图", exact=True).click()
    result = {"input_age_seconds": 0.987, "decay_seconds": 0.5, "style_changes": []}
    for mode, size, alpha in (
        ("meters", "0.1", "0.5"),
        ("pixels", "5", "0.35"),
        ("meters", "0.2", "1"),
        ("pixels", "3", "1"),
    ):
        style.get_by_label("点大小单位").select_option(mode)
        set_slider(style.get_by_role("slider", name=re.compile("^点大小")), size)
        set_slider(style.get_by_label("不透明度"), alpha)
        page.wait_for_timeout(180)
        snapshot = canvas.evaluate(
            "c => ({counts:JSON.parse(c.dataset.counts),errors:JSON.parse(c.dataset.errors)})"
        )
        assert snapshot["counts"]["raw_cloud"] > 0 and not snapshot["errors"], snapshot
        pixels = Counter(Image.open(BytesIO(canvas.screenshot())).convert("RGB").getdata())
        visible = sum(n for (r, g, b), n in pixels.items() if r < 60 and g > 100 and abs(g - b) < 5)
        assert visible > 30, (mode, size, alpha, pixels.most_common(8))
        age_ms = int(re.search(r"链路 (\d+) ms", row.inner_text()).group(1))
        assert age_ms >= 900, age_ms
        result["style_changes"].append(
            {
                "mode": mode,
                "size": float(size),
                "alpha": float(alpha),
                "count": snapshot["counts"]["raw_cloud"],
                "visible_pixels": visible,
                "displayed_age_ms": age_ms,
            }
        )
    page.screenshot(path=str(output / "delayed-raw-page.png"))
    paused_at = page.evaluate("() => { window.__fixturePaused = true; return performance.now(); }")
    page.wait_for_function(
        "() => JSON.parse(document.querySelector('canvas').dataset.histories || '{}').raw_cloud?.count === 0",
        timeout=1500,
    )
    result["expired_after_pause_ms"] = page.evaluate("performance.now()") - paused_at
    assert result["expired_after_pause_ms"] < 1250, result
    expired_pixels = Counter(Image.open(BytesIO(canvas.screenshot())).convert("RGB").getdata())
    assert not any(r < 60 and g > 100 and abs(g - b) < 5 for r, g, b in expired_pixels)
    canvas.screenshot(path=str(output / "delayed-raw-expired.png"))
    context.close()
    return result


def run(url, output):
    output.mkdir(parents=True, exist_ok=True)
    config = yaml.safe_load(
        (Path(__file__).parents[1] / "config/observe.yaml").read_text(encoding="utf-8")
    )
    result = {
        "source": "browser-only deterministic fixtures; no ROS publication",
        "views": {},
        "errors": [],
    }
    with sync_playwright() as pw:
        browser = pw.chromium.launch(headless=True, args=["--enable-unsafe-swiftshader"])
        context = browser.new_context(viewport={"width": 1440, "height": 960})
        install_fixture(context, config)
        page = context.new_page()
        page.on("pageerror", lambda error: result["errors"].append(str(error)))
        page.on(
            "console",
            lambda message: (
                result["errors"].append(message.text) if message.type == "error" else None
            ),
        )
        page.goto(url, wait_until="networkidle")
        expect(page.get_by_text("网页已连接", exact=True)).to_be_visible()
        for view in config["views"]:
            page.get_by_role("tab", name=view["title"], exact=True).click()
            canvas = page.get_by_test_id("scene-canvas")
            appearance = view["scene"]
            background_hex = appearance["background"]
            expect(canvas).to_have_attribute("data-background", background_hex)
            expect(canvas).to_have_attribute(
                "data-grid-visible",
                str(appearance["grid"]["visible"]).lower(),
            )
            expected_id = {"raw": "raw_cloud", "processed": "cloud", "map": "static_map"}[
                view["id"]
            ]
            page.wait_for_function(
                "id => JSON.parse(document.querySelector('canvas').dataset.counts || '{}')[id] > 0",
                arg=expected_id,
            )
            page.get_by_role("button", name="适配视图", exact=True).click()
            page.wait_for_timeout(300)
            assert page.locator(".layer-main input:checked").count() == sum(
                layer.get("default_visible", True)
                for layer in config["layers"]
                if layer["view"] == view["id"]
            )
            path = output / (view["id"] + ".png")
            canvas.screenshot(path=str(path))
            pixels = Counter(Image.open(path).convert("RGB").getdata())
            background = tuple(bytes.fromhex(background_hex[1:]))
            assert pixels[background] > 1000, (view["id"], pixels.most_common(8))
            if view["id"] == "processed":
                assert pixels[(0, 255, 255)] > 100, pixels.most_common(8)
                assert page.locator(".legend").count() == 0
            if view["id"] == "raw":
                assert page.locator(".legend").count() == 1
                expect(page.locator(".legend")).to_contain_text("intensity")
            if view["id"] == "map":
                expect(canvas).to_have_attribute("data-camera", "OrthographicCamera")
                assert pixels[(0, 59, 155)] > 20, pixels.most_common(12)
                assert pixels[(255, 0, 0)] > 20
                assert pixels[(0, 128, 255)] > 20
            snapshot = canvas.evaluate(
                "c => ({counts:JSON.parse(c.dataset.counts),errors:JSON.parse(c.dataset.errors),camera:c.dataset.camera})"
            )
            assert not snapshot["errors"], snapshot
            result["views"][view["id"]] = {**snapshot, "background_pixels": pixels[background]}
            page.screenshot(path=str(output / (view["id"] + "-page.png")))
        # 用户旧覆盖可由一个恢复入口同时清除，恢复后的样式再次来自 profile。
        page.get_by_role("tab", name="处理后点云", exact=True).click()
        page.get_by_role("button", name="LIO 配准点云 样式设置", exact=True).click()
        style = page.get_by_role("group", name="LIO 配准点云 样式", exact=True)
        style.get_by_label("着色").select_option("flat")
        style.get_by_label("颜色", exact=True).fill("#ff0000")
        page.get_by_role("button", name="恢复默认图层", exact=True).click()
        expect(style.get_by_label("着色")).to_have_value("flat")
        expect(style.get_by_label("颜色", exact=True)).to_have_value("#00ffff")
        expect(style.get_by_label("保留时长")).to_have_value("1")

        # 占据体素使用 RViz 几何，停止输入后改变样式仍保留有效最新帧。
        occupancy = page.locator(".layer-row").filter(
            has=page.get_by_text("/rog_map/occ", exact=True)
        )
        occupancy.locator(".layer-main input").check()
        occupancy.get_by_role("button", name="过滤后的占据体素 样式设置", exact=True).click()
        voxel_style = page.get_by_role("group", name="过滤后的占据体素 样式", exact=True)
        page.wait_for_function(
            "() => JSON.parse(document.querySelector('canvas').dataset.counts || '{}').occupancy > 0"
        )
        page.evaluate("window.__fixturePaused = true")
        for mode in ("pixels", "meters", "pixels", "meters"):
            voxel_style.get_by_label("点大小单位").select_option(mode)
            page.wait_for_timeout(150)
            snapshot = page.get_by_test_id("scene-canvas").evaluate(
                "c => ({counts:JSON.parse(c.dataset.counts),errors:JSON.parse(c.dataset.errors)})"
            )
            assert snapshot["counts"]["occupancy"] > 0 and not snapshot["errors"], snapshot
        voxel_style.get_by_role("button", name="恢复默认", exact=True).click()
        page.evaluate("window.__fixturePaused = true")
        page.wait_for_function(
            "() => JSON.parse(document.querySelector('canvas').dataset.histories || '{}').cloud?.count === 0"
        )
        page.evaluate("window.__fixturePaused = false")
        page.wait_for_function(
            "() => JSON.parse(document.querySelector('canvas').dataset.counts || '{}').cloud > 0"
        )
        page.get_by_role("tab", name="实时二维地图", exact=True).click()
        # 切换视图会重建只读连接，窄屏截图等待会话和时钟初始化完成。
        expect(page.get_by_text("网页已连接", exact=True)).to_be_visible()
        page.set_viewport_size({"width": 390, "height": 844})
        page.wait_for_timeout(500)
        assert page.evaluate(
            "document.documentElement.scrollWidth <= innerWidth"
        ), "horizontal overflow"
        page.screenshot(path=str(output / "mobile.png"), full_page=True)
        assert not result["errors"], result["errors"]
        # DPR 2 时参考 Points 的 2 px 仍占用 2×2 个物理像素。
        high = browser.new_context(viewport={"width": 1440, "height": 960}, device_scale_factor=2)
        install_fixture(high, config, single_point=True)
        hp = high.new_page()
        hp.on("pageerror", lambda error: result["errors"].append(str(error)))
        hp.goto(url, wait_until="networkidle")
        hp.get_by_role("tab", name="处理后点云", exact=True).click()
        hp.get_by_role("button", name="全部隐藏", exact=True).click()
        hp.locator(".layer-row").filter(has=hp.get_by_text("LIO 配准点云", exact=True)).locator(
            ".layer-main input"
        ).check()
        hp.get_by_role("button", name="LIO 配准点云 样式设置", exact=True).click()
        high_style = hp.get_by_role("group", name="LIO 配准点云 样式", exact=True)
        high_style.get_by_label("着色").select_option("flat")
        high_style.get_by_label("颜色", exact=True).fill("#00ffff")
        hp.wait_for_function(
            "() => JSON.parse(document.querySelector('canvas').dataset.counts || '{}').cloud > 0"
        )
        hp.get_by_role("button", name="适配视图", exact=True).click()
        hp.wait_for_timeout(300)
        path = output / "points-dpr2.png"
        hp.get_by_test_id("scene-canvas").screenshot(path=str(path), scale="device")
        im = Image.open(path).convert("RGB")
        positions = [
            (x, y)
            for y in range(im.height)
            for x in range(im.width)
            if im.getpixel((x, y)) == (0, 255, 255)
        ]
        assert positions, "DPR2 point missing"
        width = max(p[0] for p in positions) - min(p[0] for p in positions) + 1
        height = max(p[1] for p in positions) - min(p[1] for p in positions) + 1
        assert (width, height) == (2, 2), (width, height)
        result["points_dpr2_physical_size"] = [width, height]
        high.close()
        result["delayed_decay"] = verify_delayed_decay(
            browser, url, config, output, result["errors"]
        )
        assert not result["errors"], result["errors"]
        browser.close()
    (output / "results.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8"
    )
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:5187")
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args()
    run(arguments.url, arguments.output)
