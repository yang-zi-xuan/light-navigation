"""Read-only live display acceptance. Never publishes a navigation goal or ROS data."""

import argparse
import json
from pathlib import Path
import re
import time

from playwright.sync_api import expect, sync_playwright


MONITOR = r"""
(() => {
  const NativeSocket = window.WebSocket;
  const hidden = Object.getOwnPropertyDescriptor(Document.prototype, 'hidden');
  window.__live = {sockets: 0, selections: [], counts: {}, last: {}, bytes: 0, state: {}};
  Object.defineProperty(document, 'hidden', {
    get() { return window.__controlledHidden ?? hidden.get.call(document); }
  });
  window.WebSocket = class extends NativeSocket {
    constructor(...args) {
      super(...args);
      window.__live.sockets++;
      this.addEventListener('message', event => {
        try {
          let value;
          if (typeof event.data === 'string') value = JSON.parse(event.data);
          else {
            const packet = event.data;
            const size = new DataView(packet).getUint32(4, true);
            value = JSON.parse(new TextDecoder().decode(new Uint8Array(packet, 8, size)));
          }
          window.__live.bytes += typeof event.data === 'string'
            ? new TextEncoder().encode(event.data).length : event.data.byteLength;
          if (value.kind === 'state') window.__live.state = value.state.stream || {};
          for (const item of value.kind === 'display_batch' ? value.displays : [value]) {
            if (item.kind !== 'display') continue;
            const id = item.layer_id;
            window.__live.counts[id] = (window.__live.counts[id] || 0) + 1;
            window.__live.last[id] = {error: item.error || null,
              age_seconds: item.age_seconds, source_stamp_age_seconds: item.source_stamp_age_seconds,
              queue_seconds: item.queue_seconds, conversion_seconds: item.conversion_seconds,
              width: item.message?.info?.width ?? item.message?.width,
              height: item.message?.info?.height ?? item.message?.height,
              encoding: item.message?.data_encoding, revision: item.revision};
          }
        } catch (error) { window.__live.monitorError = String(error); }
      });
    }
    send(value) {
      const packet = JSON.parse(value);
      if (packet.kind === 'display_layers') {
        window.__live.selections.push({at: performance.now(), ids: packet.layer_ids});
        if (window.__live.selections.length > 100) window.__live.selections.shift();
      }
      super.send(value);
    }
  };
})();
"""


def snapshot(page):
    return page.get_by_test_id("scene-canvas").evaluate("""canvas => ({
      counts: JSON.parse(canvas.dataset.counts || '{}'),
      errors: JSON.parse(canvas.dataset.errors || '{}'),
      frame: canvas.dataset.frame, camera: canvas.dataset.camera,
      render_fps: Number(canvas.dataset.renderFps || 0)
    })""")


def run(url, output, expected_map_cells):
    output.mkdir(parents=True, exist_ok=True)
    result = {"url": url, "input": "live ROS gateway", "checks": [], "scenes": {}}
    errors, console_errors = [], []
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True,
            executable_path=r"C:\Program Files\Google\Chrome\Application\chrome.exe",
            args=["--enable-unsafe-swiftshader"])
        context = browser.new_context(viewport={"width": 1440, "height": 960})
        context.add_init_script(MONITOR)
        page = context.new_page()
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("console", lambda msg: console_errors.append(msg.text) if msg.type == "error" else None)
        page.route("**/api/v1/goals", lambda route: route.abort())
        try:
            with page.expect_response(lambda response: response.url.endswith("/api/v1/config")) as received:
                page.goto(url, wait_until="networkidle")
            config = received.value.json()
            assert config["mode"] == "observe"
            expect(page.get_by_text("网页已连接", exact=True)).to_be_visible(timeout=20000)
            map_layer = next(layer for layer in config["layers"]
                             if layer.get("view") == "map" and layer["type"] == "nav_msgs/msg/OccupancyGrid")
            map_layers = [layer for layer in config["layers"] if layer.get("view") == "map"]
            assert [layer["id"] for layer in map_layers if "PointCloud" in layer["type"]] == ["dynamic_obstacles", "static_history_obstacles"]
            assert not any(re.search("predict|预测", layer["id"] + layer["topic"] + layer["label"], re.I)
                           for layer in map_layers), map_layers
            obstacle_layer = next(layer for layer in map_layers if layer["id"] == "dynamic_obstacles")
            assert obstacle_layer["topic"] == "/dynamic_obstacles" and obstacle_layer["default_visible"]
            history_layer = next(layer for layer in map_layers if layer["id"] == "static_history_obstacles")
            assert history_layer["topic"] == "/static_history_obstacles" and history_layer["default_visible"]
            assert not any(layer["topic"] == "/rog_map/ray_evidence" for layer in config["layers"])
            page.wait_for_function("n => JSON.parse(document.querySelector('canvas').dataset.counts || '{}')[n.id] === n.cells",
                                   arg={"id": map_layer["id"], "cells": expected_map_cells}, timeout=60000)
            page.wait_for_function("window.__live.counts.dynamic_obstacles > 0", timeout=20000)
            page.wait_for_function("window.__live.counts.static_history_obstacles > 0", timeout=20000)
            result["scenes"]["map"] = snapshot(page)
            assert not result["scenes"]["map"]["errors"], result["scenes"]["map"]
            assert result["scenes"]["map"]["camera"] == "OrthographicCamera"
            page.screenshot(path=str(output / "live_desktop_map.png"), full_page=True)
            result["checks"].append("默认地图渲染实际1000x1000栅格并收到当前与历史障碍两层，无预测入口")
            toggle = page.locator(".layer-row").filter(has_text=obstacle_layer["label"]).get_by_role("checkbox")
            toggle.uncheck()
            page.wait_for_function("!window.__live.selections.at(-1)?.ids.includes('dynamic_obstacles')")
            history_toggle = page.locator(".layer-row").filter(has_text=history_layer["label"]).get_by_role("checkbox")
            history_toggle.uncheck()
            page.wait_for_function("!window.__live.selections.at(-1)?.ids.includes('static_history_obstacles')")
            page.wait_for_timeout(700)
            before = page.evaluate("window.__live.counts.dynamic_obstacles || 0")
            history_before = page.evaluate("window.__live.counts.static_history_obstacles || 0")
            page.wait_for_timeout(1000)
            assert page.evaluate("window.__live.counts.dynamic_obstacles || 0") == before
            assert page.evaluate("window.__live.counts.static_history_obstacles || 0") == history_before
            assert map_layer["id"] in page.evaluate("window.__live.selections.at(-1).ids")
            toggle.check()
            history_toggle.check()
            page.wait_for_function("window.__live.selections.at(-1)?.ids.includes('dynamic_obstacles')")
            page.wait_for_function("n => window.__live.counts.dynamic_obstacles > n", arg=before, timeout=20000)
            page.wait_for_function("n => window.__live.counts.static_history_obstacles > n", arg=history_before, timeout=20000)
            result["checks"].append("隐藏两层障碍后停止对应包并继续请求ESDF，恢复后重新收到两层")

            def select(view_id):
                view = next(view for view in config["views"] if view["id"] == view_id)
                page.locator(".source-tabs").get_by_role("tab", name=view["title"], exact=True).click()
                expect(page.get_by_test_id("scene-canvas")).to_have_attribute("data-frame", view["fixed_frame"])

            for view_id, layer_id in [("processed", "cloud"), ("raw", "raw_cloud")]:
                select(view_id)
                page.wait_for_function("id => JSON.parse(document.querySelector('canvas').dataset.counts || '{}')[id] > 0",
                                       arg=layer_id, timeout=45000)
                before = page.evaluate("id => window.__live.counts[id] || 0", layer_id)
                page.wait_for_function("v => (window.__live.counts[v.id] || 0) >= v.count + 3",
                                       arg={"id": layer_id, "count": before}, timeout=15000)
                result["scenes"][view_id] = snapshot(page)
                assert not result["scenes"][view_id]["errors"], result["scenes"][view_id]
                page.screenshot(path=str(output / ("live_desktop_" + view_id + ".png")))
            assert page.evaluate("window.__live.sockets") == 1
            result["checks"].append("处理后及原始点云均持续接收并实际渲染，三个视图切换保持同一WS")

            page.get_by_role("button", name="全部隐藏", exact=True).click()
            page.wait_for_function("window.__live.selections.at(-1)?.ids.length === 0")
            page.wait_for_timeout(1000)
            before = page.evaluate("window.__live.counts.raw_cloud || 0")
            page.wait_for_timeout(1200)
            assert page.evaluate("window.__live.counts.raw_cloud || 0") == before
            result["checks"].append("原始点云全部隐藏后1.2秒内无新增raw包")

            select("map")
            page.wait_for_function("window.__live.selections.at(-1)?.ids.includes('esdf')")
            page.evaluate("window.__controlledHidden=true; document.dispatchEvent(new Event('visibilitychange'))")
            page.wait_for_function("window.__live.selections.at(-1)?.ids.length === 0")
            page.wait_for_timeout(700)
            counts = page.evaluate("({...window.__live.counts})")
            page.wait_for_timeout(1000)
            assert page.evaluate("window.__live.counts") == counts
            page.evaluate("window.__controlledHidden=false; document.dispatchEvent(new Event('visibilitychange'))")
            page.wait_for_function("window.__live.selections.at(-1)?.ids.includes('esdf')")
            result["checks"].append("受控document.hidden事件后需求为空且显示包停止，恢复可见后重新请求地图")

            page.get_by_role("button", name="设置", exact=True).click()
            page.wait_for_function("window.__live.selections.at(-1)?.ids.length === 0")
            page.wait_for_timeout(700)
            counts = page.evaluate("({...window.__live.counts})")
            page.wait_for_timeout(1000)
            assert page.evaluate("window.__live.counts") == counts
            result["checks"].append("切至设置页后需求为空且显示包停止")

            page.get_by_role("button", name="工作台", exact=True).click()
            page.set_viewport_size({"width": 390, "height": 844})
            page.wait_for_timeout(1000)
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth + 1")
            assert not snapshot(page)["errors"]
            page.screenshot(path=str(output / "live_narrow_map.png"), full_page=True)
            result["checks"].append("390px窄屏无横向溢出，地图场景无错误")
            assert not errors, errors
            assert not console_errors, console_errors
            result["passed"] = True
        except Exception as error:
            result["passed"] = False
            result["failure"] = str(error)
            page.screenshot(path=str(output / "live_failure.png"), full_page=True)
            raise
        finally:
            result["javascript_errors"] = errors
            result["console_errors"] = console_errors
            result["wire"] = page.evaluate("window.__live || {}")
            (output / "browser_live_demand_result.json").write_text(
                json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
            print(json.dumps(result, ensure_ascii=False, indent=2))
            browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8875")
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--expected-map-cells", type=int, default=1000000)
    args = parser.parse_args()
    run(args.url, args.output, args.expected_map_cells)
