"""Browser acceptance with offline display input; never connects to ROS or publishes goals."""

import argparse
import base64
import json
from pathlib import Path
import struct
import zlib

from playwright.sync_api import expect, sync_playwright


def run(url, profile_path, output, map_only=False):
    config = json.loads(profile_path.read_text(encoding="utf-8"))
    output.mkdir(parents=True, exist_ok=True)
    map_layer = next(layer for layer in config["layers"] if layer["type"] == "nav_msgs/msg/OccupancyGrid")
    cells = bytearray(600 * 600)
    for y in range(260, 340):
        cells[y * 600 + 330:y * 600 + 334] = bytes([100] * 4)
    grid = {
        "kind": "display", "layer_id": map_layer["id"], "topic": map_layer["topic"],
        "type": map_layer["type"], "frame": "map", "received_at": 1,
        "age_seconds": 0, "revision": 1, "stream_sequence": 1,
        "transform": {"translation": {"x": 0, "y": 0, "z": 0},
                      "rotation": {"x": 0, "y": 0, "z": 0, "w": 1}},
        "message": {
            "header": {"frame_id": "map"},
            "info": {"width": 600, "height": 600, "resolution": 0.1,
                     "origin": {"position": {"x": -30, "y": -30, "z": 0},
                                "orientation": {"x": 0, "y": 0, "z": 0, "w": 1}}},
            "data_encoding": "zlib-int8-base64",
            "data": base64.b64encode(zlib.compress(cells)).decode(),
        },
    }
    obstacle_layer = next(layer for layer in config["layers"] if layer["id"] == "dynamic_obstacles")
    points = [(x / 10, y / 10, 0.2) for x in range(12, 30) for y in range(8, 26)]
    obstacle = {**grid, "layer_id": obstacle_layer["id"], "topic": obstacle_layer["topic"],
                "type": obstacle_layer["type"], "message": {
                    "header": {"frame_id": "map"}, "width": len(points), "height": 1,
                    "point_step": 12, "row_step": 12 * len(points), "is_bigendian": False,
                    "fields": [{"name": name, "offset": index * 4, "datatype": 7, "count": 1}
                               for index, name in enumerate(["x", "y", "z"])],
                    "data": base64.b64encode(b"".join(struct.pack("<fff", *point) for point in points)).decode()}}
    history = json.loads(json.dumps(obstacle))
    history["layer_id"], history["topic"] = "static_history_obstacles", "/static_history_obstacles"
    history["message"]["data"] = base64.b64encode(
        b"".join(struct.pack("<fff", -x, -y, z) for x, y, z in points)).decode()
    mock = r"""
    window.__wire = [];
    window.__sockets = [];
    window.__testHidden = false;
    window.__obstacleRevision = 0;
    Object.defineProperty(document, 'hidden', {get: () => window.__testHidden});
    localStorage.setItem('g1.console.plotLayout.v2', JSON.stringify({
      panels: [{id:'p',mode:'time',series:[]}],windowSeconds:30,watching:['/test/status'],active:'p'
    }));
    window.WebSocket = class {
      static OPEN = 1;
      constructor(url) {
        this.url = url; this.readyState = 1;
        window.__sockets.push(this);
        setTimeout(() => this.onopen?.({}), 0);
      }
      send(value) {
        const packet = JSON.parse(value);
        window.__wire.push(packet);
        if (packet.kind === 'display_layers' && packet.layer_ids.includes(GRID.layer_id)) {
          setTimeout(() => this.onmessage?.({data: JSON.stringify(GRID)}), 0);
        }
        if (packet.kind === 'display_layers' && packet.layer_ids.includes(OBSTACLE.layer_id)) {
          const value = OBSTACLE;
          value.revision = ++window.__obstacleRevision;
          value.received_at = value.revision / 10;
          setTimeout(() => this.onmessage?.({data: JSON.stringify(value)}), 0);
        }
        if (packet.kind === 'display_layers' && packet.layer_ids.includes(HISTORY.layer_id)) {
          setTimeout(() => this.onmessage?.({data: JSON.stringify(HISTORY)}), 0);
        }
      }
      close() { this.readyState = 3; }
    };
    window.__emitEmptyObstacle = () => {
      const value = OBSTACLE;
      value.revision = ++window.__obstacleRevision;
      value.received_at = value.revision / 10;
      value.message.width = value.message.row_step = 0;
      value.message.data = '';
      window.__sockets.at(-1).onmessage({data: JSON.stringify(value)});
    };
    """.replace("GRID", json.dumps(grid)).replace("OBSTACLE", json.dumps(obstacle)).replace("HISTORY", json.dumps(history))
    errors, console_errors, requests, checks = [], [], [], []
    session_number = 0
    fail_unsubscribe = True
    hold_subscribe = False
    deferred_subscribes = []
    with sync_playwright() as p:
        browser = p.chromium.launch(headless=True,
            executable_path=r"C:\Program Files\Google\Chrome\Application\chrome.exe",
            args=["--enable-unsafe-swiftshader"])
        context = browser.new_context(viewport={"width": 1440, "height": 960})
        page = context.new_page()
        page.on("pageerror", lambda error: errors.append(str(error)))
        page.on("console", lambda msg: console_errors.append(msg.text) if msg.type == "error" else None)
        page.add_init_script(mock)

        def api(route):
            nonlocal session_number, fail_unsubscribe, hold_subscribe
            endpoint = route.request.url.split("/api/v1/")[-1].split("?")[0]
            if route.request.method == "POST":
                requests.append({"endpoint": endpoint, "body": route.request.post_data_json,
                                 "page_id": route.request.headers.get("x-g1-page")})
            if endpoint == "session":
                session_number += 1
            if endpoint == "plots/unsubscribe" and fail_unsubscribe:
                fail_unsubscribe = False
                route.fulfill(status=503, json={"error": "test temporary release failure"})
                return
            if endpoint == "plots/subscribe" and hold_subscribe:
                hold_subscribe = False
                deferred_subscribes.append(route)
                return
            values = {
                "session": {"session_token": "test", "owner": "test", "page_id": "test" + str(session_number)},
                "config": config, "clock": {"monotonic_seconds": 1},
                "topics": {"topics": []}, "tf": {"frames": []},
                "plots": {"topics": []},
                "plots/subscribe": {"topic": "/test/status", "type": "std_msgs/msg/String",
                                    "fields": ["data"], "truncated": False},
            }
            route.fulfill(json=values.get(endpoint, {}))

        page.route("**/api/v1/**", api)
        page.goto(url, wait_until="networkidle")
        expect(page.get_by_text("网页已连接", exact=True)).to_be_visible()
        expect(page.get_by_role("tab", name="实时二维地图", exact=True)).to_have_attribute("aria-selected", "true")
        page.wait_for_function("id => JSON.parse(document.querySelector('canvas').dataset.counts || '{}')[id] === 360000", arg=map_layer["id"])
        page.wait_for_function("JSON.parse(document.querySelector('canvas').dataset.counts || '{}').dynamic_obstacles === 324")
        page.wait_for_function("JSON.parse(document.querySelector('canvas').dataset.counts || '{}').static_history_obstacles === 324")
        assert not requests, requests
        assert page.evaluate("window.__sockets.length") == 1
        assert "demand=explicit" in page.evaluate("window.__sockets[0].url")
        assert "view=" not in page.evaluate("window.__sockets[0].url")
        assert page.evaluate("JSON.parse(document.querySelector('canvas').dataset.errors)") == {}
        page.screenshot(path=str(output / "desktop_map.png"), full_page=True)
        checks.append("默认二维地图实际渲染600x600压缩栅格、324个当前障碍和324个历史占据点")
        assert [layer["id"] for layer in config["layers"] if layer["view"] == "map" and "PointCloud" in layer["type"]] == ["dynamic_obstacles", "static_history_obstacles"]

        def selected():
            return page.evaluate("window.__wire.filter(p=>p.kind==='display_layers').at(-1).layer_ids")

        obstacle_toggle = page.locator(".layer-row").filter(has_text=obstacle_layer["label"]).get_by_role("checkbox")
        obstacle_toggle.uncheck()
        page.wait_for_function("!window.__wire.filter(p=>p.kind==='display_layers').at(-1).layer_ids.includes('dynamic_obstacles')")
        history_toggle = page.locator(".layer-row").filter(has_text="历史占据障碍").get_by_role("checkbox")
        history_toggle.uncheck()
        page.wait_for_function("!window.__wire.filter(p=>p.kind==='display_layers').at(-1).layer_ids.includes('static_history_obstacles')")
        assert map_layer["id"] in selected()
        history_toggle.check()
        obstacle_toggle.check()
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1).layer_ids.includes('dynamic_obstacles')")
        page.evaluate("window.__emitEmptyObstacle()")
        page.wait_for_function("JSON.parse(document.querySelector('canvas').dataset.counts || '{}').dynamic_obstacles === 0")
        obstacle_toggle.uncheck()
        obstacle_toggle.check()
        page.wait_for_function("JSON.parse(document.querySelector('canvas').dataset.counts || '{}').dynamic_obstacles === 324")
        checks.append("隐藏当前及历史两层释放对应需求并保留ESDF，恢复后当前空观测清除旧点")
        if map_only:
            page.set_viewport_size({"width": 390, "height": 844})
            page.wait_for_timeout(500)
            assert page.evaluate("document.documentElement.scrollWidth <= innerWidth + 1")
            assert page.evaluate("JSON.parse(document.querySelector('canvas').dataset.errors)") == {}
            page.screenshot(path=str(output / "narrow_map.png"), full_page=True)
            assert not errors and not console_errors, (errors, console_errors)
            result = {"input": "offline mock only", "checks": checks + ["390px窄屏无横向溢出，两层场景无错误"],
                      "javascript_errors": errors, "console_errors": console_errors,
                      "sockets": page.evaluate("window.__sockets.length"),
                      "display_selections": page.evaluate("window.__wire.filter(p=>p.kind==='display_layers')")}
            (output / "browser_demand_result.json").write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding="utf-8")
            print(json.dumps(result,ensure_ascii=False,indent=2))
            browser.close()
            return

        page.get_by_role("tab", name="处理后点云", exact=True).click()
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1)?.layer_ids.includes('cloud')")
        assert all(next(layer["view"] for layer in config["layers"] if layer["id"] == item) == "processed" for item in selected())
        page.get_by_role("tab", name="原始雷达", exact=True).click()
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1)?.layer_ids.includes('raw_cloud')")
        page.get_by_role("button", name="全部隐藏", exact=True).click()
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1)?.layer_ids.length === 0")
        assert page.evaluate("window.__sockets.length") == 1
        checks.append("切换三个视图保持同一WS，隐藏原始点云后需求为空")
        page.get_by_role("tab", name="实时二维地图", exact=True).click()
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1)?.layer_ids.length > 0")
        page.evaluate("window.__testHidden=true; document.dispatchEvent(new Event('visibilitychange'))")
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1)?.layer_ids.length === 0")
        page.evaluate("window.__testHidden=false; document.dispatchEvent(new Event('visibilitychange'))")
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1)?.layer_ids.length > 0")
        checks.append("浏览器visibilitychange暂停并恢复显示需求")

        page.get_by_role("button", name="设置", exact=True).click()
        page.wait_for_function("window.__wire.filter(p=>p.kind==='display_layers').at(-1)?.layer_ids.length === 0")
        assert not requests, requests
        page.get_by_role("button", name="曲线", exact=True).click()
        expect(page.get_by_role("button", name="暂停", exact=True)).to_be_visible()
        page.wait_for_timeout(250)
        assert any(item["endpoint"] == "plots/subscribe" for item in requests), requests
        page.get_by_role("button", name="暂停", exact=True).click()
        page.wait_for_timeout(250)
        assert requests[-1]["endpoint"] == "plots/unsubscribe", requests
        page.wait_for_timeout(3300)
        assert sum(item["endpoint"] == "plots/unsubscribe" for item in requests) >= 2, requests
        page.get_by_role("button", name="继续", exact=True).click()
        page.wait_for_timeout(250)
        assert requests[-1]["endpoint"] == "plots/subscribe", requests
        page.get_by_role("button", name="工作台", exact=True).click()
        page.wait_for_timeout(250)
        assert requests[-1]["endpoint"] == "plots/unsubscribe", requests
        checks.append("非工作台停止显示流，曲线只当前页订阅，暂停及离开均释放")
        checks.append("取消订阅临时失败后按3秒间隔重试释放")

        hold_subscribe = True
        page.get_by_role("button", name="曲线", exact=True).click()
        page.wait_for_timeout(150)
        assert deferred_subscribes
        page.get_by_role("button", name="工作台", exact=True).click()
        page.evaluate("const socket=window.__sockets.at(-1); socket.close(); socket.onclose?.({})")
        page.wait_for_function("window.__sockets.length === 2")
        expect(page.get_by_text("网页已连接", exact=True)).to_be_visible()
        previous = len(requests)
        deferred_subscribes.pop().fulfill(json={"topic": "/test/status", "fields": ["data"]})
        page.wait_for_timeout(200)
        assert len(requests) == previous, requests
        page.get_by_role("button", name="曲线", exact=True).click()
        page.wait_for_timeout(200)
        assert requests[-1]["endpoint"] == "plots/subscribe" and requests[-1]["page_id"] == "test2", requests
        page.get_by_role("button", name="工作台", exact=True).click()
        page.wait_for_timeout(200)
        assert requests[-1]["endpoint"] == "plots/unsubscribe" and requests[-1]["page_id"] == "test2", requests
        checks.append("旧会话延迟HTTP响应不能污染重连后的持有记录，新页面正常订阅与释放")

        page.set_viewport_size({"width": 390, "height": 844})
        page.wait_for_timeout(500)
        assert page.evaluate("document.documentElement.scrollWidth <= innerWidth + 1")
        page.screenshot(path=str(output / "narrow_map.png"), full_page=True)
        checks.append("390px窄屏无横向溢出")
        assert not errors, errors
        # 503 是本检查注入的释放失败，浏览器仅可记录这条预期网络错误。
        assert all("503" in error for error in console_errors), console_errors
        result = {"input": "offline mock only", "checks": checks,
                  "javascript_errors": errors, "console_errors": [],
                  "injected_network_errors": console_errors,
                  "sockets": page.evaluate("window.__sockets.length"), "plot_requests": requests,
                  "display_selections": page.evaluate("window.__wire.filter(p=>p.kind==='display_layers')")}
        (output / "browser_demand_result.json").write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(result, ensure_ascii=False, indent=2))
        browser.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:5186")
    parser.add_argument("--profile-json", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--map-only", action="store_true", help="Only check map obstacle layers, empty frames and responsive rendering")
    args = parser.parse_args()
    run(args.url, args.profile_json, args.output, args.map_only)
