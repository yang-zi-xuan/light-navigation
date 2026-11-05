"""Read-only WebSocket priority allocation probe. Uses three temporary display clients."""

import argparse
import asyncio
import json
from pathlib import Path
import struct
import time

import aiohttp


def metadata(value):
    if isinstance(value, str):
        return json.loads(value)
    if len(value) < 8 or value[:4] not in (b"BPXC", b"BPXB"):
        raise ValueError("unknown binary stream packet")
    size = struct.unpack_from("<I", value, 4)[0]
    return json.loads(value[8:8 + size])


class Client:
    def __init__(self, view):
        self.view = view
        self.state = {}
        self.counts = {}
        self.bytes = 0
        self.errors = []
        self.session = aiohttp.ClientSession(cookie_jar=aiohttp.CookieJar(unsafe=True))

    async def open(self, base):
        async with self.session.get(base + "/api/v1/session") as response:
            response.raise_for_status()
            identity = await response.json()
        async with self.session.get(base + "/api/v1/config", headers={"X-G1-Page": identity["page_id"]}) as response:
            response.raise_for_status()
            config = await response.json()
        self.layer = next(layer["id"] for layer in config["layers"]
            if layer.get("view") == self.view and (
                layer["type"] == "nav_msgs/msg/OccupancyGrid" if self.view == "map"
                else layer["type"] == "sensor_msgs/msg/PointCloud2"))
        self.ws = await self.session.ws_connect(base + "/api/v1/stream?demand=explicit&client_id=" + identity["page_id"])
        self.reader = asyncio.create_task(self.read())
        await self.select(True)

    async def select(self, visible):
        await self.ws.send_json({"kind": "display_layers", "layer_ids": [self.layer] if visible else []})

    async def read(self):
        async for incoming in self.ws:
            if incoming.type not in (aiohttp.WSMsgType.TEXT, aiohttp.WSMsgType.BINARY):
                continue
            self.bytes += len(incoming.data.encode()) if isinstance(incoming.data, str) else len(incoming.data)
            packet = metadata(incoming.data)
            if packet["kind"] == "state":
                self.state = packet["state"].get("stream", {})
            displays = packet.get("displays", []) if packet["kind"] == "display_batch" else [packet]
            sequence = 0
            for display in displays:
                if display["kind"] != "display":
                    continue
                layer = display["layer_id"]
                self.counts[layer] = self.counts.get(layer, 0) + 1
                sequence = max(sequence, display.get("stream_sequence", 0))
                if display.get("error"):
                    self.errors.append(display["error"])
            if sequence:
                await self.ws.send_json({"kind": "display_ack", "sequence": sequence})

    async def close(self):
        if hasattr(self, "ws"):
            await self.ws.close()
        if hasattr(self, "reader"):
            await self.reader
        await self.session.close()

    def summary(self):
        return {"state": dict(self.state), "bytes": self.bytes,
                "layer_counts": dict(self.counts), "errors": list(self.errors)}


async def run(url, output):
    clients = {view: Client(view) for view in ("map", "processed", "raw")}
    result = {"url": url, "input": "live gateway, three temporary read-only clients", "stages": {}}
    try:
        for client in clients.values():
            await client.open(url.rstrip("/"))
        await asyncio.sleep(3.0)
        states = {view: client.summary() for view, client in clients.items()}
        result["stages"]["all_visible"] = states
        maximum = states["map"]["state"]["gateway_wire_bytes_per_second"]
        for view, weight in {"map": 8, "processed": 3, "raw": 1}.items():
            state = states[view]["state"]
            assert state["active_display_clients"] == 3, states
            assert abs(state["wire_bytes_per_second"] - maximum * weight / 12) <= 1, states
            assert clients[view].counts.get(clients[view].layer, 0) > 0, states
        await clients["map"].select(False)
        await asyncio.sleep(0.7)
        map_count = dict(clients["map"].counts)
        await asyncio.sleep(2.0)
        assert clients["map"].counts == map_count
        states = {view: client.summary() for view, client in clients.items()}
        result["stages"]["map_hidden"] = states
        assert states["processed"]["state"]["active_display_clients"] == 2
        assert abs(states["processed"]["state"]["wire_bytes_per_second"] - maximum * 3 / 4) <= 1
        assert abs(states["raw"]["state"]["wire_bytes_per_second"] - maximum / 4) <= 1
        await clients["raw"].select(False)
        await asyncio.sleep(2.0)
        result["stages"]["only_processed"] = {view: client.summary() for view, client in clients.items()}
        assert clients["processed"].state["active_display_clients"] == 1
        assert clients["processed"].state["wire_bytes_per_second"] == maximum
        result["passed"] = True
    except Exception as error:
        result["passed"] = False
        result["failure"] = str(error)
        raise
    finally:
        await asyncio.gather(*(client.close() for client in clients.values()), return_exceptions=True)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--url", default="http://127.0.0.1:8875")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    asyncio.run(run(args.url, args.output))
