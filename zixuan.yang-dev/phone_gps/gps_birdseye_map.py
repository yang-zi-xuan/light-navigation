#!/usr/bin/env python3
"""Create a bird's-eye HTML map from a rosbag2 GPS recording."""
from __future__ import annotations

import argparse
import html
import json
import math
from pathlib import Path
import sqlite3
import struct
import sys
from datetime import datetime, timezone


FIX_TOPIC = "/sensors/phone/gps/fix"


def read_fix_rows(bag: Path) -> list[dict]:
    dbs = sorted(bag.glob("*.db3"))
    if not dbs:
        raise RuntimeError(f"找不到 rosbag2 数据库：{bag}")
    rows: list[dict] = []
    for db in dbs:
        with sqlite3.connect(db) as conn:
            topic = conn.execute("SELECT id FROM topics WHERE name=?", (FIX_TOPIC,)).fetchone()
            if not topic:
                continue
            for stamp, raw in conn.execute(
                "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY timestamp",
                (topic[0],),
            ):
                data = bytes(raw)
                if len(data) < 4 or data[:2] not in (b"\x00\x00", b"\x00\x01"):
                    continue
                endian = "<" if data[1] == 1 else ">"
                # CDR encapsulation is four bytes; alignment is relative to its payload.
                base = 4
                offset = base
                if offset + 8 > len(data):
                    continue
                sec, nanosec = struct.unpack_from(endian + "iI", data, offset)
                offset += 8
                if offset + 4 > len(data):
                    continue
                frame_len = struct.unpack_from(endian + "I", data, offset)[0]
                offset += 4 + frame_len
                if frame_len < 1 or offset + 1 > len(data):
                    continue
                status = struct.unpack_from(endian + "b", data, offset)[0]
                offset += 1
                # Skip NavSatStatus.service (uint16), then align latitude to 8 bytes.
                offset += (-((offset - base) % 2)) % 2
                offset += 2
                offset += (-((offset - base) % 8)) % 8
                if offset + 24 + 72 > len(data):
                    continue
                latitude, longitude, altitude = struct.unpack_from(endian + "ddd", data, offset)
                offset += 24
                covariance = struct.unpack_from(endian + "9d", data, offset)
                accuracy_m = (math.sqrt(covariance[0])
                              if math.isfinite(covariance[0]) and covariance[0] >= 0 else None)
                # STATUS_NO_FIX is -1; retain only actual fixes with finite coordinates.
                if status < 0 or not (math.isfinite(latitude) and math.isfinite(longitude)
                                      and -90 <= latitude <= 90 and -180 <= longitude <= 180):
                    continue
                message_ns = (sec * 1_000_000_000 + nanosec) if sec or nanosec else int(stamp)
                try:
                    timestamp = datetime.fromtimestamp(message_ns / 1_000_000_000,
                                                       tz=timezone.utc).astimezone().isoformat(timespec="seconds")
                except (OverflowError, OSError, ValueError):
                    timestamp = ""
                rows.append({"timestamp_ns": int(stamp), "timestamp": timestamp,
                             "latitude": latitude, "longitude": longitude,
                             "altitude": altitude if math.isfinite(altitude) else None,
                             "accuracy_m": accuracy_m})
    rows.sort(key=lambda row: row["timestamp_ns"])
    return rows


def write_map(points: list[dict], output: Path, title: str) -> None:
    payload = json.dumps(points, ensure_ascii=False)
    center = [points[len(points) // 2]["latitude"], points[len(points) // 2]["longitude"]]
    doc = f'''<!doctype html>
<html lang="zh-CN"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>{html.escape(title)}</title>
<link rel="stylesheet" href="https://unpkg.com/leaflet@1.9.4/dist/leaflet.css">
<style>html,body,#map{{height:100%;margin:0}}.panel{{position:absolute;z-index:1000;top:12px;left:12px;background:#fff;padding:10px 12px;border-radius:6px;box-shadow:0 1px 6px #777;font:14px sans-serif}}</style></head>
<body><div id="map"></div><div class="panel"><b>{html.escape(title)}</b><br>有效定位点：{len(points)}<br>红色：起点　蓝色：终点</div>
<script src="https://unpkg.com/leaflet@1.9.4/dist/leaflet.js"></script><script>
const points={payload}; const map=L.map('map').setView({json.dumps(center)},18);
L.tileLayer('https://{{s}}.tile.openstreetmap.org/{{z}}/{{x}}/{{y}}.png',{{maxZoom:19,attribution:'© OpenStreetMap contributors'}}).addTo(map);
const coords=points.map(p=>[p.latitude,p.longitude]); const line=L.polyline(coords,{{color:'#1976d2',weight:4,opacity:.85}}).addTo(map);
points.forEach((p,i)=>L.circleMarker(coords[i],{{radius:3,color:'#0d47a1',fillColor:'#42a5f5',fillOpacity:.8,weight:1}}).addTo(map).bindPopup(`定位点 ${{i+1}}<br>${{p.timestamp||''}}<br>精度：${{p.accuracy_m==null?'未知':p.accuracy_m.toFixed(1)+' m'}}`));
const last=points[points.length-1]; const bounds=line.getBounds();
if(last.accuracy_m!==null && last.accuracy_m>0){{const area=L.circle(coords[coords.length-1],{{radius:last.accuracy_m,color:'#ef6c00',fillColor:'#ffb74d',fillOpacity:.12,weight:2}}).addTo(map).bindPopup(`最新点报告精度约 ${{last.accuracy_m.toFixed(1)}} m`);bounds.extend(area.getBounds());}}
if(points.length){{L.circleMarker(coords[0],{{radius:8,color:'#d32f2f',fillColor:'#f44336',fillOpacity:1}}).addTo(map).bindPopup('起点');L.circleMarker(coords[coords.length-1],{{radius:8,color:'#1565c0',fillColor:'#2196f3',fillOpacity:1}}).addTo(map).bindPopup('终点');}}
if(new Set(coords.map(p=>p.join(','))).size>1){{map.fitBounds(bounds,{{padding:[35,35]}});}}
</script></body></html>'''
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(doc, encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description="将 GPS rosbag2 录制转换为鸟瞰轨迹地图")
    parser.add_argument("bag", type=Path, help="rosbag2 目录")
    parser.add_argument("--output", "-o", type=Path, help="HTML 输出文件")
    args = parser.parse_args()
    try:
        points = read_fix_rows(args.bag.expanduser())
        if not points:
            raise RuntimeError("录制中没有有效的 GPS 坐标")
        output = args.output or args.bag / "birdseye_map.html"
        write_map(points, output.expanduser(), args.bag.name)
        print(f"已生成：{output.expanduser()}（{len(points)} 个有效 GPS 点）")
        return 0
    except (OSError, sqlite3.Error, RuntimeError, struct.error) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
