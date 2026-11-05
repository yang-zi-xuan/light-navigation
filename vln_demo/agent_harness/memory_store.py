"""Lossless, task-local navigation records and content-addressed image assets.

The database keeps original text/JSON and image bytes. Public model-generated
image annotations are separate versioned records; they never rewrite originals.
Image IDs identify individual observations even when bytes share an asset file.
"""
from __future__ import annotations

import base64
from collections import deque
import hashlib
import json
import math
from pathlib import Path
import re
import sqlite3
import threading
import time
from urllib.parse import unquote_to_bytes
import uuid


_TASK_ID = re.compile(r"^[A-Za-z0-9_-]{1,128}$")
_RECORD_ID = re.compile(r"^rec_[0-9a-f]{32}$")
_IMAGE_ID = re.compile(r"^img_[0-9a-f]{32}$")
_DIGEST = re.compile(r"^[0-9a-f]{64}$")
_OMIT = object()


def _json(value) -> str:
    return json.dumps(value, ensure_ascii=False, separators=(",", ":"), allow_nan=False)


def _integer(value, name: str, minimum: int = 0, maximum: int | None = None) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
        raise ValueError(f"invalid {name}")
    if maximum is not None and value > maximum:
        raise ValueError(f"invalid {name}")
    return value


def _image_mime(payload: bytes) -> str | None:
    if payload.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png"
    if payload.startswith(b"\xff\xd8\xff"):
        return "image/jpeg"
    if payload.startswith((b"GIF87a", b"GIF89a")):
        return "image/gif"
    if payload.startswith(b"RIFF") and payload[8:12] == b"WEBP":
        return "image/webp"
    return None


class MemoryStore:
    def __init__(self, directory, task_id: str | None = None):
        self._open(directory, task_id, readonly=False)

    @classmethod
    def open_readonly(cls, directory, task_id: str):
        """Open an existing task only; never create another task or database."""
        if task_id is None:
            raise ValueError("task_id is required for read-only memory")
        instance = cls.__new__(cls)
        instance._open(directory, task_id, readonly=True)
        return instance

    def _open(self, directory, task_id, readonly: bool) -> None:
        if task_id is not None and (not isinstance(task_id, str) or not _TASK_ID.fullmatch(task_id)):
            raise ValueError("invalid task_id")
        self.directory = Path(directory).resolve()
        self.readonly = readonly
        self._lock = threading.RLock()
        self._closed = False
        self._record_image_bindings = {}
        database = self.directory / "memory.sqlite3"
        if readonly:
            if not database.is_file() or database.is_symlink():
                raise ValueError("task memory does not exist")
            self._db = sqlite3.connect(database.as_uri() + "?mode=ro", uri=True, check_same_thread=False)
            self._db.execute("PRAGMA query_only=ON")
        else:
            self.directory.mkdir(parents=True, exist_ok=True)
            if database.is_symlink():
                raise ValueError("memory database must not be a symbolic link")
            self._db = sqlite3.connect(database, check_same_thread=False)
            self._db.execute("PRAGMA journal_mode=WAL")
        self._db.row_factory = sqlite3.Row
        self.assets = self.directory / "assets"
        try:
            if not readonly:
                self.assets.mkdir(exist_ok=True)
            if self.assets.resolve().parent != self.directory or self.assets.is_symlink():
                raise ValueError("invalid memory assets directory")
            if not readonly:
                self._create_schema()
            saved = self._db.execute("SELECT value FROM metadata WHERE key='task_id'").fetchone()
            if saved is None:
                if readonly:
                    raise ValueError("task memory has no identity")
                self.task_id = task_id or "task_" + uuid.uuid4().hex
                with self._db:
                    self._db.execute("INSERT INTO metadata(key,value) VALUES('task_id',?)", (self.task_id,))
            else:
                self.task_id = saved[0]
                if task_id is not None and task_id != self.task_id:
                    raise ValueError("task_id does not match this memory")
                if not _TASK_ID.fullmatch(self.task_id):
                    raise ValueError("invalid saved task_id")
        except BaseException:
            self._db.close()
            self._closed = True
            raise

    def _create_schema(self) -> None:
        self._db.executescript("""
            CREATE TABLE IF NOT EXISTS metadata(key TEXT PRIMARY KEY, value TEXT NOT NULL);
            CREATE TABLE IF NOT EXISTS records(
                seq INTEGER PRIMARY KEY AUTOINCREMENT, record_id TEXT UNIQUE NOT NULL,
                kind TEXT NOT NULL, content_json TEXT NOT NULL, cycle INTEGER NOT NULL,
                source TEXT NOT NULL, batch_json TEXT NOT NULL, call_id TEXT,
                refs_json TEXT NOT NULL, created_at_ns INTEGER NOT NULL);
            CREATE TABLE IF NOT EXISTS images(
                seq INTEGER PRIMARY KEY AUTOINCREMENT, image_id TEXT UNIQUE NOT NULL,
                record_id TEXT NOT NULL, mime_type TEXT NOT NULL, sha256 TEXT NOT NULL,
                size_bytes INTEGER NOT NULL, wire_json TEXT NOT NULL,
                FOREIGN KEY(record_id) REFERENCES records(record_id));
            CREATE TABLE IF NOT EXISTS record_images(
                seq INTEGER PRIMARY KEY AUTOINCREMENT, record_id TEXT NOT NULL, image_id TEXT NOT NULL);
            CREATE INDEX IF NOT EXISTS record_lookup ON records(kind,cycle,source,seq);
            CREATE INDEX IF NOT EXISTS images_record ON images(record_id,seq);
            CREATE INDEX IF NOT EXISTS record_images_image ON record_images(image_id,record_id);
            CREATE TABLE IF NOT EXISTS image_annotation_latest(
                image_id TEXT PRIMARY KEY, record_id TEXT NOT NULL, version INTEGER NOT NULL,
                FOREIGN KEY(image_id) REFERENCES images(image_id),
                FOREIGN KEY(record_id) REFERENCES records(record_id));
        """)

    def close(self) -> None:
        with self._lock:
            if not self._closed:
                self._db.close()
                self._closed = True

    def add_record(self, kind, content, *, cycle=0, source="", batch=None, call_id=None, refs=None,
                   image_bindings=None) -> str:
        if self.readonly:
            raise PermissionError("task memory is read-only")
        if not isinstance(kind, str) or not kind or not isinstance(source, str):
            raise ValueError("invalid record metadata")
        _integer(cycle, "cycle")
        if call_id is not None and not isinstance(call_id, str):
            raise ValueError("invalid call_id")
        if image_bindings is not None and (kind != "model_request" or not isinstance(image_bindings, list)):
            raise ValueError("image_bindings is only supported for model_request lists")
        record_id = "rec_" + uuid.uuid4().hex
        with self._lock, self._db:
            try:
                if image_bindings is not None:
                    for image_id in image_bindings:
                        self._image_metadata(image_id)
                    self._record_image_bindings[record_id] = deque(image_bindings)
                self._db.execute(
                    "INSERT INTO records(record_id,kind,content_json,cycle,source,batch_json,call_id,refs_json,created_at_ns) VALUES(?,?,?,?,?,?,?,?,?)",
                    (record_id, kind, "null", cycle, source, _json(batch), call_id, _json(refs if refs is not None else []), time.time_ns()),
                )
                packed = self._pack(content, record_id)
                if image_bindings is not None and self._record_image_bindings[record_id]:
                    raise ValueError("image_bindings contains more IDs than model input images")
                self._db.execute("UPDATE records SET content_json=? WHERE record_id=?", (_json(None if packed is _OMIT else packed), record_id))
            finally:
                self._record_image_bindings.pop(record_id, None)
        return record_id

    def _has_annotation_table(self) -> bool:
        return self._db.execute(
            "SELECT 1 FROM sqlite_master WHERE type='table' AND name='image_annotation_latest'"
        ).fetchone() is not None

    def _latest_annotation_row(self, image_id):
        if self._has_annotation_table():
            row = self._db.execute(
                "SELECT records.* FROM records JOIN image_annotation_latest latest "
                "ON records.record_id=latest.record_id WHERE latest.image_id=? AND records.kind='image_annotation'",
                (image_id,),
            ).fetchone()
            if row is not None:
                return row
        # Old read-only databases have no new table. The link-based fallback
        # also supports reading archives whose optional latest index is absent.
        return self._db.execute(
            "SELECT records.* FROM records JOIN record_images links ON records.record_id=links.record_id "
            "WHERE links.image_id=? AND records.kind='image_annotation' ORDER BY records.seq DESC LIMIT 1",
            (image_id,),
        ).fetchone()

    def _annotation_data(self, row):
        if row is None:
            return None
        content = self._unpack(json.loads(row["content_json"]), False)
        if not isinstance(content, dict):
            return None
        return {**content, "record_id": row["record_id"], "task_id": self.task_id,
                "cycle": row["cycle"], "source": row["source"], "created_at_ns": row["created_at_ns"]}

    def latest_image_annotation(self, image_id) -> dict | None:
        with self._lock:
            self._image_metadata(image_id)  # Only image IDs belonging to this task.
            return self._annotation_data(self._latest_annotation_row(image_id))

    def add_image_annotation(self, image_id, label, summary, *, cycle=0, model_request=0,
                             model_record_id=None, source_request_id=None) -> dict:
        """Append one public interpretation and atomically advance its pointer.

        Old records and original image bytes are never rewritten. Equal bytes
        may represent distinct observations, so versions are keyed by image_id.
        """
        if self.readonly:
            raise PermissionError("task memory is read-only")
        if not isinstance(label, str) or not label.strip() or not isinstance(summary, str) or not summary.strip():
            raise ValueError("image annotation requires a nonempty label and summary")
        _integer(cycle, "cycle")
        _integer(model_request, "model_request")
        for name, value in (("model_record_id", model_record_id), ("source_request_id", source_request_id)):
            if value is not None and (not isinstance(value, str) or not value.strip()):
                raise ValueError("invalid " + name)
        with self._lock, self._db:
            self._image_metadata(image_id)
            previous = self._annotation_data(self._latest_annotation_row(image_id))
            version = previous["version"] + 1 if previous is not None else 1
            created = time.time_ns()
            record_id = "rec_" + uuid.uuid4().hex
            content = {"role": "image_annotation", "model_generated": True, "image_id": image_id,
                       "label": label, "summary": summary, "version": version,
                       "model_request": model_request, "model_record_id": model_record_id,
                       "source_request_id": source_request_id}
            refs = [image_id] + ([model_record_id] if model_record_id is not None else [])
            # These fields are literal public text, even if a string happens to
            # start with data:image/. Do not reinterpret an annotation as an asset.
            packed = {"t": "dict", "v": [[key, value] for key, value in content.items()]}
            self._db.execute(
                "INSERT INTO records(record_id,kind,content_json,cycle,source,batch_json,call_id,refs_json,created_at_ns) "
                "VALUES(?,?,?,?,?,?,?,?,?)",
                (record_id, "image_annotation", _json(packed), cycle, "model_image_understanding", "null", None,
                 _json(refs), created),
            )
            self._db.execute("INSERT INTO record_images(record_id,image_id) VALUES(?,?)", (record_id, image_id))
            self._db.execute(
                "INSERT INTO image_annotation_latest(image_id,record_id,version) VALUES(?,?,?) "
                "ON CONFLICT(image_id) DO UPDATE SET record_id=excluded.record_id,version=excluded.version",
                (image_id, record_id, version),
            )
            return {**content, "record_id": record_id, "task_id": self.task_id, "cycle": cycle,
                    "source": "model_image_understanding", "created_at_ns": created}

    def _image(self, payload: bytes, mime_type: str, wire: dict, record_id: str) -> dict:
        digest = hashlib.sha256(payload).hexdigest()
        if record_id in self._record_image_bindings:
            bindings = self._record_image_bindings[record_id]
            if not bindings:
                raise ValueError("model input contains more images than image_bindings")
            image_id = bindings.popleft()
            metadata = self._image_metadata(image_id)
            if metadata["sha256"] != digest or metadata["mime_type"] != mime_type:
                raise ValueError("model input image does not match its explicit image binding")
            self._db.execute("INSERT INTO record_images(record_id,image_id) VALUES(?,?)", (record_id, image_id))
            return {"t": "image", "id": image_id, "wire": wire}
        record_kind = self._db.execute("SELECT kind FROM records WHERE record_id=?", (record_id,)).fetchone()[0]
        if record_kind in {"model_request", "model_response", "memory_wire_output"}:
            existing = self._db.execute("SELECT image_id FROM images WHERE sha256=? AND mime_type=? ORDER BY seq DESC LIMIT 1", (digest, mime_type)).fetchone()
            if existing is not None:
                image_id = existing[0]
                self._db.execute("INSERT INTO record_images(record_id,image_id) VALUES(?,?)", (record_id, image_id))
                return {"t": "image", "id": image_id, "wire": wire}
        target = self.assets / digest
        if target.is_symlink():
            raise ValueError("invalid memory asset")
        if target.exists():
            if target.read_bytes() != payload:
                raise ValueError("memory asset integrity check failed")
        else:
            # Exclusive creation also handles identical images arriving concurrently.
            try:
                with target.open("xb") as output:
                    output.write(payload)
            except FileExistsError:
                if target.read_bytes() != payload:
                    raise ValueError("memory asset integrity check failed")
        image_id = "img_" + uuid.uuid4().hex
        self._db.execute(
            "INSERT INTO images(image_id,record_id,mime_type,sha256,size_bytes,wire_json) VALUES(?,?,?,?,?,?)",
            (image_id, record_id, mime_type, digest, len(payload), _json(wire)),
        )
        self._db.execute("INSERT INTO record_images(record_id,image_id) VALUES(?,?)", (record_id, image_id))
        return {"t": "image", "id": image_id, "wire": wire}

    def _pack_base64(self, text: str, mime_type: str, record_id: str, prefix: str = ""):
        try:
            payload = base64.b64decode(text, validate=False)
        except (ValueError, TypeError):
            return None
        canonical = base64.b64encode(payload).decode("ascii")
        wire = {"format": "base64", "prefix": prefix}
        # Preserve unusual whitespace/padding exactly without duplicating normal images.
        if text != canonical:
            wire["original_encoding"] = text
        return self._image(payload, mime_type, wire, record_id)

    def _pack(self, value, record_id: str, image_mime: str | None = None):
        dumped = getattr(value, "model_dump", None)
        if callable(dumped):
            value = dumped()
        if isinstance(value, str):
            if value.startswith("data:image/") and "," in value:
                prefix, encoded = value.split(",", 1)
                mime = prefix[5:].split(";", 1)[0]
                if prefix.lower().endswith(";base64"):
                    packed = self._pack_base64(encoded, mime, record_id, prefix + ",")
                    if packed is not None:
                        return packed
                else:
                    return self._image(unquote_to_bytes(encoded), mime,
                                       {"format": "data_url_literal", "original_encoding": value}, record_id)
            if image_mime:
                packed = self._pack_base64(value, image_mime, record_id)
                if packed is not None:
                    return packed
            return value
        if value is None or isinstance(value, (bool, int)):
            return value
        if isinstance(value, float):
            return value if math.isfinite(value) else {"t": "float", "v": repr(value)}
        if isinstance(value, (bytes, bytearray, memoryview)):
            payload = bytes(value)
            image_mime = image_mime or _image_mime(payload)
            if image_mime:
                return self._image(payload, image_mime, {"format": "bytes", "kind": type(value).__name__}, record_id)
            return {"t": "bytes", "v": base64.b64encode(payload).decode("ascii"), "kind": type(value).__name__}
        if isinstance(value, dict):
            item_type = value.get("type")
            if item_type == "reasoning_text" or (value.get("role") == "assistant" and value.get("channel") == "analysis"):
                return _OMIT
            if item_type == "reasoning":
                # Never persist private content/encrypted_content; only public summaries.
                value = {key: value[key] for key in ("type", "id", "status", "summary") if key in value}
            mime = value.get("mimeType", value.get("mime_type"))
            if not isinstance(mime, str) or not mime.startswith("image/"):
                mime = None
            items = []
            for key, child in value.items():
                if not isinstance(key, str):
                    raise TypeError("memory JSON object keys must be strings")
                hint = mime if (item_type == "image" and key == "data") or key in {"jpeg_base64", "png_base64", "image_base64"} else None
                if hint is None and key in {"jpeg_base64", "png_base64"}:
                    hint = "image/jpeg" if key == "jpeg_base64" else "image/png"
                packed = self._pack(child, record_id, hint)
                if packed is not _OMIT:
                    items.append([key, packed])
            return {"t": "dict", "v": items}
        if isinstance(value, (list, tuple)):
            packed = [self._pack(item, record_id) for item in value]
            return {"t": "tuple" if isinstance(value, tuple) else "list", "v": [item for item in packed if item is not _OMIT]}
        raise TypeError(f"unsupported memory value type: {type(value).__name__}")

    def _unpack(self, value, hydrate_images: bool):
        if not isinstance(value, dict):
            return value
        kind = value.get("t")
        if kind == "dict":
            return {key: self._unpack(child, hydrate_images) for key, child in value["v"]}
        if kind in {"list", "tuple"}:
            items = [self._unpack(child, hydrate_images) for child in value["v"]]
            return tuple(items) if kind == "tuple" else items
        if kind == "float":
            return float(value["v"])
        if kind == "bytes":
            payload = base64.b64decode(value["v"])
            return bytearray(payload) if value["kind"] == "bytearray" else memoryview(payload) if value["kind"] == "memoryview" else payload
        if kind == "image":
            metadata = self._image_metadata(value["id"])
            if not hydrate_images:
                return {"type": "memory_image_ref", "image_id": value["id"], "mime_type": metadata["mime_type"]}
            metadata, payload = self.get_image(value["id"])
            row = self._db.execute("SELECT wire_json FROM images WHERE image_id=?", (value["id"],)).fetchone()
            wire = value.get("wire", json.loads(row[0]))
            if wire["format"] == "data_url_literal":
                return wire["original_encoding"]
            if wire["format"] == "bytes":
                return bytearray(payload) if wire["kind"] == "bytearray" else memoryview(payload) if wire["kind"] == "memoryview" else payload
            return wire.get("prefix", "") + wire.get("original_encoding", base64.b64encode(payload).decode("ascii"))
        raise ValueError("invalid stored memory value")

    def _record_row(self, record_id):
        if not isinstance(record_id, str) or not _RECORD_ID.fullmatch(record_id):
            raise KeyError("record not found in current task")
        row = self._db.execute("SELECT * FROM records WHERE record_id=?", (record_id,)).fetchone()
        if row is None:
            raise KeyError("record not found in current task")
        return row

    def _metadata(self, row) -> dict:
        images = self._db.execute("SELECT image_id FROM record_images WHERE record_id=? ORDER BY seq", (row["record_id"],)).fetchall()
        return {"record_id": row["record_id"], "task_id": self.task_id, "kind": row["kind"],
                "cycle": row["cycle"], "source": row["source"], "batch": json.loads(row["batch_json"]),
                "call_id": row["call_id"], "refs": json.loads(row["refs_json"]),
                "created_at_ns": row["created_at_ns"], "image_ids": [item[0] for item in images]}

    def get_record(self, record_id, hydrate_images=False) -> dict:
        with self._lock:
            row = self._record_row(record_id)
            return {**self._metadata(row), "content": self._unpack(json.loads(row["content_json"]), hydrate_images)}

    def list_records(self, kind=None, cycle=None, source=None, offset=0, limit=20,
                     image_id=None, latest_only=False) -> dict:
        _integer(offset, "offset")
        _integer(limit, "limit", 1, 100)
        if not isinstance(latest_only, bool):
            raise ValueError("invalid latest_only")
        conditions, values = [], []
        for key, value in (("kind", kind), ("cycle", cycle), ("source", source)):
            if value is not None:
                if key == "cycle":
                    _integer(value, "cycle")
                elif not isinstance(value, str):
                    raise ValueError(f"invalid {key}")
                conditions.append(key + "=?")
                values.append(value)
        with self._lock:
            if image_id is not None:
                self._image_metadata(image_id)
                conditions.append("record_id IN (SELECT record_id FROM record_images WHERE image_id=?)")
                values.append(image_id)
            if latest_only:
                conditions.append("kind='image_annotation'")
                if self._has_annotation_table():
                    conditions.append("record_id IN (SELECT record_id FROM image_annotation_latest)")
                else:
                    conditions.append("seq IN (SELECT MAX(r.seq) FROM records r JOIN record_images links "
                                      "ON r.record_id=links.record_id WHERE r.kind='image_annotation' GROUP BY links.image_id)")
            where = " WHERE " + " AND ".join(conditions) if conditions else ""
            rows = self._db.execute("SELECT * FROM records" + where + " ORDER BY seq LIMIT ? OFFSET ?", [*values, limit + 1, offset]).fetchall()
            return {"task_id": self.task_id, "records": [self._metadata(row) for row in rows[:limit]],
                    "next_offset": offset + limit if len(rows) > limit else None}

    def recent_image_records(self, *, source, max_cycle, limit=8) -> list[dict]:
        """Bounded archive lookup for derived logs, never a model tool read."""
        if not isinstance(source, str):
            raise ValueError("invalid source")
        _integer(max_cycle, "max_cycle")
        _integer(limit, "limit", 1, 100)
        with self._lock:
            rows = self._db.execute(
                "SELECT * FROM records WHERE kind='tool_result' AND source=? AND cycle<=? "
                "AND EXISTS (SELECT 1 FROM record_images i WHERE i.record_id=records.record_id) "
                "ORDER BY seq DESC LIMIT ?", (source, max_cycle, limit)).fetchall()
            return [self._metadata(row) for row in rows]

    def overview(self) -> dict:
        with self._lock:
            by_kind = dict(self._db.execute("SELECT kind,COUNT(*) FROM records GROUP BY kind").fetchall())
            bounds = self._db.execute("SELECT MIN(cycle),MAX(cycle) FROM records").fetchone()
            recent = self._db.execute("SELECT * FROM records ORDER BY seq DESC LIMIT 20").fetchall()
            return {"task_id": self.task_id,
                    "counts": {"records": sum(by_kind.values()), "images": self._db.execute("SELECT COUNT(*) FROM images").fetchone()[0], "by_kind": by_kind},
                    "round_range": {"min": bounds[0], "max": bounds[1]},
                    "recent": [self._metadata(row) for row in recent]}

    def read_text(self, record_id, offset=0, limit=16000) -> dict:
        _integer(offset, "offset")
        _integer(limit, "limit", 1, 16000)
        record = self.get_record(record_id)
        image_ids = list(record["image_ids"])
        content = self._expand_wire_refs(record["content"], {record_id}, 0, image_ids)
        text = content if isinstance(content, str) else json.dumps(content, ensure_ascii=False, indent=2)
        end = min(len(text), offset + limit)
        result = {"task_id": self.task_id, "record_id": record_id, "text": text[offset:end],
                "kind": record["kind"], "source": record["source"], "cycle": record["cycle"],
                "offset": offset, "total_chars": len(text), "next_offset": end if end < len(text) else None,
                "image_ids": image_ids, "refs": record["refs"]}
        if record["kind"] in {"reference_description", "image_annotation"}:
            result["role"] = record["kind"]
            if isinstance(record["content"], dict):
                for key in ("reference_id", "source_request_id", "image_id", "label", "version"):
                    if key in record["content"]:
                        result[key] = record["content"][key]
        return result

    def _expand_wire_refs(self, value, active: set[str], depth: int, image_ids: list[str]):
        """Reconstruct archived wire text only when a model explicitly reads it.

        Keep manifests compact on disk and in get_record. This resolver never
        opens another task or interprets text as a reference; only explicit
        structured markers may reference existing memory_wire_output records.
        """
        if isinstance(value, dict):
            if value.get("type") == "memory_wire_ref":
                if set(value) != {"type", "record_id"}:
                    raise ValueError("invalid memory wire reference")
                record_id = value.get("record_id")
                if not isinstance(record_id, str) or record_id in active:
                    raise ValueError("cyclic or invalid memory wire reference")
                if depth >= 16:
                    raise ValueError("memory wire reference depth exceeded")
                record = self.get_record(record_id)
                if record["kind"] != "memory_wire_output":
                    raise ValueError("memory wire reference must identify an archived wire output")
                image_ids.extend(image_id for image_id in record["image_ids"] if image_id not in image_ids)
                return self._expand_wire_refs(record["content"], active | {record_id}, depth + 1, image_ids)
            return {key: self._expand_wire_refs(child, active, depth, image_ids) for key, child in value.items()}
        if isinstance(value, (list, tuple)):
            children = [self._expand_wire_refs(child, active, depth, image_ids) for child in value]
            return tuple(children) if isinstance(value, tuple) else children
        return value

    def _image_metadata(self, image_id) -> dict:
        if not isinstance(image_id, str) or not _IMAGE_ID.fullmatch(image_id):
            raise KeyError("image not found in current task")
        row = self._db.execute(
            "SELECT images.*,records.cycle,records.source,records.batch_json,records.call_id,records.created_at_ns FROM images JOIN records USING(record_id) WHERE image_id=?",
            (image_id,),
        ).fetchone()
        if row is None:
            raise KeyError("image not found in current task")
        return {"image_id": row["image_id"], "record_id": row["record_id"], "task_id": self.task_id,
                "mime_type": row["mime_type"], "sha256": row["sha256"], "size_bytes": row["size_bytes"],
                "cycle": row["cycle"], "source": row["source"], "batch": json.loads(row["batch_json"]),
                "call_id": row["call_id"], "created_at_ns": row["created_at_ns"]}

    @staticmethod
    def _capture_payload(content) -> dict:
        """Find the original camera JSON in native or SDK-normalized MCP text."""
        candidates = []
        camera_fields = {"stamp_ns", "receive_time_ns", "width", "height", "header", "topic", "sensor",
                         "image_stream_order", "frames", "images", "requested_position", "reported_position"}

        def walk(value):
            if isinstance(value, dict):
                if camera_fields.intersection(value):
                    candidates.append(value)
                for key, child in value.items():
                    if key == "text" and isinstance(child, str):
                        try:
                            decoded = json.loads(child)
                        except (ValueError, TypeError):
                            continue
                        walk(decoded)
                    elif isinstance(child, (dict, list)):
                        walk(child)
            elif isinstance(value, list):
                for child in value:
                    walk(child)

        walk(content)
        for candidate in candidates:
            if any(key in candidate for key in ("image_stream_order", "frames", "images")):
                return candidate
        return candidates[0] if candidates else {}

    def _capture_metadata(self, image_metadata: dict) -> dict:
        """Add historical capture evidence without reinterpreting archive time.

        _image_metadata remains a cheap base lookup, so get_record can unpack
        image references without recursively resolving their capture metadata.
        """
        record = self.get_record(image_metadata["record_id"])
        if record["kind"] == "task_reference":
            original = record["content"] if isinstance(record["content"], dict) else {}
            # Import time describes a supplied asset, never a live camera capture.
            reference = {"role": "task_reference", "historical": False, "fresh": False,
                         "source_tool": "user_reference", "source_stream": "task_reference"}
            for key in ("reference_id", "name", "source_path", "source_request_id",
                        "width", "height", "imported_at_unix_ns"):
                if key in original:
                    reference[key] = original[key]
            return reference
        original = self._capture_payload(record["content"])
        source_tool = image_metadata["source"]
        source = source_tool.replace(":", ".").replace("/", ".").split(".")[-1]
        historical = {"historical": True, "fresh": False, "source_tool": source_tool}
        resolution = {"observe_pocket3_image": "low", "observe_pocket3_image_hd": "hd"}.get(source)
        order = original.get("image_stream_order")
        image_ids = record["image_ids"]
        if (isinstance(order, list) and len(order) == len(image_ids)
                and all(isinstance(stream, str) and stream in {"low", "hd"} for stream in order)
                and len(set(order)) == len(order)):
            resolution = order[image_ids.index(image_metadata["image_id"])]

        grouped = any(isinstance(original.get(key), dict) for key in ("frames", "images"))
        frame = {} if grouped else original
        if grouped and resolution is not None:
            # frames is the MCP alias of images; merge them for versions where
            # one contains additional single-frame details.
            for key in ("images", "frames"):
                group = original.get(key)
                part = group.get(resolution) if isinstance(group, dict) else None
                if isinstance(part, dict):
                    frame = {**frame, **part}
        for key in ("stamp_ns", "receive_time_ns", "width", "height", "jpeg_width", "jpeg_height",
                    "header", "topic", "sensor", "frame_id", "encoding", "timestamp_source"):
            if key in frame:
                historical[key] = frame[key]
        if source == "observe_lidar" or original.get("sensor") == "lidar_map":
            # A map image needs its original coordinate projection, including
            # when read from memory. Archive/read time never replaces sample time.
            for key in ("map_session_id", "snapshot_id", "view", "views", "pose", "start",
                        "active_goal", "pending_goal", "last_goal", "observation_stamp_ns",
                        "pose_stamp_ns", "rendered_stamp_ns", "frame_id"):
                if key in original:
                    historical[key] = original[key]
        for key in ("requested_position", "reported_position", "angle_reference"):
            if key in original:
                historical[key] = original[key]
            elif key in frame:
                historical[key] = frame[key]
        if resolution is not None:
            historical["resolution"] = resolution
            historical["source_stream"] = "observe_pocket3_image" + ("_hd" if resolution == "hd" else "")
        elif source.startswith("observe_"):
            historical["source_stream"] = source
        return historical

    def get_image(self, image_id) -> tuple[dict, bytes]:
        with self._lock:
            metadata = self._image_metadata(image_id)
            digest = metadata["sha256"]
            if not isinstance(digest, str) or not _DIGEST.fullmatch(digest):
                raise ValueError("invalid memory asset")
            target = self.assets / digest
            if target.is_symlink() or target.resolve().parent != self.assets.resolve():
                raise ValueError("invalid memory asset")
            payload = target.read_bytes()
            if len(payload) != metadata["size_bytes"] or hashlib.sha256(payload).hexdigest() != digest:
                raise ValueError("memory asset integrity check failed")
            annotation = self.latest_image_annotation(image_id)
            latest = ({key: annotation[key] for key in ("label", "record_id", "version")}
                      if annotation is not None else None)
            return {**metadata, **self._capture_metadata(metadata), "latest_annotation": latest}, payload
