import base64
import json
from pathlib import Path
import sqlite3
import tempfile
import unittest

from agent_harness.memory_store import MemoryStore


class DumpObject:
    def __init__(self, value):
        self.value = value

    def model_dump(self):
        return self.value


def image(payload=b"original jpeg bytes"):
    return {"type": "image", "data": base64.b64encode(payload).decode("ascii"), "mimeType": "image/jpeg"}


class MemoryStoreTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.directory = Path(self.temporary.name) / "run"
        self.store = MemoryStore(self.directory, "task_current")
        self.addCleanup(self.temporary.cleanup)
        self.addCleanup(self.store.close)

    def test_task_identity_persists_and_mismatched_reopen_is_rejected(self):
        record_id = self.store.add_record("task", "前往门口")
        self.store.close()
        reopened = MemoryStore(self.directory)
        self.addCleanup(reopened.close)
        self.assertEqual(reopened.task_id, "task_current")
        self.assertEqual(reopened.get_record(record_id)["content"], "前往门口")
        for reader in (MemoryStore, MemoryStore.open_readonly):
            with self.subTest(reader=reader.__name__), self.assertRaises(ValueError):
                reader(self.directory, "another_task")

    def test_generated_identity_and_invalid_identity(self):
        another = MemoryStore(Path(self.temporary.name) / "generated")
        self.addCleanup(another.close)
        self.assertTrue(another.task_id.startswith("task_"))
        for invalid in ("../old_task", "", "x\n", "a" * 129, 1):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                MemoryStore(self.directory, invalid)

    def test_text_is_untruncated_and_paging_reconstructs_every_character(self):
        text = ("第一轮🚶\n保持原文，包括空白\t  " * 3000) + "末尾标志"
        record_id = self.store.add_record("model_response", text, cycle=7, source="astra", batch=2,
                                          call_id="call_7", refs=["earlier_record"])
        self.assertEqual(self.store.get_record(record_id)["content"], text)
        pages, offset = [], 0
        while True:
            page = self.store.read_text(record_id, offset=offset, limit=7000)
            pages.append(page["text"])
            self.assertEqual(page["total_chars"], len(text))
            self.assertEqual(page["refs"], ["earlier_record"])
            if page["next_offset"] is None:
                break
            offset = page["next_offset"]
        self.assertEqual("".join(pages), text)
        self.assertEqual(self.store.read_text(record_id, offset=len(text) + 1)["text"], "")

    def test_model_dump_and_json_shapes_are_restored_without_reserved_key_collisions(self):
        content = {"t": "image", "id": "ordinary user JSON", "nested": [None, True, False, 3, 1.25, {"中文": "原文"}],
                   "type": "memory_image_ref", "image_id": "not an asset"}
        record_id = self.store.add_record("tool_result", DumpObject(content))
        self.assertEqual(self.store.get_record(record_id)["content"], content)
        self.assertEqual(json.loads(self.store.read_text(record_id)["text"]), content)

    def test_mcp_images_have_distinct_observation_ids_but_share_exact_original_bytes(self):
        payload = b"not re-encoded original camera jpeg\x00\xff"
        first = self.store.add_record("tool_result", [image(payload)], cycle=3, source="observe_phone_image",
                                      batch=1, call_id="call_first")
        second = self.store.add_record("tool_result", [image(payload)], cycle=4, source="observe_phone_image_hd",
                                       batch=2, call_id="call_second")
        a, b = self.store.get_record(first), self.store.get_record(second)
        self.assertNotEqual(a["image_ids"], b["image_ids"])
        self.assertEqual(len(list(self.store.assets.iterdir())), 1)
        metadata, saved = self.store.get_image(b["image_ids"][0])
        self.assertEqual(saved, payload)
        self.assertEqual((metadata["cycle"], metadata["source"], metadata["batch"], metadata["call_id"]),
                         (4, "observe_phone_image_hd", 2, "call_second"))
        self.assertEqual(a["content"][0]["data"]["type"], "memory_image_ref")
        self.assertEqual(self.store.get_record(first, hydrate_images=True)["content"], [image(payload)])

    def test_native_sdk_and_data_url_image_forms_hydrate_exactly(self):
        payload = b"png original image"
        encoded = base64.b64encode(payload).decode("ascii")
        content = DumpObject({"blocks": [
            {"type": "input_image", "image_url": "data:image/png;base64," + encoded, "detail": "auto"},
            {"type": "image_url", "image_url": {"url": "data:image/png;base64," + encoded}},
            {"jpeg_base64": encoded, "mime_type": "image/png"},
        ]})
        record_id = self.store.add_record("tool_result", content)
        record = self.store.get_record(record_id)
        self.assertEqual(len(record["image_ids"]), 3)
        self.assertEqual(len(list(self.store.assets.iterdir())), 1)
        self.assertEqual(self.store.get_record(record_id, True)["content"], content.value)

    def test_native_encoded_image_bytes_are_assets_without_reencoding(self):
        payload = b"\x89PNG\r\n\x1a\nexact original encoded bytes"
        record_id = self.store.add_record("tool_result", payload, source="camera")
        image_id = self.store.get_record(record_id)["image_ids"][0]
        metadata, saved = self.store.get_image(image_id)
        self.assertEqual(metadata["mime_type"], "image/png")
        self.assertEqual(saved, payload)
        self.assertEqual(self.store.get_record(record_id, True)["content"], payload)

    def test_history_image_metadata_preserves_original_phone_capture_evidence(self):
        capture = {"ok": True, "fresh": True, "stamp_ns": 123456789, "receive_time_ns": 123456999,
                   "width": 640, "height": 360, "topic": "/sensors/phone/image_raw", "sensor": "phone_image",
                   "header": {"frame_id": "phone_optical", "stamp": {"sec": 0, "nanosec": 123456789}}}
        content = {"content": [{"type": "text", "text": json.dumps(capture)}, image(b"phone exact bytes")]}
        record_id = self.store.add_record("tool_result", content, source="observe_phone_image", cycle=4)
        image_id = self.store.get_record(record_id)["image_ids"][0]
        metadata, payload = self.store.get_image(image_id)
        for key in ("stamp_ns", "receive_time_ns", "width", "height", "header", "topic", "sensor"):
            self.assertEqual(metadata[key], capture[key])
        self.assertEqual(metadata["source_tool"], "observe_phone_image")
        self.assertEqual(metadata["source_stream"], "observe_phone_image")
        self.assertTrue(metadata["historical"])
        self.assertFalse(metadata["fresh"])
        self.assertNotEqual(metadata["created_at_ns"], metadata["stamp_ns"])
        self.assertEqual(payload, b"phone exact bytes")
        self.assertEqual(self.store.get_record(record_id, True)["content"], content)

    def test_pocket_both_history_maps_each_image_to_its_original_frame_and_gimbal_angles(self):
        for group_name in ("frames", "images"):
            with self.subTest(group_name=group_name):
                capture = {
                    "ok": True, "fresh": True, "stamp_ns": 999999999, "resolution": "both",
                    "image_stream_order": ["hd", "low"],
                    "requested_position": {"pan_deg": 30, "tilt_deg": -15},
                    "reported_position": {"pan_deg": 29.9, "tilt_deg": -14.8, "zoom_ratio": 1.0},
                    "angle_reference": "device_absolute_uncalibrated",
                    group_name: {
                        "low": {"stamp_ns": 100000010, "receive_time_ns": 100000011, "width": 640, "height": 360,
                                "sensor": "pocket3_image", "topic": "/sensors/pocket3/image_low_raw", "fresh": True},
                        "hd": {"stamp_ns": 200000020, "receive_time_ns": 200000021, "width": 1280, "height": 720,
                               "sensor": "pocket3_image_hd", "topic": "/sensors/pocket3/image_hd_raw", "fresh": True},
                    },
                }
                content = [{"type": "text", "text": json.dumps(capture)},
                           image(b"hd original " + group_name.encode()), image(b"low original " + group_name.encode())]
                record_id = self.store.add_record("tool_result", content, source="observe_pocket3_at", cycle=5, batch=2, call_id="pocket_both")
                ids = self.store.get_record(record_id)["image_ids"]
                for index, stream in enumerate(("hd", "low")):
                    metadata, payload = self.store.get_image(ids[index])
                    original = capture[group_name][stream]
                    self.assertEqual(metadata["resolution"], stream)
                    self.assertEqual(metadata["source_stream"], "observe_pocket3_image" + ("_hd" if stream == "hd" else ""))
                    self.assertEqual(metadata["source_tool"], "observe_pocket3_at")
                    for key in ("stamp_ns", "receive_time_ns", "width", "height", "sensor", "topic"):
                        self.assertEqual(metadata[key], original[key])
                    for key in ("requested_position", "reported_position", "angle_reference"):
                        self.assertEqual(metadata[key], capture[key])
                    self.assertTrue(metadata["historical"])
                    self.assertFalse(metadata["fresh"])
                    self.assertEqual(payload, stream.encode() + b" original " + group_name.encode())
                self.assertEqual(self.store.get_record(record_id, True)["content"], content)

    def test_missing_capture_stamp_is_not_fabricated_from_archive_time(self):
        record_id = self.store.add_record("tool_result", [
            {"type": "text", "text": json.dumps({"fresh": True, "width": 640, "height": 360})}, image(),
        ], source="observe_phone_image")
        metadata, _ = self.store.get_image(self.store.get_record(record_id)["image_ids"][0])
        self.assertIn("created_at_ns", metadata)
        self.assertNotIn("stamp_ns", metadata)
        self.assertNotIn("receive_time_ns", metadata)
        self.assertTrue(metadata["historical"])
        self.assertFalse(metadata["fresh"])

    def test_ambiguous_pocket_image_order_does_not_guess_a_capture_stamp_or_stream(self):
        capture = {"stamp_ns": 12345, "image_stream_order": ["low", "low"],
                   "frames": {"low": {"stamp_ns": 111, "width": 640}, "hd": {"stamp_ns": 222, "width": 1280}},
                   "reported_position": {"pan_deg": 10, "tilt_deg": 0}}
        record_id = self.store.add_record("tool_result", [
            {"type": "text", "text": json.dumps(capture)}, image(b"first"), image(b"second"),
        ], source="observe_pocket3_at")
        for image_id in self.store.get_record(record_id)["image_ids"]:
            metadata, _ = self.store.get_image(image_id)
            self.assertNotIn("stamp_ns", metadata)
            self.assertNotIn("resolution", metadata)
            self.assertEqual(metadata["reported_position"], capture["reported_position"])
            self.assertEqual(metadata["source_stream"], "observe_pocket3_at")

    def test_model_replay_reuses_image_id_while_preserving_its_different_wire_format(self):
        original = image(b"same camera frame")
        tool_id = self.store.add_record("tool_result", original, source="observe_pocket3_at", cycle=1)
        image_id = self.store.get_record(tool_id)["image_ids"][0]
        replay = {"type": "input_image", "image_url": "data:image/jpeg;base64," + original["data"]}
        for kind in ("model_request", "model_response"):
            record_id = self.store.add_record(kind, replay, cycle=1)
            self.assertEqual(self.store.get_record(record_id)["image_ids"], [image_id])
            self.assertEqual(self.store.get_record(record_id, True)["content"], replay)
        self.assertEqual(self.store.overview()["counts"]["images"], 1)
        next_call = self.store.add_record("tool_result", original, source="observe_pocket3_at", cycle=2)
        self.assertNotEqual(self.store.get_record(next_call)["image_ids"], [image_id])

    def test_large_wire_text_is_stored_once_and_manifest_reads_reconstruct_every_page(self):
        text = "只存一次的记忆读取原文🚶\n" * 5000
        wire = {"type": "text", "text": text}
        wire_id = self.store.add_record("memory_wire_output", wire, call_id="memory_call_1")
        manifest = {"type": "memory_wire_ref", "record_id": wire_id}
        requests = []
        for cycle in range(1, 4):
            requests.append(self.store.add_record("model_request", {
                "input_items": [{"type": "function_call_output", "call_id": "memory_call_1", "output": manifest}],
            }, cycle=cycle))
        for record_id in requests:
            raw = self.store._db.execute("SELECT content_json FROM records WHERE record_id=?", (record_id,)).fetchone()[0]
            self.assertLess(len(raw), 600)
            self.assertNotIn("只存一次", raw)
            record = self.store.get_record(record_id)
            self.assertEqual(record["content"]["input_items"][0]["output"], manifest)
        parts, offset = [], 0
        while True:
            page = self.store.read_text(requests[-1], offset=offset, limit=16000)
            parts.append(page["text"])
            if page["next_offset"] is None:
                break
            offset = page["next_offset"]
        restored = json.loads("".join(parts))
        self.assertEqual(restored["input_items"][0]["output"], wire)

    def test_wire_image_replay_reuses_original_image_id_and_remains_a_ref_in_text_reads(self):
        original = image(b"wire memory picture")
        image_record = self.store.add_record("tool_result", original, source="observe_phone_image")
        image_id = self.store.get_record(image_record)["image_ids"][0]
        wire_record = self.store.add_record("memory_wire_output", original, source="memory_read_image")
        self.assertEqual(self.store.get_record(wire_record)["image_ids"], [image_id])
        request = self.store.add_record("model_request", {"output": {"type": "memory_wire_ref", "record_id": wire_record}})
        page = self.store.read_text(request)
        restored = json.loads(page["text"])
        self.assertEqual(restored["output"]["data"]["image_id"], image_id)
        self.assertEqual(page["image_ids"], [image_id])
        self.assertEqual(self.store.overview()["counts"]["images"], 1)

    def test_wire_references_reject_other_tasks_missing_records_cycles_and_excessive_depth(self):
        other = MemoryStore(Path(self.temporary.name) / "wire_other", "other_task")
        self.addCleanup(other.close)
        other_id = other.add_record("memory_wire_output", "other task content")
        ordinary = self.store.add_record("model_response", "not an archived wire")
        for target in (other_id, "rec_" + "0" * 32, ordinary, "../../private"):
            request = self.store.add_record("model_request", {"type": "memory_wire_ref", "record_id": target})
            with self.subTest(target=target), self.assertRaises((KeyError, ValueError)):
                self.store.read_text(request)
        cyclic = self.store.add_record("memory_wire_output", "initial")
        packed_cycle = {"t": "dict", "v": [["type", "memory_wire_ref"], ["record_id", cyclic]]}
        with self.store._db:
            self.store._db.execute("UPDATE records SET content_json=? WHERE record_id=?", (json.dumps(packed_cycle), cyclic))
        with self.assertRaisesRegex(ValueError, "cyclic"):
            self.store.read_text(cyclic)
        previous = self.store.add_record("memory_wire_output", "original")
        for _ in range(17):
            previous = self.store.add_record("memory_wire_output", {"type": "memory_wire_ref", "record_id": previous})
        with self.assertRaisesRegex(ValueError, "depth"):
            self.store.read_text(previous)

    def test_unusual_base64_whitespace_and_literal_data_url_round_trip(self):
        content = {"type": "image", "data": "Y W J j\n", "mimeType": "image/png"}
        record_id = self.store.add_record("tool_result", content)
        self.assertEqual(self.store.get_record(record_id, True)["content"], content)
        literal = "data:image/svg+xml,%3Csvg%3E%20%3C/svg%3E"
        record_id = self.store.add_record("tool_result", literal)
        self.assertEqual(self.store.get_record(record_id, True)["content"], literal)
        image_id = self.store.get_record(record_id)["image_ids"][0]
        self.assertEqual(self.store.get_image(image_id)[1], b"<svg> </svg>")

    def test_hidden_reasoning_and_encrypted_payload_are_not_persisted(self):
        hidden = "PRIVATE_REASONING_SHOULD_NOT_APPEAR"
        record_id = self.store.add_record("model_response", [
            {"type": "reasoning", "id": "rs_1", "content": [{"text": hidden}],
             "encrypted_content": hidden, "summary": [{"type": "summary_text", "text": "公开摘要"}]},
            {"type": "reasoning_text", "text": hidden},
            {"role": "assistant", "channel": "analysis", "content": hidden},
            {"type": "message", "text": "公开回答"},
        ])
        result = self.store.get_record(record_id)["content"]
        self.assertEqual(len(result), 2)
        self.assertEqual(result[0]["summary"][0]["text"], "公开摘要")
        self.assertNotIn("content", result[0])
        self.assertNotIn("encrypted_content", result[0])
        stored = self.store._db.execute("SELECT content_json FROM records WHERE record_id=?", (record_id,)).fetchone()[0]
        self.assertNotIn(hidden, stored)

    def test_pagination_filters_and_overview_only_expose_metadata(self):
        ids = [self.store.add_record("tool_result" if n % 2 else "model_response", "DO NOT SUMMARIZE ME " + str(n),
                                    cycle=n, source="camera" if n % 2 else "astra") for n in range(25)]
        first = self.store.list_records(limit=10)
        second = self.store.list_records(offset=first["next_offset"], limit=10)
        third = self.store.list_records(offset=second["next_offset"], limit=10)
        self.assertEqual([r["record_id"] for page in (first, second, third) for r in page["records"]], ids)
        self.assertIsNone(third["next_offset"])
        self.assertEqual(len(self.store.list_records(kind="tool_result", source="camera")["records"]), 12)
        self.assertEqual(self.store.list_records(cycle=7)["records"][0]["record_id"], ids[7])
        overview = self.store.overview()
        self.assertEqual(overview["counts"]["records"], 25)
        self.assertEqual(overview["round_range"], {"min": 0, "max": 24})
        self.assertEqual(len(overview["recent"]), 20)
        self.assertNotIn("DO NOT SUMMARIZE", json.dumps(overview))
        self.assertTrue(all("content" not in row for row in first["records"]))

    def test_readonly_reader_sees_new_writer_commits_and_cannot_write(self):
        reader = MemoryStore.open_readonly(self.directory, "task_current")
        self.addCleanup(reader.close)
        with self.assertRaises(PermissionError):
            reader.add_record("task", "no writes")
        with self.assertRaises(sqlite3.OperationalError):
            reader._db.execute("DELETE FROM records")
        record_id = self.store.add_record("tool_result", "new committed observation")
        self.assertEqual(reader.get_record(record_id)["content"], "new committed observation")

    def test_readonly_does_not_create_a_missing_database(self):
        missing = Path(self.temporary.name) / "missing"
        with self.assertRaises(ValueError):
            MemoryStore.open_readonly(missing, "task_current")
        self.assertFalse(missing.exists())

    def test_other_tasks_and_arbitrary_paths_cannot_be_used_as_ids(self):
        other = MemoryStore(Path(self.temporary.name) / "other", "task_other")
        self.addCleanup(other.close)
        other_record = other.add_record("tool_result", image())
        other_image = other.get_record(other_record)["image_ids"][0]
        for invalid in (other_record, "../../memory.sqlite3", "rec_" + "0" * 32):
            with self.subTest(invalid=invalid), self.assertRaises(KeyError):
                self.store.get_record(invalid)
        with self.assertRaises(KeyError):
            self.store.get_image(other_image)

    def test_asset_tampering_is_reported_not_returned(self):
        record_id = self.store.add_record("tool_result", image())
        image_id = self.store.get_record(record_id)["image_ids"][0]
        asset = next(self.store.assets.iterdir())
        asset.write_bytes(b"replaced bytes")
        with self.assertRaisesRegex(ValueError, "integrity"):
            self.store.get_image(image_id)

    def test_failed_serialization_rolls_back_the_whole_record(self):
        before = self.store.overview()["counts"]
        with self.assertRaises(TypeError):
            self.store.add_record("tool_result", {"picture": image(), "unsupported": object()})
        self.assertEqual(self.store.overview()["counts"], before)

    def test_invalid_page_ranges_are_rejected_and_filter_values_are_parameterized(self):
        record_id = self.store.add_record("task", "safe")
        for arguments in ({"limit": 0}, {"limit": 101}, {"offset": -1}, {"offset": True}):
            with self.subTest(arguments=arguments), self.assertRaises(ValueError):
                self.store.list_records(**arguments)
        for arguments in ({"limit": 0}, {"limit": 16001}, {"offset": -1}):
            with self.subTest(arguments=arguments), self.assertRaises(ValueError):
                self.store.read_text(record_id, **arguments)
        self.assertEqual(self.store.list_records(source="' OR 1=1 --")["records"], [])


if __name__ == "__main__":
    unittest.main()
