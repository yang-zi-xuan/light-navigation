"""Pure local-document tests: no model, ROS, SDK or hardware transports."""
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from agent_harness.prompt_library import ManualContext, PromptLibrary, PromptLibraryError


class PromptLibraryTests(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        (self.root / "documents").mkdir()
        (self.root / "tool_notes").mkdir()
        (self.root / "rules").mkdir()
        (self.root / "core.md").write_text("共同规则", encoding="utf-8")
        (self.root / "profile.md").write_text("机器人安装概况", encoding="utf-8")
        (self.root / "rules/lidar.md").write_text("雷达分工", encoding="utf-8")
        (self.root / "rules/direct.md").write_text("直控分工", encoding="utf-8")
        for name in ("camera", "map", "memory"):
            (self.root / "documents" / (name + ".md")).write_text(name + " detailed manual", encoding="utf-8")
        for tool in ("camera_image", "camera_state", "observe_map", "read_memory"):
            (self.root / "tool_notes" / (tool + ".md")).write_text(tool + " called-tool note", encoding="utf-8")
        self.catalog = {
            "documents": {name: {"title": name + " title", "path": "documents/" + name + ".md"}
                          for name in ("camera", "map", "memory")},
            "tools": {
                "camera_image": {"brief": "观察前方画面。", "document": "camera"},
                "camera_state": {"brief": "读取相机状态。", "document": "camera"},
                "observe_map": {"brief": "查看地图。", "document": "map"},
                "read_memory": {"brief": "查阅历史。", "document": "memory"},
                "answer_user": {"brief": "回答用户。", "document": None},
            },
        }
        self.write_catalog()
        self.library = PromptLibrary(self.root)
        self.context = ManualContext(self.library, max_documents=2)

    def write_catalog(self):
        (self.root / "catalog.json").write_text(json.dumps(self.catalog, ensure_ascii=False), encoding="utf-8")

    def test_base_instructions_load_only_shared_material_and_selected_backend(self):
        base = self.library.base_instructions("lidar")
        self.assertIn("共同规则", base)
        self.assertIn("机器人安装概况", base)
        self.assertIn("雷达分工", base)
        self.assertNotIn("直控分工", base)
        self.assertNotIn("detailed manual", base)
        self.assertEqual(self.library.short_description("camera_image"), "观察前方画面。")
        self.assertEqual(self.context.render(), ("", {}))
        with self.assertRaises(ValueError):
            self.library.base_instructions("../../outside")

    def test_result_attaches_manual_without_an_extra_call_or_execution(self):
        result = self.context.manual_for_result("camera_image")
        self.assertEqual(result["type"], "tool_manual")
        self.assertEqual(result["document_id"], "tool:camera_image")
        self.assertEqual(result["title"], "camera_image")
        self.assertEqual(result["text"], "camera_image called-tool note")
        rendered, versions = self.context.render()
        self.assertIn(result["text"], rendered)
        self.assertEqual(versions, {"tool:camera_image": result["version"]})
        self.assertNotIn("camera_state called-tool note", rendered)
        self.assertNotIn("manual", self.library.short_description("camera_image"))
        self.assertIsNone(self.context.manual_for_result("answer_user"))

    def test_related_tools_keep_separate_notes_and_receipts_have_no_body(self):
        receipt = self.context.load_tools(["camera_image", "camera_state", "camera_image", "answer_user"])
        self.assertTrue(receipt["ok"])
        self.assertEqual(len(receipt["loaded"]), 2)
        self.assertTrue(all("text" not in value for value in receipt["loaded"]))
        rendered, versions = self.context.render()
        self.assertEqual(rendered.count("camera_image called-tool note"), 1)
        self.assertEqual(rendered.count("camera_state called-tool note"), 1)
        self.assertNotIn("camera detailed manual", rendered)
        self.assertEqual(list(versions), ["tool:camera_image", "tool:camera_state"])

    def test_uncalled_same_topic_notes_are_not_read_or_loaded(self):
        (self.root / "tool_notes/camera_state.md").unlink()
        (self.root / "documents/camera.md").unlink()
        result = self.context.manual_for_result("camera_image")
        self.assertEqual(result["text"], "camera_image called-tool note")
        self.assertEqual(list(self.context.render()[1]), ["tool:camera_image"])
        with self.assertRaises(PromptLibraryError):
            self.context.manual_for_result("camera_state")
        # The older topic API remains explicitly accessible; actual tool use
        # does not read it as a side effect.
        with self.assertRaises(PromptLibraryError):
            self.library.read_document("camera")

    def test_active_manuals_have_lru_bound_and_actual_usage_refreshes_order(self):
        self.context.manual_for_result("camera_image")
        self.context.manual_for_result("observe_map")
        self.context.touch("camera_image")
        receipt = self.context.load_tools(["read_memory"])
        self.assertEqual(receipt["evicted"], ["tool:observe_map"])
        rendered, versions = self.context.render()
        self.assertEqual(list(versions), ["tool:camera_image", "tool:read_memory"])
        self.assertNotIn("observe_map called-tool note", rendered)
        self.context.touch("camera_state")
        self.assertEqual(list(self.context.render()[1]), list(versions))
        self.context.manual_for_result("camera_image")
        self.assertEqual(list(self.context.render()[1]), ["tool:read_memory", "tool:camera_image"])

    def test_updated_document_invalidates_old_diagnostic_version(self):
        before = self.context.manual_for_result("camera_image")
        visible = self.context.render()[1]
        self.assertTrue(self.context.visible_for("camera_image", visible))
        self.assertFalse(self.context.visible_for("camera_state", visible))
        (self.root / "tool_notes/camera_image.md").write_text("updated camera image note", encoding="utf-8")
        self.assertFalse(self.context.visible_for("camera_image", visible))
        # Rendering retains the exact result snapshot until next actual use.
        self.assertIn(before["text"], self.context.render()[0])
        after = self.context.manual_for_result("camera_image")
        self.assertNotEqual(after["version"], before["version"])
        self.assertTrue(self.context.visible_for("camera_image", self.context.render()[1]))
        self.assertIn("updated camera image note", self.context.render()[0])
        self.assertFalse(self.context.visible_for("camera_state", self.context.render()[1]))

    def test_missing_or_unknown_documents_do_not_partially_replace_active_context(self):
        self.context.manual_for_result("camera_image")
        before = self.context.render()
        with self.assertRaises(KeyError):
            self.context.load_tools(["observe_map", "unknown_tool"])
        self.assertEqual(before, self.context.render())
        (self.root / "tool_notes/read_memory.md").unlink()
        with self.assertRaises(PromptLibraryError):
            self.context.load_tools(["observe_map", "read_memory"])
        self.assertEqual(before, self.context.render())
        self.assertFalse(self.context.visible_for("read_memory", {}))
        self.assertFalse(self.context.visible_for("unknown_tool", {}))
        self.assertTrue(self.context.visible_for("answer_user", {}))

    def test_bulk_request_cannot_claim_more_manuals_than_active_limit(self):
        with self.assertRaises(ValueError):
            self.context.load_tools(["camera_image", "observe_map", "read_memory"])
        self.assertEqual(self.context.render(), ("", {}))
        for invalid in (0, -1, True, 1.5):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                ManualContext(self.library, invalid)
        with self.assertRaises(ValueError):
            self.context.load_tools("camera_image")

    def test_document_hash_matches_exact_bytes_including_crlf(self):
        payload = "相机\r\n详细说明\r\n".encode("utf-8")
        (self.root / "tool_notes/camera_image.md").write_bytes(payload)
        result = self.context.manual_for_result("camera_image")
        self.assertEqual(result["version"], hashlib.sha256(payload).hexdigest())
        self.assertEqual(result["text"], payload.decode("utf-8"))

    def test_topic_document_api_is_retained_but_not_used_for_tool_results(self):
        self.assertEqual(self.library.read_document("camera"), "camera detailed manual")
        snapshot = self.library.tool_snapshot("camera_state")
        self.assertEqual(snapshot.document_id, "tool:camera_state")
        self.assertEqual(snapshot.title, "camera_state")
        self.assertEqual(snapshot.text, "camera_state called-tool note")
        self.assertIsNone(self.library.tool_snapshot("answer_user"))

    def test_catalog_rejects_outside_paths_and_unknown_document_references(self):
        for path in ("../outside.md", "/outside.md", "C:/outside.md", "documents\\camera.md"):
            self.catalog["documents"]["camera"]["path"] = path
            self.write_catalog()
            with self.subTest(path=path), self.assertRaises(PromptLibraryError):
                PromptLibrary(self.root)
        self.catalog["documents"]["camera"]["path"] = "documents/camera.md"
        self.catalog["tools"]["camera_image"]["document"] = "nonexistent"
        self.write_catalog()
        with self.assertRaises(PromptLibraryError):
            PromptLibrary(self.root)

    def test_catalog_and_files_are_not_modified_by_loading(self):
        before = {p.relative_to(self.root): p.read_bytes() for p in self.root.rglob("*") if p.is_file()}
        self.library.base_instructions("direct")
        self.context.manual_for_result("camera_image")
        self.context.render()
        after = {p.relative_to(self.root): p.read_bytes() for p in self.root.rglob("*") if p.is_file()}
        self.assertEqual(before, after)


if __name__ == "__main__":
    unittest.main()
