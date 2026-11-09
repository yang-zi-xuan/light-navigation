"""The packaged manual is the same source used by every default model entry."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from agent_harness import codex_mcp, lidar_mcp, mcp_server, memory_mcp, step_server
from agent_harness.codex_tools import TOOLS
from agent_harness.legacy_api_contract import tool_description as legacy_description
from agent_harness.navigation_manual import read_manual, filter_manual, section, tool_description
from agent_harness.prompt_library import ManualContext, PromptLibrary


class NavigationManualTests(unittest.IsolatedAsyncioTestCase):
    def test_handoff_and_default_prompts_use_identical_document(self):
        handoff = Path(__file__).resolve().parents[1] / "CODEX.md"
        manual = read_manual()
        self.assertEqual(filter_manual(handoff.read_text(encoding="utf-8"), "pocket4"), manual)
        self.assertEqual(codex_mcp.INSTRUCTIONS, manual)
        for module in (mcp_server, lidar_mcp, memory_mcp, step_server):
            self.assertEqual(module.server.create_initialization_options().instructions, manual)
        for backend in ("direct", "lidar"):
            self.assertEqual(PromptLibrary().base_instructions(backend), manual)
        context = ManualContext()
        self.assertIsNone(context.manual_for_result("observe_phone_image"))

    async def test_native_catalogue_uses_manual_and_legacy_notes_are_separate(self):
        names = set()
        library = PromptLibrary()
        for name, definition in TOOLS.items():
            self.assertEqual(definition["description"], tool_description(name))
            names.add(name)
        for module in (mcp_server, lidar_mcp, memory_mcp, step_server):
            for tool in (await module.list_tools(None, None)).tools:
                self.assertEqual(tool.description, legacy_description(tool.name))
                self.assertEqual(library.short_description(tool.name), tool.description)
                names.add(tool.name)
        for obsolete in ("image_context", "reuse_image_ids", "memory_overview", "memory_read",
                         "reference_id", "兼容入口", "参考图预理解", "finish_navigation",
                         "Pocket 3", "pocket3", "set_pocket3_control"):
            self.assertNotIn(obsolete, read_manual())
        self.assertIn("雷达底图", section("参考与归档"))
        self.assertNotIn("camera_state", names)  # This is a source, not a tool.
        self.assertNotIn("robot_camera", names)
        self.assertNotIn("set_pocket3_control", names)
        self.assertIn("set_pocket4_view", names)
        self.assertNotIn("robot_goal_pixel", names)
        self.assertNotIn("observe_phone_gps", names)

    def test_manual_edits_reach_default_library_without_auxiliary_documents(self):
        manual = read_manual()
        original = tool_description("robot_observe")
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "navigation_instructions.md"
            edited = manual.replace(original, "统一文件中的新工具说明")
            path.write_text(edited, encoding="utf-8")
            with patch("agent_harness.navigation_manual.MANUAL_PATH", path):
                library = PromptLibrary()
                self.assertEqual(library.base_instructions("lidar"), edited)
                self.assertEqual(library.short_description("robot_observe"), "统一文件中的新工具说明")
                self.assertEqual(library.read_document("phone_camera"), section("设备与观测"))
                self.assertIsNone(ManualContext(library).manual_for_result("observe_phone_image"))


if __name__ == "__main__":
    unittest.main()
