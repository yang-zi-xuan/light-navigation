"""Task inputs, immutable image import and tool-free initialization; no devices."""
import asyncio
import base64
import builtins
import copy
from contextlib import contextmanager
import importlib
import io
import json
import math
from pathlib import Path
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from agent_harness import task_references as references
from agent_harness.memory_store import MemoryStore

try:
    from PIL import Image
except ImportError:
    Image = None

try:
    from agents import ModelSettings, Runner
    from agents.items import ModelResponse
    from agents.models.interface import Model
    from agents.usage import Usage
    from openai.types.responses import ResponseOutputMessage, ResponseOutputText
    import mcp  # Required by the public-record helper, not used for transport.
except ModuleNotFoundError:
    Model = None


class TaskInputTests(unittest.TestCase):
    def test_cli_keeps_task_words_and_multiple_quoted_paths_already_tokenized(self):
        parsed = references.parse_task_input(["请找到门口", "--image", "images/门口 参考.jpg",
                                              "并过去", "--image=images/second.png"])
        self.assertEqual(parsed.prompt, "请找到门口 并过去")
        self.assertEqual(parsed.images, ["images/门口 参考.jpg", "images/second.png"])

    def test_option_terminator_keeps_subsequent_tokens_as_task_text(self):
        parsed = references.parse_task_input(["--image=images/a.png", "--", "--image", "literal.png"])
        self.assertEqual(parsed.images, ["images/a.png"])
        self.assertEqual(parsed.prompt, "--image literal.png")

    def test_plain_interactive_text_is_not_shell_normalized(self):
        for text in ["  我想问\n这个 '引号没有闭合  ", 'Please don\'t move "now"', r"路径 C:\Users\someone\photo.png", ""]:
            parsed = references.parse_interactive_input(text)
            self.assertEqual(parsed.prompt, text)
            self.assertEqual(parsed.images, [])

    def test_interactive_image_flags_parse_spaces_and_inline_values(self):
        parsed = references.parse_interactive_input('去这个门口 --image "images/门口 参考.jpg" --image="images/第二 张.png"')
        self.assertEqual(parsed.prompt, "去这个门口")
        self.assertEqual(parsed.images, ["images/门口 参考.jpg", "images/第二 张.png"])

    def test_quoted_image_flag_in_plain_question_preserves_original_text(self):
        text = '  解释 "the flag --image path" 的意思  '
        parsed = references.parse_interactive_input(text)
        self.assertEqual(parsed.prompt, text)
        self.assertEqual(parsed.images, [])

    def test_missing_path_and_bad_quotes_fail_explicitly(self):
        for args in [["任务", "--image"], ["--image="], ["--image", "--"], ["--image", "--image=x"]]:
            with self.subTest(args=args), self.assertRaises(references.TaskInputError):
                references.parse_task_input(args)
        with self.assertRaises(references.TaskInputError):
            references.parse_interactive_input('任务 --image "not closed')

    def test_plain_import_and_empty_inputs_do_not_require_optional_image_or_sdk_packages(self):
        original = builtins.__import__
        def guarded(name, *args, **kwargs):
            if name == "PIL" or name.startswith(("PIL.", "agents")) or name.endswith("autonomous"):
                raise AssertionError("Optional package was imported for a text-only input")
            return original(name, *args, **kwargs)
        with patch.object(builtins, "__import__", side_effect=guarded):
            importlib.reload(references)
            self.assertEqual(references.parse_interactive_input("普通问题").prompt, "普通问题")
            self.assertEqual(references.import_references(None, [], "request"), [])

    def test_shared_directories_only_create_the_three_empty_folders(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary) / "library"
            with patch.dict("os.environ", {"VLN_SHARED_KNOWLEDGE_DIR": str(root)}):
                result = references.ensure_shared_directories()
            self.assertEqual(result, root.resolve())
            self.assertEqual({child.name for child in result.iterdir()}, {"images", "documents", "rules"})
            self.assertFalse(any(child.is_file() for child in result.rglob("*")))


@unittest.skipIf(Image is None, "Pillow is unavailable")
class ReferenceImportTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.shared = references.ensure_shared_directories(self.root / "shared")
        self.store = MemoryStore(self.root / "task", "reference_test")
        self.addCleanup(self.store.close)

    def image(self, name="image.png", format="PNG"):
        path = self.shared / "images" / name
        output = io.BytesIO()
        Image.new("RGB", (4, 3), "red").save(output, format=format)
        path.write_bytes(output.getvalue())
        return path, output.getvalue()

    def attach(self, paths, request="request_one", offset=0):
        return references.import_references(self.store, paths, request, offset=offset, shared_root=self.shared)

    def test_each_supported_static_format_keeps_exact_original_bytes_and_dimensions(self):
        for format, suffix, mime in [("JPEG", "jpg", "image/jpeg"), ("PNG", "png", "image/png"),
                                     ("WEBP", "webp", "image/webp"), ("GIF", "gif", "image/gif")]:
            with self.subTest(format=format):
                _, original = self.image("photo." + suffix, format)
                ref = self.attach(["images/photo." + suffix])[0]
                metadata, archived = self.store.get_image(ref.image_id)
                self.assertEqual(archived, original)
                self.assertEqual((ref.width, ref.height, ref.mime_type), (4, 3, mime))
                record = self.store.get_record(ref.image_record_id)
                self.assertEqual(record["kind"], "task_reference")
                self.assertEqual(record["source"], "user_reference")
                self.assertEqual(record["cycle"], 0)
                self.assertEqual(record["content"]["role"], "task_reference")
                self.assertEqual(record["content"]["source_request_id"], "request_one")
                self.assertNotIn("stamp_ns", record["content"])
                self.assertEqual(ref.status, "pending")

    def test_one_bad_attachment_prevents_all_record_writes(self):
        self.image()
        (self.shared / "images" / "broken.jpg").write_bytes(b"not an image")
        with self.assertRaises(references.ReferenceImportError):
            self.attach(["images/image.png", "images/broken.jpg"])
        self.assertEqual(self.store.overview()["counts"]["records"], 0)

    def test_outside_windows_directory_and_missing_paths_are_rejected(self):
        for path in ["../outside.png", "C:/Users/person/photo.jpg", r"C:\Users\person\photo.jpg",
                     r"\\server\share\photo.jpg", "images", "images/missing.png", ""]:
            with self.subTest(path=path), self.assertRaises(references.ReferenceImportError):
                self.attach([path])
        self.assertEqual(self.store.overview()["counts"]["records"], 0)

    def test_symlink_cannot_escape_the_shared_library(self):
        outside = self.root / "outside.png"
        _, original = self.image()
        outside.write_bytes(original)
        alias = self.shared / "images" / "escape.png"
        try:
            alias.symlink_to(outside)
        except OSError:
            self.skipTest("Host does not permit creating test symlinks")
        with self.assertRaises(references.ReferenceImportError):
            self.attach(["images/escape.png"])

    def test_animated_and_unsupported_images_are_rejected(self):
        path = self.shared / "images" / "animation.gif"
        Image.new("RGB", (3, 3), "red").save(path, save_all=True,
            append_images=[Image.new("RGB", (3, 3), "blue")], duration=100, loop=0)
        self.image("unsupported.bmp", "BMP")
        for name in ["animation.gif", "unsupported.bmp"]:
            with self.subTest(name=name), self.assertRaises(references.ReferenceImportError):
                self.attach(["images/" + name])

    def test_task_copy_survives_source_change_and_other_tasks_cannot_read_its_id(self):
        path, original = self.image()
        ref = self.attach(["images/image.png"])[0]
        path.write_bytes(b"source replaced")
        self.assertEqual(self.store.get_image(ref.image_id)[1], original)
        other = MemoryStore(self.root / "other-task", "other_task")
        try:
            with self.assertRaises(KeyError):
                other.get_image(ref.image_id)
        finally:
            other.close()

    def test_reference_index_is_small_and_duplicate_imports_never_overwrite(self):
        self.image()
        first = self.attach(["images/image.png"])[0]
        second = self.attach(["images/image.png"], request="request_two", offset=1)[0]
        self.assertNotEqual(first.image_id, second.image_id)
        self.assertNotEqual(first.reference_id, second.reference_id)
        self.assertTrue(second.reference_id.startswith("ref_0002_"))
        index = references.reference_index([first, second])
        self.assertEqual(index[0]["source_request_id"], "request_one")
        self.assertEqual(index[1]["source_request_id"], "request_two")
        self.assertNotIn("description", index[0])
        self.assertNotIn("data", json.dumps(index))
        self.assertEqual(len(list(self.store.assets.iterdir())), 1)


if Model is not None:
    class ReferenceModel(Model):
        def __init__(self, content, delay=0, error=None):
            self.content, self.delay, self.error, self.requests = content, delay, error, []

        def __str__(self):
            return "offline-reference-model"

        async def get_response(self, system_instructions, input, model_settings, tools, output_schema,
                               handoffs, tracing, **kwargs):
            self.requests.append({"system": system_instructions, "input": copy.deepcopy(input),
                                  "tools": list(tools), "handoffs": list(handoffs), "settings": model_settings,
                                  "output_schema": output_schema})
            if self.error is not None:
                raise self.error
            if self.delay:
                await asyncio.sleep(self.delay)
            message = ResponseOutputMessage(id="reference_message", type="message", role="assistant", status="completed",
                content=[ResponseOutputText(type="output_text", text=json.dumps(self.content, ensure_ascii=False), annotations=[])])
            return ModelResponse(output=[message], usage=Usage(), response_id="offline_reference_response")

        async def stream_response(self, *args, **kwargs):
            raise AssertionError("Reference initialization never streams in these tests")
            yield


@unittest.skipIf(Image is None or Model is None, "Pillow or Agents SDK/MCP is unavailable")
class ReferenceUnderstandingTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        root = Path(self.temporary.name)
        self.shared = references.ensure_shared_directories(root / "library")
        output = io.BytesIO()
        Image.new("RGB", (4, 3), "blue").save(output, format="PNG")
        (self.shared / "images" / "ref.png").write_bytes(output.getvalue())
        self.original = output.getvalue()
        self.store = MemoryStore(root / "task", "understanding_test")
        self.addCleanup(self.store.close)
        self.refs = references.import_references(self.store, ["images/ref.png"], "user_request_1", shared_root=self.shared)

    def output(self, **changes):
        item = {"reference_id": self.refs[0].reference_id, "name": "蓝色目标参考",
                "label": "任务初始蓝色目标", "summary": "这是用户给定的蓝色目标参考，位置需结合实时观察核实。",
                "description": "原文说明\n" + "细节和空白  " * 3000}
        item.update(changes)
        return {"references": [item]}

    async def execute(self, model, *, deadline=math.inf, finalize=None):
        actual_run = Runner.run
        async def wrapped(*args, **kwargs):
            kwargs["context"].trace_finalize = finalize or (lambda context: None)
            return await actual_run(*args, **kwargs)
        with patch.object(Runner, "run", side_effect=wrapped) as runner:
            await references.understand_references(self.store, self.refs, "寻找这张图片里的目标",
                model, ModelSettings(), deadline)
        return runner

    @contextmanager
    def isolated_case(self):
        """Every provider-response variant gets a clean task and image identity."""
        original_store, original_refs = self.store, self.refs
        with tempfile.TemporaryDirectory(dir=self.temporary.name) as directory:
            store = MemoryStore(Path(directory) / "task", "understanding_case")
            try:
                self.store = store
                self.refs = references.import_references(store, ["images/ref.png"], "user_request_1", shared_root=self.shared)
                yield
            finally:
                self.store, self.refs = original_store, original_refs
                store.close()

    def assert_advertised_schema_remains_strict(self, model):
        schema = model.requests[0]["output_schema"].json_schema()
        self.assertIs(schema["additionalProperties"], False)
        item_schema = schema["properties"]["references"]["items"]
        if "$ref" in item_schema:
            pointer = item_schema["$ref"]
            self.assertTrue(pointer.startswith("#/"))
            item_schema = schema
            for part in pointer[2:].split("/"):
                item_schema = item_schema[part.replace("~1", "/").replace("~0", "~")]
        self.assertIs(item_schema["additionalProperties"], False)
        self.assertNotIn("description_note", item_schema["properties"])
        self.assertTrue({"reference_id", "name", "description"}.issubset(item_schema["required"]))

    def assert_original_output_is_archived(self, content):
        responses = self.store.list_records(kind="model_response")["records"]
        self.assertEqual(len(responses), 1)
        archived = self.store.get_record(responses[0]["record_id"])["content"]
        message = archived["output"][0]
        self.assertEqual(message["content"][0]["text"], json.dumps(content, ensure_ascii=False))

    async def test_provider_extra_nested_fields_are_ignored_without_losing_raw_output_or_declared_fields(self):
        for note in [None, "提供方附加的说明原文。\n保留换行。", {"detail": [None, "附加内容", {"confidence": 0.8}]}]:
            with self.subTest(description_note=note), self.isolated_case():
                output = self.output(description_note=note,
                                     provider_extension={"flags": [True, None], "nested": {"text": "原始扩展字段"}})
                model = ReferenceModel(output)
                runner = await self.execute(model)
                self.assertEqual(len(model.requests), 1)
                runner.assert_called_once()
                self.assertEqual(runner.call_args.kwargs["max_turns"], 1)
                self.assert_advertised_schema_remains_strict(model)
                self.assert_original_output_is_archived(output)
                ref = self.refs[0]
                self.assertEqual(ref.status, "ready")
                descriptions = self.store.list_records(kind="reference_description")["records"]
                self.assertEqual(len(descriptions), 1)
                saved = self.store.get_record(ref.description_record_id)["content"]
                self.assertEqual(saved["name"], output["references"][0]["name"])
                self.assertEqual(saved["description"], output["references"][0]["description"])
                self.assertNotIn("description_note", saved)
                self.assertNotIn("provider_extension", saved)
                annotation = self.store.latest_image_annotation(ref.image_id)
                self.assertEqual(annotation["label"], output["references"][0]["label"])
                self.assertEqual(annotation["summary"], output["references"][0]["summary"])
                self.assertEqual(annotation["record_id"], ref.annotation_record_id)
                self.assertEqual(len(self.store.list_records(kind="image_annotation")["records"]), 1)
                self.assertEqual(self.store.get_image(ref.image_id)[1], self.original)

    async def test_top_level_extras_and_missing_or_nonstring_required_fields_still_fail_once(self):
        cases = [("top_extra", None, None)]
        for field in ("reference_id", "name", "description"):
            cases.append(("missing", field, None))
            for value in (None, 42, False, {"not": "text"}, ["not", "text"]):
                cases.append(("nonstring", field, value))
        for kind, field, value in cases:
            with self.subTest(kind=kind, field=field, value=value), self.isolated_case():
                output = self.output(description_note=None)
                if kind == "top_extra":
                    output["description_note"] = None
                elif kind == "missing":
                    del output["references"][0][field]
                else:
                    output["references"][0][field] = value
                model = ReferenceModel(output)
                with self.assertRaises(references.ReferenceInitializationError) as error:
                    await self.execute(model)
                self.assertEqual(len(model.requests), 1)
                self.assertEqual(error.exception.context.model_requests, 1)
                self.assertEqual(error.exception.context.status, "failed")
                self.assert_advertised_schema_remains_strict(model)
                self.assert_original_output_is_archived(output)
                self.assertEqual(self.refs[0].status, "failed")
                self.assertIsNone(self.refs[0].description_record_id)
                self.assertIsNone(self.refs[0].annotation_record_id)
                self.assertEqual(self.store.list_records(kind="reference_description")["records"], [])
                self.assertEqual(self.store.list_records(kind="image_annotation")["records"], [])
                self.assertIsNone(self.store.latest_image_annotation(self.refs[0].image_id))
                self.assertEqual(self.store.get_image(self.refs[0].image_id)[1], self.original)

    async def test_one_real_sdk_run_with_original_image_and_no_tools_preserves_long_description(self):
        output = self.output()
        model = ReferenceModel(output)
        snapshots = []
        async def finalize(context):
            snapshots.append((context.status, context.model_requests, list(context.record_ids)))
        runner = await self.execute(model, finalize=finalize)
        self.assertEqual(len(model.requests), 1)
        self.assertEqual(runner.call_args.kwargs["max_turns"], 1)
        self.assertEqual(model.requests[0]["tools"], [])
        self.assertEqual(model.requests[0]["handoffs"], [])
        self.assertEqual(model.requests[0]["system"], references.REFERENCE_INSTRUCTIONS)
        images = [part for item in model.requests[0]["input"] for part in item.get("content", [])
                  if isinstance(part, dict) and part.get("type") == "input_image"]
        self.assertEqual(base64.b64decode(images[0]["image_url"].partition(",")[2]), self.original)
        ref = self.refs[0]
        self.assertEqual(ref.status, "ready")
        record = self.store.get_record(ref.description_record_id)
        self.assertEqual(record["content"]["description"], output["references"][0]["description"])
        self.assertTrue(record["content"]["model_generated"])
        self.assertIn(ref.image_id, record["refs"])
        annotation = self.store.latest_image_annotation(ref.image_id)
        self.assertEqual(annotation["label"], output["references"][0]["label"])
        self.assertEqual(annotation["summary"], output["references"][0]["summary"])
        self.assertEqual(annotation["record_id"], ref.annotation_record_id)
        self.assertIn(annotation["record_id"], snapshots[0][2])
        self.assertEqual(snapshots[0][:2], ("ready", 1))
        self.assertIn(ref.description_record_id, snapshots[0][2])
        request = self.store.list_records(kind="model_request")["records"][0]
        self.assertEqual(self.store.get_record(request["record_id"])["content"]["phase"], "reference_initialization")
        self.assertEqual(request["cycle"], 0)
        self.assertEqual(self.store.overview()["counts"]["images"], 1)

    async def test_missing_short_fields_do_not_block_a_valid_detailed_description_or_invent_annotations(self):
        for label, summary in [(None, "说明"), ("标签", ""), (4, {"not": "text"})]:
            with self.subTest(label=label):
                model = ReferenceModel(self.output(label=label, summary=summary))
                await self.execute(model)
                self.assertEqual(len(model.requests), 1)
                self.assertEqual(self.refs[0].status, "ready")
                self.assertEqual(self.refs[0].annotation_status, "missing")
                self.assertIsNone(self.store.latest_image_annotation(self.refs[0].image_id))
                self.assertIsNotNone(self.refs[0].description_record_id)
        self.assertEqual(len(self.store.list_records(kind="image_annotation_missing")["records"]), 3)

    async def test_initialization_binds_identical_reference_bytes_to_each_correct_image_id(self):
        duplicate = references.import_references(self.store, ["images/ref.png"], "user_request_1", offset=1, shared_root=self.shared)[0]
        self.refs.append(duplicate)
        output = {"references": [{"reference_id": ref.reference_id, "name": ref.name,
                                  "label": "参考" + str(index), "summary": "公开总结" + str(index), "description": "详细说明"}
                                 for index, ref in enumerate(self.refs)]}
        await self.execute(ReferenceModel(output))
        request = self.store.list_records(kind="model_request")["records"][0]
        self.assertEqual(request["image_ids"], [ref.image_id for ref in self.refs])
        self.assertEqual([self.store.latest_image_annotation(ref.image_id)["label"] for ref in self.refs], ["参考0", "参考1"])

    async def test_missing_duplicate_and_unknown_reference_ids_fail_without_retry(self):
        for content in [{"references": []}, self.output(reference_id="unknown"),
                        {"references": self.output()["references"] * 2}]:
            with self.subTest(content_length=len(content["references"])):
                model = ReferenceModel(content)
                snapshots = []
                with self.assertRaises(references.ReferenceInitializationError) as error:
                    await self.execute(model, finalize=lambda context: snapshots.append(context.status))
                self.assertEqual(len(model.requests), 1)
                self.assertEqual(self.refs[0].status, "failed")
                self.assertEqual(error.exception.context.status, "failed")
                self.assertEqual(snapshots, ["failed"])
        self.assertEqual(self.store.list_records(kind="reference_description")["records"], [])

    async def test_blank_description_and_model_timeout_are_failures_and_keep_original_image(self):
        # Raise a deterministic timeout after the fake model has actually been
        # entered. A tiny wall-clock deadline can legitimately expire during
        # SDK/schema setup, before the first model request, on slower machines.
        for model in [ReferenceModel(self.output(description="  \n")),
                      ReferenceModel(self.output(), error=TimeoutError("offline simulated request timeout"))]:
            with self.subTest(error=type(model.error).__name__), self.assertRaises(references.ReferenceInitializationError):
                await self.execute(model)
            self.assertEqual(len(model.requests), 1)
            self.assertEqual(self.refs[0].status, "failed")
            self.assertEqual(self.store.get_image(self.refs[0].image_id)[1], self.original)

    async def test_expired_deadline_makes_no_sdk_request(self):
        model = ReferenceModel(self.output())
        with patch.object(Runner, "run") as run:
            with self.assertRaises(references.ReferenceInitializationError):
                await references.understand_references(self.store, self.refs, "任务", model,
                    ModelSettings(), time.monotonic() - 1)
        run.assert_not_called()
        self.assertEqual(model.requests, [])
        self.assertEqual(self.refs[0].status, "failed")

    async def test_rendering_failure_does_not_change_ready_status_or_repeat_model(self):
        model = ReferenceModel(self.output())
        await self.execute(model, finalize=Mock(side_effect=RuntimeError("drawing failed")))
        self.assertEqual(len(model.requests), 1)
        self.assertEqual(self.refs[0].status, "ready")


if __name__ == "__main__":
    unittest.main()
