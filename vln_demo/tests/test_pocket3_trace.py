import base64
import io
import unittest
from types import SimpleNamespace

from PIL import Image

from agent_harness.trace_recorder import (
    IMAGE_PANEL_HEIGHT,
    IMAGE_SLOTS,
    GAP,
    ToolTiming,
    _image_call_status,
    build_frame,
    image_content_box,
    image_grid_height,
    image_slots,
    render_frame,
)


def call(call_id, name):
    return SimpleNamespace(type="tool_call_item", call_id=call_id, tool_name=name,
                           raw_item=SimpleNamespace(arguments="{}"))


def output(call_id, color=None):
    parts = [{"type": "text", "text": '{"ok":true,"age_ms":40}'}]
    if color is not None:
        buf = io.BytesIO()
        Image.new("RGB", (64, 36), color).save(buf, format="PNG")
        parts.append({"type": "image", "image_url": "data:image/png;base64," +
                      base64.b64encode(buf.getvalue()).decode("ascii")})
    else:
        parts[0]["text"] = '{"ok":false,"error":"color frame is stale","age_ms":3000}'
    return SimpleNamespace(type="tool_call_output_item", call_id=call_id, output=parts)


def frame(items=(), calls=None):
    return build_frame(SimpleNamespace(name="VLN Agent"), "相机检查",
                       SimpleNamespace(new_items=list(items), final_output="检查完毕"), calls=calls)


class Pocket3TraceTests(unittest.TestCase):
    def test_unused_pocket_tools_add_no_panels_or_height(self):
        current = frame()
        self.assertEqual(len(IMAGE_SLOTS), 4)
        self.assertEqual(image_slots(current), IMAGE_SLOTS)
        self.assertEqual(image_grid_height(current), image_grid_height())
        self.assertFalse(current.images)

    def test_one_pocket_image_is_an_optional_panel_and_keeps_original_positions(self):
        ordinary = frame()
        current = frame([call("f", "observe_phone_image"), output("f", (220, 50, 10)),
                         call("p", "VLN sensors.observe_pocket3_image"), output("p", (19, 97, 211))])
        self.assertEqual(image_slots(current)[:4], IMAGE_SLOTS)
        self.assertEqual([name for name, _ in image_slots(current)[4:]], ["observe_pocket3_image"])
        self.assertEqual(current.images["observe_pocket3_image"].label, "Pocket 3 普通图")
        self.assertNotIn("observe_pocket3_image_hd", current.images)
        self.assertNotIn("observe_pocket3_image", [snap.name for snap in current.texts])
        self.assertEqual(image_grid_height(current) - image_grid_height(ordinary), IMAGE_PANEL_HEIGHT + GAP)
        rendered = render_frame(current)
        x0, y0, x1, y1 = image_content_box(0, current)
        self.assertEqual(rendered.getpixel(((x0 + x1) // 2, (y0 + y1) // 2)), (220, 50, 10))
        x0, y0, x1, y1 = image_content_box(4, current)
        self.assertEqual(rendered.getpixel(((x0 + x1) // 2, (y0 + y1) // 2)), (19, 97, 211))

    def test_hd_can_be_used_alone_without_adding_an_unused_low_panel(self):
        current = frame([call("h", "observe_pocket3_image_hd"), output("h", (130, 40, 60))])
        self.assertEqual([name for name, _ in image_slots(current)[4:]], ["observe_pocket3_image_hd"])
        self.assertEqual(current.images["observe_pocket3_image_hd"].label, "Pocket 3 高清图")
        rendered = render_frame(current)
        x0, y0, x1, y1 = image_content_box(4, current)
        self.assertEqual(rendered.getpixel(((x0 + x1) // 2, (y0 + y1) // 2)), (130, 40, 60))

    def test_both_pocket_images_share_one_additional_row_in_stable_order(self):
        current = frame([call("h", "observe_pocket3_image_hd"), output("h", (210, 10, 30)),
                         call("l", "observe_pocket3_image"), output("l", (20, 200, 50))])
        self.assertEqual([name for name, _ in image_slots(current)[4:]],
                         ["observe_pocket3_image", "observe_pocket3_image_hd"])
        self.assertEqual(image_grid_height(current) - image_grid_height(), IMAGE_PANEL_HEIGHT + GAP)
        rendered = render_frame(current)
        for slot, color in [(4, (20, 200, 50)), (5, (210, 10, 30))]:
            x0, y0, x1, y1 = image_content_box(slot, current)
            self.assertEqual(rendered.getpixel(((x0 + x1) // 2, (y0 + y1) // 2)), color)

    def test_stale_and_pending_pocket_calls_remain_visible_as_image_status(self):
        current = frame([call("l", "observe_pocket3_image"), output("l")],
                        calls=[ToolTiming("observe_pocket3_image"), ToolTiming("observe_pocket3_image_hd")])
        self.assertEqual(len(image_slots(current)), 6)
        stale = current.images["observe_pocket3_image"]
        pending = current.images["observe_pocket3_image_hd"]
        self.assertIsNone(stale.image)
        self.assertIn("stale", stale.text)
        self.assertEqual(_image_call_status(stale), "本轮已调用 · 未获得图像")
        self.assertEqual(pending.call_count, 1)
        self.assertEqual(pending.pending_count, 1)
        self.assertEqual(_image_call_status(pending), "本轮已调用 · 尚无返回")
        render_frame(current)


if __name__ == "__main__":
    unittest.main()
