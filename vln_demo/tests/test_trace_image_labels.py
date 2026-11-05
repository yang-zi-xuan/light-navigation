"""Actual image provenance and encoded dimensions are visible in log titles."""
import copy
import io
import unittest

from PIL import Image
from agent_harness.trace_image_labels import image_request_title, image_source_title


def png(width, height):
    stream = io.BytesIO()
    Image.new("RGB", (width, height), "black").save(stream, format="PNG")
    return stream.getvalue()


class TraceImageTitles(unittest.TestCase):
    def test_phone_low_and_hd_named_channels(self):
        self.assertEqual(image_request_title({"origin": "new", "metadata": {
            "source_tool": "observe_phone_image", "jpeg_width": 640, "jpeg_height": 360}}),
            "新增输入 · 手机普通图（低清） 640×360")
        self.assertEqual(image_request_title({"origin": "new", "metadata": {
            "source_stream": "observe_phone_image_hd", "width": 1280, "height": 720}}),
            "新增输入 · 手机高清图 1280×720")

    def test_pocket_directional_both_keeps_per_image_channel(self):
        for channel, label, dimensions in [("low", "低清", (640, 360)), ("hd", "高清", (1280, 720))]:
            source = "observe_pocket3_image" + ("_hd" if channel == "hd" else "")
            metadata = {"source_tool": "observe_pocket3_at", "source_stream": source,
                        "resolution": "both", "width": dimensions[0], "height": dimensions[1]}
            self.assertEqual(image_source_title(metadata), f"Pocket 3 {label}图 {dimensions[0]}×{dimensions[1]}")

    def test_generic_pocket_sensor_and_explicit_resolution(self):
        self.assertEqual(image_source_title({"source_tool": "observe_pocket3_at", "resolution": "hd",
                                             "jpeg_width": 1280, "jpeg_height": 720}),
                         "Pocket 3 高清图 1280×720")
        self.assertEqual(image_source_title({"source_tool": "observe_pocket3_at", "sensor": "pocket3_image_hd",
                                             "width": 1280, "height": 720}),
                         "Pocket 3 高清图 1280×720")

    def test_dimensions_alone_do_not_invent_a_quality_channel(self):
        self.assertEqual(image_source_title({"sensor": "pocket3_observation"}, png(1280, 720)),
                         "Pocket 3 图像（清晰度未标明） 1280×720")
        self.assertEqual(image_source_title({"sensor": "phone", "width": 640, "height": 360}),
                         "手机图（清晰度未标明） 640×360")

    def test_actual_bytes_win_over_raw_camera_or_incorrect_metadata_size(self):
        image = png(640, 360)
        self.assertEqual(image_source_title({"sensor": "phone_image", "width": 1920, "height": 1080,
                                             "jpeg_width": 1280, "jpeg_height": 720}, image),
                         "手机普通图（低清） 640×360")

    def test_depth_preview_not_source_camera_dimensions(self):
        metadata = {"source_tool": "observe_d435", "width": 640, "height": 480}
        self.assertEqual(image_source_title(metadata, png(85, 48)), "RealSense D435 深度预览 85×48")
        self.assertEqual(image_source_title(metadata), "RealSense D435 深度预览 · 尺寸未标明")
        self.assertEqual(image_source_title({**metadata, "grid_width": 85, "grid_height": 48}),
                         "RealSense D435 深度预览 85×48")

    def test_realsense_rgb_is_never_labelled_depth_or_phone(self):
        self.assertEqual(image_source_title({"source_tool": "observe_realsense_color"}, png(640, 480)),
                         "RealSense RGB 彩色图 640×480")

    def test_radar_view_is_not_a_camera_or_hd_channel(self):
        for view, label in [("fused", "ESDF与障碍融合图"), ("grid", "发布栅格"),
                            ("overview", "总览"), ("local", "局部")]:
            title = image_request_title({"origin": "new", "image": png(960, 720),
                "metadata": {"source_tool": "observe_lidar", "view": view}})
            self.assertEqual(title, f"新增输入 · 雷达二维图 · {label} 960×720")
        self.assertEqual(image_source_title({"source_stream": "observe_lidar"}),
                         "雷达二维图 · 视图未标明 · 尺寸未标明")

    def test_memory_image_preserves_original_source(self):
        entry = {"origin": "new", "metadata": {"source_tool": "memory_read_image",
            "source_stream": "observe_phone_image_hd", "historical": True, "width": 1280, "height": 720}}
        self.assertEqual(image_request_title(entry), "历史读取 · 手机高清图 1280×720")
        entry["metadata"].update(source_stream="observe_lidar", view="local", width=960)
        self.assertEqual(image_request_title(entry), "历史读取 · 雷达二维图 · 局部 960×720")

    def test_original_capture_source_wins_over_retrieval_tool(self):
        self.assertEqual(image_source_title({"source": "memory_read_image", "source_stream": "history:observe_pocket3_image_hd",
                                             "width": 1280, "height": 720}),
                         "Pocket 3 高清图 1280×720")

    def test_reused_old_image_and_new_history_are_distinct(self):
        metadata = {"sensor": "phone_image", "historical": True, "width": 640, "height": 360}
        self.assertTrue(image_request_title({"origin": "reused", "metadata": metadata}).startswith("复用旧图 · 手机"))
        self.assertTrue(image_request_title({"origin": "new", "metadata": metadata}).startswith("历史读取 · 手机"))

    def test_task_reference_name_and_reuse_do_not_turn_into_live_camera(self):
        metadata = {"role": "task_reference", "name": "一楼平面图", "historical": True,
                    "obtained_via": "memory_read_image", "width": 1000, "height": 800}
        self.assertEqual(image_request_title({"origin": "new", "metadata": metadata}),
                         "新增输入 · 任务参考图 · 一楼平面图 1000×800")
        self.assertEqual(image_request_title({"origin": "reused", "metadata": metadata}),
                         "复用旧图 · 任务参考图 · 一楼平面图 1000×800")

    def test_generic_sensor_can_use_explicit_batch_source_hint_or_topic(self):
        self.assertEqual(image_source_title({"sensor": "pocket3_observation"}, None, "observe_pocket3_image_hd"),
                         "Pocket 3 高清图 · 尺寸未标明")
        self.assertEqual(image_source_title({"topic": "/sensors/phone/image_hd_raw", "width": 1280, "height": 720}),
                         "手机高清图 1280×720")

    def test_unknown_source_bad_payload_and_bad_dimensions_are_honest(self):
        self.assertEqual(image_request_title({"origin": "new", "image": png(1920, 1080), "metadata": {}}),
                         "新增输入 · 来源未知图像 1920×1080")
        self.assertEqual(image_source_title({"source_tool": "unrecognized", "width": True, "height": float("nan")}, b"bad"),
                         "来源未知图像 · 尺寸未标明")
        self.assertEqual(image_request_title(None), "输入来源未标明 · 来源未知图像 · 尺寸未标明")

    def test_metadata_and_original_asset_are_unchanged(self):
        entry = {"origin": "reused", "image": png(640, 360), "metadata": {
            "source_stream": "observe_phone_image", "historical": True,
            "annotation": {"label": "旧标签", "version": 3}, "width": 1280, "height": 720}}
        before = copy.deepcopy(entry)
        image_request_title(entry)
        self.assertEqual(entry, before)

    def test_malformed_descriptors_cannot_interrupt_trace_rendering(self):
        self.assertEqual(image_request_title({"origin": "new", "metadata": {
            "sensor": "pocket3", "resolution": {}, "width": 10**1000, "height": 720,
            "obtained_via": []}}), "新增输入 · Pocket 3 图像（清晰度未标明） · 尺寸未标明")
        self.assertEqual(image_source_title({"sensor": "lidar_map", "view": []}),
                         "雷达二维图 · 视图未标明 · 尺寸未标明")
        self.assertNotIn("\n", image_source_title({"role": "task_reference", "name": "一楼\n平面图"}))


if __name__ == "__main__":
    unittest.main()
