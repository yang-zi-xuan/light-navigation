# profile 参数校验：目标显式开关、动态图层阈值与静态层语义。
from pathlib import Path
import pytest
import yaml
from g1_console.configuration import load_profile


# 检查 observe 默认只读；显式布尔开关可启用，字符串 false 必须报错。
def test_real_goal_requires_explicit_boolean_and_preserves_configured_topic(tmp_path):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    assert load_profile(source)["goals"]["enabled"] is False
    data["goals"]["enabled"] = True
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data))
    assert load_profile(path)["goals"]["topic"] == "/g1/goal_pose"
    assert load_profile(path)["goals"]["enabled"] is True
    data["goals"]["enabled"] = "false"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="boolean"):
        load_profile(path)


# 将非正数、NaN、无穷和错误类型逐项写入阈值，确认配置加载拒绝这些值。
@pytest.mark.parametrize("value", [0, -1, float("nan"), float("inf"), True, "2"])
def test_layer_stale_seconds_rejects_nonpositive_or_nonfinite_values(tmp_path, value):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data["layers"][0]["stale_seconds"] = value
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="stale_seconds"):
        load_profile(path)


# 核对点云、里程计和 TF 的阈值，静态地图不附加统一失效期限。
def test_static_layers_have_no_expiry_and_dynamic_layers_use_profile_threshold():
    source = Path(__file__).parents[1] / "config/observe.yaml"
    layers = {layer["id"]: layer for layer in load_profile(source)["layers"]}
    for topic in ("/cloud_registered", "/Odometry_to_base_link", "/tf"):
        selected = [layer for layer in layers.values() if layer["topic"] == topic]
        assert selected, topic
        assert all(layer["stale_seconds"] == (0.5 if layer['id'] == 'navigation_body' else 10.0)
                   for layer in selected)
    for layer in layers.values():
        if layer["type"] == "nav_msgs/msg/OccupancyGrid":
            assert "stale_seconds" not in layer


# default_visible 只接受布尔值；observe 中的大数据图层默认隐藏。
def test_default_visible_must_be_boolean_and_heavy_layers_start_hidden(tmp_path):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    layers = {layer["id"]: layer for layer in load_profile(source)["layers"]}
    accumulated = [layer for layer in layers.values() if layer["topic"] == "/cloud_accumulated"]
    assert not accumulated
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data["layers"][0]["default_visible"] = "no"
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="default_visible"):
        load_profile(path)


# 曲线预算有默认值，计数类预算必须是整数。
def test_plot_budgets_have_defaults_and_integer_counts(tmp_path):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    budgets = load_profile(source)["budgets"]
    assert budgets["max_plot_topics"] == 12 and budgets["plot_max_hz"] == 30
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data["budgets"]["max_plot_topics"] = 2.5
    path = tmp_path / "profile.yaml"
    path.write_text(yaml.safe_dump(data))
    with pytest.raises(ValueError, match="max_plot_topics"):
        load_profile(path)


# 一个 profile 中的多个视图分别决定源图层的固定坐标系，不把雷达帧混到地图帧。
def test_view_frames_resolve_per_layer_and_reject_unknown_view(tmp_path):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data["views"] = [
        {"id": "raw", "title": "原始雷达", "fixed_frame": "livox_frame"},
        {"id": "map", "title": "二维地图", "fixed_frame": "map"},
    ]
    data["layers"] = [
        {
            "id": "raw",
            "topic": "/g1/test/raw",
            "type": "sensor_msgs/msg/PointCloud2",
            "label": "原始点云",
            "view": "raw",
        },
        {
            "id": "map",
            "topic": "/g1/test/map",
            "type": "nav_msgs/msg/OccupancyGrid",
            "label": "地图",
            "view": "map",
        },
    ]
    path = tmp_path / "views.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    profile = load_profile(path)
    assert [layer["fixed_frame"] for layer in profile["layers"]] == ["livox_frame", "map"]
    data["layers"][0]["view"] = "missing"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(ValueError, match="view"):
        load_profile(path)


# SHM Livox 消息的 header 没有 frame_id，因此配置必须提供与驱动一致的源 frame。
def test_livox_source_frame_is_required(tmp_path):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data.pop("views", None)
    data["layers"] = [
        {
            "id": "raw",
            "topic": "/livox/lidar",
            "type": "livox_ros_driver2/msg/CustomMsg",
            "label": "原始雷达",
        }
    ]
    path = tmp_path / "livox.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(ValueError, match="source_frame"):
        load_profile(path)
    data["layers"][0]["source_frame"] = "livox_frame"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    assert load_profile(path)["layers"][0]["source_frame"] == "livox_frame"


def test_batch_frame_budget_matches_browser_protocol_limit(tmp_path):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    data["budgets"]["max_cloud_batch_frames"] = 65
    path = tmp_path / "invalid_batch.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(ValueError, match="protocol limit 64"):
        load_profile(path)


def _rviz_document(relative_path):
    """读取本地参考 RViz，测试期望值直接来自实际配置。"""
    source_root = Path(__file__).parent / "reference"
    return yaml.safe_load((source_root / relative_path).read_text(encoding="utf-8"))[
        "Visualization Manager"
    ]


def _rviz_display(document, message_class, topic):
    """展开 RViz Group 后按消息类型与 topic 定位唯一 Display。"""
    queue = list(document["Displays"])
    while queue:
        display = queue.pop(0)
        queue.extend(display.get("Displays", []))
        configured_topic = display.get("Topic")
        if isinstance(configured_topic, dict):
            configured_topic = configured_topic["Value"]
        if display.get("Class") == "rviz_default_plugins/" + message_class:
            if configured_topic == topic:
                return display
    raise AssertionError(f"RViz missing {message_class} {topic}")


def _rviz_color(value):
    """把 RViz 分号 RGB 转为 profile 十六进制 RGB。"""
    return "#" + "".join(f"{int(part.strip()):02x}" for part in value.split(";"))


def test_profile_scenes_match_each_reference_background_and_grid():
    """点云沿用RViz；导航采用用户要求的可见米制参考网格。"""
    profile = load_profile(Path(__file__).parents[1] / "config/observe.yaml")
    assert profile["profile_id"] == "g1-bandwidth-v2"
    references = {
        "raw": "shm_lio_group/livox_driver_2/config/display_point_cloud.rviz",
        "processed": "shm_lio_group/shm_lio_bringup/rviz_cfg/loam_livox.rviz",
        "map": "ego-planner/navigation_bringup/rviz/nav.rviz",
    }
    for view in profile["views"]:
        rviz = _rviz_document(references[view["id"]])
        scene = view["scene"]
        assert scene["background"] == _rviz_color(rviz["Global Options"]["Background Color"])
        assert view["fixed_frame"] == rviz["Global Options"]["Fixed Frame"]
        if view['id'] == 'map':
            assert scene['grid'] == {'visible': True, 'color': '#aebac5', 'alpha': 0.35,
                                     'cell_size_m': 1.0, 'cell_count': 200}
            continue
        grid = next(d for d in rviz["Displays"] if d["Class"] == "rviz_default_plugins/Grid")
        assert scene["grid"] == {
            "visible": grid["Enabled"],
            "color": _rviz_color(grid["Color"]),
            "alpha": grid["Alpha"],
            "cell_size_m": grid["Cell Size"],
            "cell_count": grid["Plane Cell Count"],
        }
    views = {view["id"]: view for view in profile["views"]}
    assert views["raw"]["scene"]["axes"] == []
    assert views["processed"]["scene"]["axes"] == []
    assert views["map"]["scene"]["axes"] == [{"frame": "map", "length_m": 1.5, "radius_m": 0.1}]


@pytest.mark.parametrize(
    "layer_id,reference_path",
    [
        ("raw_cloud", "shm_lio_group/livox_driver_2/config/display_point_cloud.rviz"),
        ("cloud", "shm_lio_group/shm_lio_bringup/rviz_cfg/loam_livox.rviz"),
    ],
)
def test_cloud_defaults_follow_active_rviz_transformer_and_size(layer_id, reference_path):
    """核对有效 transformer、尺寸单位、衰减和显隐，排除保存的无效属性干扰。"""
    profile = load_profile(Path(__file__).parents[1] / "config/observe.yaml")
    layer = next(layer for layer in profile["layers"] if layer["id"] == layer_id)
    reference_topic = "/livox/lidar" if layer_id == "raw_cloud" else layer["topic"]
    display = _rviz_display(_rviz_document(reference_path), "PointCloud2", reference_topic)
    style = layer["style"]
    transformer = display["Color Transformer"]
    assert (
        style["colorBy"]
        == {
            "FlatColor": "flat",
            "Intensity": "intensity",
            "AxisColor": "height",
        }[transformer]
    )
    assert layer.get("default_visible", True) == (
        False if layer_id in ('static_map', 'prior_free') else display["Enabled"])
    assert style["alpha"] == display["Alpha"]
    if layer_id in ("raw_cloud", "cloud"):
        assert style["decay_seconds"] == 0  # 无线调试保留最后有效画面。
    else:
        assert style["decay_seconds"] == pytest.approx(display["Decay Time"])
    if layer_id == "raw_cloud":
        # 无线实流默认固定 3 px，避免原 RViz 的 1 cm 方格在远视距下不可辨认。
        assert style["size_mode"] == "pixels"
        assert style["size_pixels"] == 3
    elif display["Style"] == "Points":
        assert style["size_mode"] == "pixels"
        assert style["size_pixels"] == display["Size (Pixels)"]
    else:
        assert display["Style"] == "Flat Squares"
        assert style["color_transformer"] == "rviz"
        assert style["size_mode"] == "meters"
        assert style["size"] == pytest.approx(
            0.1 if layer_id == 'dynamic_obstacles' else display["Size (m)"])
    if transformer == "FlatColor":
        assert style["color"] == _rviz_color(display["Color"])
    elif transformer == "Intensity":
        assert style["color_transformer"] == "rviz"
        assert style["channel_name"] == display["Channel Name"]
        assert style["auto_bounds"] == display["Autocompute Intensity Bounds"]
        assert style["rainbow"] == display["Use rainbow"]
        assert style["invert_rainbow"] == display["Invert Rainbow"]
    else:
        assert style["auto_bounds"] == display["Autocompute Value Bounds"]["Value"]
        assert style["channel_name"].upper() == display["Axis"]


def test_navigation_map_markers_and_extra_layers_follow_reference_visibility():
    """保留远程配置的ESDF显示入口，默认显示JPS和MINCO结果。"""
    profile = load_profile(Path(__file__).parents[1] / "config/observe.yaml")
    layers = {layer["id"]: layer for layer in profile["layers"]}
    rviz = _rviz_document("ego-planner/navigation_bringup/rviz/nav.rviz")
    esdf = _rviz_display(rviz, "Map", "/esdf_map")
    assert layers["esdf"]["encoding"] == esdf["Color Scheme"]
    assert layers["esdf"]["style"]["alpha"] == esdf["Alpha"]
    assert layers['esdf']['topic'] == '/esdf_map'
    assert layers['esdf']['type'] == 'nav_msgs/msg/OccupancyGrid'
    for layer_id in (
        "waypoints",
        "route",
        "trajectory",
        "spheres",
        "planned_trajectory",
    ):
        layer = layers[layer_id]
        assert layer['default_visible'] is True
    assert layers["received_trajectory"]["default_visible"] is False
    assert not {"accumulated", "prior", "occupancy", "unknown_cells", "cross_hole",
                "static_map", "prior_free", "navigation_cloud", "navigation_prior"} & set(layers)
    map_clouds = [layer for layer in layers.values()
                  if layer["type"] == "sensor_msgs/msg/PointCloud2" and layer["view"] == "map"]
    assert [layer["id"] for layer in map_clouds] == ["dynamic_obstacles", "static_history_obstacles"]
    obstacle = map_clouds[0]
    assert obstacle["topic"] == "/dynamic_obstacles"
    assert obstacle["default_visible"] is True
    assert obstacle["style"] == {"colorBy": "flat", "color": "#e65100",
                                 "size_mode": "pixels", "size_pixels": 5, "alpha": 1.0,
                                 "decay_seconds": 0, "max_history_points": 50000,
                                 "max_history_frames": 1}
    history = map_clouds[1]
    assert history["topic"] == "/static_history_obstacles"
    assert history["durability"] == "transient_local" and history["default_visible"] is True
    assert history["style"]["color"] == "#6a1b9a"
    assert history["style"]["size_pixels"] == 4
    assert history["style"]["max_history_frames"] == 1 and history["style"]["decay_seconds"] == 0
    assert not any(layer["topic"] == "/rog_map/ray_evidence" for layer in layers.values())
    assert layers['forward_reference_path']['topic'] == '/g1/controller/reference_path'
    assert layers['forward_reference_path']['type'] == 'nav_msgs/msg/Path'
    assert layers['forward_controller_status']['topic'] == '/g1/controller/status'
    assert layers['forward_controller_status']['type'] == 'std_msgs/msg/String'
    assert 'relative_goal_result' in layers
    assert not any(layer_id.startswith('se2_') or layer_id == 'dynamic_tracks'
                   for layer_id in layers)
    assert not any(layer["topic"] == "/prior_pcd" for layer in layers.values())


def test_lio_pose_and_tf_defaults_preserve_axes_and_keep_one_pose():
    """实际雷达位姿保留RViz几何，默认启用新增的固定朝向里程计。"""
    profile = load_profile(Path(__file__).parents[1] / "config/observe.yaml")
    layers = {layer["id"]: layer for layer in profile["layers"]}
    rviz = _rviz_document("shm_lio_group/shm_lio_bringup/rviz_cfg/loam_livox.rviz")
    for layer_id in ("robot", "lio_odom"):
        layer = layers[layer_id]
        display = _rviz_display(rviz, "Odometry", layer["topic"])
        style = layer["style"]
        assert layer["default_visible"] is False
        assert style["pose_shape"] == display["Shape"]["Value"].lower()
        assert style["covariance_visible"] == display["Covariance"]["Value"]
        covariance = display["Covariance"]
        assert style["covariance_position_color"] == _rviz_color(covariance["Position"]["Color"])
        assert style["covariance_position_alpha"] == pytest.approx(covariance["Position"]["Alpha"])
        assert style["covariance_position_scale"] == covariance["Position"]["Scale"]
        assert style["covariance_orientation_color"] == _rviz_color(
            covariance["Orientation"]["Color"]
        )
        assert style["covariance_orientation_alpha"] == covariance["Orientation"]["Alpha"]
        assert style["covariance_orientation_scale"] == covariance["Orientation"]["Scale"]
        assert style["covariance_orientation_offset"] == covariance["Orientation"]["Offset"]
        assert style["covariance_orientation_frame"] == covariance["Orientation"]["Frame"].lower()
        assert style["position_tolerance"] == pytest.approx(display["Position Tolerance"])
        assert style["angle_tolerance"] == pytest.approx(display["Angle Tolerance"])
        assert display["Keep"] == 1 and style["trail"] == 0
    assert layers["path"]["default_visible"] is False
    gravity = layers["gravity_odom"]
    assert gravity["topic"] == "/g1/odometry/gravity_aligned"
    assert gravity["type"] == "nav_msgs/msg/Odometry"
    assert gravity["default_visible"] is True
    assert gravity["style"]["pose_shape"] == "axes"
    assert gravity["style"]["position_tolerance"] == 0.0
    assert gravity["style"]["angle_tolerance"] == 0.0
    assert gravity["style"]["trail"] == 0
    tf = next(d for d in rviz["Displays"] if d["Class"] == "rviz_default_plugins/TF")
    style = layers["tf"]["style"]
    expected_frames = {
        frame for frame, value in tf["Frames"].items() if isinstance(value, dict) and value["Value"]
    }
    # G1 使用按安装条件定义的机体参考帧，原 base_link/lidar_frame 不作为生产 TF。
    expected_frames = (expected_frames - {"base_link", "lidar_frame"}) | {"g1_base_link", "g1_lio_imu", "g1_world_base"}
    assert set(style["tf_frames"]) == expected_frames
    assert style["labels"] == tf["Show Names"]
    assert style["tf_arrows"] == tf["Show Arrows"]
    assert style["tf_axes"] == tf["Show Axes"]
    assert style["tf_display_mode"] == "tf"
    assert style["tf_timeout_seconds"] == tf["Frame Timeout"]
    assert style["tf_marker_scale"] == tf["Marker Scale"]
    assert style["axes_length"] == 0.2 * tf["Marker Scale"]
    assert style["axes_radius"] == 0.02 * tf["Marker Scale"]


def test_navigation_axes_uses_the_reference_axes_display_mode():
    """导航独立Axes沿用自身尺寸与Frame，生命周期通过显示类型和定位TF区分。"""
    profile = load_profile(Path(__file__).parents[1] / "config/observe.yaml")
    layer = next(layer for layer in profile["layers"] if layer["id"] == "navigation_tf")
    rviz = _rviz_document("ego-planner/navigation_bringup/rviz/nav.rviz")
    display = next(
        entry
        for entry in rviz["Displays"]
        if entry["Class"] == "rviz_default_plugins/Axes" and entry["Reference Frame"] == "base_link"
    )
    assert layer['default_visible'] is False  # 实际机体朝向作为默认导航标记。
    assert layer["style"]["tf_display_mode"] == "axes"
    assert layer["style"]["tf_frames"] == ["g1_world_base"]
    assert layer["style"]["axes_length"] == pytest.approx(display["Length"])
    assert layer["style"]["axes_radius"] == pytest.approx(display["Radius"])


@pytest.mark.parametrize("mode", ["unknown", "", True, None])
def test_tf_display_mode_rejects_invalid_values(tmp_path, mode):
    """无效Display模式报告具体字段，防止配置拼写错误被默认为TF生命周期。"""
    source = Path(__file__).parents[1] / "config/observe.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    layer = next(layer for layer in data["layers"] if layer["id"] == "navigation_tf")
    layer["style"]["tf_display_mode"] = mode
    path = tmp_path / "invalid_display_mode.yaml"
    path.write_text(yaml.safe_dump(data), encoding="utf-8")
    with pytest.raises(ValueError, match=r"navigation_tf\.tf_display_mode"):
        load_profile(path)


# 队列入口默认关闭；开启时服务与状态话题必须是绝对 ROS 名，中间点上限限制在 1 至 4。
def test_waypoint_queue_profile_defaults_and_validation(tmp_path):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    data = yaml.safe_load(source.read_text(encoding="utf-8"))
    shipped = load_profile(source)["goals"]["queue"]
    assert shipped["enabled"] is True and shipped["max_intermediates"] == 4
    path = tmp_path / "profile.yaml"
    del data["goals"]["queue"]
    path.write_text(yaml.safe_dump(data))
    assert load_profile(path)["goals"]["queue"] == {"enabled": False}
    for change, message in [
        ({"enabled": "yes"}, "boolean"),
        ({"enabled": True, "service": "queue", "state_topic": "/s"}, "service"),
        ({"enabled": True, "service": "/q", "state_topic": "state"}, "state_topic"),
        ({"enabled": True, "service": "/q", "state_topic": "/s", "max_intermediates": 5}, "max_intermediates"),
        ({"enabled": True, "service": "/q", "state_topic": "/s", "max_intermediates": True}, "max_intermediates"),
    ]:
        data["goals"]["queue"] = change
        path.write_text(yaml.safe_dump(data))
        with pytest.raises(ValueError, match=message):
            load_profile(path)
