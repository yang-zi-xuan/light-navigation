# RViz 视图参数通过正式 profile 入口校验，动态坐标轴必须走真实 TF。
from copy import deepcopy
from pathlib import Path

import pytest
import yaml

from g1_console.configuration import load_profile


@pytest.mark.parametrize(
    "field,value,reason",
    [
        ("background", "blue", "background"),
        ("grid.visible", "true", "grid.visible"),
        ("grid.cell_count", 1000000, "cell_count"),
        ("grid.cell_size_m", float("nan"), "cell_size_m"),
        ("grid.alpha", -0.1, "alpha"),
        ("axes", [{"frame": "base_link", "length_m": 1, "radius_m": 0.1}], "TF layer"),
    ],
)
def test_profile_rejects_invalid_scene_geometry(tmp_path, field, value, reason):
    source = Path(__file__).parents[1] / "config/observe.yaml"
    profile = deepcopy(load_profile(source))
    target = profile["views"][0]["scene"]
    keys = field.split(".")
    for key in keys[:-1]:
        target = target[key]
    target[keys[-1]] = value
    path = tmp_path / "invalid.yaml"
    path.write_text(yaml.safe_dump(profile), encoding="utf-8")
    with pytest.raises(ValueError, match=reason):
        load_profile(path)
