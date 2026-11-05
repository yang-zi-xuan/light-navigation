import importlib.util
import math
import re
from pathlib import Path

import pytest


def load_terrain_generator():
    path = (
        Path(__file__).resolve().parents[2] / "sim2sim" / "gen_policy_test_terrains.py"
    )
    spec = importlib.util.spec_from_file_location("gen_policy_test_terrains", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_ramp_euler_uses_model_radians():
    generator = load_terrain_generator()
    for angle_deg in (5, 10, 15, 20):
        for direction, sign in (("up", -1.0), ("down", 1.0)):
            xml, *_ = generator.ramp_case(angle_deg, direction)
            match = re.search(r'euler="0 ([^ ]+) 0"', xml)
            assert match is not None
            assert float(match.group(1)) == pytest.approx(
                sign * math.radians(angle_deg), abs=1e-9
            )
