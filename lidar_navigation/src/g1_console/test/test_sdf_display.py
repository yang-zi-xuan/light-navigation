"""The SE2 map reaches the existing grid renderer without a legacy planner."""
import math
import pytest
from sdf_interfaces.msg import SdfMap
from g1_console.configuration import BUDGET_DEFAULTS
from g1_console.display import display_json, SDF_TYPE


def fixture():
    message = SdfMap()
    message.header.frame_id = 'map'
    message.header.stamp.sec = 42
    message.revision = 7
    message.map_size.x, message.map_size.y = 3, 2
    message.origin.x, message.origin.y = -2.0, 3.0
    message.scale = 0.1
    message.sdf = [-0.2, 0.0, 0.5, 1.0, float('inf'), float('nan')]
    return message


def test_sdf_grid_preserves_world_geometry_cell_order_and_source_time():
    message = fixture()
    value, sampled = display_json(message, SDF_TYPE, BUDGET_DEFAULTS)
    assert value['data'] == [91, 91, 46, 1, 1, -1]
    assert value['header']['stamp']['sec'] == 42
    assert value['info']['origin']['position'] == {'x': -2.0, 'y': 3.0, 'z': 0.0}
    assert value['info']['resolution'] == 0.1
    assert (value['info']['width'], value['info']['height']) == (3, 2)
    assert value['sdf_revision'] == 7 and sampled == 0
    assert math.isnan(message.sdf[-1])  # Conversion changes no source values.


@pytest.mark.parametrize('field,value,reason', [
    ('scale', 0.0, 'geometry'), ('scale', float('nan'), 'geometry'),
    ('sdf', [0.0], 'length'),
])
def test_invalid_sdf_is_rejected(field, value, reason):
    message = fixture()
    setattr(message, field, value)
    with pytest.raises(ValueError, match=reason):
        display_json(message, SDF_TYPE, BUDGET_DEFAULTS)


def test_sdf_display_is_bounded():
    with pytest.raises(ValueError, match='cell budget'):
        display_json(fixture(), SDF_TYPE, {**BUDGET_DEFAULTS, 'max_map_cells': 5})
