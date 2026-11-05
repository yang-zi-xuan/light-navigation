"""Bounded PointCloud2 layout check without importing ROS or reading point data."""


def history_count(message):
    """Return the point count of the upstream world-space projection.

    Empty snapshots are valid. Only the layout and the presence of float XY fields
    are checked here; decoding and coordinate validation of up to one million
    points is done by the C++ fusion_map_renderer, not under the manager's lock.
    """
    width, height = message.width, message.height
    point_step, row_step = message.point_step, message.row_step
    if (width < 0 or height < 0 or width * height > 1000000 or
            point_step < 0 or row_step < 0 or row_step < width * point_step or
            len(message.data) != row_step * height):
        raise ValueError('invalid history cloud layout')
    if width * height == 0:
        return 0
    sizes = {7: 4, 8: 8}  # sensor_msgs/PointField FLOAT32 and FLOAT64
    seen = set()
    for field in message.fields:
        if field.name not in ('x', 'y'):
            continue
        size = sizes.get(field.datatype)
        if (field.name in seen or field.count != 1 or size is None or
                field.offset < 0 or field.offset + size > point_step):
            raise ValueError('invalid history cloud XY field')
        seen.add(field.name)
    if seen != {'x', 'y'}:
        raise ValueError('missing history cloud XY fields')
    return width * height
