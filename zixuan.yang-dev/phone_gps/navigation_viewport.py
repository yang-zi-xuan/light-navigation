"""Strict display-only map request/metadata validation. No device I/O."""
import math
import re


ERRORS = {'api_key_missing', 'sdk_unavailable', 'map_timeout', 'timeout', 'cancelled',
          'invalid_request', 'invalid_response', 'api_rejected', 'network_error', 'config_changed',
          'destroyed', 'busy', 'location_unavailable', 'map_render_timeout', 'response_too_large'}


def number(value, low, high):
    if type(value) not in (int, float) or not math.isfinite(value) or not low <= value <= high:
        raise ValueError('invalid viewport number')
    return float(value)


def normalize_request(value):
    fields = {'schema_version', 'request_id', 'source', 'zoom', 'offset_east_m', 'offset_north_m'}
    if not isinstance(value, dict) or set(value) - fields:
        raise ValueError('invalid viewport request')
    if type(value.get('schema_version', 1)) is not int or value.get('schema_version', 1) != 1:
        raise ValueError('invalid viewport schema')
    rid = value.get('request_id')
    source = value.get('source', 'route_map')
    if not isinstance(rid, str) or not re.fullmatch(r'[A-Za-z0-9_-]{1,80}', rid):
        raise ValueError('invalid viewport ID')
    if source not in ('route_map', 'route_screen'):
        raise ValueError('invalid viewport source')
    return {'schema_version': 1, 'request_id': rid, 'source': source,
            'zoom': number(value.get('zoom', 1), .125, 8),
            'offset_east_m': number(value.get('offset_east_m', 0), -50000, 50000),
            'offset_north_m': number(value.get('offset_north_m', 0), -50000, 50000)}


def sanitize(value):
    if value is None:
        return None
    if not isinstance(value, dict):
        raise ValueError('invalid viewport metadata')
    request = normalize_request({key: value[key] for key in (
        'request_id', 'source', 'zoom', 'offset_east_m', 'offset_north_m') if key in value})
    status = value.get('status')
    if status not in ('applying', 'applied', 'error'):
        raise ValueError('invalid viewport status')
    result = {**request, 'status': status}
    if status == 'error':
        result['error'] = value.get('error') if value.get('error') in ERRORS else 'invalid_response'
    if status == 'applied':
        result['base_zoom_level'] = number(value.get('base_zoom_level'), 16, 16)
        level = number(value.get('zoom_level'), 2, 20)
        ratio = number(value.get('actual_zoom'), 2 ** -14, 16)
        if abs(ratio - 2 ** (level - 16)) > .01:
            raise ValueError('viewport zoom mismatch')
        result.update(zoom_level=level, actual_zoom=ratio)
        if value.get('anchor_source') not in ('gps', 'coarse_location'):
            raise ValueError('invalid viewport origin')
        result['anchor_source'] = value['anchor_source']
        for name in ('origin', 'center'):
            point = value.get(name)
            if not isinstance(point, dict) or point.get('coordinate_system') != 'gcj02':
                raise ValueError('invalid viewport coordinates')
            result[name] = {'longitude': number(point.get('longitude'), -180, 180),
                            'latitude': number(point.get('latitude'), -90, 90), 'coordinate_system': 'gcj02'}
        bounds = value.get('bounds')
        if not isinstance(bounds, dict):
            raise ValueError('invalid viewport bounds')
        result['bounds'] = {key: number(bounds.get(key), -limit, limit)
                            for key, limit in [('west', 180), ('south', 90), ('east', 180), ('north', 90)]}
        if result['bounds']['south'] > result['bounds']['north']:
            raise ValueError('invalid viewport bounds order')
    return result


def matches(request, viewport):
    return viewport is not None and all(viewport.get(key) == request[key]
        for key in ('request_id', 'zoom', 'offset_east_m', 'offset_north_m', 'source'))
