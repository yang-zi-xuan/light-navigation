"""Display controls must return the new matching map, without touching navigation."""
import copy
import io
import json
from types import SimpleNamespace

import pytest

from test_phone_navigation_map import map_snapshot, reader


viewport = reader.viewport_module


def request(**changes):
    return viewport.normalize_request({'request_id': 'view-test-1', **changes})


def applied(**changes):
    result = {**request(), 'status': 'applied', 'base_zoom_level': 16,
              'zoom_level': 16, 'actual_zoom': 1, 'anchor_source': 'coarse_location',
              'origin': {'longitude': 117.13, 'latitude': 31.82, 'coordinate_system': 'gcj02'},
              'center': {'longitude': 117.13, 'latitude': 31.82, 'coordinate_system': 'gcj02'},
              'bounds': {'west': 117.12, 'south': 31.81, 'east': 117.14, 'north': 31.83}}
    result.update(changes)
    return result


def test_defaults_are_one_times_zoom_and_current_position_without_offset():
    assert request() == {'schema_version': 1, 'request_id': 'view-test-1', 'source': 'route_map',
                         'zoom': 1.0, 'offset_east_m': 0.0, 'offset_north_m': 0.0}
    assert request(source='route_screen', zoom=.125, offset_east_m=-50000,
                   offset_north_m=50000)['zoom'] == .125
    assert request(zoom=8)['zoom'] == 8


@pytest.mark.parametrize('field,value', [
    ('schema_version', True), ('schema_version', 2), ('request_id', ''),
    ('request_id', 'x' * 81), ('request_id', 'a; cmd'), ('source', 'phone'),
    ('zoom', True), ('zoom', '1'), ('zoom', 0), ('zoom', .1249), ('zoom', 8.001),
    ('zoom', float('nan')), ('zoom', float('inf')), ('offset_east_m', -50000.1),
    ('offset_north_m', 50000.1), ('offset_north_m', None), ('unknown', 0),
])
def test_invalid_display_requests_are_rejected(field, value):
    with pytest.raises(ValueError):
        request(**{field: value})


def test_applied_metadata_keeps_map_geometry_and_drops_arbitrary_child_fields():
    value = applied(api_key='do-not-return', debug={'token': 'do-not-return'})
    value['center']['private'] = 'do-not-return'
    clean = viewport.sanitize(value)
    assert clean['status'] == 'applied'
    assert clean['anchor_source'] == 'coarse_location'
    assert clean['center']['coordinate_system'] == 'gcj02'
    assert clean['bounds'] == value['bounds']
    assert 'do-not-return' not in json.dumps(clean)
    assert viewport.matches(request(), clean)
    assert not viewport.matches(request(zoom=2), clean)


@pytest.mark.parametrize('changes', [
    {'base_zoom_level': 17}, {'zoom_level': float('nan')}, {'actual_zoom': 8},
    {'anchor_source': 'map_default'}, {'center': {'longitude': 117, 'latitude': 32, 'coordinate_system': 'wgs84'}},
    {'origin': None}, {'bounds': {'west': 117, 'south': 33, 'east': 118, 'north': 32}},
    {'status': 'navigation_started'}, {'request_id': 'bad id'},
])
def test_invalid_applied_geometry_never_reaches_model(changes):
    with pytest.raises(ValueError):
        viewport.sanitize(applied(**changes))


def test_pending_and_error_metadata_never_fabricate_geometry_or_private_messages():
    pending = viewport.sanitize({**request(), 'status': 'applying', 'center': {'private': 'ignore'}})
    assert pending['status'] == 'applying' and 'center' not in pending
    error = viewport.sanitize({**request(), 'status': 'error', 'error': 'https://private/?key=secret'})
    assert error['error'] == 'invalid_response'
    assert 'secret' not in json.dumps(error)


def test_new_picture_retains_its_exact_viewport_and_original_sequence():
    raw, current = map_snapshot()
    raw['navigation_snapshot']['map_viewport'] = applied()
    current['map_viewport'] = applied()
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result['ok']
    assert result['map_viewport'] == viewport.sanitize(applied())
    assert result['seq'] == raw['navigation_snapshot']['seq'] < current['seq']
    assert result['png_base64'] == raw['png_base64']


@pytest.mark.parametrize('new_view', [None, applied(request_id='view-test-2'), applied(zoom=2, zoom_level=17, actual_zoom=2)])
def test_old_picture_is_rejected_after_reset_new_request_or_zoom_change(new_view):
    raw, current = map_snapshot()
    raw['navigation_snapshot']['map_viewport'] = applied()
    current['map_viewport'] = new_view
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result['status'] == 'map_context_changed'
    assert 'png_base64' not in result
    if new_view is None:
        assert 'map_viewport' not in result
    else:
        assert result['map_viewport'] == viewport.sanitize(new_view)


@pytest.mark.parametrize('status', ['applying', 'error'])
def test_pending_and_failed_view_never_return_previous_pixels(status):
    raw, current = map_snapshot()
    metadata = {**request(), 'status': status, 'error': 'location_unavailable'}
    raw['navigation_snapshot']['map_viewport'] = copy.deepcopy(metadata)
    current['map_viewport'] = copy.deepcopy(metadata)
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert result['status'] == 'map_view_' + status
    assert 'png_base64' not in result
    assert result['map_viewport'] == viewport.sanitize(metadata)


@pytest.mark.parametrize('failure', ['missing', 'changed', 'applying', 'error'])
def test_failed_image_read_returns_only_current_whitelisted_view_receipt(failure):
    raw, current = map_snapshot()
    status = applied(request_id='current-view', private='do-not-return')
    status['center']['api_key'] = 'do-not-return'
    if failure == 'missing':
        raw = None
        expected = 'map_unavailable'
    elif failure == 'changed':
        raw['navigation_snapshot']['map_viewport'] = applied(request_id='old-view')
        expected = 'map_context_changed'
    else:
        status.update(status=failure, error='location_unavailable')
        raw['navigation_snapshot']['map_viewport'] = copy.deepcopy(status)
        expected = 'map_view_' + failure
    current['map_viewport'] = status
    result = reader.sanitize_navigation_map(raw, current, 101)
    assert not result['ok'] and result['status'] == expected
    assert 'png_base64' not in result
    assert result['map_viewport'] == viewport.sanitize(status)
    assert result['map_viewport']['request_id'] == 'current-view'
    assert 'do-not-return' not in json.dumps(result)


@pytest.mark.parametrize('bad_view', [[], {'request_id': 'private id', 'private': 'do-not-return'}, applied(actual_zoom=8)])
def test_failed_image_read_drops_invalid_current_view_metadata(bad_view):
    _, current = map_snapshot()
    current['map_viewport'] = bad_view
    result = reader.sanitize_navigation_map(None, current, 101)
    assert result['status'] == 'map_unavailable' and not result['ok']
    assert 'map_viewport' not in result and 'png_base64' not in result
    assert 'do-not-return' not in json.dumps(result)


class Clock:
    def __init__(self):
        self.now = 1000.0

    def monotonic(self):
        return self.now

    def sleep(self, value):
        self.now += value


def device(monkeypatch, snapshots):
    """Fake only the device boundary; keep the real command/wait state machine."""
    clock = Clock()
    monkeypatch.setattr(reader.time, 'monotonic', clock.monotonic)
    monkeypatch.setattr(reader.time, 'sleep', clock.sleep)
    monkeypatch.setattr(reader, '_target_find_serial', lambda serial, deadline: 'test-device')
    calls, index = [], [0]
    def adb(serial, args, deadline):
        calls.append(args)
        if args[:2] == ['am', 'start']:
            return SimpleNamespace(returncode=0, stdout='Starting activity', stderr='')
        assert args == ['run-as', reader.PACKAGE, 'cat', 'files/navigation.json']
        item = snapshots[min(index[0], len(snapshots) - 1)]
        index[0] += 1
        return SimpleNamespace(returncode=0, stdout=json.dumps(item), stderr='')
    monkeypatch.setattr(reader, '_target_adb', adb)
    return calls


def test_control_sends_one_display_intent_and_waits_for_matching_new_image(monkeypatch):
    pending = {**request(), 'status': 'applying'}
    calls = device(monkeypatch, [{'map_viewport': pending}, {'map_viewport': applied()}])
    images = [
        {'ok': True, 'map_viewport': applied(request_id='old-view'), 'png_base64': 'old'},
        {'ok': True, 'map_viewport': viewport.sanitize(applied()), 'png_base64': 'new', 'seq': 20},
    ]
    reads = []
    def image(serial, *, max_age_seconds, view):
        reads.append(view)
        return images.pop(0)
    monkeypatch.setattr(reader, '_read_navigation_image', image)
    result = reader.control_navigation_view(None, request())
    assert result['ok'] and result['view_applied']
    assert result['png_base64'] == 'new' and result['seq'] == 20
    assert result['outcome'] == 'applied'
    assert reads == ['map', 'map']
    intents = [args for args in calls if args[:2] == ['am', 'start']]
    assert len(intents) == 1
    assert intents[0][intents[0].index('navigation_action') + 1] == 'view_command'
    assert json.loads(intents[0][-1]) == request()
    assert not any('target_command' in str(args) or 'motor' in str(args) for args in calls)


def test_screen_source_selects_screen_image_after_apply(monkeypatch):
    command = request(source='route_screen')
    status = applied(source='route_screen')
    calls = device(monkeypatch, [{'map_viewport': status}])
    def image(serial, *, max_age_seconds, view):
        assert view == 'screen'
        return {'ok': True, 'map_viewport': status, 'source': 'phone_navigation_screen'}
    monkeypatch.setattr(reader, '_read_navigation_image', image)
    result = reader.control_navigation_view(None, command)
    assert result['ok'] and result['source'] == 'phone_navigation_screen'
    assert len([args for args in calls if args[:2] == ['am', 'start']]) == 1


@pytest.mark.parametrize('state,status,outcome', [
    ({**request(), 'status': 'applying'}, 'view_outcome_unknown', 'unknown'),
    ({**request(), 'status': 'error', 'error': 'location_unavailable'}, 'location_unavailable', 'rejected'),
    ({**request(), 'status': 'error', 'error': 'map_render_timeout'}, 'map_render_timeout', 'unknown'),
    ({**request(), 'status': 'error', 'error': 'timeout'}, 'timeout', 'unknown'),
    ({**request(), 'status': 'error', 'error': 'invalid_response'}, 'invalid_response', 'unknown'),
    (applied(zoom=2, zoom_level=17, actual_zoom=2), 'view_request_conflict', 'rejected'),
])
def test_unknown_error_and_conflict_never_retry_or_return_pixels(monkeypatch, state, status, outcome):
    calls = device(monkeypatch, [{'map_viewport': state}])
    monkeypatch.setattr(reader, '_read_navigation_image', lambda *args, **kwargs: pytest.fail('no applied matching view'))
    result = reader.control_navigation_view(None, request())
    assert not result['ok'] and result['status'] == status and result['outcome'] == outcome
    assert not result['view_applied'] and 'png_base64' not in result
    assert len([args for args in calls if args[:2] == ['am', 'start']]) == 1


def test_applied_view_with_missing_new_image_reports_apply_without_claiming_screenshot(monkeypatch):
    calls = device(monkeypatch, [{'map_viewport': applied()}])
    monkeypatch.setattr(reader, '_read_navigation_image', lambda *args, **kwargs: {'ok': False, 'status': 'map_stale'})
    result = reader.control_navigation_view(None, request())
    assert result['view_applied'] and not result['ok']
    assert result['status'] == 'view_image_timeout'
    assert 'png_base64' not in result
    assert len([args for args in calls if args[:2] == ['am', 'start']]) == 1


@pytest.mark.parametrize('raw', [None, [], 'not-a-snapshot'])
def test_malformed_device_snapshot_returns_unknown_without_crashing(monkeypatch, raw):
    calls = device(monkeypatch, [raw])
    result = reader.control_navigation_view(None, request())
    assert not result['ok'] and result['outcome'] == 'unknown'
    assert 'png_base64' not in result
    assert len([args for args in calls if args[:2] == ['am', 'start']]) == 1


def test_cli_stdin_applies_only_valid_exclusive_display_request(monkeypatch, capsys):
    body = {'request_id': 'stdin-view'}
    monkeypatch.setattr(reader.sys, 'stdin', SimpleNamespace(buffer=io.BytesIO(json.dumps(body).encode())))
    calls = []
    monkeypatch.setattr(reader, 'control_navigation_view', lambda serial, command: calls.append(command) or {'ok': True})
    assert reader.main(['--view-request-stdin']) == 0
    assert calls == [request(request_id='stdin-view')]
    assert json.loads(capsys.readouterr().out)['ok']
    with pytest.raises(SystemExit):
        reader.main(['--view-request-stdin', '--action', 'start'])
    with pytest.raises(SystemExit):
        reader.main(['--view-request-stdin', '--map'])


@pytest.mark.parametrize('body', [b'[]', b'{"request_id":"x","zoom":true}', b'x' * 4097])
def test_invalid_or_oversized_cli_request_never_touches_device(monkeypatch, capsys, body):
    monkeypatch.setattr(reader.sys, 'stdin', SimpleNamespace(buffer=io.BytesIO(body)))
    monkeypatch.setattr(reader, 'control_navigation_view', lambda *args: pytest.fail('invalid request must not send'))
    assert reader.main(['--view-request-stdin']) == 1
    result = json.loads(capsys.readouterr().out)
    assert not result['ok'] and result['outcome'] == 'not_sent'
