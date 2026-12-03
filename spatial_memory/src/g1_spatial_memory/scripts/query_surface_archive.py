"""Query an explicit historical surface manifest on the workstation. No ROS runtime is required."""
import argparse
import json
from pathlib import Path

from surface_checkpoint import SurfaceCheckpoint


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('manifest', type=Path, help='path to the recorded checkpoint manifest.json')
    parser.add_argument('--center', type=float, nargs=3, required=True, metavar=('X', 'Y', 'Z'),
                        help='box center in the recording map frame, metres')
    parser.add_argument('--half-extent', type=float, nargs=3, required=True, metavar=('DX', 'DY', 'DZ'),
                        help='positive half-lengths along the recorded map axes, metres')
    parser.add_argument('--expected-session', help='require this recorded session ID')
    parser.add_argument('--limit', type=int, default=24, help='maximum returned original points, 1 to 128')
    parser.add_argument('--include-all-classes', action='store_true', help='also return non-stable sample classes')
    opts = parser.parse_args()
    request = dict(center=opts.center, half_extent=opts.half_extent, limit=opts.limit,
                   include_all_classes=opts.include_all_classes)
    if opts.expected_session is not None:
        request['expected_session'] = opts.expected_session
    try:
        result = SurfaceCheckpoint(opts.manifest).query_archive(request)
    except (ValueError, OSError, KeyError, TypeError, OverflowError) as error:
        result = dict(status='archive_query_failed', reason=str(error), session_scope='archive_only',
                      live_session_verified=False, fresh=False, visibility_now='unknown', points=[])
    print(json.dumps(result, allow_nan=False))
    return 0 if result['status'] in ('ok', 'no_recorded_samples', 'no_stable_samples') else 2


if __name__ == '__main__':
    raise SystemExit(main())
