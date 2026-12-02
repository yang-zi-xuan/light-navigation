"""Own one operator-requested SONIC launch and its tool selection until exit."""
import os
import sys

import controller_selection
from ros2cli.cli import main as ros2


def main(root, end_effector):
    # The launch service runs in this PID, which owns the selection and locks.
    # Foxy returns 0 for a Shutdown event, including when a child failed.
    os.environ.pop('G1_SONIC_CHILD_EXIT_CODE', None)
    try:
        controller_selection.write(root, 'sonic', end_effector, True, os.getpid())
        result = ros2(argv=['launch', 'navigation_bridge', 'navigation_bridge.launch.py',
                            'fusion_mode:=true', 'sonic_takeover:=true'])
        return result or int(os.environ.get('G1_SONIC_CHILD_EXIT_CODE', '0'))
    finally:
        controller_selection.clear(root, os.getpid())


if __name__ == '__main__':
    sys.exit(main(*sys.argv[1:]))
