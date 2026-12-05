"""Replace this checkout's standalone body publisher before running its installed entry."""
import os
from pathlib import Path
import re
import runpy
import sys


ROOT = Path(__file__).resolve().parent
LAUNCHER = Path('body_launcher.py')
ENTRY = Path('install/g1_spatial_memory/lib/g1_spatial_memory/g1_body_model')


def in_checkout(path, relative):
    target = Path(path)
    count = len(relative.parts)
    # Resolve the checkout root, leaving any installed symlink target out of the test.
    return (target.is_absolute() and target.parts[-count:] == relative.parts
            and target.parents[count - 1].resolve() == ROOT)


def body_process(process):
    argv = process.argv
    if process.state in {'Z', 'X'} or not argv:
        return False
    if re.fullmatch(r'python(?:[0-9]+(?:\.[0-9]+)*)?', Path(argv[0]).name):
        argv = argv[1:]
        while argv and argv[0] in {'-B', '-u'}:
            argv = argv[1:]
    if not argv or not (in_checkout(argv[0], ENTRY) or in_checkout(argv[0], LAUNCHER)):
        return False
    if process.uid != os.getuid():
        return True
    try:
        environ = (Path('/proc') / str(process.pid) / 'environ').read_bytes().split(b'\0')
    except (FileNotFoundError, ProcessLookupError):
        return False
    except PermissionError as error:
        raise RuntimeError('无法确认旧机体反馈的 ROS 域，PID: ' + str(process.pid)) from error
    domain = next((entry.split(b'=', 1)[1] for entry in environ if entry.startswith(b'ROS_DOMAIN_ID=')), b'0')
    current_domain = os.fsencode(os.getenv('ROS_DOMAIN_ID', '0'))
    return (domain.lstrip(b'0') or b'0') == (current_domain.lstrip(b'0') or b'0')


def main():
    arg_fd, *arguments = sys.argv[1:]
    entry = ROOT / ENTRY
    try:
        with os.fdopen(int(arg_fd), 'a'):
            if not entry.is_file():
                raise RuntimeError('机体反馈入口未安装: ' + str(entry))
            sys.path.insert(0, str(ROOT.parent / 'operations/g1_sensor_recorder'))
            from rgbd_process_guard import stop_previous
            sys.path.pop(0)
            stop_previous(matches=body_process, label='机体反馈', grace=(8, 3))
    except RuntimeError as error:
        print(str(error), file=sys.stderr)
        return 1
    sys.argv = [str(entry), *arguments]
    sys.path[0] = str(entry.resolve().parent)
    runpy.run_path(str(entry), run_name='__main__')
    return 0


if __name__ == '__main__':
    sys.exit(main())
