"""Same output lock as the native lidar SDK bridge; never stops another writer."""
import os


def claim_output(path=None):
    import fcntl
    path = path or '/tmp/g1_navigation_sdk_{}.lock'.format(os.getuid())
    fd = os.open(path, os.O_CREAT | os.O_RDWR | getattr(os, 'O_NOFOLLOW', 0), 0o600)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError as exc:
        os.close(fd)
        raise RuntimeError('Automatic output is already owned by lidar navigation or another direct motion bridge') from exc
    return fd
