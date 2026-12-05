"""Read the six RH56DFQ position registers over an exclusive serial lease."""
from contextlib import ExitStack, contextmanager
import errno
import os
import select
import stat
import struct
import time


class DFQReadError(Exception):
    def __init__(self, code):
        super().__init__(code)
        self.code = code


def _crc(data):
    value = 0xFFFF
    for byte in data:
        value ^= byte
        for _ in range(8):
            value = (value >> 1) ^ (0xA001 if value & 1 else 0)
    return struct.pack('<H', value)


# Modbus device 1, FC03, position register 1546, six consecutive values.
_REQUEST = struct.pack('>BBHH', 1, 0x03, 1546, 6)
_REQUEST += _crc(_REQUEST)


@contextmanager
def _exclusive_port(path):
    try:
        import fcntl
        import termios
    except ImportError as error:
        raise DFQReadError('serial_unsupported') from error

    path = os.path.realpath(path)
    device = os.stat(path)
    if not stat.S_ISCHR(device.st_mode):
        raise DFQReadError('serial_not_character_device')
    # The original device lock protects us even when an older client uses a symlink.
    lock = '/tmp/g1_inspire_serial_{}_{}.lock'.format(os.major(device.st_rdev), os.minor(device.st_rdev))
    with ExitStack() as cleanup:
        lock_fd = os.open(lock, os.O_RDWR | os.O_CREAT | os.O_CLOEXEC | os.O_NOFOLLOW, 0o600)
        cleanup.callback(os.close, lock_fd)
        lock_info = os.fstat(lock_fd)
        if not stat.S_ISREG(lock_info.st_mode) or lock_info.st_nlink != 1:
            raise DFQReadError('serial_lock_invalid')
        try:
            fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as error:
            raise DFQReadError('serial_busy') from error

        fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK | os.O_CLOEXEC | os.O_NOFOLLOW)
        cleanup.callback(os.close, fd)
        opened = os.fstat(fd)
        if not stat.S_ISCHR(opened.st_mode) or opened.st_rdev != device.st_rdev:
            raise DFQReadError('serial_device_changed')
        fcntl.ioctl(fd, termios.TIOCEXCL)
        saved = None
        try:
            saved = termios.tcgetattr(fd)
            settings = saved.copy()
            settings[0] = settings[1] = settings[3] = 0
            settings[2] &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | getattr(termios, 'CRTSCTS', 0))
            settings[2] |= termios.CS8 | termios.CLOCAL | termios.CREAD
            settings[4] = settings[5] = termios.B115200
            settings[6] = saved[6].copy()
            settings[6][termios.VMIN] = settings[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, settings)
            termios.tcflush(fd, termios.TCIFLUSH)
        except termios.error as error:
            raise DFQReadError('serial_open_failed') from error
        else:
            yield fd
        finally:
            if saved is not None:
                try:
                    termios.tcsetattr(fd, termios.TCSANOW, saved)
                except (OSError, termios.error):
                    pass
            try:
                fcntl.ioctl(fd, termios.TIOCNXCL)
            except OSError:
                pass


def _wait(fd, deadline, writable=False):
    remaining = deadline - time.monotonic()
    if remaining <= 0:
        raise DFQReadError('serial_timeout')
    reads, writes, _ = select.select([] if writable else [fd], [fd] if writable else [], [], remaining)
    if not (reads or writes):
        raise DFQReadError('serial_timeout')


def read_positions(path):
    """Acquire, poll once and release. The request cannot address a write register."""
    try:
        with _exclusive_port(path) as fd:
            if select.select([fd], [], [], 0)[0]:
                raise DFQReadError('serial_unexpected_input')
            deadline = time.monotonic() + .09
            pending = _REQUEST
            while pending:
                _wait(fd, deadline, writable=True)
                try:
                    count = os.write(fd, pending)
                except BlockingIOError:
                    continue
                if count == 0:
                    raise DFQReadError('serial_disconnected')
                pending = pending[count:]

            response = bytearray()
            size = 17
            while len(response) < size:
                _wait(fd, deadline)
                try:
                    chunk = os.read(fd, 64)
                except BlockingIOError:
                    continue
                if not chunk:
                    raise DFQReadError('serial_disconnected')
                response.extend(chunk)
                if response[0] != _REQUEST[0]:
                    raise DFQReadError('hand_reply_wrong_id')
                if len(response) >= 2 and response[1] == 0x83:
                    size = 5
                elif len(response) >= 2 and response[1] != 0x03:
                    raise DFQReadError('hand_reply_wrong_operation')
                elif len(response) >= 3 and response[2] != 12:
                    raise DFQReadError('hand_reply_bad_length')
                if len(response) > size:
                    raise DFQReadError('hand_reply_trailing_data')
            if response[-2:] != _crc(response[:-2]):
                raise DFQReadError('hand_reply_bad_checksum')
            if size == 5:
                raise DFQReadError('hand_modbus_exception')
            return list(struct.unpack('>6H', response[3:-2]))
    except OSError as error:
        code = {errno.EACCES: 'serial_permission_denied', errno.EPERM: 'serial_permission_denied',
                errno.EBUSY: 'serial_busy', errno.ENOENT: 'serial_disconnected'}.get(error.errno, 'serial_io_failed')
        raise DFQReadError(code) from error
