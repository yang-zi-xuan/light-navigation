import os
from pathlib import Path
import tempfile
import unittest
from agent_harness.output_ownership import claim_output


@unittest.skipUnless(os.name == 'posix', 'native SDK and flock are Linux-only')
class OutputOwnership(unittest.TestCase):
    def test_same_native_flock_prevents_second_writer_and_releases(self):
        import fcntl
        with tempfile.TemporaryDirectory() as directory:
            path = str(Path(directory)/'output.lock')
            native = os.open(path, os.O_CREAT | os.O_RDWR, 0o600)
            fcntl.flock(native, fcntl.LOCK_EX | fcntl.LOCK_NB)
            try:
                with self.assertRaises(RuntimeError):
                    claim_output(path)
            finally:
                os.close(native)
            owned = claim_output(path)
            try:
                with self.assertRaises(RuntimeError):
                    claim_output(path)
            finally:
                os.close(owned)
            os.close(claim_output(path))
