"""Phone map export validation and bounded read-only subprocesses, without ADB."""
import asyncio
import base64
import io
import json
import os
from pathlib import Path
import sys
import struct
import tempfile
import unittest
import zlib
from unittest.mock import patch

from PIL import Image

from agent_harness import phone_navigation_map as maps


def snapshot(width=200, height=100, source='route_map'):
    output = io.BytesIO()
    Image.new('RGB', (width, height), (40, 90, 120)).save(output, format='PNG')
    return {'ok': True, 'fresh': True, 'map_ready': True, 'available': True,
            'source': 'phone_navigation_screen' if source == 'route_screen' else 'phone_navigation_map',
            'age_ms': 100, 'coordinate_system': 'gcj02', 'reference_only': True,
            'session_id': 'phone-session', 'seq': 8, 'target_request_id': 'target-1',
            'state': 'navigating', 'navigable': True, 'width': width, 'height': height,
            'mime_type': 'image/png', 'png_base64': base64.b64encode(output.getvalue()).decode()}


class MapFormatTests(unittest.TestCase):
    def test_complete_navigation_screen_keeps_large_png_and_source_identity(self):
        raw = snapshot(1920, 850, source='route_screen')
        metadata, images = maps.format_navigation_map(raw, source='route_screen')
        self.assertTrue(metadata['ok'])
        self.assertEqual((metadata['width'], metadata['height']), (1920, 850))
        self.assertEqual(metadata['source'], 'route_screen')
        self.assertFalse(metadata['pixel_goal_supported'])
        self.assertNotIn('observation_token', metadata)
        self.assertEqual(images[0]['source'], 'route_screen')
        self.assertEqual(images[0]['data'], raw['png_base64'])

    def test_complete_screen_cannot_be_replaced_by_map_only_export(self):
        with self.assertRaisesRegex(maps.MapReadFailure, 'navigation_view_mismatch'):
            maps.format_navigation_map(snapshot(), source='route_screen')

    def test_large_navigation_view_rejects_oversized_side_or_pixel_count(self):
        for width, height in ((1921, 850), (1500, 1500)):
            with self.subTest(size=(width, height)):
                with self.assertRaises(maps.MapReadFailure):
                    maps.format_navigation_map(snapshot(width, height, source='route_screen'), source='route_screen')

    def test_pixels_and_identity_survive_without_credentials_or_pixel_goal_token(self):
        raw = snapshot()
        raw.update(api_key='private-key', raw={'secret': 'private-key'}, observation_token='invented',
                   geometry={'xmin': 1}, route={'polyline': 'large raw route'})
        metadata, images = maps.format_navigation_map(raw)
        self.assertTrue(metadata['ok'])
        self.assertEqual(metadata['session_id'], 'phone-session')
        self.assertEqual(metadata['target_request_id'], 'target-1')
        self.assertEqual(metadata['seq'], 8)
        self.assertEqual(images[0]['data'], raw['png_base64'])
        self.assertFalse(metadata['pixel_goal_supported'])
        self.assertNotIn('private-key', json.dumps(metadata))
        self.assertNotIn('observation_token', metadata)
        self.assertNotIn('geometry', metadata)
        self.assertNotIn('png_base64', metadata)

    def test_stale_missing_or_unready_map_never_returns_even_present_image_bytes(self):
        for mutation in ({'ok': False, 'status': 'missing_map'}, {'map_ready': False},
                         {'fresh': False}, {'age_ms': 5001}, {'age_ms': float('nan')},
                         {'age_ms': True}, {'age_ms': -1}):
            with self.subTest(mutation=mutation):
                metadata, images = maps.format_navigation_map({**snapshot(), **mutation})
                self.assertFalse(metadata['ok'])
                self.assertEqual(images, [])
                self.assertNotIn('png_base64', metadata)
                json.dumps(metadata, allow_nan=False)

    def test_invalid_png_dimensions_identity_and_coordinate_contract_are_rejected(self):
        for mutation in ({'png_base64': 'broken!'}, {'png_base64': base64.b64encode(b'not PNG').decode()},
                         {'width': 199}, {'height': True}, {'width': 3000}, {'mime_type': 'image/jpeg'},
                         {'coordinate_system': 'wgs84'}, {'reference_only': False},
                         {'session_id': ''}, {'seq': True}):
            with self.subTest(mutation=mutation):
                with self.assertRaises(maps.MapReadFailure):
                    maps.format_navigation_map({**snapshot(), **mutation})

    def test_png_with_valid_chunk_checksums_but_invalid_pixels_is_rejected(self):
        def chunk(kind, data):
            return struct.pack('!I', len(data)) + kind + data + struct.pack('!I', zlib.crc32(kind + data))
        data = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('!2I5B', 200, 100, 8, 2, 0, 0, 0))
                + chunk(b'IDAT', b'invalid zlib pixels') + chunk(b'IEND', b''))
        with self.assertRaises(maps.MapReadFailure):
            maps.format_navigation_map({**snapshot(), 'png_base64': base64.b64encode(data).decode()})


class MapSubprocessTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.directory = Path(self.temporary.name)
        self.script = self.directory / 'read phone map.py'
        self.environment = patch.dict(os.environ, {
            'VLN_PHONE_NAVIGATION_MAP_READER': str(self.script),
            'VLN_PHONE_NAVIGATION_MAP_PYTHON': sys.executable,
            'PHONE_NAVIGATION_SERIAL': 'phone test device',
        })
        self.environment.start()

    def tearDown(self):
        self.environment.stop()
        self.temporary.cleanup()

    async def test_read_only_arguments_and_safe_reader_failure(self):
        value = snapshot()
        self.script.write_text('import json,sys\n'
                               'assert sys.argv[1:]==["--map","--serial","phone test device"]\n'
                               'print(' + repr(json.dumps(value)) + ')\n')
        metadata, images = await maps.PhoneNavigationMapReader().read()
        self.assertTrue(metadata['ok'])
        self.assertEqual(len(images), 1)
        self.script.write_text('import sys\nprint("private diagnostic",file=sys.stderr)\n'
                               'print(\'{"ok":false,"status":"missing_map"}\')\nsys.exit(1)\n')
        metadata, images = await maps.PhoneNavigationMapReader().read()
        self.assertEqual(metadata['error'], 'missing_map')
        self.assertNotIn('private diagnostic', json.dumps(metadata))
        self.assertEqual(images, [])

    async def test_complete_screen_uses_read_only_screen_argument_and_preserves_view_identity(self):
        value = snapshot(1920, 850, source='route_screen')
        self.script.write_text('import json,sys\n'
                               'assert sys.argv[1:]==["--screen","--serial","phone test device"]\n'
                               'print(' + repr(json.dumps(value)) + ')\n')
        metadata, images = await maps.PhoneNavigationMapReader(source='route_screen').read()
        self.assertTrue(metadata['ok'])
        self.assertEqual(metadata['source'], 'route_screen')
        self.assertEqual(images[0]['source'], 'route_screen')
        self.script.write_text('import json\nprint(' + repr(json.dumps(snapshot())) + ')\n')
        metadata, images = await maps.PhoneNavigationMapReader(source='route_screen').read()
        self.assertFalse(metadata['ok'])
        self.assertEqual(metadata['error'], 'navigation_view_mismatch')
        self.assertEqual(images, [])

    async def test_invalid_or_excess_output_and_nonzero_success_do_not_return_images(self):
        cases = [
            ('print("debug logs\\n{}")', 'invalid_map_response'),
            ('print("x"*2048)', 'map_reader_output_too_large'),
            ('import sys\nprint(' + repr(json.dumps(snapshot())) + ')\nsys.exit(1)', 'map_reader_failed'),
        ]
        for body, expected in cases:
            self.script.write_text(body + '\n')
            with patch.object(maps, 'MAX_OUTPUT_BYTES', 1024 if expected == 'map_reader_output_too_large' else 65536):
                metadata, images = await maps.PhoneNavigationMapReader().read()
            self.assertEqual(metadata['error'], expected)
            self.assertEqual(images, [])

    async def test_timeout_and_cancellation_reap_the_reader_process(self):
        marker = self.directory / 'pid'
        self.script.write_text('import os,time\nfrom pathlib import Path\n'
                               'Path(' + repr(str(marker)) + ').write_text(str(os.getpid()))\n'
                               'time.sleep(30)\n')
        with patch.object(maps, 'PROCESS_TIMEOUT_SECONDS', .25):
            metadata, images = await maps.PhoneNavigationMapReader().read()
        self.assertEqual(metadata['error'], 'map_reader_timeout')
        self.assertEqual(images, [])
        with self.assertRaises(ProcessLookupError):
            os.kill(int(marker.read_text()), 0)
        marker.unlink()
        reading = asyncio.create_task(maps.PhoneNavigationMapReader().read())
        for _ in range(100):
            if marker.exists():
                break
            await asyncio.sleep(.01)
        self.assertTrue(marker.exists())
        reading.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await reading
        with self.assertRaises(ProcessLookupError):
            os.kill(int(marker.read_text()), 0)


if __name__ == '__main__':
    unittest.main()
