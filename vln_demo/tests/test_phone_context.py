"""Phone prefetch and historical-input parsing without ROS, MCP or API calls."""
import asyncio
import base64
import io
import json
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from PIL import Image

from agent_harness.phone_context import (
    PHONE_MARKER, PHONE_END_MARKER, prefetch_phone_context, prefetched_phone_from_input,
)


def png(color=(10, 150, 40)):
    buffer = io.BytesIO()
    Image.new('RGB', (64, 36), color).save(buffer, format='PNG')
    return base64.b64encode(buffer.getvalue()).decode('ascii')


def response(color=(10, 150, 40), **changes):
    metadata = {'ok': True, 'sensor': 'phone_image', 'topic': '/sensors/phone/image_raw',
                'stamp_ns': time.time_ns(), 'receive_time_ns': time.monotonic_ns(),
                'age_ms': 1.0, 'freshness_limit_ms': 2500.0, 'width': 640, 'height': 360,
                'jpeg_width': 64, 'jpeg_height': 36, 'encoding': 'bgr8', **changes}
    return SimpleNamespace(isError=False, content=[
        SimpleNamespace(type='text', text=json.dumps(metadata)),
        SimpleNamespace(type='image', data=png(color), mimeType='image/png')])


class Server:
    def __init__(self, *results):
        self.results = list(results)
        self.calls = []

    async def call_tool(self, name, arguments):
        self.calls.append((name, arguments))
        result = self.results.pop(0)
        if isinstance(result, BaseException):
            raise result
        return result


class PhoneContextTests(unittest.IsolatedAsyncioTestCase):
    async def test_native_image_and_existing_freshness_become_first_request_input(self):
        source = response()
        server = Server(source)
        observation = await prefetch_phone_context(server, cycle=1)
        self.assertEqual(server.calls, [('observe_phone_image', {})])
        self.assertTrue(observation.metadata['ok'])
        self.assertTrue(observation.metadata['fresh'])  # ordinary MCP does not supply this key
        self.assertEqual(observation.metadata['cycle'], 1)
        self.assertEqual(observation.metadata['source'], 'observe_phone_image')
        self.assertEqual(observation.metadata['acquisition'], 'program_prefetch')
        self.assertEqual(observation.metadata['decoded_width'], 64)
        self.assertEqual(observation.metadata['freshness_limit_ms'], 2500.0)
        self.assertLessEqual(observation.metadata['requested_at_unix_ns'], observation.metadata['received_at_unix_ns'])
        self.assertGreaterEqual(observation.metadata['prefetch_seconds'], 0)
        message = observation.message('走到门口')
        self.assertEqual(message['role'], 'user')
        self.assertEqual(message['content'][0], {'type': 'input_text', 'text': '走到门口'})
        self.assertTrue(message['content'][1]['text'].startswith(PHONE_MARKER + '\n'))
        self.assertEqual(message['content'][2]['type'], 'input_image')
        self.assertEqual(message['content'][2]['detail'], 'auto')
        self.assertEqual(prefetched_phone_from_input([message]), (observation.metadata, observation.image_url))
        self.assertNotIn(source.content[1].data, json.dumps(observation.metadata))

    async def test_each_cycle_fetches_another_image_and_never_caches_a_previous_success(self):
        server = Server(response(), response((20, 50, 200)), response(ok=False, error='No color frame received'))
        first = await prefetch_phone_context(server, 1)
        second = await prefetch_phone_context(server, 2)
        third = await prefetch_phone_context(server, 3)
        self.assertNotEqual(first.image_url, second.image_url)
        self.assertEqual(len(server.calls), 3)
        self.assertFalse(third.metadata['ok'])
        self.assertIsNone(third.image_url)
        self.assertEqual(len(third.message('继续')['content']), 2)

    async def test_error_and_stale_flags_or_invalid_timestamps_never_attach_images(self):
        for changes in [{'ok': False}, {'fresh': False}, {'timestamp_valid': False},
                        {'age_ms': 2501}, {'freshness_limit_ms': 0}, {'stamp_ns': 0},
                        {'receive_time_ns': time.monotonic_ns() - 10_000_000_000}]:
            with self.subTest(changes=changes):
                observation = await prefetch_phone_context(Server(response(**changes)), 1)
                self.assertFalse(observation.metadata['ok'])
                self.assertIsNone(observation.image_url)

    async def test_native_mcp_is_error_flag_overrides_ok_metadata(self):
        result = response()
        result.isError = True
        observation = await prefetch_phone_context(Server(result), 1)
        self.assertFalse(observation.metadata['ok'])
        self.assertIsNone(observation.image_url)

    async def test_missing_image_cannot_be_a_success(self):
        result = response()
        result.content.pop()
        observation = await prefetch_phone_context(Server(result), 1)
        self.assertFalse(observation.metadata['ok'])
        self.assertIn('image', observation.metadata['error'])
        self.assertIsNone(observation.image_url)

    async def test_bad_base64_invalid_image_and_mime_mismatch_are_not_forwarded_or_logged(self):
        for data, mime in [('bad!base64', 'image/png'), (base64.b64encode(b'not-image').decode(), 'image/png'),
                           (png(), 'image/jpeg'), (png(), 'image/svg+xml')]:
            with self.subTest(mime=mime, data_length=len(data)):
                result = response()
                result.content[1].data, result.content[1].mimeType = data, mime
                observation = await prefetch_phone_context(Server(result), 1)
                self.assertFalse(observation.metadata['ok'])
                self.assertIsNone(observation.image_url)
                self.assertNotIn(data, json.dumps(observation.metadata))

    async def test_receipt_freshness_does_not_silently_add_an_exposure_wall_clock_gate(self):
        observation = await prefetch_phone_context(Server(response(stamp_ns=123)), 1)
        self.assertTrue(observation.metadata['ok'])
        self.assertEqual(observation.metadata['stamp_ns'], 123)

    async def test_timeout_is_explicit_and_cancellation_still_propagates(self):
        class SlowServer:
            async def call_tool(self, name, arguments):
                await asyncio.sleep(10)

        observation = await prefetch_phone_context(SlowServer(), 1, timeout_s=0.01)
        self.assertFalse(observation.metadata['ok'])
        self.assertIn('timed out', observation.metadata['error'])
        self.assertIsNone(observation.image_url)
        self.assertIsNone(observation.metadata['received_at_unix_ns'])
        with self.assertRaises(asyncio.CancelledError):
            await prefetch_phone_context(Server(asyncio.CancelledError()), 2)

    async def test_unexpected_server_errors_do_not_expose_image_payloads(self):
        encoded = png()
        observation = await prefetch_phone_context(Server(RuntimeError('data:image/png;base64,' + encoded)), 1)
        self.assertNotIn(encoded, json.dumps(observation.metadata))
        self.assertFalse(observation.metadata['ok'])

    async def test_serialized_mcp_content_is_accepted_too(self):
        native = response()
        result = {'isError': False, 'content': [vars(block) for block in native.content]}
        observation = await prefetch_phone_context(Server(result), 1)
        self.assertTrue(observation.metadata['ok'])

    async def test_parser_uses_only_the_last_user_message_and_adjacent_current_image(self):
        first = await prefetch_phone_context(Server(response()), 1)
        failed = await prefetch_phone_context(Server(response(ok=False)), 2)
        old = first.message('第一轮')
        current = failed.message('第二轮')
        current['content'].append(old['content'][2])
        metadata, image = prefetched_phone_from_input([old, current])
        self.assertEqual(metadata['cycle'], 2)
        self.assertIsNone(image)
        self.assertFalse(metadata['image_present'])
        self.assertIsNone(prefetched_phone_from_input([old, {'role': 'user', 'content': '新一轮没有预取'}]))
        misplaced = first.message('第三轮')
        misplaced['content'].insert(2, {'type': 'input_text', 'text': '图片未紧邻状态'})
        metadata, image = prefetched_phone_from_input([misplaced])
        self.assertFalse(metadata['ok'])
        self.assertIsNone(image)

    async def test_parser_replays_the_actual_input_without_reaging_it_after_model_latency(self):
        observation = await prefetch_phone_context(Server(response()), 1)
        with patch('agent_harness.phone_context.time.monotonic_ns', return_value=10**24):
            metadata, image = prefetched_phone_from_input([observation.message('用户任务')])
        self.assertTrue(metadata['ok'])
        self.assertEqual(image, observation.image_url)

    async def test_parser_rejects_bad_marker_or_image_without_falling_back_to_history(self):
        observation = await prefetch_phone_context(Server(response()), 1)
        old = observation.message('旧轮')
        for marker in [PHONE_MARKER + '\nnot-json\n' + PHONE_END_MARKER,
                       PHONE_MARKER + '\n{}\n' + PHONE_END_MARKER,
                       PHONE_MARKER + '\n{}\nmissing-end']:
            current = {'role': 'user', 'content': [{'type': 'input_text', 'text': marker}]}
            self.assertIsNone(prefetched_phone_from_input([old, current]))
        broken = observation.message('新轮')
        broken['content'][2]['image_url'] = 'data:image/png;base64,invalid'
        metadata, image = prefetched_phone_from_input([old, broken])
        self.assertFalse(metadata['ok'])
        self.assertIsNone(image)
        self.assertNotIn('base64', metadata['error'])


if __name__ == '__main__':
    unittest.main()
