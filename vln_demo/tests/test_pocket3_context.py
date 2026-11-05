import asyncio
import json
import unittest
from types import SimpleNamespace
from agent_harness.pocket3_context import pocket3_initial_context, STATE_MARKER


class Pocket3ContextTests(unittest.IsolatedAsyncioTestCase):
    async def test_initial_input_reads_only_state_and_preserves_position_and_live_ranges(self):
        calls = []

        class Server:
            async def call_tool(self, name, arguments):
                calls.append((name, arguments))
                return SimpleNamespace(content=[SimpleNamespace(text=json.dumps({
                    'ok': True, 'fresh': True, 'stamp_ns': 123, 'roll_deg': 2,
                    'controls': {'pan_deg': {'value': 10, 'minimum': -90, 'maximum': 90,
                                             'step': 1, 'unit': 'deg', 'writable': True}},
                    'jpeg_base64': 'do-not-put-images-in-initial-input'}))])

        text = await pocket3_initial_context(Server())
        self.assertEqual(calls, [('observe_pocket3_state', {})])
        self.assertTrue(text.startswith(STATE_MARKER + '\n'))
        state = json.loads(text.splitlines()[1])
        self.assertEqual(state['controls']['pan_deg']['value'], 10)
        self.assertEqual(state['controls']['pan_deg']['minimum'], -90)
        self.assertEqual(state['stamp_ns'], 123)
        self.assertNotIn('jpeg_base64', text)
        self.assertGreater(state['prefetched_at_monotonic_ns'], 0)

    async def test_unavailable_or_invalid_state_is_explicit_without_blocking_other_cameras(self):
        for response in [RuntimeError('disconnected'), SimpleNamespace(content=[]),
                         SimpleNamespace(content=[SimpleNamespace(text='not json')])]:
            with self.subTest(response=response):
                class Server:
                    async def call_tool(self, name, arguments):
                        if isinstance(response, Exception):
                            raise response
                        return response
                state = json.loads((await pocket3_initial_context(Server())).splitlines()[1])
                self.assertFalse(state['ok'])
                self.assertIn('error', state)

    async def test_cancellation_is_not_hidden_as_an_unavailable_camera(self):
        class Server:
            async def call_tool(self, name, arguments):
                raise asyncio.CancelledError()
        with self.assertRaises(asyncio.CancelledError):
            await pocket3_initial_context(Server())
