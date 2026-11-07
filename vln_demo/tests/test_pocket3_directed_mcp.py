import asyncio
import base64
import json
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock, patch

from agent_harness import mcp_server
from agent_harness.pocket3_observation import Pocket3Observer


class Pocket3DirectedMcpTests(unittest.IsolatedAsyncioTestCase):
    async def test_all_pocket_observation_tools_remain_available_with_legacy_session_flag(self):
        with patch.dict('os.environ', {'VLN_POCKET3_DIRECTED_ONLY': '1'}):
            names = {tool.name for tool in (await mcp_server.list_tools(None, None)).tools}
            self.assertTrue({'observe_pocket3_at', 'observe_pocket3_image',
                             'observe_pocket3_image_hd', 'observe_pocket3_state',
                             'set_pocket3_control'} <= names)
            with patch.object(mcp_server, '_bridge_request', return_value={
                    'ok': True, 'jpeg_base64': 'anBlZw=='}) as request:
                result = await mcp_server.call_tool(None, SimpleNamespace(name='observe_pocket3_image', arguments={}))
            request.assert_called_once_with('pocket3_image', timeout_ms=1500)
            self.assertFalse(result.model_dump(by_alias=True)["isError"])
            self.assertEqual([part.type for part in result.content], ['text', 'image'])

    async def test_direction_and_resolution_are_required_in_one_tool(self):
        tools = (await mcp_server.list_tools(None, None)).tools
        tool = next(t for t in tools if t.name == 'observe_pocket3_at')
        schema = tool.model_dump(by_alias=True)['inputSchema']
        self.assertEqual(set(schema['required']), {'pan_deg', 'tilt_deg', 'resolution'})
        self.assertEqual(schema['properties']['resolution']['enum'], ['low', 'hd', 'both'])
        self.assertFalse(schema['additionalProperties'])

    async def test_selected_images_and_positions_are_returned_in_a_declared_order(self):
        observer = Pocket3Observer()
        args = {'pan_deg': 25, 'tilt_deg': -10, 'resolution': 'both'}
        observer.observe = AsyncMock(return_value=({'ok': True, 'sensor': 'pocket3_observation',
            'requested_position': {'pan_deg': 25, 'tilt_deg': -10},
            'reported_position': {'pan_deg': 25, 'tilt_deg': -10},
            'images': {'low': {'width': 640}, 'hd': {'width': 1280}}},
            {'hd': {'jpeg_base64': base64.b64encode(b'hd').decode()},
             'low': {'jpeg_base64': base64.b64encode(b'low').decode()}}))
        with patch.object(mcp_server, 'pocket3_observer', observer):
            result = await mcp_server.call_tool(None, SimpleNamespace(name='observe_pocket3_at', arguments=args))
        meta = json.loads(result.content[0].text)
        self.assertEqual(meta['image_stream_order'], ['low', 'hd'])
        self.assertEqual(meta['requested_position'], meta['reported_position'])
        self.assertNotIn('jpeg_base64', result.content[0].text)
        self.assertEqual([base64.b64decode(p.data) for p in result.content[1:]], [b'low', b'hd'])
        self.assertFalse(result.model_dump(by_alias=True)['isError'])
        observer.observe.assert_awaited_once()
        self.assertEqual(observer.observe.call_args.args[0], args)

    async def test_directed_failure_remains_visible_without_an_image(self):
        observer = Pocket3Observer()
        observer.observe = AsyncMock(return_value=({'ok': False, 'error': 'No post-aim frame',
            'requested_position': {'pan_deg': 12, 'tilt_deg': 0}}, {}))
        with patch.object(mcp_server, 'pocket3_observer', observer):
            result = await mcp_server.call_tool(None, SimpleNamespace(name='observe_pocket3_at',
                arguments={'pan_deg': 12, 'tilt_deg': 0, 'resolution': 'hd'}))
        self.assertTrue(result.model_dump(by_alias=True)['isError'])
        self.assertEqual([p.type for p in result.content], ['text'])
        self.assertEqual(json.loads(result.content[0].text)['requested_position']['pan_deg'], 12)

    async def test_configured_angle_tolerance_is_forwarded_to_the_observer(self):
        observer = SimpleNamespace(observe=AsyncMock(return_value=({'ok': True, 'images': {}}, {})))
        cfg = SimpleNamespace(pocket3_control_timeout_ms=1500, pocket3_angle_tolerance_deg=2.5)
        arguments = {'pan_deg': 25, 'tilt_deg': -10, 'resolution': 'low'}
        with patch.object(mcp_server, 'pocket3_observer', observer), patch.object(mcp_server, 'cfg', cfg):
            result = await mcp_server.call_tool(None, SimpleNamespace(name='observe_pocket3_at', arguments=arguments))
        self.assertFalse(result.model_dump(by_alias=True)['isError'])
        observer.observe.assert_awaited_once()
        self.assertEqual(observer.observe.call_args.kwargs['angle_tolerance_deg'], 2.5)

    async def test_invalid_tolerance_configuration_is_rejected_without_observer_or_bridge_access(self):
        for value in (0, -1, float('nan'), float('inf'), True, False, '5', None):
            with self.subTest(value=value):
                observer = SimpleNamespace(observe=AsyncMock())
                cfg = SimpleNamespace(pocket3_control_timeout_ms=1500, pocket3_angle_tolerance_deg=value)
                with patch.object(mcp_server, 'pocket3_observer', observer), \
                     patch.object(mcp_server, 'cfg', cfg), \
                     patch.object(mcp_server, '_pocket3_request') as request:
                    result = await mcp_server.call_tool(None, SimpleNamespace(name='observe_pocket3_at',
                        arguments={'pan_deg': 12, 'tilt_deg': 0, 'resolution': 'low'}))
                self.assertTrue(result.model_dump(by_alias=True)['isError'])
                self.assertFalse(json.loads(result.content[0].text)['ok'])
                observer.observe.assert_not_awaited()
                request.assert_not_called()

    async def test_manual_control_cannot_interleave_with_a_directed_observation(self):
        observer = Pocket3Observer()
        await observer.lock.acquire()
        with patch.object(mcp_server, 'pocket3_observer', observer), \
             patch.object(mcp_server, '_bridge_request', return_value={'ok': True}) as request:
            task = asyncio.create_task(mcp_server.call_tool(None, SimpleNamespace(name='set_pocket3_control',
                arguments={'control': 'pan_deg', 'value': 10})))
            try:
                await asyncio.sleep(0)
                request.assert_not_called()
            finally:
                observer.lock.release()
            await task
            request.assert_called_once()
