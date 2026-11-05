"""Actual SDK tool serialization; no provider, ROS transport or hardware."""
import copy
import math
from pathlib import Path
import tempfile
import unittest

import test_autonomous_runtime as support
from agent_harness.memory_store import MemoryStore

if support.autonomous is not None:
    from agents import Agent, RunContextWrapper
    from agents.mcp.util import MCPUtil
    from agents.models.openai_responses import Converter
    from agent_harness.prompt_library import ManualContext


@unittest.skipIf(support.autonomous is None, 'Agents SDK/MCP dependencies unavailable')
class MinimalToolTableTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.store = MemoryStore(Path(temp.name) / 'memory', 'minimal_tool_table')
        self.addCleanup(self.store.close)
        self.state = support.autonomous.RoundContext(
            1, '查看前方', self.store, '当前任务', math.inf, manuals=ManualContext())
        self.server = support.LocalGuardedServer()
        self.server.bind(self.state)
        self.pocket_schema = {'type':'object', 'properties': {
            'pan_deg': {'type':'number', 'minimum':-35, 'maximum':215, 'default':0,
                        'description':'device absolute pan degrees'},
            'tilt_deg': {'type':'number', 'minimum':-45, 'maximum':90,
                         'description':'device absolute tilt degrees'},
            'resolution': {'type':'string', 'enum':['low','hd','both'], 'default':'hd',
                           'description':'low=640×360普通图，hd=1280×720高清图，both=同方向两张；两路均为1Hz。'},
            'exposure_hint': {'type':'string', 'description':'独有业务说明必须保留'}},
            'required':['pan_deg','tilt_deg','resolution'], 'additionalProperties':False}
        self.server.catalogue.append(support.Tool(name='observe_pocket3_at',
            title='backend-only title', description='backend original description',
            inputSchema=copy.deepcopy(self.pocket_schema),
            outputSchema={'type':'object','properties':{'backend_output':{'type':'string'}}},
            _meta={'backend_metadata':'must not become model tool fields'}))
        self.original = [tool.model_dump(by_alias=True) for tool in self.server.catalogue]

    async def wire(self):
        functions = await MCPUtil.get_function_tools(
            self.server, False, RunContextWrapper(self.state), Agent(name='Offline tool schema'))
        self.assertTrue(all(not tool.strict_json_schema for tool in functions))
        return Converter.convert_tools(functions, []).tools

    async def test_real_model_wire_contains_only_function_contract_fields(self):
        tools = await self.wire()
        self.assertTrue(tools)
        for tool in tools:
            self.assertEqual(set(tool), {'type','name','description','parameters','strict'})
            self.assertEqual(tool['type'], 'function')
            self.assertIs(tool['strict'], False)
            self.assertTrue(tool['name'])
            self.assertTrue(tool['description'])
        # The trace table is minimal too, while backend metadata is untouched.
        for tool in self.state.tool_schemas.values():
            self.assertEqual(set(tool), {'name','description','inputSchema'})
        self.assertEqual([tool.model_dump(by_alias=True) for tool in self.server.catalogue], self.original)

    async def test_empty_image_request_has_no_shared_image_parameter(self):
        for tool in await self.wire():
            self.assertNotIn('image_context', tool['parameters'].get('properties', {}))
            self.assertNotIn('image_context', tool['parameters'].get('required', []))
        # Knowing a past image does not mean its pixels are selected now.
        self.state.image_seen_ids = ['archived_image']
        self.state.image_visible_ids = ['previous_request_image']
        for tool in await self.wire():
            self.assertNotIn('image_context', tool['parameters'].get('properties', {}))

    async def test_pending_and_explicit_reused_images_enable_optional_metadata_only_then(self):
        for pending, reused in (([{'image_id':'new_image'}], []), ([], ['old_image'])):
            self.state.image_pending = pending
            self.state.image_next_reuse_ids = reused
            for tool in await self.wire():
                image = tool['parameters']['properties']['image_context']
                self.assertEqual(image['type'], 'object')
                self.assertEqual(set(image['required']), {'summaries', 'reuse_image_ids'})
                self.assertFalse(image['additionalProperties'])
                summary = image['properties']['summaries']
                self.assertEqual(summary['type'], 'array')
                self.assertEqual(set(summary['items']['required']), {'image_id', 'label', 'summary'})
                self.assertFalse(summary['items']['additionalProperties'])
                for name in ('image_id', 'label', 'summary'):
                    self.assertEqual(summary['items']['properties'][name]['type'], 'string')
                reuse = image['properties']['reuse_image_ids']
                self.assertEqual(reuse['type'], 'array')
                self.assertEqual(reuse['items']['type'], 'string')
                self.assertNotIn('image_context', tool['parameters'].get('required', []))
        self.state.image_pending = []
        self.state.image_next_reuse_ids = []
        for tool in await self.wire():
            self.assertNotIn('image_context', tool['parameters'].get('properties', {}))
        self.assertEqual([tool.model_dump(by_alias=True) for tool in self.server.catalogue], self.original)

    async def test_pocket_brief_carries_resolution_meaning_and_schema_keeps_business_constraints(self):
        tool = next(tool for tool in await self.wire() if tool['name'] == 'observe_pocket3_at')
        for meaning in ('low', '640×360', 'hd', '1280×720', 'both', '1Hz'):
            self.assertIn(meaning, tool['description'])
        expected = copy.deepcopy(self.pocket_schema)
        for name in ('pan_deg', 'tilt_deg', 'resolution'):
            expected['properties'][name].pop('description')
        self.assertEqual(tool['parameters'], expected)
        self.assertEqual(tool['parameters']['properties']['exposure_hint']['description'], '独有业务说明必须保留')
        self.assertEqual([tool.model_dump(by_alias=True) for tool in self.server.catalogue], self.original)

    def test_shared_base_prompt_omits_image_protocol_until_an_image_is_selected(self):
        base = self.state.manuals.library.base_instructions('lidar')
        self.assertNotIn('image_context={', base)
        self.assertNotIn('reuse_image_ids', base)

    async def test_new_resolution_restrictions_are_not_silently_removed(self):
        schema = getattr(self.server.catalogue[-1], 'input_schema', None)
        if schema is None:
            schema = self.server.catalogue[-1].inputSchema
        schema['properties']['resolution']['description'] = '新增限制：hd仅允许特定曝光模式'
        tool = next(t for t in await self.wire() if t['name'] == 'observe_pocket3_at')
        self.assertEqual(tool['parameters']['properties']['resolution']['description'],
                         '新增限制：hd仅允许特定曝光模式')


if __name__ == '__main__':
    unittest.main()
