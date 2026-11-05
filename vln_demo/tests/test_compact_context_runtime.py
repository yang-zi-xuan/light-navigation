"""Actual SDK input projection with fake tools; no provider, ROS or hardware."""
import copy
import json
import math
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import test_autonomous_runtime as support
from agent_harness.memory_store import MemoryStore
from agent_harness.prompt_library import ManualContext

if support.autonomous is not None:
    from agent_harness import image_context
    from test_image_context_runtime import DynamicImageModel, image_bytes
    from test_phone_prefetch_navigation import picture


def text_blocks(value):
    if isinstance(value, list):
        for child in value:
            yield from text_blocks(child)
    elif isinstance(value, dict):
        if value.get('type') in {'text', 'input_text'} and isinstance(value.get('text'), str):
            yield value['text']
        else:
            for child in value.values():
                if isinstance(child, (dict, list)):
                    yield from text_blocks(child)


def visible_image_metadata(inputs):
    result = []
    for text in text_blocks(inputs):
        start = text.find('{')
        if start < 0:
            continue
        try:
            value = json.loads(text[start:])
        except ValueError:
            continue
        if isinstance(value, dict) and {'image_id', 'origin', 'metadata'} <= set(value):
            result.append(value)
    return result


def business_outputs(request, name):
    call_ids = {item['call_id'] for item in request['input'] if isinstance(item, dict)
                and item.get('type') == 'function_call' and item.get('name') == name}
    values = []
    for item in request['input']:
        if not isinstance(item, dict) or item.get('type') != 'function_call_output' or item.get('call_id') not in call_ids:
            continue
        blocks = item['output']
        blocks = [{'type':'input_text', 'text':blocks}] if isinstance(blocks, str) else blocks
        for text in text_blocks(blocks):
            try:
                value = json.loads(text)
            except ValueError:
                continue
            if isinstance(value, dict) and 'ok' in value:
                values.append(value)
    return values


def tool_schema(tool):
    schema = getattr(tool, 'input_schema', None)
    return schema if schema is not None else tool.inputSchema


@unittest.skipIf(support.autonomous is None, 'Agents SDK/MCP dependencies unavailable')
class CompactContextRuntimeTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.store = MemoryStore(Path(temporary.name)/'memory', 'compact_context_runtime')
        self.addCleanup(self.store.close)
        self.manuals = ManualContext()
        self.state = support.autonomous.RoundContext(
            1, '观察前方', self.store, '当前任务', math.inf, manuals=self.manuals)
        self.server = support.LocalGuardedServer()
        self.server.catalogue.extend([
            support.Tool(name='observe_lidar', description='Offline map observation', inputSchema={
                'type':'object', 'properties':{'include_image':{'type':'boolean'}, 'view':{'type':'string'}},
                'additionalProperties':False}),
            support.Tool(name='set_pocket3_control', description='Offline one-parameter control', inputSchema={
                'type':'object', 'properties':{'control':{'type':'string'}, 'value':{'type':'number'}},
                'required':['control','value'], 'additionalProperties':False}),
        ])
        self.server.bind(self.state)
        blocker = patch.object(support.autonomous, 'bridge_request', side_effect=AssertionError('real bridge forbidden'))
        blocker.start()
        self.addCleanup(blocker.stop)

    async def run_sdk(self, script):
        model = DynamicImageModel(script)
        agent = support.Agent(name='Offline compact context', model=model,
            instructions=self.manuals.library.base_instructions('direct'),
            model_settings=support.ModelSettings(parallel_tool_calls=True), mcp_servers=[self.server],
            tool_use_behavior=support.autonomous.terminal_output)
        await support.Runner.run(agent, '观察前方', context=self.state,
            hooks=support.autonomous.NavigationHooks(), max_turns=10,
            run_config=support.RunConfig(tracing_disabled=True,
                                         call_model_input_filter=image_context.filter_model_input))
        return model

    async def test_structured_image_protocol_is_present_only_with_visible_images(self):
        self.assertEqual(set(image_context.IMAGE_CONTEXT_SCHEMA['properties']),
                         {'summaries', 'reuse_image_ids'})
        base = self.manuals.library.base_instructions('direct')
        for field in ('image_context', 'summaries', 'reuse_image_ids'):
            self.assertNotIn(field, base)
        original = {tool.name:copy.deepcopy(tool_schema(tool)) for tool in self.server.catalogue}
        tools = await self.server.list_tools()
        for tool in tools:
            self.assertNotIn('image_context', tool_schema(tool).get('properties', {}))
        self.state.image_next_reuse_ids = ['schema_only_visible_image']
        tools = await self.server.list_tools()
        for tool in tools:
            schema = tool_schema(tool)
            self.assertEqual(schema['properties']['image_context'], image_context.IMAGE_CONTEXT_SCHEMA)
            self.assertNotIn('image_context', schema.get('required', []))
        self.assertEqual({tool.name:tool_schema(tool) for tool in self.server.catalogue}, original)

    async def test_single_map_image_keeps_one_metadata_manifest_and_original_bytes(self):
        image = picture('orange')
        transform = {'xmin':-4.0, 'xmax':6.0, 'ymin':-3.0, 'ymax':5.0,
            'pixels_per_metre':54.0, 'plot_rect':[60,65,920,605], 'x_right':True, 'y_up':True,
            'width':960, 'height':720, 'source_grid_width':115}
        raw = {'ok':True, 'fresh':True, 'ready':True, 'frame_id':'map', 'units':'m',
            'stamp_ns':123456, 'observation_stamp_ns':123456, 'pose_stamp_ns':123457,
            'pose':{'x':1.1,'y':2.7,'yaw':2.4}, 'map_session_id':'internal-map',
            'control_epoch':44, 'snapshot_id':'internal-map:12', 'view':'overview',
            'views':{'overview':transform, 'local':dict(transform, xmin=-1.0)},
            'health':{'map':True,'lio':True}}
        self.server.responses['observe_lidar'] = support.native_result(raw, image=image)

        def script(number, request):
            if number == 1:
                self.assertFalse(image_bytes(request['input']))
                self.assertNotIn('image_context={', request['system_prompt'])
                return [support.function_call('observe_lidar', {'include_image':True,'view':'overview'}, 1)]
            self.assertEqual(number, 2)
            self.assertIn('image_context={summaries:', request['system_prompt'])
            visible = self.state.image_requests[-1]['images']
            image_id = visible[0]['image_id']
            return [support.function_call('answer_user', {'answer':'图像已收到', 'image_context':{
                'summaries':[{'image_id':image_id,'label':'地图','summary':'仅作输入投影测试'}],
                'reuse_image_ids':[]}}, 2)]

        # A note cached by an earlier operation must not even be enumerated or
        # formatted while this request uses only the map observation.
        self.manuals.manual_for_result('set_lidar_goal')
        with patch.object(self.manuals, 'render', side_effect=AssertionError('cached topic render forbidden')) as render:
            model = await self.run_sdk(script)
        render.assert_not_called()
        self.assertEqual(len(model.requests), 2)
        second = model.requests[1]
        self.assertEqual(image_bytes(second['input']), [image])
        manifests = visible_image_metadata(second['input'])
        self.assertEqual(len(manifests), 1)
        self.assertEqual(manifests[0]['metadata']['view'], 'overview')
        self.assertEqual(manifests[0]['metadata']['frame_id'], 'map')
        self.assertEqual(set(manifests[0]['metadata']['views']), {'overview'})
        self.assertNotIn('sha256', manifests[0]['metadata'])
        self.assertNotIn('task_id', manifests[0]['metadata'])
        # The tool-history manifest is represented by IDs, rather than a
        # second copy of the actual image's full identity/provenance metadata.
        self.assertFalse(any('image_manifest' in text for text in text_blocks(second['input'])))
        image_id = manifests[0]['image_id']
        self.assertEqual(self.store.get_image(image_id)[1], image)
        record = self.store.list_records(kind='tool_result',source='observe_lidar')['records'][0]
        saved = self.store.get_record(record['record_id'])['content']
        saved_payload = json.loads(saved['content'][0]['text'])
        self.assertEqual(saved_payload, raw)
        called = self.manuals.library.tool_snapshot('observe_lidar').text.strip()
        uncalled = self.manuals.library.tool_snapshot('set_lidar_goal').text.strip()
        self.assertIn(called, second['system_prompt'])
        self.assertNotIn(uncalled, second['system_prompt'])
        self.assertEqual(self.state.request_manual_versions.keys(), {'tool:observe_lidar'})
        self.assertEqual(model.requests[0]['tools'], second['tools'])

    async def test_unknown_camera_control_outcome_keeps_uncertainty_and_error(self):
        raw = {'ok':False,'outcome':'unknown','may_have_applied':True,
            'command_outcome_unknown':True,'physical_arrival_confirmed':False,
            'feedback_valid':False,'error':'control timeout','current_value':None,
            'control':'pan_deg','requested_value':15.0}
        self.server.responses['set_pocket3_control'] = support.native_result(raw)

        def script(number, request):
            if number == 1:
                return [support.function_call('set_pocket3_control', {'control':'pan_deg','value':15.0}, 1)]
            self.assertEqual(number, 2)
            return [support.function_call('answer_user', {'answer':'控制结果未知，需要核实'}, 2)]

        model = await self.run_sdk(script)
        outputs = business_outputs(model.requests[1], 'set_pocket3_control')
        self.assertEqual(outputs, [raw])
        called = self.manuals.library.tool_snapshot('set_pocket3_control').text.strip()
        uncalled = self.manuals.library.tool_snapshot('observe_pocket3_at').text.strip()
        self.assertIn(called, model.requests[1]['system_prompt'])
        self.assertNotIn(uncalled, model.requests[1]['system_prompt'])
        self.assertEqual(len(model.requests), 2)
        self.assertEqual([name for name,_ in self.server.backend_calls], ['set_pocket3_control','answer_user'])


if __name__ == '__main__':
    unittest.main()
