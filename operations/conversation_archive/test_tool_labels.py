"""Only synthetic public calls; source text is inspected and never executed."""
import unittest

from tool_labels import call_text, describe_call


class ToolLabelTests(unittest.TestCase):
    def test_observation_wrapper_explains_actual_sources_and_keeps_tool_name(self):
        source = '''const r=await tools.mcp__longan_robot__robot_observe({
            sources:["pocket3_hd","camera_state","map_fused"],include_state:true});
            for(const block of r.content) { if(block.type === "image") image(block); }'''
        tool = describe_call('functions.exec', script=source)
        call = tool['calls'][0]
        self.assertEqual(call['name'], 'mcp__longan_robot__robot_observe')
        self.assertEqual(call['label'], '观察周围环境')
        text = call_text(tool)
        for expected in ('Pocket 3 高清画面', '云台状态', '融合雷达地图', '机器人位姿',
                         '脚本中识别到的工具', 'mcp__longan_robot__robot_observe'):
            self.assertIn(expected, text)
        self.assertNotIn('const r', text)
        self.assertNotIn('\\_', text)
        self.assertNotIn('调用入口', text)
        self.assertTrue(text.startswith('**观察周围环境**'))

    def test_comments_strings_templates_and_regex_cannot_invent_calls(self):
        source = r'''// tools.comment_fake({});
        /* tools.block_fake({}); */
        const s = "tools.string_fake({})";
        const escaped = 'test\' tools.escaped_fake({})';
        const template = `tools.template_fake({}) ${`tools.nested_fake({})`}`;
        const regex = /tools.regex_fake\(\{\}\)/;
        await tools.robot_status({detail:true});'''
        tool = describe_call('exec', script=source)
        self.assertEqual([call['name'] for call in tool['calls']], ['robot_status'])
        self.assertIn('传感器健康状态', call_text(tool))

    def test_astra_service_names_preserve_tool_name_and_readable_observation(self):
        name = 'mcp__astra-navigation__navigation_observe'
        arguments = {'sources': ['phone'], 'include_state': True}
        direct = describe_call(name, arguments)
        source = f'await tools["{name}"]({{sources:["phone"],include_state:true}});'
        wrapped = describe_call('exec', script=source)
        self.assertEqual(direct['calls'], wrapped['calls'])
        self.assertEqual(wrapped['calls'][0]['name'], name)
        self.assertIn('手机画面', call_text(wrapped))
        self.assertIn('同时读取导航状态', call_text(wrapped))

    def test_dynamic_calls_are_explicitly_unknown_not_guessed(self):
        source = '''const name = "robot_stop"; await tools[name]({reason:"dynamic"});'''
        tool = describe_call('exec', script=source)
        self.assertEqual(tool['calls'], [])
        self.assertIn('未能静态识别', call_text(tool))
        self.assertNotIn('robot_stop', call_text(tool))

    def test_conditionals_and_multiple_calls_are_only_static_descriptions(self):
        source = '''if (false) await tools.robot_stop({reason:"test"});
                    await tools.robot_status({}); await tools.robot_status({});'''
        tool = describe_call('exec', script=source)
        self.assertEqual([call['name'] for call in tool['calls']], ['robot_stop', 'robot_status', 'robot_status'])
        text = call_text(tool)
        self.assertIn('脚本中识别到', text)
        self.assertNotIn('实际执行', text)

    def test_direct_json_arguments_show_only_allowlisted_details_and_reason(self):
        tool = describe_call('mcp__longan_robot__robot_goal', arguments='''{
            "x":45.3,"y":-0.7,"yaw_deg":-90,"reason":"走到 110 门前",
            "observation_token":"SECRET_TOKEN","api_key":"SECRET_KEY"}''')
        text = call_text(tool)
        for expected in ('设置导航目标', 'x=45.3 米', 'y=-0.7 米', '-90°', '走到 110 门前'):
            self.assertIn(expected, text)
        self.assertNotIn('SECRET', repr(tool))

    def test_shell_commands_and_arbitrary_file_contents_are_not_archived(self):
        source = '''await tools.exec_command({cmd:"echo SECRET_COMMAND",api_key:"SECRET_KEY"});
                    await tools.apply_patch("SECRET_PATCH");'''
        tool = describe_call('exec', script=source)
        self.assertEqual([call['label'] for call in tool['calls']], ['运行终端命令', '修改文件'])
        self.assertNotIn('SECRET', repr(tool))
        direct = describe_call('Read', {'path': '/SECRET_PATH', 'content': 'SECRET_CONTENT'})
        self.assertNotIn('SECRET', repr(direct))

    def test_dynamic_and_overridden_parameters_are_not_presented_as_literals(self):
        source = '''await tools.robot_goal({x:1+variable,y:2,reason:"kept"});
                    await tools.robot_goal({x:1,y:2,...unknown});
                    await tools.robot_goal({x:1,y:2,x:variable});'''
        tool = describe_call('exec', script=source)
        self.assertEqual([call['details'] for call in tool['calls']], [[], [], []])
        self.assertEqual(tool['calls'][0]['reason'], 'kept')

    def test_movement_camera_control_and_wait_have_readable_units(self):
        source = '''await tools.robot_move({segments:[{forward_m:2,turn_deg:-90},{left_m:-0.3}]});
                    await tools.robot_camera({pan_deg:-20,tilt_deg:10,resolution:"hd"});
                    await tools.set_pocket3_control({control:"zoom_ratio",value:2});
                    await tools.clock__sleep({duration_ms:2500});'''
        text = call_text(describe_call('exec', script=source))
        for expected in ('前进 2米', '右转 90°', '右移 0.3米', '水平角：-20°',
                         '俯仰角：10°', '高清画面', '变焦：2倍', '2.5 秒'):
            self.assertIn(expected, text)

    def test_arm_tools_are_described_in_body_frame_terms(self):
        source = '''await tools.robot_arm_move({side:"left",x:0.3,y:0.2,z:0.1,reason:"reach the button",speed_m_s:0.1});
                    await tools.robot_arm_move({side:"right",x:0,y:-0.05,z:0.02,relative:true});
                    await tools.robot_arm_release({reason:"done"});'''
        tool = describe_call('exec', script=source)
        self.assertEqual([call['label'] for call in tool['calls']], ['移动手臂', '移动手臂', '结束手臂控制'])
        text = call_text(tool)
        for expected in ('左手移到机身坐标：x=0.3 米，y=0.2 米，z=0.1 米', '手的速度：0.1 米/秒',
                         '右手相对当前位置：向右 0.05 米，向上 0.02 米', 'reach the button'):
            self.assertIn(expected, text)
        # Malformed arguments render without details rather than guessing.
        for arguments in ({'side': 'both', 'x': 1, 'y': 2, 'z': 3}, {'side': 'left', 'x': 'a', 'y': 2, 'z': 3},
                          {'side': 'left', 'x': 1}):
            self.assertEqual(describe_call('robot_arm_move', arguments=arguments)['calls'][0]['details'], [])
        rotation = describe_call('robot_arm_move', arguments={
            'side': 'left', 'relative': True, 'x': 0, 'y': 0, 'z': 0,
            'roll_deg': 0, 'pitch_deg': -8, 'yaw_deg': 15})
        self.assertIn('绕机身轴相对旋转 横滚 0°，俯仰 -8°，偏航 15°', call_text(rotation))

    def test_unknown_tool_and_bad_arguments_do_not_break_rendering(self):
        tool = describe_call('custom_unknown', arguments='not JSON')
        self.assertEqual(tool['calls'][0]['label'], '调用工具')
        self.assertIn('custom_unknown', call_text(tool))
        for source in ('await tools.robot_goal({x:NaN,y:2});', 'await tools.robot_goal({',
                       'await tools.robot_goal({x:1e999,y:2});'):
            self.assertEqual(describe_call('exec', script=source)['calls'][0]['details'], [])


if __name__ == '__main__':
    unittest.main()
