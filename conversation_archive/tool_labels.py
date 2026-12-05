"""Readable public tool descriptions; inspect literals, never execute source code."""
import ast
import html
import json
import math
import re


LABELS = {
    'navigation_observe': '观察周围环境', 'navigation_submit': '提交导航子任务',
    'navigation_query': '查询导航指令执行情况', 'navigation_status': '查看机器人状态和导航进度',
    'navigation_stop': '停止机器人运动', 'voice_listen': '听取语音', 'voice_speak': '播报语音',
    'archive_overview': '查看任务归档概况', 'archive_list': '列出归档条目',
    'archive_read': '读取归档条目', 'archive_read_image': '读取归档图片',
    'robot_observe': '观察周围环境', 'robot_status': '查看机器人状态和导航进度',
    'robot_navigate': '提交导航子任务',
    'robot_get_state': '查看机器人状态', 'robot_goal': '设置导航目标',
    'robot_move': '直接控制机器人移动', 'robot_stop': '停止机器人运动',
    'robot_query': '查询导航指令执行情况', 'robot_camera': '转动云台并拍摄画面',
    'set_pocket3_control': '调整 Pocket 3 云台或变焦',
    'robot_set_final': '设置导航终点', 'robot_append_final': '追加导航终点',
    'robot_add_waypoint': '添加导航中间点', 'robot_remove_waypoints': '移除导航中间点',
    'robot_arm_move': '移动手臂', 'robot_arm_step': '手臂控制期间调整站位',
    'robot_arm_release': '结束手臂控制',
    'set_phone_navigation_target': '设置手机导航目的地',
    'set_phone_navigation_view': '调整手机导航地图视图',
    'exec_command': '运行终端命令', 'Bash': '运行终端命令',
    'apply_patch': '修改文件', 'Edit': '修改文件', 'Write': '写入文件',
    'Read': '读取文件', 'read_file': '读取文件',
    'Grep': '搜索文件内容', 'Glob': '查找文件',
    'view_image': '查看本地图片', 'write_stdin': '读取或发送终端输入',
    'wait': '等待工具执行结果', 'sleep': '等待一段时间',
    'curr_time': '读取当前时间', 'exec': '执行工具脚本',
    'spawn_agent': '分派协作任务', 'send_message': '发送协作消息',
    'followup_task': '追加协作任务', 'wait_agent': '等待协作结果',
    'list_agents': '查看协作任务状态', 'interrupt_agent': '中断协作任务',
}
SOURCES = {
    'pocket3': 'Pocket 3 画面', 'pocket3_hd': 'Pocket 3 高清画面',
    'pocket4': 'Pocket 4 画面', 'pocket4_hd': 'Pocket 4 高清画面',
    'camera_state': '云台状态', 'map_fused': '融合雷达地图',
    'map_local': '局部雷达地图', 'phone': '手机画面', 'phone_hd': '手机高清画面',
    'realsense': 'RealSense 画面', 'realsense_depth': 'RealSense 深度图',
    'depth': 'RealSense 深度图', 'color': 'RealSense 彩色画面', 'route': '手机导航路线',
    'route_map': '手机导航地图', 'route_screen': '手机导航界面',
    'phone_gps': '手机定位',
}
NUMBER = re.compile(r'(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?')
IDENTIFIER = re.compile(r'[A-Za-z_$][A-Za-z0-9_$]*')
TOOL_KEY = re.compile(r'[A-Za-z_$][A-Za-z0-9_$-]*')
UNKNOWN = object()


def short_name(name):
    return str(name).rsplit('__', 1)[-1].rsplit('.', 1)[-1]


def _quoted_end(source, start):
    quote, index = source[start], start + 1
    while index < len(source):
        if source[index] == '\\':
            index += 2
        elif source[index] == quote:
            return index + 1
        else:
            index += 1
    return len(source)


def _template_end(source, start, depth=0):
    # Template expressions may contain nested templates. Ignore the whole template,
    # including expressions, instead of treating quoted examples as actual calls.
    if depth > 20:
        return len(source)
    index, braces = start + 1, 0
    while index < len(source):
        char = source[index]
        if char == '\\':
            index += 2
            continue
        if not braces:
            if char == '`':
                return index + 1
            if source.startswith('${', index):
                braces = 1
                index += 2
                continue
        else:
            if char in "\"'":
                index = _quoted_end(source, index)
                continue
            if char == '`':
                index = _template_end(source, index, depth + 1)
                continue
            if source.startswith('//', index):
                end = source.find('\n', index + 2)
                index = len(source) if end < 0 else end + 1
                continue
            if source.startswith('/*', index):
                end = source.find('*/', index + 2)
                index = len(source) if end < 0 else end + 2
                continue
            if char == '{':
                braces += 1
            elif char == '}':
                braces -= 1
        index += 1
    return len(source)


def _tokens(source):
    result, index = [], 0
    while index < len(source):
        char = source[index]
        if char.isspace():
            index += 1
            continue
        if source.startswith('//', index):
            end = source.find('\n', index + 2)
            index = len(source) if end < 0 else end + 1
            continue
        if source.startswith('/*', index):
            end = source.find('*/', index + 2)
            index = len(source) if end < 0 else end + 2
            continue
        if char in "\"'":
            end = _quoted_end(source, index)
            try:
                value = ast.literal_eval(source[index:end])
            except (SyntaxError, ValueError):
                value = UNKNOWN
            result.append(('string', value))
            index = end
            continue
        if char == '`':
            index = _template_end(source, index)
            result.append(('opaque', 'template'))
            continue
        if char == '/':
            # Conservatively mask regexp literals as well. This can omit source
            # after an ambiguous division, but cannot invent a tool from regexp text.
            end, in_class = index + 1, False
            while end < len(source) and source[end] not in '\r\n':
                if source[end] == '\\':
                    end += 2
                    continue
                if source[end] == '[':
                    in_class = True
                elif source[end] == ']':
                    in_class = False
                elif source[end] == '/' and not in_class:
                    end += 1
                    break
                end += 1
            result.append(('opaque', 'regexp'))
            index = end
            continue
        match = IDENTIFIER.match(source, index)
        if match:
            result.append(('identifier', match[0]))
            index = match.end()
            continue
        match = NUMBER.match(source, index)
        if match:
            result.append(('number', match[0]))
            index = match.end()
            continue
        result.append(('punctuation', char))
        index += 1
    return result


def _parts(tokens):
    """Split an expression at top-level commas, without interpreting expressions."""
    depth, start, result = 0, 0, []
    for index, token in enumerate(tokens):
        if token[0] != 'punctuation':
            continue
        if token[1] in '([{':
            depth += 1
        elif token[1] in ')]}':
            depth -= 1
        elif token[1] == ',' and depth == 0:
            result.append(tokens[start:index])
            start = index + 1
    if tokens[start:]:
        result.append(tokens[start:])
    return result


def _literal(tokens, depth=0):
    if not tokens or depth > 12:
        return UNKNOWN
    if len(tokens) == 1:
        kind, value = tokens[0]
        if kind == 'string':
            return value
        if kind == 'number':
            try:
                return float(value) if any(char in value for char in '.eE') else int(value)
            except (ValueError, OverflowError):
                return UNKNOWN
        if kind == 'identifier':
            return {'true': True, 'false': False, 'null': None}.get(value, UNKNOWN)
    if len(tokens) == 2 and tokens[0] in [('punctuation', '-'), ('punctuation', '+')] and tokens[1][0] == 'number':
        value = _literal(tokens[1:], depth + 1)
        if value is UNKNOWN:
            return UNKNOWN
        return -value if tokens[0][1] == '-' else value
    if tokens[0] == ('punctuation', '[') and tokens[-1] == ('punctuation', ']'):
        values = [_literal(part, depth + 1) for part in _parts(tokens[1:-1])]
        return values if all(value is not UNKNOWN for value in values) else UNKNOWN
    if tokens[0] == ('punctuation', '{') and tokens[-1] == ('punctuation', '}'):
        result = {}
        for part in _parts(tokens[1:-1]):
            if len(part) < 3 or part[0][0] not in ('string', 'identifier') or part[1] != ('punctuation', ':'):
                return UNKNOWN  # Spread/computed keys might override any earlier value.
            key = part[0][1]
            if not isinstance(key, str):
                return UNKNOWN
            value = _literal(part[2:], depth + 1)
            result.pop(key, None)
            if value is not UNKNOWN:
                result[key] = value
        return result
    return UNKNOWN


def _static_calls(source):
    tokens = _tokens(source)
    calls = []
    for index in range(len(tokens) - 3):
        if tokens[index] != ('identifier', 'tools'):
            continue
        if index and tokens[index - 1] == ('punctuation', '.'):
            continue  # object.tools is not the global tool binding.
        accessor, (kind, name), following = tokens[index + 1:index + 4]
        if accessor == ('punctuation', '.') and kind == 'identifier':
            opening = index + 3
        elif (accessor == ('punctuation', '[') and kind == 'string' and isinstance(name, str)
              and TOOL_KEY.fullmatch(name) and following == ('punctuation', ']')):
            opening = index + 4
        else:
            continue
        if opening >= len(tokens) or tokens[opening] != ('punctuation', '('):
            continue
        depth, end = 1, opening + 1
        while end < len(tokens):
            if tokens[end] == ('punctuation', '('):
                depth += 1
            elif tokens[end] == ('punctuation', ')'):
                depth -= 1
                if not depth:
                    break
            end += 1
        args = _parts(tokens[opening + 1:end])
        value = _literal(args[0]) if args and not depth else UNKNOWN
        calls.append((name, value if isinstance(value, dict) else {}))
    return calls


def _number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _description(name, arguments):
    short = short_name(name)
    result = {'name': str(name), 'label': LABELS.get(short, '调用工具'), 'details': []}
    args = arguments if isinstance(arguments, dict) else {}
    details = result['details']
    if isinstance(args.get('reason'), str) and args['reason'].strip():
        result['reason'] = args['reason']
    if short in ('navigation_observe', 'robot_observe'):
        sources = args.get('sources')
        if isinstance(sources, list):
            known = [SOURCES[source] for source in sources if isinstance(source, str) and source in SOURCES]
            if known:
                details.append('观察来源：' + '、'.join(known))
        if args.get('include_state') is True:
            details.append('同时读取导航状态' if short == 'navigation_observe' else '同时读取机器人位姿、队列和进度')
    if short in ('navigation_status', 'robot_status') and args.get('detail') is True:
        details.append('包含传感器健康状态')
    if short in ('robot_goal', 'robot_set_final', 'robot_append_final', 'robot_add_waypoint'):
        if _number(args.get('x')) and _number(args.get('y')):
            details.append('地图目标：x={:g} 米，y={:g} 米'.format(args['x'], args['y']))
        if _number(args.get('yaw_deg')):
            details.append('目标朝向：{:g}°'.format(args['yaw_deg']))
    if short == 'robot_move' and isinstance(args.get('segments'), list):
        for index, segment in enumerate(args['segments'][:3], 1):
            if not isinstance(segment, dict):
                continue
            items = []
            for key, positive, negative, unit in (
                    ('forward_m', '前进', '后退', '米'), ('left_m', '左移', '右移', '米'),
                    ('turn_deg', '左转', '右转', '°')):
                value = segment.get(key)
                if _number(value):
                    items.append('{} {:g}{}'.format(positive if value >= 0 else negative, abs(value), unit))
            if items:
                details.append('第 {} 段：{}'.format(index, '，'.join(items)))
    if short == 'robot_arm_move':
        sides = {'left': '左手', 'right': '右手'}
        if isinstance(args.get('side'), str) and args['side'] in sides and all(
                _number(args.get(key)) for key in ('x', 'y', 'z')):
            if args.get('relative') is True:
                items = []
                for key, positive, negative in (('x', '向前', '向后'), ('y', '向左', '向右'), ('z', '向上', '向下')):
                    if args[key]:
                        items.append('{} {:g} 米'.format(positive if args[key] > 0 else negative, abs(args[key])))
                details.append('{}相对当前位置：{}'.format(sides[args['side']], '，'.join(items) or '平移 0 米'))
            else:
                details.append('{}移到机身坐标：x={:g} 米，y={:g} 米，z={:g} 米'.format(
                    sides[args['side']], args['x'], args['y'], args['z']))
            if all(_number(args.get(key)) for key in ('roll_deg', 'pitch_deg', 'yaw_deg')):
                label = '绕机身轴相对旋转' if args.get('relative') is True else '机身系目标朝向'
                details.append('{} 横滚 {:g}°，俯仰 {:g}°，偏航 {:g}°'.format(
                    label, args['roll_deg'], args['pitch_deg'], args['yaw_deg']))
        if _number(args.get('speed_m_s')):
            details.append('手的速度：{:g} 米/秒'.format(args['speed_m_s']))
    if short == 'robot_camera':
        for key, label in (('pan_deg', '云台水平角'), ('tilt_deg', '云台俯仰角')):
            if _number(args.get(key)):
                details.append('{}：{:g}°'.format(label, args[key]))
        resolutions = {'low': '普通画面', 'hd': '高清画面', 'both': '普通和高清画面'}
        if isinstance(args.get('resolution'), str) and args['resolution'] in resolutions:
            details.append('拍摄：' + resolutions[args['resolution']])
    if short == 'set_pocket3_control':
        controls = {'pan_deg': ('水平角', '°'), 'tilt_deg': ('俯仰角', '°'),
                    'zoom_ratio': ('变焦', '倍'), 'zoom_raw': ('变焦原始值', '')}
        control = args.get('control')
        if isinstance(control, str) and control in controls and _number(args.get('value')):
            label, unit = controls[control]
            details.append('{}：{:g}{}'.format(label, args['value'], unit))
    if short in ('wait', 'sleep', 'wait_agent'):
        for key in ('duration_ms', 'yield_time_ms', 'timeout_ms'):
            if _number(args.get(key)):
                details.append('等待时长上限：{:g} 秒'.format(args[key] / 1000))
                break
    return result


def describe_call(name, arguments=None, script=None):
    """Describe a direct call or statically named calls inside an exec wrapper.

    Names are evidence from the public call. Details contain only allowlisted
    literal parameters and explicit reasons, never raw commands, source or tokens.
    Calls inside a script are not proof that a branch or loop actually ran.
    """
    if isinstance(arguments, str):
        try:
            arguments = json.loads(arguments)
        except (TypeError, ValueError):
            arguments = None
    result = {'name': str(name), 'calls': [], 'script': short_name(name) == 'exec'}
    if result['script']:
        if script is None and isinstance(arguments, dict):
            script = arguments.get('code', arguments.get('input'))
        if isinstance(script, str) and len(script) <= 1024 * 1024:
            result['calls'] = [_description(inner, args) for inner, args in _static_calls(script)]
        if not result['calls']:
            result['note'] = '执行工具脚本；未能静态识别内部工具，可能使用了变量或动态调用。'
    else:
        result['calls'] = [_description(name, arguments)]
    return result


def _text(value):
    value = html.escape(str(value), quote=False)
    return re.sub(r'([\\`*_{}\[\]<>#|])', r'\\\1', value)


def _code(value):
    value = str(value).replace('\n', ' ').replace('\r', ' ')
    fence = '`' * (max((len(item) for item in re.findall(r'`+', value)), default=0) + 1)
    return fence + ' ' + value + ' ' + fence


def call_text(tool):
    """Render the description without IDs; callers choose where to fold IDs."""
    lines = []
    for call in tool.get('calls', []):
        lines.append('**{}**（{}）\n'.format(_text(call['label']), _code(call['name'])))
        lines.extend('- ' + _text(detail) for detail in call.get('details', []))
        if call.get('reason'):
            lines.append('- 调用原因：' + _text(call['reason']).replace('\n', ' '))
        lines.append('')
    if tool.get('script'):
        lines.append('以上为脚本中识别到的工具。' if tool.get('calls') else
                     _text(tool.get('note', '执行工具脚本')))
    return '\n'.join(lines).strip()
