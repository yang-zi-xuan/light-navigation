#!/usr/bin/env python3
"""Local, model-free archiving of public Codex and Claude Code session records."""
import argparse
import base64
from datetime import datetime, timedelta, timezone
import fcntl
import hashlib
import html
import json
import os
from pathlib import Path
import re
import signal
import sqlite3
import sys
import tempfile
import time

from tool_labels import call_text, describe_call


WORKSPACE = Path(__file__).resolve().parents[1]
BEIJING = timezone(timedelta(hours=8))
MAX_LINE = 32 * 1024 * 1024
MAX_IMAGE = 24 * 1024 * 1024
IMAGE_TYPES = {'image/png': '.png', 'image/jpeg': '.jpg', 'image/webp': '.webp',
               'image/gif': '.gif'}
SAFE_ID = re.compile(r'^[A-Za-z0-9_-]{1,128}$')
TOOL_FORMAT_VERSION = 1
IMAGE_NAME = re.compile(
    r'^(?:(?:\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}\.\d{6}|undated)_(\d+)_)?'
    r'([0-9a-f]{64})\.(?:png|jpe?g|webp|gif)$')


def stamp(value):
    try:
        result = datetime.fromisoformat(str(value).replace('Z', '+00:00'))
        return result if result.tzinfo else result.replace(tzinfo=timezone.utc)
    except (ValueError, TypeError):
        return None


def json_text(value):
    return json.dumps(value, ensure_ascii=False, separators=(',', ':'))


def digest(value):
    return hashlib.sha256(value.encode('utf-8')).hexdigest()


def atomic(path, content):
    fd, temporary = tempfile.mkstemp(prefix='.' + path.name + '-', dir=str(path.parent))
    try:
        with os.fdopen(fd, 'wb') as stream:
            stream.write(content if isinstance(content, bytes) else content.encode('utf-8'))
        os.replace(temporary, str(path))
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def text_blocks(content):
    if isinstance(content, str):
        return content
    if not isinstance(content, list):
        return ''
    return '\n\n'.join(block['text'] for block in content if isinstance(block, dict)
                       and block.get('type') in ('text', 'input_text', 'output_text')
                       and isinstance(block.get('text'), str))


def safe_numbers(value):
    """Usage snapshots contain numeric counters, never headers or raw requests."""
    if not isinstance(value, dict):
        return {}
    allowed = ('input_tokens', 'output_tokens', 'total_tokens', 'cached_input_tokens',
               'reasoning_output_tokens', 'cache_creation_input_tokens', 'cache_read_input_tokens')
    return {key: value[key] for key in allowed
            if type(value.get(key)) in (int, float) and value[key] >= 0}


def public_limits(value):
    if not isinstance(value, dict):
        return None
    result = {}
    for window in ('primary', 'secondary'):
        item = value.get(window)
        if isinstance(item, dict):
            result[window] = {key: item[key] for key in ('used_percent', 'window_minutes', 'resets_at')
                              if type(item.get(key)) in (int, float)}
    credits = value.get('credits')
    if isinstance(credits, dict):
        result['credits'] = {key: credits[key] for key in ('balance', 'has_credits', 'unlimited')
                             if isinstance(credits.get(key), (str, bool, int, float))}
    return result or None


def event_tool(event):
    """Recover the old name/ID when a source is no longer available for backfill."""
    tool = json.loads(event['tool'])
    if tool:
        return tool
    match = re.search(r'调用标识：([^\n]+)', event['text'])
    if not match:
        return {}
    if event['kind'] == 'tool':
        tool = describe_call(event['text'].splitlines()[0])
        reason = re.search(r'公开理由：(.*)', event['text'], re.S)
        if reason and tool.get('calls'):
            tool['calls'][0]['reason'] = reason[1]
    elif event['kind'] == 'image':
        tool = {'role': 'result'}
    else:
        return {}
    tool['call_id'] = match[1].strip()
    return tool


def tool_summary(tool):
    labels = list(dict.fromkeys(call['label'] for call in tool.get('calls', [])))
    return '、'.join(labels) if labels else ('执行脚本' if tool.get('name') in ('exec', 'functions.exec') else '工具调用')


def call_details(tool):
    if not tool.get('call_id'):
        return ''
    # IDs are for tracing; keep them out of the main narrative.
    details = '调用标识：<code>{}</code>'.format(html.escape(tool['call_id']))
    if tool.get('name'):
        details += '\n\n调用入口：<code>{}</code>'.format(html.escape(tool['name']))
    return '<details>\n<summary>调用信息（用于追溯）</summary>\n\n' + details + '\n\n</details>\n\n'


class Archive:
    def __init__(self, root, workspace=WORKSPACE, claude_home=None, codex_home=None):
        self.root = Path(root).absolute()
        self.workspace = Path(workspace).resolve()
        self.claude_home = Path(claude_home or os.environ.get('CLAUDE_CONFIG_DIR') or Path.home() / '.claude')
        self.codex_home = Path(codex_home or os.environ.get('CODEX_HOME') or Path.home() / '.codex')
        self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.db = sqlite3.connect(str(self.root / '.index.sqlite3'), timeout=5)
        self.db.row_factory = sqlite3.Row
        self.db.execute('PRAGMA journal_mode=WAL')
        self.db.executescript('''
            CREATE TABLE IF NOT EXISTS sessions (
                provider TEXT, sid TEXT, started TEXT, folder TEXT UNIQUE,
                revision INTEGER DEFAULT 0, rendered_revision INTEGER DEFAULT -1,
                PRIMARY KEY(provider,sid));
            CREATE TABLE IF NOT EXISTS sources (
                path TEXT PRIMARY KEY, device INTEGER, inode INTEGER, offset INTEGER,
                provider TEXT, sid TEXT, tool_version INTEGER NOT NULL DEFAULT 0);
            CREATE TABLE IF NOT EXISTS events (
                seq INTEGER PRIMARY KEY AUTOINCREMENT, provider TEXT, sid TEXT,
                event_key TEXT, stamp TEXT, kind TEXT, text TEXT, images TEXT,
                tool TEXT NOT NULL DEFAULT '{}',
                UNIQUE(provider,sid,event_key));
            CREATE TABLE IF NOT EXISTS usage (
                provider TEXT, sid TEXT, usage_key TEXT, stamp TEXT, data TEXT,
                PRIMARY KEY(provider,sid,usage_key));
        ''')
        upgraded = False
        for table, column, declaration in (
                ('events', 'tool', "TEXT NOT NULL DEFAULT '{}'"),
                ('sources', 'tool_version', 'INTEGER NOT NULL DEFAULT 0')):
            if column not in {row['name'] for row in self.db.execute('PRAGMA table_info(' + table + ')')}:
                self.db.execute('ALTER TABLE ' + table + ' ADD COLUMN ' + column + ' ' + declaration)
                upgraded = True
        if upgraded:
            self.db.execute('UPDATE sessions SET rendered_revision=-1')
        self.db.commit()
        os.chmod(str(self.root / '.index.sqlite3'), 0o600)
        self.dirty = set()
        self.errors = []
        self.image_catalogs = {}

    def close(self):
        self.db.close()

    def session(self, provider, sid, started):
        existing = self.db.execute('SELECT * FROM sessions WHERE provider=? AND sid=?',
                                   (provider, sid)).fetchone()
        if existing:
            return existing
        when = stamp(started)
        if not when or not SAFE_ID.fullmatch(sid):
            raise ValueError('invalid session identity or start time')
        name = when.astimezone(BEIJING).strftime('%Y-%m-%d_%H-%M-%S.%f') + '_' + provider
        if self.db.execute('SELECT 1 FROM sessions WHERE folder=?', (name,)).fetchone():
            name += '_' + digest(sid)[:12]
        directory = self.root / name
        directory.mkdir(mode=0o700, exist_ok=True)
        (directory / 'images').mkdir(mode=0o700, exist_ok=True)
        self.db.execute('INSERT INTO sessions(provider,sid,started,folder) VALUES (?,?,?,?)',
                        (provider, sid, when.isoformat(), name))
        self.dirty.add((provider, sid))
        return self.db.execute('SELECT * FROM sessions WHERE provider=? AND sid=?', (provider, sid)).fetchone()

    def discover(self):
        # Claude's per-project transcript directory excludes nested subagents.
        project = re.sub(r'[^A-Za-z0-9]', '-', str(self.workspace))
        candidates = [('claude', path) for path in (self.claude_home / 'projects' / project).glob('*.jsonl')]
        candidates += [('codex', path) for path in (self.codex_home / 'sessions').rglob('*.jsonl')]
        return sorted(candidates, key=lambda item: str(item[1]))

    def identify(self, provider, path):
        """Read only identity metadata; never derive public output from reasoning records."""
        sid, started, cwd = None, None, None
        with path.open('rb') as stream:
            for _ in range(256):
                line = stream.readline(MAX_LINE + 1)
                if not line or len(line) > MAX_LINE:
                    break
                try:
                    row = json.loads(line)
                except (ValueError, UnicodeError):
                    continue
                if not isinstance(row, dict):
                    continue
                if provider == 'codex':
                    if row.get('type') != 'session_meta':
                        continue
                    meta = row.get('payload', {})
                    if not isinstance(meta, dict) or isinstance(meta.get('source'), dict):
                        return None  # Exclude inherited subagent histories.
                    if meta.get('cwd') != str(self.workspace):
                        return None
                    sid, started = meta.get('id'), meta.get('timestamp')
                    break
                sid = sid or row.get('sessionId')
                if row.get('cwd'):
                    cwd = row['cwd']
                    if cwd != str(self.workspace):
                        return None
                if stamp(row.get('timestamp')):
                    started = started or row['timestamp']
                if sid and started and cwd:
                    break
        if isinstance(sid, str) and SAFE_ID.fullmatch(sid) and stamp(started):
            return self.session(provider, sid, started)
        return None

    def add_event(self, session, key, when, kind, text='', images=None, tool=None):
        images = images or []
        if not text and not images:
            return
        values = (when or '', kind, text, json_text(images), json_text(tool or {}))
        identity = (session['provider'], session['sid'], key)
        previous = self.db.execute('SELECT stamp,kind,text,images,tool FROM events WHERE provider=? AND sid=? AND event_key=?', identity).fetchone()
        if previous and tuple(previous) == values:
            return
        self.db.execute('''INSERT INTO events(provider,sid,event_key,stamp,kind,text,images,tool)
            VALUES (?,?,?,?,?,?,?,?) ON CONFLICT(provider,sid,event_key) DO UPDATE SET
            stamp=excluded.stamp,kind=excluded.kind,text=excluded.text,images=excluded.images,
            tool=excluded.tool''', identity + values)
        self.dirty.add(identity[:2])
        self.db.execute('UPDATE sessions SET revision=revision+1 WHERE provider=? AND sid=?', identity[:2])

    def tag_image_result(self, session, key, call_id):
        """Enrich an old result without rereading, renaming or recopying its images."""
        event = self.db.execute('SELECT * FROM events WHERE provider=? AND sid=? AND event_key=?',
                                (session['provider'], session['sid'], key)).fetchone()
        if event:
            self.add_event(session, key, event['stamp'], event['kind'], event['text'],
                           json.loads(event['images']), {'call_id': call_id, 'role': 'result'})

    def usage(self, session, key, when, data):
        previous = self.db.execute('SELECT stamp FROM usage WHERE provider=? AND sid=? AND usage_key=?',
                                   (session['provider'], session['sid'], key)).fetchone()
        if previous and stamp(previous['stamp']) and stamp(when) and stamp(previous['stamp']) > stamp(when):
            return
        self.db.execute('INSERT OR REPLACE INTO usage VALUES (?,?,?,?,?)',
                        (session['provider'], session['sid'], key, when or '', json_text(data)))
        self.dirty.add((session['provider'], session['sid']))
        self.db.execute('UPDATE sessions SET revision=revision+1 WHERE provider=? AND sid=?',
                        (session['provider'], session['sid']))

    def save_image(self, directory, data, extension, when):
        """Name new images by event time; reuse both dated and legacy hash names."""
        if directory not in self.image_catalogs:
            files, sequence = {}, 0
            for path in sorted(directory.iterdir()):
                match = IMAGE_NAME.fullmatch(path.name)
                if match and path.is_file():
                    files.setdefault(match[2], path.name)
                    sequence = max(sequence, int(match[1] or 0))
            self.image_catalogs[directory] = [files, max(sequence, len(files))]
        catalog = self.image_catalogs[directory]
        files = catalog[0]
        checksum = hashlib.sha256(data).hexdigest()
        filename = files.get(checksum)
        if filename is None:
            moment = stamp(when)
            prefix = moment.astimezone(BEIJING).strftime('%Y-%m-%d_%H-%M-%S.%f') if moment else 'undated'
            filename = '{}_{:06d}_{}{}'.format(prefix, catalog[1] + 1, checksum, extension)
        destination = directory / filename
        if not destination.exists():
            atomic(destination, data)
        if checksum not in files:
            files[checksum] = filename
            catalog[1] += 1
        return filename, checksum

    def images(self, content, session, when=''):
        """Copy explicit public image blocks. Never fetch URLs or scan arbitrary text paths."""
        found = []
        directory = self.root / session['folder'] / 'images'

        def visit(value, depth=0):
            if depth > 12:
                return
            if isinstance(value, list):
                for child in value:
                    visit(child, depth + 1)
            elif isinstance(value, dict):
                kind = value.get('type')
                if kind in ('image', 'input_image', 'image_url'):
                    source = value.get('source', {})
                    uri = value.get('image_url', value.get('url', ''))
                    if isinstance(uri, dict):
                        uri = uri.get('url', '')
                    media, data = None, None
                    try:
                        if isinstance(source, dict) and source.get('type') == 'base64':
                            media = source.get('media_type')
                            encoded = source.get('data', '')
                        elif isinstance(uri, str) and uri.startswith('data:image/') and ';base64,' in uri:
                            header, encoded = uri.split(',', 1)
                            media = header[5:].split(';', 1)[0]
                        elif isinstance(value.get('data'), str) and value.get('mimeType') in IMAGE_TYPES:
                            media, encoded = value['mimeType'], value['data']
                        else:
                            encoded = ''
                        if media in IMAGE_TYPES and len(encoded) <= MAX_IMAGE * 4 // 3 + 4:
                            data = base64.b64decode(encoded, validate=True)
                        if data and len(data) <= MAX_IMAGE:
                            filename, checksum = self.save_image(directory, data, IMAGE_TYPES[media], when)
                            found.append({'path': 'images/' + filename, 'sha256': checksum,
                                          'source': 'transcript_image', 'bytes': len(data)})
                        else:
                            found.append({'missing': True, 'reason': '图片未嵌入会话、格式不支持或超过大小限制'})
                    except (ValueError, TypeError):
                        found.append({'missing': True, 'reason': '图片编码无效'})
                    return
                # Explicit archive metadata refers to a saved frame, not a live screenshot.
                for key, child in value.items():
                    if key in ('information_archive', 'radar_archive') and isinstance(child, dict):
                        self.archive_images(child, directory, found, when=when)
                    elif key in ('content', 'output', 'result', 'structuredContent'):
                        visit(child, depth + 1)
        visit(content)
        unique = {json_text(item): item for item in found}
        return list(unique.values())

    def archive_images(self, value, directory, found, depth=0, when=''):
        if depth > 8:
            return
        if isinstance(value, dict):
            for child in value.values():
                self.archive_images(child, directory, found, depth + 1, when)
        elif isinstance(value, list):
            for child in value:
                self.archive_images(child, directory, found, depth + 1, when)
        elif isinstance(value, str) and Path(value).suffix.lower() in ('.png', '.jpg', '.jpeg', '.webp', '.gif'):
            path = Path(value)
            if not path.is_absolute():
                path = self.workspace / path
            try:
                path = path.resolve()
                # Only copy explicit saved frames from this workspace, never arbitrary home files.
                path.relative_to(self.workspace)
                if path.stat().st_size > MAX_IMAGE:
                    raise ValueError('oversized image')
                data = path.read_bytes()
                filename, checksum = self.save_image(directory, data, path.suffix.lower(), when)
                found.append({'path': 'images/' + filename, 'sha256': checksum,
                              'source': 'saved_archive', 'original_path': str(path), 'bytes': len(data)})
            except (OSError, ValueError):
                found.append({'missing': True, 'reason': '原存档图片不存在、超限或不在工作区',
                              'original_path': value})

    def codex(self, session, row, tools_only=False):
        item = row.get('payload', {})
        if not isinstance(item, dict):
            return
        when = row.get('timestamp', '')
        if row.get('type') == 'event_msg' and item.get('type') == 'token_count':
            if tools_only:
                return
            info = item.get('info') or {}
            data = {'tokens': safe_numbers(info.get('total_token_usage')) if isinstance(info, dict) else {},
                    'rate_limits': public_limits(item.get('rate_limits')),
                    'source': 'client_snapshot', 'live_account_query': False}
            self.usage(session, 'codex_latest', when, data)
            if data['rate_limits'] is not None:
                self.usage(session, 'codex_limits', when,
                           {'rate_limits': data['rate_limits'], 'source': 'client_snapshot', 'live_account_query': False})
            return
        if row.get('type') != 'response_item':
            return
        kind = item.get('type')
        if tools_only and kind not in ('function_call', 'custom_tool_call',
                                       'function_call_output', 'custom_tool_call_output'):
            return
        # Never inspect/export reasoning, encrypted content, or private analysis channels.
        if kind == 'message' and item.get('role') in ('user', 'assistant'):
            if item.get('channel') not in (None, 'commentary', 'final'):
                return
            phase = item.get('phase')
            if item['role'] == 'assistant' and phase not in (None, 'commentary', 'final_answer'):
                return
            content = item.get('content', [])
            text = text_blocks(content)
            category = 'user' if item['role'] == 'user' else ('public_note' if phase == 'commentary' else 'answer')
            key = 'message:' + str(item.get('id') or digest(json_text([when, category, content])))
            self.add_event(session, key, when, category, text, self.images(content, session, when))
        elif kind in ('function_call', 'custom_tool_call'):
            name = str(item.get('name', 'tool'))
            try:
                args = json.loads(item.get('arguments', '{}'))
            except (TypeError, ValueError):
                args = {}
            key = 'call:' + str(item.get('call_id') or item.get('id') or digest(json_text(item)))
            tool = describe_call(name, args, item.get('input'))
            tool['call_id'] = key[5:]
            self.add_event(session, key, when, 'tool', call_text(tool), tool=tool)
        elif kind in ('function_call_output', 'custom_tool_call_output'):
            output = item.get('output')
            if tools_only:
                identifier = item.get('call_id') or item.get('id')
                if identifier:
                    self.tag_image_result(session, 'result:' + str(identifier), str(identifier))
                return
            if isinstance(output, str):
                try:
                    output = json.loads(output)
                except ValueError:
                    return
            pictures = self.images(output, session, when)
            if pictures:
                key = 'result:' + str(item.get('call_id') or item.get('id') or digest(json_text(output)))
                self.add_event(session, key, when, 'image', '工具返回图片。', pictures,
                               {'call_id': str(item.get('call_id') or item.get('id') or ''), 'role': 'result'})

    def claude(self, session, row, tools_only=False):
        if row.get('isSidechain') or row.get('sessionId') not in (None, session['sid']):
            return
        kind = row.get('type')
        if kind not in ('user', 'assistant'):
            return  # No API request blobs, headers, system prompts, signatures or cost internals.
        msg = row.get('message', {})
        if not isinstance(msg, dict):
            return
        when = row.get('timestamp', '')
        identity = str(row.get('uuid') or msg.get('id') or digest(json_text([when, msg.get('content')])))
        content = msg.get('content', [])
        if isinstance(content, str):
            content = [{'type': 'text', 'text': content}]
        if not isinstance(content, list):
            return
        for index, block in enumerate(content):
            if not isinstance(block, dict):
                continue
            key = identity + ':' + str(index)
            category = block.get('type')
            if tools_only and category not in ('tool_use', 'tool_result'):
                continue
            if category == 'thinking' and kind == 'assistant' and isinstance(block.get('thinking'), str):
                self.add_event(session, key, when, 'thinking', block['thinking'])
            elif category == 'text' and isinstance(block.get('text'), str):
                self.add_event(session, key, when, 'user' if kind == 'user' else 'answer', block['text'])
            elif category == 'tool_use':
                args = block.get('input', {})
                tool = describe_call(str(block.get('name', 'tool')), args)
                tool['call_id'] = str(block.get('id') or '')
                self.add_event(session, key, when, 'tool', call_text(tool), tool=tool)
            elif category in ('image', 'tool_result'):
                call_id = str(block.get('tool_use_id') or '')
                if tools_only:
                    self.tag_image_result(session, key, call_id)
                    continue
                pictures = self.images(block, session, when)
                if pictures:
                    tool = {'call_id': call_id, 'role': 'result'} if category == 'tool_result' else None
                    self.add_event(session, key, when, 'image', '工具返回图片。' if tool else '用户提供的图片。',
                                   pictures, tool)
        if not tools_only and kind == 'assistant' and isinstance(msg.get('usage'), dict):
            self.usage(session, str(msg.get('id') or identity), when,
                       {'tokens': safe_numbers(msg['usage']), 'rate_limits': None,
                        'source': 'client_snapshot', 'live_account_query': False})

    def sync_source(self, provider, path):
        if path.is_symlink():
            return
        info = path.stat()
        source = self.db.execute('SELECT * FROM sources WHERE path=?', (str(path),)).fetchone()
        same_file = source and source['device'] == info.st_dev and source['inode'] == info.st_ino
        backfill = source and source['tool_version'] < TOOL_FORMAT_VERSION
        if same_file and source['offset'] == info.st_size and not backfill:
            return
        if source:
            session = self.db.execute('SELECT * FROM sessions WHERE provider=? AND sid=?',
                                      (source['provider'], source['sid'])).fetchone()
        else:
            session = self.identify(provider, path)
        if not session:
            return
        previous_offset = source['offset'] if same_file and source['offset'] <= info.st_size else 0
        offset = 0 if backfill else previous_offset
        with path.open('rb') as stream:
            stream.seek(offset)
            while True:
                line = stream.readline(MAX_LINE + 1)
                if not line:
                    break
                if len(line) > MAX_LINE:
                    # Leave offset unchanged, report a gap rather than parse a fragment.
                    raise ValueError('transcript line exceeds 32 MiB')
                if not line.endswith(b'\n'):
                    break  # Writer has not finished this record yet.
                offset = stream.tell()
                try:
                    row = json.loads(line)
                except (ValueError, UnicodeError):
                    self.errors.append({'source': str(path), 'error': 'invalid_json', 'offset': offset})
                    self.add_event(session, 'invalid:' + digest(str(path)) + ':' + str(offset), '', 'warning',
                                   '原始会话文件有一条无法解析的记录，已跳过。文件：{}，字节位置：{}。'.format(path.name, offset))
                    continue
                if isinstance(row, dict):
                    (self.codex if provider == 'codex' else self.claude)(
                        session, row, tools_only=bool(backfill and offset <= previous_offset))
        self.db.execute('INSERT OR REPLACE INTO sources(path,device,inode,offset,provider,sid,tool_version) VALUES (?,?,?,?,?,?,?)',
                        (str(path), info.st_dev, info.st_ino, offset, provider, session['sid'], TOOL_FORMAT_VERSION))
        if source is None:
            self.db.execute('UPDATE sessions SET revision=revision+1 WHERE provider=? AND sid=?',
                            (provider, session['sid']))

    def render(self, session):
        directory = self.root / session['folder']
        rows = self.db.execute('SELECT * FROM events WHERE provider=? AND sid=? ORDER BY seq',
                               (session['provider'], session['sid'])).fetchall()
        events = [dict(row, images=json.loads(row['images']), tool=event_tool(row)) for row in rows]
        calls = {event['tool']['call_id']: event['tool'] for event in events
                 if event['kind'] == 'tool' and event['tool'].get('call_id')}
        when = stamp(session['started']).astimezone(BEIJING).strftime('%Y-%m-%d %H:%M:%S %z')
        header = '# {} 对话记录\n\n开始时间：{}（北京时间）\n\n会话 ID：`{}`\n\n'.format(session['provider'], when, session['sid'])
        header += '本文件由本地程序持续更新，不调用模型。图片保存在同目录 images/。\n\n'
        if session['provider'] == 'codex':
            header += 'Codex 收录公开说明、答复、工具调用与图片；内部 reasoning / analysis 不导出。\n\n'
        else:
            header += 'Claude 收录会话文件中公开可读取的 thinking 和消息；加密、redacted 内容不导出。\n\n'
        labels = {'user': '用户', 'answer': '模型答复', 'public_note': '公开思考说明',
                  'thinking': 'Claude thinking', 'tool': '工具调用', 'image': '图片', 'warning': '记录缺口'}
        body = [header]
        for number, event in enumerate(events, 1):
            moment = stamp(event['stamp'])
            label = moment.astimezone(BEIJING).strftime('%Y-%m-%d %H:%M:%S') if moment else '时间未提供'
            title = labels.get(event['kind'], event['kind'])
            tool = event['tool']
            if event['kind'] == 'tool' and tool:
                title += '：' + tool_summary(tool)
                event['text'] = call_text(tool)
            elif event['kind'] == 'image' and tool.get('role') == 'result':
                source = calls.get(tool.get('call_id'))
                if source:
                    tool = event['tool'] = dict(source, role='result')
                    title += '：' + tool_summary(tool)
                    names = list(dict.fromkeys('{}（`{}`）'.format(call['label'], call['name'])
                                               for call in tool.get('calls', [])))
                    if not names:
                        names = ['执行脚本（`{}`）'.format(tool['name'])]
                    event['text'] = '对应工具：' + '、'.join(names) + '。'
                    if len(tool.get('calls', [])) > 1:
                        event['text'] += '\n\n这些图片来自同一批调用的返回，原始记录未逐张标注对应工具。'
                    event['text'] += '\n\n返回图片：{} 张。'.format(len(event['images']))
                else:
                    event['text'] = '工具返回图片；原始记录缺少对应的调用信息，无法确认工具名。'
            section = '## {}. {} · {}\n\n{}\n\n'.format(number, label, title, event['text'])
            for picture in event['images']:
                if picture.get('path'):
                    section += '![调用图片]({})\n\n'.format(picture['path'])
                else:
                    section += '> 图片缺失：{}\n\n'.format(picture.get('reason', '未提供原图'))
            section += call_details(tool)
            body.append(section)
        atomic(directory / '对话记录.md', ''.join(body))
        atomic(directory / '公开事件.jsonl', ''.join(json_text(event) + '\n' for event in events))
        sources = [row[0] for row in self.db.execute('SELECT path FROM sources WHERE provider=? AND sid=?', (session['provider'], session['sid']))]
        metadata = dict(session, timezone='Asia/Shanghai', sources=sources, event_count=len(events))
        atomic(directory / 'session.json', json.dumps(metadata, ensure_ascii=False, indent=2) + '\n')
        usage = [dict(row, data=json.loads(row['data'])) for row in self.db.execute(
            'SELECT usage_key,stamp,data FROM usage WHERE provider=? AND sid=?', (session['provider'], session['sid']))]
        atomic(directory / '用量与额度.json', json.dumps({'live_account_query': False, 'snapshots': usage,
               'note': '仅客户端已提供的快照；null 表示未提供，不表示额度无限或耗尽。'}, ensure_ascii=False, indent=2) + '\n')
        self.db.execute('UPDATE sessions SET rendered_revision=revision WHERE provider=? AND sid=?',
                        (session['provider'], session['sid']))

    def sync(self):
        self.errors = []
        for provider, path in self.discover():
            try:
                self.sync_source(provider, path)
            except (OSError, ValueError, sqlite3.Error) as error:
                self.errors.append({'source': str(path), 'error': type(error).__name__})
        self.db.commit()
        # Also repair missing output after an interrupted write on the previous run.
        for session in self.db.execute('SELECT * FROM sessions').fetchall():
            if (session['revision'] != session['rendered_revision'] or
                    not (self.root / session['folder'] / '对话记录.md').exists()):
                self.render(session)
        self.db.commit()
        changed = len(self.dirty)
        self.dirty.clear()
        report = {'updated_at': datetime.now(timezone.utc).isoformat(), 'pid': os.getpid(),
                  'process_start_ticks': process_start(os.getpid()),
                  'sessions': self.db.execute('SELECT COUNT(*) FROM sessions').fetchone()[0],
                  'updated_sessions': changed, 'errors': self.errors[-20:], 'model_calls': 0}
        atomic(self.root / 'status.json', json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        return report


def process_start(pid):
    try:
        value = Path('/proc/{}/stat'.format(pid)).read_text()
        return value[value.rfind(')') + 2:].split()[19]
    except (OSError, IndexError):
        return None


def status(root):
    path = Path(root) / 'status.json'
    if not path.exists():
        return {'running': False, 'reason': '尚未启动归档器'}
    report = json.loads(path.read_text())
    recorded = stamp(report.get('updated_at'))
    age = (datetime.now(timezone.utc) - recorded).total_seconds() if recorded else None
    identity = report.get('process_start_ticks')
    report['running'] = identity is not None and identity == process_start(report.get('pid'))
    report['fresh'] = (report['running'] and age is not None and
                       0 <= age <= max(10, report.get('interval_seconds', 2) * 3))
    report['age_seconds'] = age
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=WORKSPACE / '.runtime/conversation_logs')
    parser.add_argument('--workspace', type=Path, default=WORKSPACE)
    parser.add_argument('--claude-home', type=Path)
    parser.add_argument('--codex-home', type=Path)
    parser.add_argument('--interval', type=float, default=2.0)
    parser.add_argument('action', choices=('sync', 'watch', 'status', 'quota'))
    args = parser.parse_args(argv)
    os.umask(0o077)
    if args.action == 'status':
        print(json.dumps(status(args.root), ensure_ascii=False, indent=2))
        return 0
    if args.action == 'quota':
        files = sorted(args.root.glob('*/用量与额度.json'))
        print(json.dumps([{'conversation': path.parent.name, **json.loads(path.read_text())} for path in files], ensure_ascii=False, indent=2))
        return 0
    if not 0.5 <= args.interval <= 60:
        parser.error('--interval must be between 0.5 and 60 seconds')
    args.root.mkdir(parents=True, exist_ok=True, mode=0o700)
    with (args.root / '.writer.lock').open('a') as lock:
        try:
            fcntl.flock(lock.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('归档器已在运行，请查看 status。', file=sys.stderr)
            return 1
        archive = Archive(args.root, args.workspace, args.claude_home, args.codex_home)
        stopping = [False]
        signal.signal(signal.SIGTERM, lambda *_: stopping.__setitem__(0, True))
        signal.signal(signal.SIGINT, lambda *_: stopping.__setitem__(0, True))
        try:
            while not stopping[0]:
                report = archive.sync()
                report['interval_seconds'] = args.interval
                atomic(args.root / 'status.json', json.dumps(report, ensure_ascii=False, indent=2) + '\n')
                if report['updated_sessions'] or report['errors'] or args.action == 'sync':
                    print(json_text(report), flush=True)
                if args.action == 'sync':
                    return 0 if not report['errors'] else 1
                time.sleep(args.interval)
        finally:
            archive.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
