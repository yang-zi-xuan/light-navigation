"""Synthetic public transcripts only; no model, network, robot or real account calls."""
import base64
import importlib.util
import json
import os
from pathlib import Path
import shlex
import sqlite3
import struct
import subprocess
import sys
import tempfile
import time
import unittest
from unittest import mock
import zlib

SPEC = importlib.util.spec_from_file_location('conversation_archive_tested', Path(__file__).with_name('archive.py'))
module = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(module)
PNG = base64.b64decode('iVBORw0KGgoAAAANSUhEUgAAAAEAAAABCAQAAAC1HAwCAAAAC0lEQVR42mP8/x8AAwMCAO+j4N8AAAAASUVORK5CYII=')
IMAGE = 'data:image/png;base64,' + base64.b64encode(PNG).decode()


def picture(value):
    """A valid one-pixel grayscale PNG with distinct bytes for ordering checks."""
    def chunk(kind, data):
        return struct.pack('>I', len(data)) + kind + data + struct.pack('>I', zlib.crc32(kind + data))
    data = (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', 1, 1, 8, 0, 0, 0, 0)) +
            chunk(b'IDAT', zlib.compress(bytes([0, value]))) + chunk(b'IEND', b''))
    return data, {'type': 'input_image', 'image_url': 'data:image/png;base64,' + base64.b64encode(data).decode()}


class ArchiveTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.workspace = self.root / 'workspace'
        self.workspace.mkdir()
        self.claude = self.root / '.claude'
        self.codex = self.root / '.codex'
        self.output = self.root / 'output'
        self.writer = module.Archive(self.output, self.workspace, self.claude, self.codex)
        self.addCleanup(lambda: self.writer.close())

    def write(self, path, rows, mode='w'):
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open(mode) as stream:
            for row in rows:
                stream.write(json.dumps(row) + '\n')

    def claude_file(self, sid='claude-one'):
        project = module.re.sub(r'[^A-Za-z0-9]', '-', str(self.workspace))
        return self.claude / 'projects' / project / (sid + '.jsonl')

    def claude_row(self, uid='message-one', content=None, **extra):
        return dict(type='assistant', sessionId='claude-one', uuid=uid, cwd=str(self.workspace),
                    timestamp='2026-11-06T02:03:04.123Z',
                    message={'id': uid, 'content': content or [{'type': 'thinking', 'thinking': '公开 thinking 一'}]}, **extra)

    def codex_meta(self, sid='codex-one', **changes):
        payload = dict(id=sid, timestamp='2026-11-06T02:03:04.123Z', cwd=str(self.workspace), source='vscode')
        payload.update(changes)
        return {'type': 'session_meta', 'payload': payload}

    def response(self, **payload):
        return dict(type='response_item', timestamp='2026-11-06T02:04:00Z', payload=payload)

    def session(self, provider):
        return self.writer.db.execute('SELECT * FROM sessions WHERE provider=?', (provider,)).fetchone()

    def md(self, provider, name='对话记录.md'):
        return (self.output / self.session(provider)['folder'] / name).read_text()

    def test_relocated_archive_resolves_the_repository_and_unit_entry(self):
        archive_directory = Path(__file__).resolve().parent
        workspace = archive_directory.parents[1]
        self.assertEqual(module.WORKSPACE, workspace)
        with mock.patch.object(module, 'status', return_value={}) as status, \
                mock.patch.object(module.os, 'umask'), mock.patch('builtins.print'):
            self.assertEqual(module.main(['status']), 0)
        status.assert_called_once_with(workspace / '.runtime/conversation_logs')

        result = subprocess.run(
            [sys.executable, str(archive_directory / 'service.py'), 'print-unit'],
            cwd=self.root,
            env={**os.environ, 'CLAUDE_CONFIG_DIR': str(self.claude), 'CODEX_HOME': str(self.codex)},
            check=True, capture_output=True, text=True,
        )
        exec_start = next(line.split('=', 1)[1] for line in result.stdout.splitlines()
                          if line.startswith('ExecStart='))
        self.assertEqual(shlex.split(exec_start), [
            '/bin/bash', str(archive_directory / 'run_archive.sh'),
            '--claude-home', str(self.claude), '--codex-home', str(self.codex), 'watch',
        ])

    def test_one_conversation_one_beijing_folder_resume_adds_without_duplicates(self):
        path = self.claude_file()
        one = self.claude_row()
        self.write(path, [one])
        self.assertFalse(self.writer.sync()['errors'])
        folder = self.session('claude')['folder']
        self.assertTrue(folder.startswith('2026-11-06_10-03-04.123000_claude'))
        self.write(path, [one, self.claude_row('message-two', [{'type': 'thinking', 'thinking': '公开 thinking 二'}])], 'a')
        self.writer.sync()
        self.assertEqual(self.session('claude')['folder'], folder)
        result = self.md('claude')
        self.assertEqual(result.count('公开 thinking 一'), 1)
        self.assertEqual(result.count('公开 thinking 二'), 1)
        self.assertEqual(self.writer.sync()['updated_sessions'], 0)

    def test_codex_public_phase_and_images_exclude_private_reasoning_and_system(self):
        path = self.codex / 'sessions' / 'one.jsonl'
        rows = [self.codex_meta(),
                self.response(type='reasoning', summary=[{'text': 'SECRET_CHAIN'}], encrypted_content='SECRET_ENCRYPTED'),
                self.response(type='message', role='developer', content=[{'type': 'input_text', 'text': 'SECRET_SYSTEM'}]),
                self.response(type='message', role='assistant', channel='analysis', content=[{'type': 'output_text', 'text': 'SECRET_ANALYSIS'}]),
                self.response(type='message', role='assistant', phase='commentary', id='public-one', content=[{'type': 'output_text', 'text': '正在检查公开结果'}]),
                self.response(type='message', role='assistant', phase='final_answer', id='public-two', content=[{'type': 'output_text', 'text': '已完成'}]),
                self.response(type='function_call', call_id='call-one', name='robot_get_state', arguments='{"reason":"查看前方"}'),
                self.response(type='function_call_output', call_id='call-one', output=[{'type': 'input_image', 'image_url': IMAGE}])]
        self.write(path, rows)
        self.writer.sync()
        result = self.md('codex')
        self.assertIn('正在检查公开结果', result)
        self.assertIn('已完成', result)
        self.assertIn('查看前方', result)
        self.assertIn('call-one', result)
        folder = self.output / self.session('codex')['folder']
        images = list((folder / 'images').iterdir())
        self.assertEqual(len(images), 1)
        self.assertEqual(images[0].read_bytes(), PNG)
        for file in folder.iterdir():
            if file.is_file():
                self.assertNotIn('SECRET_', file.read_text())
        event_texts = '\n'.join(row[0] for row in self.writer.db.execute('SELECT text FROM events'))
        self.assertNotIn('SECRET_', event_texts)

    def test_wrapped_tool_and_image_have_readable_names_and_folded_call_ids(self):
        name = 'mcp__longan_robot__robot_observe'
        script = ('const r = await tools.' + name +
                  '({sources:["pocket3_hd","camera_state","map_fused"],'
                  'include_state:true,reason:"确认门前环境",api_key:"SECRET_KEY"});'
                  'for (const c of r.content) if(c.type==="image") image(c);')
        self.write(self.codex / 'sessions/one.jsonl', [self.codex_meta(),
            self.response(type='custom_tool_call', call_id='visible-call', name='exec', input=script),
            self.response(type='custom_tool_call_output', call_id='visible-call',
                          output=[{'type': 'input_image', 'image_url': IMAGE}])])
        self.assertFalse(self.writer.sync()['errors'])
        result = self.md('codex')
        self.assertIn('观察周围环境', result)
        self.assertIn('Pocket 3', result)
        self.assertIn('确认门前环境', result)
        self.assertNotIn('SECRET_KEY', result)
        self.assertNotIn('const r =', result)
        events = [json.loads(line) for line in self.md('codex', '公开事件.jsonl').splitlines()]
        self.assertEqual(len(events), 2)
        for event in events:
            self.assertEqual(event['tool']['call_id'], 'visible-call')
            self.assertEqual(event['tool']['name'], 'exec')
            self.assertEqual(event['tool']['calls'][0]['name'], name)
            self.assertIn(name, event['text'])
        self.assertEqual(events[1]['tool']['role'], 'result')
        without_details = module.re.sub(r'<details>.*?</details>', '', result, flags=module.re.S)
        self.assertNotIn('visible-call', without_details)
        self.assertEqual(result.count('visible-call'), 2)

    def test_result_links_survive_restart_late_calls_and_reused_ids_in_other_sessions(self):
        one = self.codex / 'sessions/one.jsonl'
        two = self.codex / 'sessions/two.jsonl'
        output = self.response(type='function_call_output', call_id='shared-id',
                               output=[{'type': 'input_image', 'image_url': IMAGE}])
        self.write(one, [self.codex_meta('codex-one'), output])
        self.write(two, [self.codex_meta('codex-two'),
            self.response(type='function_call', call_id='shared-id', name='robot_status', arguments='{}'), output])
        self.writer.sync()
        self.writer.close()
        self.writer = module.Archive(self.output, self.workspace, self.claude, self.codex)
        self.write(one, [self.response(type='function_call', call_id='shared-id',
                                     name='robot_observe', arguments='{}')], 'a')
        self.assertFalse(self.writer.sync()['errors'])
        for sid, expected, unwanted in [('codex-one', 'robot_observe', 'robot_status'),
                                        ('codex-two', 'robot_status', 'robot_observe')]:
            session = self.writer.db.execute('SELECT * FROM sessions WHERE sid=?', (sid,)).fetchone()
            directory = self.output / session['folder']
            events = [json.loads(line) for line in (directory / '公开事件.jsonl').read_text().splitlines()]
            image = next(event for event in events if event['kind'] == 'image')
            self.assertEqual(image['tool']['calls'][0]['name'], expected)
            self.assertIn(expected, image['text'])
            self.assertNotIn(unwanted, (directory / '对话记录.md').read_text())
            self.assertEqual(len(events), 2)
        self.assertEqual(self.writer.sync()['updated_sessions'], 0)

    def test_old_schema_backfills_tool_metadata_without_reprocessing_images_or_usage(self):
        path = self.codex / 'sessions/one.jsonl'
        script = 'await tools.mcp__longan_robot__robot_observe({sources:["pocket3_hd"]});'
        self.write(path, [self.codex_meta(),
            self.response(type='message', role='user', id='old-user',
                          content=[{'type': 'input_text', 'text': '旧消息保留'}]),
            self.response(type='custom_tool_call', call_id='old-call', name='exec', input=script),
            self.response(type='custom_tool_call_output', call_id='old-call',
                          output=[{'type': 'input_image', 'image_url': IMAGE}]),
            {'type': 'event_msg', 'timestamp': '2026-11-06T02:04:00Z', 'payload': {
                'type': 'token_count', 'info': {'total_token_usage': {'total_tokens': 999}}}}])
        folder = '2026-11-06_10-03-04.123000_codex'
        directory = self.output / folder
        (directory / 'images').mkdir(parents=True)
        checksum = module.hashlib.sha256(PNG).hexdigest()
        image_path = 'images/' + checksum + '.png'
        (directory / image_path).write_bytes(PNG)
        image_time = (directory / image_path).stat().st_mtime_ns
        pictures = [{'path': image_path, 'sha256': checksum,
                     'source': 'transcript_image', 'bytes': len(PNG)}]
        self.writer.close()
        db = sqlite3.connect(str(self.output / '.index.sqlite3'))
        db.executescript('''
            DROP TABLE sources;
            DROP TABLE events;
            CREATE TABLE sources(path TEXT PRIMARY KEY, device INTEGER, inode INTEGER,
                                 offset INTEGER, provider TEXT, sid TEXT);
            CREATE TABLE events(seq INTEGER PRIMARY KEY AUTOINCREMENT, provider TEXT,
                sid TEXT, event_key TEXT, stamp TEXT, kind TEXT, text TEXT, images TEXT,
                UNIQUE(provider,sid,event_key));
        ''')
        db.execute('INSERT INTO sessions VALUES (?,?,?,?,?,?)',
                   ('codex', 'codex-one', '2026-11-06T02:03:04.123Z', folder, 3, 3))
        stat = path.stat()
        db.execute('INSERT INTO sources VALUES (?,?,?,?,?,?)',
                   (str(path), stat.st_dev, stat.st_ino, stat.st_size, 'codex', 'codex-one'))
        for key, kind, text, images in [
                ('message:old-user', 'user', '旧消息保留', []),
                ('call:old-call', 'tool', 'exec\n\n调用标识：old-call', []),
                ('result:old-call', 'image', '工具返回图片；调用标识：old-call', pictures)]:
            db.execute('INSERT INTO events(provider,sid,event_key,stamp,kind,text,images) VALUES (?,?,?,?,?,?,?)',
                       ('codex', 'codex-one', key, '2026-11-06T02:04:00Z', kind, text, json.dumps(images)))
        usage = json.dumps({'tokens': {'total_tokens': 123}, 'source': 'client_snapshot'})
        db.execute('INSERT INTO usage VALUES (?,?,?,?,?)',
                   ('codex', 'codex-one', 'codex_latest', '2026-11-06T02:04:00Z', usage))
        db.commit()
        db.close()
        self.writer = module.Archive(self.output, self.workspace, self.claude, self.codex)
        with mock.patch.object(self.writer, 'images', side_effect=AssertionError('old images must not be reread')):
            self.assertFalse(self.writer.sync()['errors'])
        self.assertIn('robot_observe', self.md('codex'))
        self.assertEqual(self.md('codex').count('旧消息保留'), 1)
        self.assertEqual(self.writer.db.execute('SELECT COUNT(*) FROM events').fetchone()[0], 3)
        self.assertEqual(self.writer.db.execute('SELECT data FROM usage').fetchone()[0], usage)
        self.assertEqual((directory / image_path).read_bytes(), PNG)
        self.assertEqual((directory / image_path).stat().st_mtime_ns, image_time)
        self.assertEqual(len(list((directory / 'images').iterdir())), 1)
        events = [json.loads(line) for line in self.md('codex', '公开事件.jsonl').splitlines()]
        self.assertEqual(events[-1]['images'], pictures)
        self.assertEqual(events[-1]['tool']['calls'][0]['name'], 'mcp__longan_robot__robot_observe')
        markdown_time = (directory / '对话记录.md').stat().st_mtime_ns
        with mock.patch.object(self.writer, 'codex', side_effect=AssertionError('completed backfill must not replay')):
            self.assertEqual(self.writer.sync()['updated_sessions'], 0)
        self.assertEqual((directory / '对话记录.md').stat().st_mtime_ns, markdown_time)

    def test_claude_tool_images_link_to_named_call(self):
        self.write(self.claude_file(), [self.claude_row(content=[
            {'type': 'tool_use', 'id': 'claude-image', 'name': 'Read', 'input': {'file_path': 'frame.png'}},
            {'type': 'tool_result', 'tool_use_id': 'claude-image', 'content': [
                {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/png',
                                           'data': base64.b64encode(PNG).decode()}}]}])])
        self.assertFalse(self.writer.sync()['errors'])
        events = [json.loads(line) for line in self.md('claude', '公开事件.jsonl').splitlines()]
        self.assertEqual(len(events), 2)
        self.assertEqual(events[-1]['tool']['call_id'], 'claude-image')
        self.assertEqual(events[-1]['tool']['calls'][0]['name'], 'Read')
        self.assertIn('读取文件', events[-1]['text'])
        self.assertEqual(self.md('claude').count('claude-image'), 2)

    def test_claude_thinking_and_tool_images_exclude_signature_and_redaction(self):
        rows = [self.claude_row(content=[
            {'type': 'thinking', 'thinking': '可见思考', 'signature': 'SECRET_SIGNATURE'},
            {'type': 'redacted_thinking', 'data': 'SECRET_REDACTED'},
            {'type': 'text', 'text': '答复'},
            {'type': 'tool_use', 'name': 'Read', 'input': {'path': '/tmp/private', 'api_key': 'SECRET_KEY'}},
            {'type': 'tool_result', 'tool_use_id': 'image-call', 'content': [
                {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/png', 'data': base64.b64encode(PNG).decode()}}]}]),
            dict(type='api-request-blob', sessionId='claude-one', message={'text': 'SECRET_REQUEST'})]
        self.write(self.claude_file(), rows)
        self.writer.sync()
        result = self.md('claude')
        self.assertIn('可见思考', result)
        self.assertIn('images/', result)
        self.assertNotIn('SECRET_', result)

    def test_partial_line_is_consumed_only_after_newline_arrives(self):
        path = self.claude_file()
        self.write(path, [self.claude_row()])
        self.writer.sync()
        second = json.dumps(self.claude_row('second', [{'type': 'thinking', 'thinking': '第二轮'}]))
        with path.open('a') as stream:
            stream.write(second[:30])
        self.writer.sync()
        self.assertNotIn('第二轮', self.md('claude'))
        with path.open('a') as stream:
            stream.write(second[30:] + '\n')
        self.writer.sync()
        self.assertEqual(self.md('claude').count('第二轮'), 1)

    def test_replaced_or_truncated_source_is_deduplicated(self):
        path = self.claude_file()
        first = self.claude_row()
        self.write(path, [first])
        self.writer.sync()
        path.unlink()
        self.write(path, [first, self.claude_row('second', [{'type': 'thinking', 'thinking': '追加'}])])
        self.writer.sync()
        self.assertEqual(self.md('claude').count('公开 thinking 一'), 1)
        self.assertEqual(self.md('claude').count('追加'), 1)

    def test_subagent_and_other_workspace_sessions_are_not_imported(self):
        for number, metadata in enumerate([
                self.codex_meta(source={'subagent': {'thread_spawn': {}}}),
                self.codex_meta(cwd='/different/workspace')]):
            self.write(self.codex / 'sessions' / (str(number) + '.jsonl'), [metadata])
        self.writer.sync()
        self.assertEqual(self.writer.db.execute('SELECT COUNT(*) FROM sessions').fetchone()[0], 0)

    def test_two_providers_and_same_timestamp_sessions_do_not_merge(self):
        self.write(self.claude_file(), [self.claude_row()])
        self.write(self.codex / 'sessions/one.jsonl', [self.codex_meta('codex-one')])
        self.write(self.codex / 'sessions/two.jsonl', [self.codex_meta('codex-two')])
        self.writer.sync()
        folders = [row[0] for row in self.writer.db.execute('SELECT folder FROM sessions')]
        self.assertEqual(len(set(folders)), 3)

    def test_saved_frame_copies_exact_bytes_missing_and_external_paths_are_reported(self):
        saved = self.workspace / 'saved.png'
        saved.write_bytes(PNG)
        session = self.writer.session('claude', 'claude-one', '2026-11-06T02:03:04Z')
        result = self.writer.images({'information_archive': {'image_path': str(saved),
            'missing': str(self.workspace / 'missing.png'), 'external': str(self.root / 'external.png')}}, session)
        self.assertEqual(sum(bool(item.get('missing')) for item in result), 2)
        copy = next(item for item in result if item.get('path'))
        saved.write_bytes(b'now changed')
        self.assertEqual((self.output / session['folder'] / copy['path']).read_bytes(), PNG)

    def test_duplicate_image_blocks_share_one_file_but_keep_both_events(self):
        session = self.writer.session('codex', 'codex-one', '2026-11-06T02:03:04Z')
        block = {'type': 'input_image', 'image_url': IMAGE}
        pictures = self.writer.images([block, block], session)
        self.assertEqual(len(pictures), 1)
        self.writer.add_event(session, 'one', '', 'image', images=pictures)
        self.writer.add_event(session, 'two', '', 'image', images=pictures)
        self.writer.sync()
        self.assertEqual(self.md('codex').count('![调用图片]'), 2)
        self.assertEqual(len(list((self.output / session['folder'] / 'images').iterdir())), 1)

    def test_image_names_sort_by_beijing_event_time_and_same_event_order(self):
        later_data, later = picture(0)
        earlier_data, earlier = picture(64)
        saved_data, _ = picture(128)
        saved = self.workspace / 'frame.png'
        saved.write_bytes(saved_data)
        one = self.response(type='message', role='user', id='later', content=[later])
        one['timestamp'] = '2026-11-05T16:00:00.000001Z'
        two = self.response(type='function_call_output', call_id='earlier', output=[earlier,
                            {'information_archive': {'images': [{'path': str(saved)}]}}])
        two['timestamp'] = '2026-11-05T23:59:59.999999+08:00'
        self.write(self.codex / 'sessions/one.jsonl', [self.codex_meta(), one, two])
        self.writer.sync()
        folder = self.output / self.session('codex')['folder']
        files = sorted((folder / 'images').iterdir())
        self.assertEqual([path.read_bytes() for path in files], [earlier_data, saved_data, later_data])
        self.assertTrue(files[0].name.startswith('2026-11-05_23-59-59.999999_000002_'))
        self.assertTrue(files[1].name.startswith('2026-11-05_23-59-59.999999_000003_'))
        self.assertTrue(files[2].name.startswith('2026-11-06_00-00-00.000001_000001_'))
        events = [json.loads(line) for line in (folder / '公开事件.jsonl').read_text().splitlines()]
        for event in events:
            for image in event['images']:
                self.assertTrue((folder / image['path']).is_file())
                self.assertIn('](' + image['path'] + ')', self.md('codex'))
                self.assertEqual(module.hashlib.sha256((folder / image['path']).read_bytes()).hexdigest(), image['sha256'])

    def test_dated_image_names_and_dedup_survive_restart_and_source_replay(self):
        path = self.codex / 'sessions/one.jsonl'
        first_data, first = picture(0)
        second_data, second = picture(64)
        one = self.response(type='message', role='user', id='one', content=[first])
        self.write(path, [self.codex_meta(), one])
        self.writer.sync()
        folder = self.output / self.session('codex')['folder']
        original = next((folder / 'images').iterdir())
        self.writer.close()
        self.writer = module.Archive(self.output, self.workspace, self.claude, self.codex)
        two = self.response(type='message', role='user', id='two', content=[second])
        repeated = self.response(type='message', role='user', id='repeat', content=[first])
        repeated['timestamp'] = '2026-11-07T02:04:00Z'
        path.unlink()
        self.write(path, [self.codex_meta(), one, two, repeated])
        self.writer.sync()
        files = sorted((folder / 'images').iterdir())
        self.assertEqual(files[0], original)
        self.assertEqual([p.read_bytes() for p in files], [first_data, second_data])
        self.assertTrue(files[1].name.startswith('2026-11-06_10-04-00.000000_000002_'))
        self.assertEqual(self.md('codex').count('](images/' + original.name + ')'), 2)
        self.assertEqual(self.writer.sync()['updated_sessions'], 0)

    def test_legacy_image_paths_remain_valid_when_new_images_get_dates(self):
        session = self.writer.session('codex', 'codex-one', '2026-11-06T02:03:04Z')
        folder = self.output / session['folder']
        legacy = folder / 'images' / (module.hashlib.sha256(PNG).hexdigest() + '.png')
        legacy.write_bytes(PNG)
        pictures = self.writer.images({'type': 'input_image', 'image_url': IMAGE}, session, '2026-11-08T02:00:00Z')
        self.assertEqual(pictures[0]['path'], 'images/' + legacy.name)
        self.writer.add_event(session, 'old', '', 'image', images=pictures)
        data, block = picture(64)
        new = self.writer.images(block, session, '2026-11-08T02:00:00Z')
        self.writer.add_event(session, 'new', '2026-11-08T02:00:00Z', 'image', images=new)
        self.writer.sync()
        self.assertEqual(legacy.read_bytes(), PNG)
        self.assertIn('](images/' + legacy.name + ')', self.md('codex'))
        self.assertTrue(Path(new[0]['path']).name.startswith('2026-11-08_10-00-00.000000_000002_'))
        self.assertEqual((folder / new[0]['path']).read_bytes(), data)

    def test_claude_image_event_time_and_missing_time_are_explicit(self):
        self.write(self.claude_file(), [self.claude_row(content=[
            {'type': 'tool_result', 'content': [{'type': 'image', 'source': {
                'type': 'base64', 'media_type': 'image/png', 'data': base64.b64encode(PNG).decode()}}]}])])
        self.writer.sync()
        session = self.session('claude')
        files = list((self.output / session['folder'] / 'images').iterdir())
        self.assertTrue(files[0].name.startswith('2026-11-06_10-03-04.123000_000001_'))
        _, block = picture(64)
        unknown = self.writer.images(block, session, 'invalid timestamp')
        self.assertTrue(Path(unknown[0]['path']).name.startswith('undated_000002_'))

    def test_quota_snapshot_is_not_invented_or_confused_with_token_usage(self):
        self.write(self.codex / 'sessions/one.jsonl', [self.codex_meta(),
            {'type': 'event_msg', 'timestamp': '2026-11-06T02:04:00Z', 'payload': {
                'type': 'token_count', 'info': {'total_token_usage': {'input_tokens': 123, 'output_tokens': 45, 'api_key': 'SECRET_KEY'}},
                'rate_limits': {'primary': {'used_percent': 10, 'window_minutes': 300, 'resets_at': 200}, 'authorization': 'SECRET_AUTH'}}}])
        self.writer.sync()
        data = json.loads((self.output / self.session('codex')['folder'] / '用量与额度.json').read_text())
        snapshot = data['snapshots'][0]['data']
        self.assertFalse(data['live_account_query'])
        self.assertEqual(snapshot['rate_limits']['primary']['used_percent'], 10)
        self.assertEqual(snapshot['tokens']['input_tokens'], 123)
        self.assertNotIn('SECRET_', json.dumps(data))

    def test_failed_render_is_retried_after_process_restart_with_committed_offsets(self):
        path = self.claude_file()
        self.write(path, [self.claude_row()])
        self.writer.sync()
        self.write(path, [self.claude_row('two', [{'type': 'thinking', 'thinking': '重启后可见'}])], 'a')
        with mock.patch.object(self.writer, 'render', side_effect=OSError('disk failure')):
            with self.assertRaises(OSError):
                self.writer.sync()
        self.writer.close()
        self.writer = module.Archive(self.output, self.workspace, self.claude, self.codex)
        self.writer.sync()
        self.assertIn('重启后可见', self.md('claude'))

    def test_older_usage_cannot_replace_newer_and_missing_limits_keep_observation_time(self):
        session = self.writer.session('codex', 'codex-one', '2026-11-06T02:03:04Z')
        def token_row(when, percent):
            return {'type': 'event_msg', 'timestamp': when, 'payload': {'type': 'token_count',
                    'info': {'total_token_usage': {'input_tokens': 123}},
                    'rate_limits': None if percent is None else {'primary': {'used_percent': percent}}}}
        self.writer.codex(session, token_row('2026-11-06T04:00:00Z', 20))
        self.writer.codex(session, token_row('2026-11-06T03:00:00Z', 5))
        self.writer.codex(session, token_row('2026-11-06T05:00:00Z', None))
        row = self.writer.db.execute("SELECT stamp,data FROM usage WHERE usage_key='codex_limits'").fetchone()
        self.assertEqual(row['stamp'], '2026-11-06T04:00:00Z')
        self.assertEqual(json.loads(row['data'])['rate_limits']['primary']['used_percent'], 20)

    def test_file_permissions_and_unchanged_md_not_rewritten(self):
        self.write(self.claude_file(), [self.claude_row()])
        self.writer.sync()
        path = self.output / self.session('claude')['folder'] / '对话记录.md'
        before = path.stat().st_mtime_ns
        self.writer.sync()
        self.assertEqual(path.stat().st_mode & 0o777, 0o600)
        self.assertEqual(path.stat().st_mtime_ns, before)

    def test_corrupt_record_is_marked_once_and_later_records_continue(self):
        path = self.claude_file()
        self.write(path, [self.claude_row()])
        with path.open('a') as stream:
            stream.write('{invalid json}\n')
        self.write(path, [self.claude_row('later', [{'type': 'thinking', 'thinking': '缺口后的内容'}])], 'a')
        report = self.writer.sync()
        self.assertEqual(len(report['errors']), 1)
        self.assertIn('记录缺口', self.md('claude'))
        self.assertIn('缺口后的内容', self.md('claude'))
        self.writer.sync()
        self.assertEqual(self.md('claude').count('记录缺口'), 1)

    def test_resume_in_another_file_keeps_one_session_and_records_both_sources(self):
        meta = self.codex_meta()
        first = self.codex / 'sessions/a.jsonl'
        second = self.codex / 'sessions/b.jsonl'
        self.write(first, [meta])
        self.writer.sync()
        self.write(second, [meta])
        self.writer.sync()
        session = self.session('codex')
        manifest = json.loads((self.output / session['folder'] / 'session.json').read_text())
        self.assertEqual(set(manifest['sources']), {str(first), str(second)})
        self.assertEqual(self.writer.db.execute('SELECT COUNT(*) FROM sessions').fetchone()[0], 1)

    def test_background_watch_updates_markdown_without_invoking_a_model(self):
        path = self.claude_file()
        self.write(path, [self.claude_row()])
        command = [sys.executable, str(Path(module.__file__)), '--root', str(self.output),
                   '--workspace', str(self.workspace), '--claude-home', str(self.claude),
                   '--codex-home', str(self.codex), '--interval', '0.5']
        child = subprocess.Popen(command + ['watch'], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
        try:
            deadline = time.monotonic() + 5
            while not list(self.output.glob('*/对话记录.md')) and time.monotonic() < deadline:
                time.sleep(0.05)
            files = list(self.output.glob('*/对话记录.md'))
            self.assertEqual(len(files), 1)
            before = files[0].stat().st_size
            duplicate = subprocess.run(command + ['sync'], capture_output=True, text=True, timeout=5)
            self.assertEqual(duplicate.returncode, 1)
            self.write(path, [self.claude_row('next', [{'type': 'thinking', 'thinking': '后台自动追加'},
                {'type': 'image', 'source': {'type': 'base64', 'media_type': 'image/png', 'data': base64.b64encode(PNG).decode()}}])], 'a')
            deadline = time.monotonic() + 5
            while '后台自动追加' not in files[0].read_text() and time.monotonic() < deadline:
                time.sleep(0.05)
            self.assertIn('后台自动追加', files[0].read_text())
            self.assertIn('![调用图片]', files[0].read_text())
            self.assertGreater(files[0].stat().st_size, before)
            self.assertEqual(len(list(self.output.glob('*/对话记录.md'))), 1)
            status = module.status(self.output)
            self.assertTrue(status['fresh'])
            self.assertEqual(status['model_calls'], 0)
        finally:
            child.terminate()
            _, errors = child.communicate(timeout=5)
        self.assertEqual(child.returncode, 0, errors.decode())
        self.assertFalse(module.status(self.output)['running'])


if __name__ == '__main__':
    unittest.main()
