"""Loopback tunnel discovery must reject stale or unrelated listeners."""
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
import task_tool_api as api


class EndpointTest(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.home=Path(self.tmp.name)
        self.path=self.home/'.cache/g1-spatial-tasks/endpoint.json'
        self.path.parent.mkdir(parents=True)
        self.record=dict(url='http://127.0.0.1:9229',nonce='a'*32,serial='1421426022480')
        self.path.write_text(json.dumps(self.record))
        self.h=patch.object(api.Path,'home',return_value=self.home);self.h.start()
        self.e=patch.dict(api.os.environ,{},clear=True);self.e.start()

    def tearDown(self):
        self.e.stop();self.h.stop();self.tmp.cleanup()

    def health(self,nonce):
        return io.BytesIO(json.dumps(dict(service='g1-spatial-task',instance_nonce=nonce)).encode())

    def test_dynamic_endpoint_is_reread_over_legacy_default(self):
        with patch.dict(api.os.environ,G1_SPATIAL_TASK_URL='http://127.0.0.1:9228'), \
                patch.object(api,'build_opener') as factory:
            factory.return_value.open.side_effect=[self.health('a'*32),self.health('b'*32)]
            self.assertEqual(api.task_endpoint(),('http://127.0.0.1:9229','a'*32))
            self.record.update(url='http://127.0.0.1:9230',nonce='b'*32)
            self.path.write_text(json.dumps(self.record))
            self.assertEqual(api.task_endpoint(),('http://127.0.0.1:9230','b'*32))

    def test_stale_nonce_is_rejected_without_fallback(self):
        with patch.object(api,'build_opener') as factory:
            factory.return_value.open.return_value=self.health('old')
            with self.assertRaisesRegex(ValueError,'task_instance_changed'):
                api.task_endpoint()
            self.assertEqual(factory.return_value.open.call_count,1)

    def test_offline_selected_endpoint_is_rejected(self):
        with patch.object(api,'build_opener') as factory:
            factory.return_value.open.side_effect=OSError('offline')
            with self.assertRaisesRegex(ValueError,'selected reverse tunnel is offline'):
                api.task_endpoint()

    def test_invalid_host_port_serial_or_nonce_never_queried(self):
        for key,value in [('url','http://other:9229'),('url','http://127.0.0.1:9240'),
                          ('serial','another-robot'),('nonce','short')]:
            self.path.write_text(json.dumps(dict(self.record,**{key:value})))
            with patch.object(api,'build_opener') as factory:
                with self.assertRaisesRegex(ValueError,'invalid_task_endpoint'):
                    api.task_endpoint()
                factory.assert_not_called()

    def test_missing_file_preserves_default_and_explicit_override(self):
        self.path.unlink()
        self.assertEqual(api.task_endpoint(),('http://127.0.0.1:9228',None))
        with patch.dict(api.os.environ,G1_SPATIAL_TASK_URL_OVERRIDE='http://127.0.0.1:9231'):
            self.assertEqual(api.task_endpoint(),('http://127.0.0.1:9231',None))

    def test_reply_must_match_verified_instance(self):
        response=io.BytesIO(b'{"content":[]}')
        response.headers={'X-Spatial-Instance':'different'}
        with patch.object(api,'task_endpoint',return_value=('http://127.0.0.1:9229','a'*32)), \
                patch.object(api,'build_opener') as factory:
            factory.return_value.open.return_value=response
            with self.assertRaisesRegex(ValueError,'task_instance_changed'):
                api.call_task('get_spatial_marks',{})
            request=factory.return_value.open.call_args.args[0]
            self.assertEqual(request.get_header('X-spatial-instance'),'a'*32)


if __name__=='__main__':
    unittest.main()
