"""Exercise the installed, wired G1 stdio MCP. Only this probe's unique task is modified."""
import argparse
import base64
import io
import json
import queue
import subprocess
import threading
import time
import uuid
from pathlib import Path

import numpy as np
from PIL import Image


class Client:
    def __init__(self, host, wrapper):
        self.process = subprocess.Popen(['ssh','-o','BatchMode=yes',host,'bash '+wrapper],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=None)
        self.responses = queue.Queue()
        def collect():
            for line in self.process.stdout:
                if line.strip().startswith(b'{'):
                    self.responses.put(json.loads(line))
            self.responses.put(None)
        threading.Thread(target=collect,daemon=True).start()
        self.seq = 0

    def rpc(self, method, params):
        self.seq += 1
        self.process.stdin.write((json.dumps(dict(jsonrpc='2.0',id=self.seq,method=method,params=params))+'\n').encode())
        self.process.stdin.flush()
        reply = self.responses.get(timeout=65)
        if reply is None or reply.get('id') != self.seq or 'error' in reply:
            raise RuntimeError(str(reply)[:400])
        return reply['result']

    def call(self, name, **args):
        t = time.monotonic()
        response = self.rpc('tools/call',dict(name=name,arguments=args))
        if response.get('isError'):
            raise ValueError(response['content'][0]['text'])
        blocks = response['content']
        return json.loads(blocks[0]['text']), blocks[1:], round(time.monotonic()-t,3)

    def close(self):
        self.process.stdin.close()
        try:
            self.process.wait(timeout=8)
        except subprocess.TimeoutExpired:
            self.process.terminate()


def run(args):
    client = Client(args.host,args.wrapper)
    task = 'spatial-probe-'+uuid.uuid4().hex[:12]
    report = dict(task=task, host=args.host, wrapper=args.wrapper, views={}, checks={})
    args.out.mkdir(parents=True,exist_ok=True)
    names = ['contact','reference','approach']
    def picture(label, tool='get_spatial_view', **kw):
        for _ in range(14):
            data, images, elapsed = client.call(tool, **kw)
            view = data['front_view'] if tool=='get_scene_overview' else data
            if view.get('status') == 'ok':
                break
            time.sleep(.45)
        else:
            raise RuntimeError('view unavailable '+str(view)[:400])
        assert len(images) == (2 if kw.get('depth') else 1)
        for i, image in enumerate(images):
            png = base64.b64decode(image['data'],validate=True)
            with Image.open(io.BytesIO(png)) as decoded:
                decoded.load()
                assert decoded.size==tuple(view['size'])
            (args.out/(label+('-depth' if i else '')+'.png')).write_bytes(png)
        assert view['source_points'] > 8192 and view['sampling']=='all_selected_points'
        report['views'][label] = {k:view[k] for k in ('size','session','source_points','submitted_points','body',
            'valid_pixels','projected_points','geometry_version','marks','sampling','refined_points','surface_model_count') if k in view}
        report['views'][label]['roundtrip_s'] = elapsed
        return view
    try:
        client.rpc('initialize',dict(protocolVersion='2025-03-26',capabilities={},clientInfo=dict(name='acceptance',version='1')))
        tools = client.rpc('tools/list',{})['tools']
        report['tools'] = [t['name'] for t in tools]
        assert {'get_spatial_view','sample_spatial_view','set_spatial_marks','get_spatial_marks','remove_spatial_marks'}.issubset(report['tools'])
        view = picture('chest',view='chest',depth=True,anchors=True,geometry='raw')
        assert len(view['anchors'])>=2
        first, second = view['anchors'][:2]
        hits = client.call('sample_spatial_view',view_ref=view['view_ref'],pixels=[a['view_pixel'] for a in (first,second)])[0]
        for anchor,hit in zip((first,second),hits['samples']):
            assert hit['selectable'] and np.array_equal(hit['position_m'],anchor['map_xyz'])
        report['checks']['same_view_pixel_xyz'] = True
        args_set=dict(task=task,request_id='initial',marks=[
            dict(name='contact',view_ref=view['view_ref'],pixel=first['view_pixel'],normal=[-1,0,0]),
            dict(name='reference',mode='fixed',view_ref=view['view_ref'],pixel=second['view_pixel']),
            dict(name='approach',mode='relative',parent='contact',normal_offset_m=.06)])
        original = client.call('set_spatial_marks',**args_set)[0]
        repeat = client.call('set_spatial_marks',**args_set)[0]
        assert repeat==original
        report['checks']['atomic_batch_and_retry'] = True
        picture('overview',view='overview',task=task,geometry='refined',width=960,height=640)
        directed=picture('directed',view='look_at',target='contact',task=task,depth=True,
                         depth_encoding='millimetres_u16',environment_only=True)
        width,height=directed['size']
        region=client.call('sample_spatial_view',view_ref=directed['view_ref'],rect=[0,0,width-1,height-1])[0]
        depths=np.asarray(Image.open(args.out/'directed-depth.png'))
        assert region['region']['environment_pixels']==int(np.count_nonzero(depths))
        for hit in region['samples']:
            u,v=hit['pixel']
            assert abs(int(depths[v,u])*.001-hit['depth_m'])<=.000501
        report['checks']['metric_image_and_region']=region['region']
        picture('top',view='top',task=task,width=640,height=480)
        legacy = picture('legacy-front','get_scene_overview',front_view=True,limit=8)
        assert legacy['anchor_kind']=='measured_geometry_search_seeds' and len(legacy['anchors'])>=2
        report['checks']['legacy_full_image'] = True
        for frame in ('map','base','body/R_hand_base_link','body/L_hand_base_link'):
            for _ in range(10):
                result = client.call('get_spatial_marks',task=task,names=names,frame=frame,
                                     pairs=[['contact','approach']],diagnostics=(frame=='map'),
                                     body_time_basis='scan_aligned' if frame.startswith('body/') else 'live')[0]
                if all(m.get('position_m') for m in result['marks']):
                    break
                time.sleep(.12)
            else:
                raise RuntimeError('frame unavailable '+str(result)[:450])
            assert abs(result['relations'][0]['distance_m']-.06)<1e-7
            report['checks'][frame] = {'states':[m['state'] for m in result['marks']],
                'frame_observation':result['frame_observation'],
                'distance_m':result['relations'][0]['distance_m'], 'contact_position_m':result['marks'][0]['position_m']}
            if frame=='map':
                report['checks']['surface_observation'] = result['marks'][0].get('details',{})
        assert client.call('sample_spatial_view',view_ref='expired',pixels=[[0,0]])[0]['status']=='view_expired'
        report['checks']['expired_view'] = True
    finally:
        try:
            result = client.call('remove_spatial_marks',task=task,names=names,dependents='cascade')[0]
            report['checks']['cleanup'] = result['removed']
        finally:
            client.close()
            (args.out/'acceptance.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')
    print(json.dumps({k:{'points':v['source_points'],'seconds':v['roundtrip_s']} for k,v in report['views'].items()}))


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='g1-15-wired')
    parser.add_argument('--wrapper',default='~/astra-navigation/robot_stack.sh spatial-mcp')
    parser.add_argument('--out',required=True,type=Path)
    run(parser.parse_args())

