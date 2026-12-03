"""Measure a passive live A/B/A run. Start LIO first and source the package overlay."""
import argparse
import json
import os
import pathlib
import select
import signal
import subprocess
import threading
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from point_lio_enhance.msg import LioInfo
from rclpy.qos import qos_profile_sensor_data


def metrics(values):
    if not values:
        return None
    return {k:round(float(v),3) for k,v in
            zip(('min','p50','p95','max'),np.percentile(values,[0,50,95,100]))}


def usage(pid):
    d = {}
    try:
        for name in ('status','smaps_rollup'):
            for line in pathlib.Path('/proc',str(pid),name).read_text().splitlines():
                key,sep,value = line.partition(':')
                if key in ('VmRSS','VmHWM','Pss'):
                    d[key] = int(value.split()[0])*1024
        ticks = pathlib.Path('/proc',str(pid),'stat').read_text().rsplit(')',1)[1].split()
        d['cpu_ticks'] = int(ticks[11])+int(ticks[12])
    except (OSError,ValueError):
        pass
    return d


def tree(pid):
    found, pending = set(), [pid]
    while pending:
        current = pending.pop()
        if current in found:
            continue
        found.add(current)
        for path in pathlib.Path('/proc',str(current),'task').glob('*/children'):
            try:
                pending.extend(int(c) for c in path.read_text().split())
            except OSError:
                pass
    return sorted(found)


class StdioClient:
    def __init__(self, exe):
        self.p = subprocess.Popen([str(exe)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
                                  stderr=open('mcp-probe.log','w'),bufsize=0)
        self.seq = 0
        self.rpc('initialize',dict(protocolVersion='2025-06-18',capabilities={},
                                   clientInfo=dict(name='passive-probe',version='1')))
        self.write(dict(jsonrpc='2.0',method='notifications/initialized'))
        self.names = [v['name'] for v in self.rpc('tools/list')['tools']]

    def write(self,obj):
        self.p.stdin.write((json.dumps(obj)+'\n').encode())
        self.p.stdin.flush()

    def rpc(self,method,params=None):
        self.seq += 1
        self.write(dict(jsonrpc='2.0',method=method,id=self.seq,params=params or {}))
        if not select.select([self.p.stdout],[],[],10)[0]:
            raise RuntimeError('stdio timeout')
        line = self.p.stdout.readline()
        if not line:
            raise RuntimeError('stdio server exited')
        msg = json.loads(line)
        if msg.get('id') != self.seq or 'error' in msg:
            raise RuntimeError(str(msg))
        return msg['result']

    def tool(self,name,**args):
        result = self.rpc('tools/call',dict(name=name,arguments=args))
        if result.get('isError'):
            raise ValueError(result['content'][0]['text'])
        content = result['content']
        return json.loads(content[0]['text']),len(content[1].get('data','')) if len(content)>1 else 0

    def close(self):
        self.p.stdin.close()
        try:
            self.p.wait(5)
        except subprocess.TimeoutExpired:
            self.p.terminate()
            self.p.wait(5)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output',type=pathlib.Path)
    parser.add_argument('--baseline',type=float,default=20)
    parser.add_argument('--concurrent',type=float,default=75)
    args = parser.parse_args()
    rclpy.init()
    n = rclpy.create_node('spatial_memory_passive_measure')
    samples,diag = [],[]
    def info(m):
        samples.append((time.monotonic(),m.header.stamp.sec*1e9+m.header.stamp.nanosec,
                        bool(m.tracking_valid),m.time_process))
    def diagnostics(m):
        for s in m.status:
            diag.append((time.monotonic(),{v.key:v.value for v in s.values}))
    n.create_subscription(LioInfo,'/point_lio_enhance/lio_info',info,qos_profile_sensor_data)
    n.create_subscription(DiagnosticArray,'/spatial_memory/status',diagnostics,qos_profile_sensor_data)
    stop = threading.Event()
    def spin():
        while not stop.is_set():
            rclpy.spin_once(n,timeout_sec=.1)
    t = threading.Thread(target=spin)
    t.start()
    def window(begin,end):
        rows = [x for x in samples if begin<=x[0]<end]
        return dict(seconds=round(end-begin,3),frames=len(rows),valid=sum(int(x[2]) for x in rows),
                    receive_interval_ms=metrics(list(np.diff([x[0] for x in rows])*1000)),
                    source_interval_ms=metrics(list(np.diff([x[1] for x in rows])/1e6)),
                    reported_process=metrics([x[3] for x in rows]))
    exe = pathlib.Path(get_package_prefix('g1_spatial_memory'))/'lib/g1_spatial_memory'
    node,client = None,None
    out = dict(host=os.uname().machine,method='adjacent live baseline / concurrent / baseline; passive robot')
    try:
        wait = time.monotonic()+25
        while len(samples)<25 and time.monotonic()<wait:
            time.sleep(.1)
        if len(samples)<25:
            raise RuntimeError('LIO input unavailable')
        begin = time.monotonic()
        time.sleep(args.baseline)
        end = time.monotonic()
        out['baseline_before'] = window(begin,end)
        node = subprocess.Popen([str(exe/'spatial_memory_node')],stderr=open('node-probe.log','w'))
        client = StdioClient(exe/'spatial_memory_mcp')
        out['tools'] = client.names
        time.sleep(2)
        elapsed, snapshots, responses, fits = [], [], {}, []
        example = {}
        start = time.monotonic()
        it = 0
        while time.monotonic()-start < args.concurrent:
            if node.poll() is not None:
                raise RuntimeError('geometry node exited')
            kind = ['get_region','locate','get_history'][it%3] if example else 'get_region'
            kw = dict(frame='g1_base_link',center=[0,0,0],half_extent=[5,5,5],limit=12)
            if kind != 'get_region':
                kw = dict(session=example['session'],id=example['id'])
                if kind=='locate':
                    kw['frame']='g1_base_link'
            tick = time.monotonic()
            row,_ = client.tool(kind,**kw)
            elapsed.append((kind,(time.monotonic()-tick)*1000))
            responses[kind+':'+row['status']] = responses.get(kind+':'+row['status'],0)+1
            if kind=='get_region' and row.get('points') and not example:
                p = row['points'][0]
                example = dict(session=row['session'],id=p['id'],first_ns=p['first_ns'],
                               basis=p['position_basis'],visibility=p['visibility'])
            if os.environ.get('G1_PROBE_FIT')=='1' and kind=='get_region' and row.get('points') and it%12==0:
                center=row['points'][0]['position']
                sub,_=client.tool('get_region',frame='g1_base_link',center=[center[k] for k in 'xyz'],
                                  half_extent=[.10]*3,limit=128,fit_plane=True)
                fit=sub['plane_fit']
                assert fit['scope']=='returned_samples_only' and fit['sample_count']==len(sub['points'])
                fits.append(fit)
            if it%8==0:
                procs = dict(memory=usage(node.pid),mcp=usage(client.p.pid))
                snapshots.append(procs)
            it += 1
            time.sleep(.15)
        end = time.monotonic()
        out.update(concurrent=window(start,end),queries=responses,point_example=example,
                   query_ms={k:metrics([v for name,v in elapsed if name==k]) for k,_ in elapsed},
                   samples_process_bytes=snapshots,plane_fits=fits,
                   diagnostics=[d for t,d in diag if start<=t<=end][::5])
        if not example:
            raise RuntimeError('no measured point returned')
        out['last_diagnostic']=diag[-1][1] if diag else None
        out['sensor_publishers'] = {topic:n.count_publishers(topic)
                                    for topic,types in n.get_topic_names_and_types()
                                    if any(t in ('sensor_msgs/msg/JointState','sensor_msgs/msg/CameraInfo',
                                                 'sensor_msgs/msg/Image','tf2_msgs/msg/TFMessage') for t in types)}
    finally:
        if client:
            client.close()
        if node and node.poll() is None:
            node.send_signal(signal.SIGINT)
            try:
                node.wait(8)
            except subprocess.TimeoutExpired:
                node.terminate()
                node.wait(5)
        start=time.monotonic()
        time.sleep(args.baseline)
        out['baseline_after']=window(start,time.monotonic())
        stop.set()
        t.join(2)
        n.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(out,indent=2)+'\n')
    print(json.dumps({k:out[k] for k in ('baseline_before','concurrent','baseline_after','queries','query_ms')}))


if __name__=='__main__':
    main()
