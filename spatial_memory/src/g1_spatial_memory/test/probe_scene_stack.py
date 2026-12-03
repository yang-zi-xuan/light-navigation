"""Measure an already-running G1 geometry/body/HTTP stack; no camera or motion clients."""
import argparse
from collections import Counter, defaultdict
import json
import os
from pathlib import Path
import subprocess
import threading
import time
import urllib.request

import numpy as np
import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray
from point_lio_enhance.msg import LioInfo
from rclpy.qos import qos_profile_sensor_data
from probe_live import StdioClient, metrics, usage


COUNTERS=('points','point_pool_limit','bucket_cap','buckets','merged','bucket_rejected',
          'pool_rejected','coverage_reserve_rejected','new_bucket_replaced','measurement_renewed',
          'local_detail_replaced','capacity_replaced','forgotten','cleared','paired_frames','pose_gaps',
          'unpaired_evictions','input_budget_skipped','session_resets','invalid_tracking','dropped_service_replies')


def process_ids(directory,mcp,console):
    entries={}
    for p in Path('/proc').glob('[0-9]*'):
        try:
            entries[int(p.name)]=[os.fsdecode(x) for x in (p/'cmdline').read_bytes().split(b'\0') if x]
        except (PermissionError,FileNotFoundError,ProcessLookupError):
            pass
    def unique(predicate,name):
        pids=[]
        for pid,args in entries.items():
            if not predicate(args):
                continue
            try:
                env=(Path('/proc',str(pid),'environ')).read_bytes().split(b'\0')
            except (PermissionError,FileNotFoundError,ProcessLookupError):
                continue
            domain=next((v.split(b'=',1)[1] for v in env if v.startswith(b'ROS_DOMAIN_ID=')),b'0')
            if domain==os.fsencode(os.getenv('ROS_DOMAIN_ID','0')):
                pids.append(pid)
        if len(pids)!=1:
            raise RuntimeError('expected one %s PID, found %s'%(name,pids))
        return pids[0]
    out={'mcp':mcp}
    for k,exe in [('geometry','spatial_memory_node'),('body','g1_body_model'),('http','spatial_scene_bridge')]:
        out[k]=unique(lambda a:any(v.endswith('/lib/g1_spatial_memory/'+exe) for v in a[:2]),k)
    out['lio']=unique(lambda a:a and Path(a[0]).name=='point_lio_enhance_node','lio')
    out['launch']=int(Path('/proc',str(out['geometry']),'stat').read_text().rsplit(')',1)[1].split()[1])
    if 'g1_spatial_memory' not in entries.get(out['launch'],[]) or 'launch' not in entries[out['launch']]:
        raise RuntimeError('geometry parent is not the expected ROS launch process')
    body_parent=int(Path('/proc',str(out['body']),'stat').read_text().rsplit(')',1)[1].split()[1])
    if body_parent!=out['launch'] and 'g1_spatial_memory' in entries.get(body_parent,[]):
        out['body_launch']=body_parent
    # A hot-reloaded HTTP bridge may run under its own ros2 wrapper.
    http_parent=int(Path('/proc',str(out['http']),'stat').read_text().rsplit(')',1)[1].split()[1])
    if http_parent not in out.values() and 'g1_spatial_memory' in entries.get(http_parent,[]):
        out['http_launch']=http_parent
    out['console']=console if console else unique(lambda a:'g1_console.server' in a and '-m' in a,'console')
    if len(set(out.values()))!=len(out):
        raise RuntimeError('role PIDs overlap')
    return out


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('output',type=Path)
    parser.add_argument('--seconds',type=float,default=90.)
    parser.add_argument('--console-pid',type=int)
    args=parser.parse_args()
    if not 3<=args.seconds<=3600:
        parser.error('--seconds must be in [3,3600]')
    exe=Path(get_package_prefix('g1_spatial_memory'))/'lib/g1_spatial_memory'
    console=args.console_pid
    if console is None:
        cmd=subprocess.run(['systemctl','--user','show','astra-spatial25-console.service','-p','MainPID','--value'],
                           capture_output=True,text=True)
        console=int(cmd.stdout.strip() or 0) if cmd.returncode==0 else None
    rclpy.init()
    node=rclpy.create_node('g1_scene_stack_probe')
    lio,diag,http_rows,processes=[],[],[],[]
    failures,tool_status=Counter(),Counter()
    latency=defaultdict(list)
    stop=threading.Event()
    start=time.monotonic()
    def info(m):
        lio.append((time.monotonic(),m.header.stamp.sec*10**9+m.header.stamp.nanosec,m.tracking_valid))
    def diagnostic(m):
        for s in m.status:
            d={v.key:v.value for v in s.values}
            if 'point_pool_limit' in d:
                diag.append(dict(offset_s=round(time.monotonic()-start,3),session=d.get('session'),
                                 **{k:int(d[k]) for k in COUNTERS if k in d}))
    node.create_subscription(LioInfo,'/point_lio_enhance/lio_info',info,qos_profile_sensor_data)
    node.create_subscription(DiagnosticArray,'/spatial_memory/status',diagnostic,qos_profile_sensor_data)
    def spin():
        while not stop.is_set():
            rclpy.spin_once(node,timeout_sec=.05)
    def measure_http():
        while not stop.is_set():
            t=time.monotonic()
            try:
                with urllib.request.urlopen('http://127.0.0.1:18765/api/spatial-memory/snapshot',timeout=2.) as f:
                    packet=f.read(2*1024*1024+1)
                if len(packet)>2*1024*1024:
                    raise ValueError('snapshot_too_large')
                s=json.loads(packet)
                b=s['body']
                dt=abs(int(s['pose_ns'])-int(b['pose_ns']))/1e6 if s.get('pose_ns') and b.get('pose_ns') else None
                same=bool(s.get('session') and s['session']==b.get('session'))
                if 'surface_mesh' in s:
                    failures['unexpected_environment_mesh']+=1
                valid=bool(s.get('fresh') and b.get('fresh') and b.get('status')=='ok'
                           and b.get('frame')=='map' and s['frame']=='map' and same and dt is not None and dt<=200)
                http_rows.append(dict(ms=(time.monotonic()-t)*1000,same_session=same,dt_ms=dt,
                                      overlay=bool(b.get('overlay_allowed')),valid=valid,points=len(s['points']),
                                      stored=s.get('stored_points'),fresh=s.get('fresh'),bytes=len(packet)))
            except (OSError,ValueError,KeyError) as e:
                failures['http:'+type(e).__name__]+=1
            stop.wait(max(0.,.5-(time.monotonic()-t)))
    client=None
    threads=[]
    result={'scope':'wired target, already running sensor domain; HWM values include process lifetime before test'}
    try:
        client=StdioClient(exe/'spatial_memory_mcp')
        pids=process_ids(exe,client.p.pid,console)
        result.update(pids=pids,tools=client.names)
        start=time.monotonic()
        start_ticks={role:usage(pid)['cpu_ticks'] for role,pid in pids.items()}
        for target in (spin,measure_http):
            t=threading.Thread(target=target,daemon=True)
            threads.append(t)
            t.start()
        reference=None
        last_sample=-10.
        while time.monotonic()-start<args.seconds:
            for label,tool,kw in [('overview','get_scene_overview',dict(limit=64)),
                    ('region','get_region',dict(center=[0.,0.,0.],half_extent=[5.,5.,5.],frame='g1_base_link',limit=16)),
                    ('body','get_body_model',dict(include_joints=True)),
                    ('right_wrist','get_body_model',dict(link='right_wrist_yaw_link')),
                    ('history','get_history',{})]:
                if label=='history':
                    if reference is None:
                        continue
                    kw=reference
                t=time.monotonic()
                try:
                    r,_=client.tool(tool,**kw)
                    latency[label].append((time.monotonic()-t)*1000)
                    tool_status[label+':'+r.get('status','missing')]+=1
                    if label=='region' and r.get('points'):
                        reference=dict(session=r['session'],id=r['points'][0]['id'])
                    if label=='right_wrist' and r.get('status')=='ok' and (r.get('link') or {}).get('name')!='right_wrist_yaw_link':
                        failures['missing_wrist']+=1
                    if label=='body' and r.get('status')=='ok' and len(r.get('joints_rad',{}))!=29:
                        failures['missing_joints']+=1
                except (RuntimeError,ValueError,KeyError) as e:
                    failures[label+':'+str(e)[:80]]+=1
            if time.monotonic()-start-last_sample>=1.:
                last_sample=time.monotonic()-start
                processes.append({k:usage(v) for k,v in pids.items()})
            stop.wait(.1)
        end=time.monotonic()
        result['cpu_percent_one_core']={role:round(100*(usage(pid)['cpu_ticks']-start_ticks[role])/
                                      (os.sysconf('SC_CLK_TCK')*(end-start)),2) for role,pid in pids.items()}
        stop.set()
        for t in threads:
            t.join(3)
        budget={}
        keys=('VmRSS','Pss','VmHWM')
        new_roles=tuple(r for r in pids if r not in ('lio','console'))
        for label,roles in dict(new_service=new_roles,
                                service_and_console=new_roles+('console',),
                                lio=('lio',)).items():
            budget[label]={k:max((sum(r[role][k] for role in roles) for r in processes
                                   if all(k in r[role] for role in roles)),default=None) for k in keys}
        per_role={role:{k:max((r[role][k] for r in processes if k in r[role]),default=None) for k in keys} for role in pids}
        valid_lio=[x for x in lio if start<=x[0]<=end]
        receipt=[x[0] for x in valid_lio]
        stamps=[x[1] for x in valid_lio]
        diag=diag[:]
        stable=bool(diag) and len({r['session'] for r in diag})==1
        delta={k:diag[-1][k]-diag[0][k] for k in COUNTERS if stable and k in diag[0] and k in diag[-1]}
        overlays=sum(h['overlay'] for h in http_rows)
        violations=sum(h['overlay'] and not h['valid'] for h in http_rows)
        result.update(seconds=round(end-start,3),status_counts=dict(tool_status),tool_ms={k:metrics(v) for k,v in latency.items()},
                      attempts_with_error=dict(failures),process_sample_count=len(processes),max_bytes_per_role=per_role,
                      max_bytes_groups=budget,diagnostic_rows=diag,diagnostic_first=diag[0] if diag else None,
                      diagnostic_last=diag[-1] if diag else None,diagnostic_delta=delta,
                      pool_reached=any(d.get('points',0)==d.get('point_pool_limit',-1) for d in diag),
                      lio=dict(count=len(valid_lio),valid=sum(int(x[2]) for x in valid_lio),
                               receipt_interval_ms=metrics(list(np.diff(receipt)*1000)),source_interval_ms=metrics(list(np.diff(stamps)/1e6))),
                      http=dict(count=len(http_rows),overlay_count=overlays,same_session=sum(h['same_session'] for h in http_rows),
                                alignment_rule_violations=violations,body_pose_delta_ms=metrics([h['dt_ms'] for h in http_rows if h['dt_ms'] is not None]),
                                returned_points=metrics([h['points'] for h in http_rows]),latency_ms=metrics([h['ms'] for h in http_rows]),
                                payload_bytes=metrics([h['bytes'] for h in http_rows])))
        result['passed']=bool(not failures and overlays and not violations and stable and len(valid_lio)>=5
                              and all(tool_status[k+':ok']>0 for k in ('overview','region','history','body','right_wrist'))
                              and all(all(v is not None for v in d.values()) for d in per_role.values()))
    finally:
        stop.set()
        for t in threads:
            t.join(3)
        if client:
            client.close()
        node.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    print(json.dumps({k:result[k] for k in ('passed','seconds','http','pool_reached','max_bytes_groups')}))
    return 0 if result['passed'] else 1


if __name__=='__main__':
    raise SystemExit(main())
