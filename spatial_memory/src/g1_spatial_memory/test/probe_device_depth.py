"""Short D435i depth measurement. Read existing producers first; acquire an idle device only."""
import argparse
import importlib
import json
import os
from pathlib import Path
import stat
import struct
import sys
import time

import numpy as np


def quantiles(values):
    if not len(values):
        return None
    return dict(zip(('min','p50','p95','max'),map(float,np.percentile(values,[0,50,95,100]))))


class Samples:
    """Store sparse interior range differences and frame statistics only."""
    def __init__(self):
        self.stamps, self.invalid, self.interior_invalid, self.deltas, self.radial = [], [], [], [], []
        self.pair_min, self.pair_max = [], []
        self.profile, self.reference, self.xy_factor = None,None,None
        self.duplicates, self.changed = 0,0

    def add(self, native, stamp_ms, profile):
        if self.stamps and stamp_ms<=self.stamps[-1]:
            self.duplicates+=1
            return
        if self.profile and self.profile!=profile:
            self.changed+=1
            return
        h,w=native.shape
        good=np.isfinite(native) & (native>0)
        sy,sx=slice(h//4,3*h//4,8),slice(w//4,3*w//4,8)
        sparse=native[sy,sx].astype(float)
        valid=good[sy,sx]
        self.stamps.append(stamp_ms)
        self.invalid.append(float(1-good.mean()))
        self.interior_invalid.append(float(1-valid.mean()))
        if self.reference is None:
            self.profile=dict(profile)
            self.reference=np.where(valid,sparse,np.nan)
            intr=profile.get('intrinsics') or {}
            dist=intr.get('distortion','')
            coeff=intr.get('coefficients',[])
            if (dist in ('plumb_bob','distortion.none','distortion.brown_conrady',
                         'distortion.inverse_brown_conrady','distortion.modified_brown_conrady')
                    and len(coeff)==5 and not any(coeff) and intr.get('fx',0)>0 and intr.get('fy',0)>0):
                y,x=np.mgrid[sy,sx]
                self.xy_factor=np.sqrt(1+((x-intr['cx'])/intr['fx'])**2+((y-intr['cy'])/intr['fy'])**2)
            return
        overlap=valid & np.isfinite(self.reference)
        delta=np.abs(sparse[overlap]-self.reference[overlap])
        if delta.size:
            self.deltas.extend(delta.tolist())
            self.pair_min.extend(np.minimum(sparse[overlap],self.reference[overlap]).tolist())
            self.pair_max.extend(np.maximum(sparse[overlap],self.reference[overlap]).tolist())
            if self.xy_factor is not None:
                self.radial.extend((delta*self.xy_factor[overlap]).tolist())

    def report(self, scale):
        mm=1000*scale if scale is not None and np.isfinite(scale) and scale>0 else None
        in_band=None
        if mm:
            qualified=(np.array(self.pair_min)*scale>=.25) & (np.array(self.pair_max)*scale<=4.)
            count=int(np.count_nonzero(qualified))
            in_band=dict(depth_range_m=[.25,4.],sample_pairs=count,
                         outside_or_crossing_pairs=len(self.deltas)-count,
                         axial_absolute_difference_mm=quantiles(np.array(self.deltas)[qualified]*mm),
                         camera_xyz_displacement_mm=(quantiles(np.array(self.radial)[qualified]*mm)
                             if self.radial else None))
        return dict(frames=len(self.stamps),profile=self.profile,unit_m=scale,
                    source_span_ms=(self.stamps[-1]-self.stamps[0]) if len(self.stamps)>1 else None,
                    source_interval_ms=quantiles(np.diff(self.stamps)),
                    duplicate_or_late=self.duplicates,changed_profile=self.changed,
                    invalid_fraction=quantiles(self.invalid),interior_invalid_fraction=quantiles(self.interior_invalid),
                    overlap_sample_pairs=len(self.deltas),
                    both_measurements_in_configured_default_band=in_band,
                    axial_absolute_difference_mm=quantiles(np.array(self.deltas)*mm) if mm else None,
                    camera_xyz_displacement_mm=quantiles(np.array(self.radial)*mm) if mm else None,
                    comparison='first frame vs later frames at identical interior pixels, stride 8; '
                               'motion and surface changes are included; no external position truth')


def plugin(name):
    try:
        return importlib.import_module(name)
    except ImportError:
        # The G1 driver uses these installations for pyzmq and pyrealsense2.
        paths=('/home/unitree/pihai/hiking_deploy_g1/.venv/lib/python3.8/site-packages',
               '/home/unitree/pihai/Hiking_deploy/.venv/lib/python3.8/site-packages',
               '/home/unitree/astra-navigation/zixuan.yang-dev/sensor_hub')
        for p in paths:
            if Path(p).is_dir() and p not in sys.path:
                sys.path.append(p)
        return importlib.import_module(name)


def ros_stream(seconds, state):
    import rclpy
    from diagnostic_msgs.msg import DiagnosticArray
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, Image
    rclpy.init()
    n=rclpy.create_node('d435_passive_depth_readout')
    samples=Samples()
    images,infos={},{}
    scale=[None]
    def status(msg):
        for kv in (v for st in msg.status for v in st.values):
            if kv.key=='depth_scale_m':
                try:
                    value=float(kv.value)
                    if np.isfinite(value) and value>0:
                        scale[0]=value
                except ValueError:
                    pass
    def receive(msg, store):
        key=(msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,msg.header.frame_id)
        if key[0]<=0:
            return
        store[key]=msg
        while len(store)>4:
            del store[min(store)]
        if key not in images or key not in infos:
            return
        m,i=images.pop(key),infos.pop(key)
        if (m.width!=i.width or m.height!=i.height or m.encoding not in ('16UC1','32FC1') or
                not 3<=m.width<=4096 or not 3<=m.height<=4096 or len(m.data)>16*1024**2):
            return
        dtype=np.dtype(('>' if m.is_bigendian else '<')+('u2' if m.encoding=='16UC1' else 'f4'))
        if m.step<m.width*dtype.itemsize or len(m.data)!=m.height*m.step:
            return
        data=np.ndarray((m.height,m.width),dtype=dtype,buffer=m.data,strides=(m.step,dtype.itemsize))
        profile=dict(width=m.width,height=m.height,encoding=m.encoding,frame=key[1],
                     clock='ROS header; acquisition vs receiver timestamp must be verified at driver',
                     intrinsics=dict(fx=i.k[0],fy=i.k[4],cx=i.k[2],cy=i.k[5],
                                     distortion=i.distortion_model,coefficients=list(i.d)))
        samples.add(data,key[0]/1e6,profile)
    try:
        n.create_subscription(Image,'/sensors/depth/image_raw',lambda m:receive(m,images),qos_profile_sensor_data)
        n.create_subscription(CameraInfo,'/sensors/depth/camera_info',lambda m:receive(m,infos),qos_profile_sensor_data)
        n.create_subscription(DiagnosticArray,'/sensors/realsense/status',status,qos_profile_sensor_data)
        def spin(dt):
            end=time.monotonic()+dt
            while time.monotonic()<end and len(samples.stamps)<48:
                rclpy.spin_once(n,timeout_sec=min(.05,max(0,end-time.monotonic())))
        spin(1.4)
        state['publishers']=n.count_publishers('/sensors/depth/image_raw')
        state['info_publishers']=n.count_publishers('/sensors/depth/camera_info')
        if state['publishers']==1 and state['info_publishers']==1:
            spin(seconds)
            state['stats']=samples.report(1.0 if (samples.profile or {}).get('encoding')=='32FC1' else scale[0])
        return bool(state.get('stats',{}).get('frames'))
    finally:
        n.destroy_node()
        rclpy.shutdown()


def shared_stream(seconds,state):
    zmq=plugin('zmq')
    packet=plugin('sensor_hub.depth_stream')
    ctx=zmq.Context()
    sub=ctx.socket(zmq.SUB)
    samples=Samples()
    scale=None
    previous=None
    state['endpoint']='tcp://127.0.0.1:5557'
    try:
        sub.setsockopt(zmq.LINGER,0)
        sub.setsockopt(zmq.RCVHWM,2)
        sub.setsockopt(zmq.SUBSCRIBE,b'')
        sub.connect(state['endpoint'])
        end=time.monotonic()+seconds
        while time.monotonic()<end and len(samples.stamps)<48:
            if not sub.poll(150):
                continue
            header,data=packet.decode_depth_packet(sub.recv_multipart())
            packet.validate_depth_capture(header,now_ns=time.time_ns(),max_age_sec=2.,
                                          future_tolerance_sec=.25)
            if previous is not None and header['frame_id']<=previous:
                continue
            previous=header['frame_id']
            scale=float(header['depth_scale'])
            profile=dict(width=int(data.shape[1]),height=int(data.shape[0]),encoding='16UC1',
                         clock='shared v1 capture_time_ns, unix_time',depth_unit_m=scale,
                         intrinsics=dict(fx=header['fx'],fy=header['fy'],cx=header['ppx'],cy=header['ppy'],
                                         distortion='not carried by shared depth v1',coefficients=[]))
            samples.add(data,header['capture_time_ns']/1e6,profile)
    finally:
        sub.close(0)
        ctx.term()
    state['stats']=samples.report(scale)
    return bool(samples.stamps)


def known_owners(nodes):
    devices={os.stat(path).st_rdev for path in nodes}
    owners,incomplete=set(),set()
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        try:
            for fd in os.listdir('/proc/'+pid+'/fd'):
                try:
                    s=os.stat('/proc/'+pid+'/fd/'+fd)
                    if stat.S_ISCHR(s.st_mode) and s.st_rdev in devices:
                        owners.add(int(pid))
                except (FileNotFoundError,ProcessLookupError):
                    pass
                except PermissionError:
                    incomplete.add(int(pid))
        except (FileNotFoundError,ProcessLookupError):
            pass
        except PermissionError:
            incomplete.add(int(pid))
    return dict(owners=sorted(owners),inaccessible_processes=len(incomplete))


def check_uvc_queues(cam, state):
    import fcntl
    usb=Path(cam['sysfs'])
    links={}
    for interface in sorted(usb.glob(usb.name+':*')):
        kind=interface/'bInterfaceClass'
        if kind.exists() and kind.read_text().strip().lower()=='0e':
            driver=interface/'driver'
            links[interface.name]=driver.resolve().name if driver.is_symlink() else None
    state['usb_video_drivers']=links
    if not links or any(name!='uvcvideo' for name in links.values()):
        state['reason']='D435 video interface is detached, claimed externally or not bound to uvcvideo'
        return False
    state['queues']=[]
    for path in (p for p in cam['nodes'] if p.startswith('/dev/video')):
        entry={'node':path}
        state['queues'].append(entry)
        fd=os.open(path,os.O_RDWR|os.O_NONBLOCK|os.O_CLOEXEC)
        try:
            # Linux videodev2 ABI, arm64/x86_64: v4l2_capability=104B, requestbuffers=20B.
            cap=fcntl.ioctl(fd,0x80685600,bytes(104))  # VIDIOC_QUERYCAP
            driver=cap[:16].split(b'\x00',1)[0].decode('ascii')
            capabilities,device_caps=struct.unpack_from('=II',cap,84)
            effective=device_caps if capabilities & 0x80000000 else capabilities
            entry.update(driver=driver,device_caps=hex(effective))
            if driver!='uvcvideo' or not effective & 0x04000000:
                state['reason']='unexpected capture driver or unsupported streaming queue'
                return False
            # A new fd has no buffers. UVC video checks uvc_acquire_privileges before handling
            # REQBUFS. Its metadata queue uses vb2_ioctl_reqbufs, which checks the queue owner
            # before releasing buffers. A different active fd therefore returns EBUSY.
            kind=13 if effective & 0x00800000 else 1 if effective & 1 else 0
            if not kind:
                state['reason']='unrecognized UVC queue type'
                return False
            entry['type']='metadata' if kind==13 else 'video'
            response=fcntl.ioctl(fd,0xc0145608,struct.pack('=5I',0,kind,1,0,0))
            if struct.unpack_from('=I',response)[0]!=0:
                state['reason']='unexpected queue acknowledgement'
                return False
            entry['unowned']=True
        except OSError as e:
            entry['errno']=e.errno
            state['reason']='device queue check failed or queue is held: '+str(e)
            return False
        finally:
            os.close(fd)
    return bool(state['queues'])


def cameras():
    devices={}
    for item in sorted(Path('/sys/class/video4linux').glob('video*')):
        for p in item.resolve().parents:
            if not (p/'idVendor').is_file() or not (p/'product').is_file():
                continue
            model=(p/'product').read_text().strip()
            if (p/'idVendor').read_text().strip()=='8086' and '435' in model:
                if p not in devices:
                    usb='/dev/bus/usb/%03d/%03d'%(int((p/'busnum').read_text()),int((p/'devnum').read_text()))
                    devices[p]=dict(model=model,serial=(p/'serial').read_text().strip(),sysfs=str(p),nodes=[usb])
                devices[p]['nodes'].append('/dev/'+item.name)
            break
    return list(devices.values())


def direct_stream(seconds, cam,state):
    nodes=cam['nodes']
    state['before_import']=known_owners(nodes)
    if state['before_import']['owners']:
        state['reason']='a process already holds a D435 node'
        return False
    rs=plugin('pyrealsense2')
    state['before_start']=known_owners(nodes)
    if state['before_start']['owners'] or not check_uvc_queues(cam,state):
        state.setdefault('reason','a process already holds a D435 node')
        return False
    # D435i exposes both a module serial and an ASIC serial. On G1-15 sysfs exposes the ASIC
    # serial, while enable_device accepts only the module serial.
    def identity(dev):
        result={}
        for name in ('name','serial_number','asic_serial_number','physical_port'):
            key=getattr(rs.camera_info,name,None)
            result[name]=dev.get_info(key) if key is not None and dev.supports(key) else ''
        return result
    def same_camera(identity):
        port=Path(identity['physical_port'])
        if str(port) in nodes and port.name.startswith('video'):
            port=Path('/sys/class/video4linux')/port.name
        path=port.resolve()
        usb=Path(cam['sysfs']).resolve()
        return (identity['serial_number'] and '435' in identity['name'] and
                cam['serial'] in (identity['serial_number'],identity['asic_serial_number']) and
                (usb==path or usb in path.parents))
    ctx=rs.context()
    detected=[identity(dev) for dev in ctx.query_devices()]
    state['sdk_devices']=detected
    matched=[dev for dev in detected if same_camera(dev)]
    if len(matched)!=1:
        state['reason']='no unique SDK D435 matching physical port and module or ASIC serial'
        return False
    sdk_serial=matched[0]['serial_number']
    pipe,cfg=rs.pipeline(ctx),rs.config()
    cfg.enable_device(sdk_serial)
    cfg.enable_stream(rs.stream.depth,640,480,rs.format.z16,30)
    samples=Samples()
    acquired=False
    try:
        profile=pipe.start(cfg)
        acquired=True
        sensor=profile.get_device().first_depth_sensor()
        scale=float(sensor.get_depth_scale())
        dev=profile.get_device()
        opened=identity(dev)
        if opened['serial_number']!=sdk_serial or not same_camera(opened):
            raise RuntimeError('active depth source no longer matches the checked USB camera')
        state['active_identity']=opened
        state['sdk_name']=dev.get_info(rs.camera_info.name)
        state['firmware']=dev.get_info(rs.camera_info.firmware_version)
        end=time.monotonic()+seconds
        timeouts=0
        while time.monotonic()<end and len(samples.stamps)<48:
            try:
                frames=pipe.wait_for_frames(500)
            except RuntimeError:
                timeouts+=1
                continue
            depth=frames.get_depth_frame()
            if not depth:
                continue
            intr=depth.profile.as_video_stream_profile().get_intrinsics()
            record=dict(width=intr.width,height=intr.height,fps=depth.profile.fps(),encoding='Z16',
                        clock=str(depth.get_frame_timestamp_domain()),
                        intrinsics=dict(fx=intr.fx,fy=intr.fy,cx=intr.ppx,cy=intr.ppy,
                                        distortion=str(intr.model),coefficients=list(intr.coeffs)))
            samples.add(np.asanyarray(depth.get_data()),depth.get_timestamp(),record)
        state['timeouts']=timeouts
        state['stats']=samples.report(scale)
        return bool(samples.stamps)
    finally:
        if acquired:
            pipe.stop()
            state['released']=True


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('output',type=Path)
    ap.add_argument('--seconds',type=float,default=3.)
    args=ap.parse_args()
    if not 1<=args.seconds<=10:
        ap.error('--seconds must be between 1 and 10')
    report={'ros':{},'shared':{},'direct':{},'measured_source':None,
            'geometry_scope':'camera-local repeatability only; no map extrinsics or hand ground truth',
            'source_identity':'direct SDK verifies USB serial; ROS/shared identification depends on their publisher'}
    try:
        devices=cameras()
        report['usb_candidates']=devices
        for method,fn in [('ros',ros_stream),('shared',shared_stream)]:
            try:
                if fn(args.seconds,report[method]):
                    report['measured_source']=method
                    break
            except Exception as error:
                report[method]['reason']=str(error)
        if not report['measured_source']:
            if report['ros'].get('publishers',0):
                report['direct']['reason']='an existing ROS depth publisher is present'
            elif len(devices)!=1:
                report['direct']['reason']='no unique D435-series USB and video-node match'
            elif direct_stream(args.seconds,devices[0],report['direct']):
                report['measured_source']='direct'
    except Exception as error:
        report['error']=str(error)
    finally:
        args.output.write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    print(json.dumps({'measured_source':report['measured_source'],
                      'frames':report.get(report['measured_source'],{}).get('stats',{}).get('frames',0),
                      'error':report.get('error')}))
    return 0 if report['measured_source'] else 2


if __name__=='__main__':
    sys.exit(main())
