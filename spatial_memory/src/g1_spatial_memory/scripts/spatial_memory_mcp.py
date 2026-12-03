#!/usr/bin/env python3
"""Stdio MCP reader for measured geometry and the live G1 joint model."""
import array
import json
import math
import os
import sys
import threading

from task_tool_api import SCENE_TOOLS, SCENE_SCHEMAS, call_task

ID = dict(type='string', pattern='^[0-9]{1,20}$')
FRAME = dict(type='string', minLength=1, maxLength=120)
LIMIT = dict(type='integer', minimum=1, maximum=128)


def vector(size):
    return dict(type='array', minItems=size, maxItems=size, items=dict(type='number'))


def tool(name, description, fields, required=()):
    return dict(name=name, description=description, inputSchema=dict(type='object',
                properties=fields, required=list(required), additionalProperties=False))


TOOLS = [
    tool('get_surface_checkpoint', 'Inspect a previously captured surface in its verified map session. '
         'All coordinates and observation times come from the bound recording. Current visibility is unknown. '
         'Returns stable measured representatives by default, with counts of all raw classes in this map box.',
         dict(center=vector(3),half_extent=vector(3),limit=LIMIT,expected_session=ID,
              include_all_classes=dict(type='boolean')), ('center','half_extent')),
    tool('get_region', 'Read measured representative points in a box, metres. '
         'Default map frame. IDs and ROS nanosecond times are decimal strings. '
         'An empty or truncated answer cannot certify free space. '
         'Set fit_plane=true for a local single-plane fit. Set surface_layers=true to select '
         'repeatable original returns using independent observation times; unresolved areas remain unknown.',
         dict(frame=FRAME, center=vector(3), half_extent=vector(3), limit=LIMIT,
              expected_session=ID, expected_revision=ID, fit_plane=dict(type='boolean'),
              surface_layers=dict(type='boolean')), ('center','half_extent')),
    tool('locate', 'Read a previously returned point in a requested TF frame, or use body/<URDF link> '
         'for the measured G1 joint model. Exact-revision body queries require a matching pose stamp. '
         'Read visibility, time and position_basis before using a position.',
         dict(frame=FRAME, session=ID, id=ID, expected_revision=ID), ('session','id')),
    tool('get_history', 'Read retained observation times and terminal events for a point.',
         dict(session=ID, id=ID, limit=LIMIT), ('session','id')),
    tool('get_scene_overview', 'Read a spatially distributed sample of the measured map plus the '
         'body alignment status. Set front_view=true for a synthetic forward geometry image and '
         'numbered map search seeds. Compare landmarks with the independent task camera; its pixels '
         'are not registered to this virtual view. Coordinates are XYZ metres. Sampled empty space is unknown.',
         dict(limit=dict(type='integer', minimum=1, maximum=256),front_view=dict(type='boolean'))),
    tool('get_body_model', 'Read the G1 articulated model from measured joint feedback. '
         'Request a named link for its XYZ and quaternion. Inspect hands.left and hands.right for '
         'encoder values, per-hand freshness and uncalibrated finger model angles. Check the link position_basis.',
         dict(link=FRAME, include_joints=dict(type='boolean'))),
] + SCENE_TOOLS
SCHEMAS = {t['name']: t['inputSchema'] for t in TOOLS}
VERSIONS = ('2025-06-18','2025-03-26','2024-11-05')


def validate(schema, args):
    if not isinstance(args, dict) or (set(args)-set(schema['properties'])) or any(
            field not in args for field in schema['required']):
        raise ValueError('unexpected or missing arguments')
    for key, value in args.items():
        spec = schema['properties'][key]
        kind = spec['type']
        if kind == 'array':
            valid = (type(value) is list and len(value) == spec['minItems'] and
                     all(type(n) in (float,int) and math.isfinite(n) for n in value))
        elif kind == 'integer':
            valid = type(value) is int and spec['minimum'] <= value <= spec['maximum']
        elif kind == 'boolean':
            valid = type(value) is bool
        elif spec is ID:
            valid = (type(value) is str and 1 <= len(value) <= 20 and value.isascii() and
                     value.isdecimal() and int(value) < 2**64)
        else:
            valid = type(value) is str and spec.get('minLength',0) <= len(value) <= spec['maxLength']
        if not valid:
            raise ValueError('invalid ' + key)


def serialize(obj):
    if hasattr(obj, 'get_fields_and_field_types'):
        out = {}
        for key in obj.get_fields_and_field_types():
            value = getattr(obj, key)
            if key in ('session','revision','id') or key.endswith('_ns'):
                out[key] = str(value)
            else:
                out[key] = serialize(value)
        return out
    if isinstance(obj,(list,tuple,array.array)):
        return [serialize(v) for v in obj]
    return obj


class Reader:
    def __init__(self):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from g1_spatial_memory.srv import GetHistory, GetRegion, GetScene, Locate
        from std_msgs.msg import String
        from scene_data import BodyCache
        self.services = dict(get_region=GetRegion, locate=Locate, get_history=GetHistory, get_scene_overview=GetScene)
        self.node = rclpy.create_node('spatial_memory_ai_reader')
        ns = os.environ.get('G1_MEMORY_SERVICE_NS','/spatial_memory').rstrip('/')
        self.clients = {k:self.node.create_client(t, ns+'/'+('get_scene' if k=='get_scene_overview' else k))
                        for k,t in self.services.items()}
        self.body = BodyCache()
        self.lock = threading.Lock()
        self.node.create_subscription(String,ns+'/body',self.on_body,qos_profile_sensor_data)

    def on_body(self, msg):
        with self.lock:
            self.body.update(msg)

    def call_ros(self, name, args):
        request = self.services[name].Request()
        for key,value in args.items():
            if key in ('center','half_extent'):
                point = getattr(request,key)
                point.x,point.y,point.z = map(float,value)
            elif key in ('session','id','expected_session','expected_revision'):
                setattr(request,key,int(value))
            else:
                setattr(request,key,value)
        if 'limit' not in args and hasattr(request,'limit'):
            request.limit = 24
        client = self.clients[name]
        if not client.wait_for_service(timeout_sec=.8):
            raise ValueError('service_unavailable')
        future = client.call_async(request)
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        if not event.wait(1.5):
            # Foxy rclpy exposes remove_pending_request. Detach from sequence lookup
            # before cancelling so a later server reply cannot re-enter this call.
            client.remove_pending_request(future)
            future.cancel()
            raise ValueError('service_timeout')
        response = future.result()
        if response is None:
            raise ValueError('service_no_response')
        if name == 'get_scene_overview':
            from scene_data import scene_payload
            return scene_payload(response)
        payload = serialize(response)
        if name == 'locate' and (payload['status'] != 'ok' or
                                 payload.get('point',{}).get('id') == '0'):
            payload['point'] = None
        if name == 'get_history' and not payload['point_available']:
            payload['first_ns'] = payload['last_direct_ns'] = None
        return payload

    def locate_body(self,args):
        from body_kinematics import transform
        target=args['frame']
        # An empty frame asks the ROS service for its configured map frame. Session,
        # revision and point ID are checked by the same lookup as an ordinary query.
        row=self.call_ros('locate',dict(args,frame=''))
        map_frame=row['frame']
        result=dict(row,frame=target,map_frame=map_frame,map_fresh=row['fresh'],fresh=False,point=None)
        if row['status']!='ok':
            return result
        if not row['fresh']:
            return dict(result,status='stale_map_pose')
        with self.lock:
            body=self.body.view(row)
        if body.get('status')!='ok':
            return dict(result,status=body.get('status') or 'body_unavailable')
        if not body['fresh']:
            return dict(result,status='stale_body')
        if str(body.get('session'))!=str(row['session']):
            return dict(result,status='body_session_mismatch')
        if body.get('frame')!=map_frame:
            return dict(result,status='body_frame_unaligned')
        try:
            map_ns=int(row['pose_ns'])
            pose_ns=int(body['pose_ns'])
            joint_ns=int(body['joint_ns'])
            age=float(body['joint_age_ms'])+1000*body['receipt_age_s']
            if min(map_ns,pose_ns,joint_ns)<=0 or not math.isfinite(age) or not 0<=age<=350.:
                return dict(result,status='stale_joint_sample')
        except (KeyError,ValueError,TypeError,OverflowError):
            return dict(result,status='body_time_unavailable')
        pinned=int(args.get('expected_revision','0'))!=0
        if (not body['overlay_allowed'] or abs(map_ns-pose_ns)>(0 if pinned else 100000000) or
                abs(joint_ns-pose_ns)>100000000 or abs(joint_ns-map_ns)>100000000):
            return dict(result,status='body_time_unaligned')
        links=[v for v in body.get('links',[]) if isinstance(v,dict) and v.get('name')==target[5:]]
        if len(links)!=1:
            return dict(result,status='link_unavailable')
        side=links[0].get('hand_side')
        hand=body.get('hands',{}).get(side,{}) if side else None
        if side:
            try:
                sample_ns=int(hand['sample_ns'])
                span=float(hand['read_span_ms'])*1e6
                if (not hand.get('fresh') or not hand.get('geometry_available') or
                        not 0<=span<=250000000 or abs(map_ns-sample_ns)+span/2>130000000):
                    return dict(result,status='hand_time_unaligned')
            except (KeyError,ValueError,TypeError,OverflowError):
                return dict(result,status='hand_time_unavailable')
        try:
            link=transform(links[0]['xyz'],links[0]['quat_xyzw'])
            pos=row['point']['position']
            delta=[pos[k]-link[i,3] for i,k in enumerate('xyz')]
            relative=link[:3,:3].T @ delta
            if not all(math.isfinite(v) for v in relative):
                raise ValueError('invalid relative position')
        except (KeyError,ValueError,TypeError,OverflowError):
            return dict(result,status='invalid_link_transform')
        result['fresh']=True
        result['point']=dict(row['point'],position=dict(zip('xyz',relative.tolist())))
        result['body_transform']=dict(link=target[5:],pose_ns=str(pose_ns),joint_ns=str(joint_ns),
            joint_tick=body.get('joint_tick'),pose_minus_map_ms=(pose_ns-map_ns)/1e6,
            joint_minus_pose_ms=(joint_ns-pose_ns)/1e6,joint_age_ms=round(age,3),
            sources=body.get('sources',{}))
        if side:
            result['body_transform']['hand']=dict(side=side,sample_ns=str(sample_ns),source=hand['source'],
                read_span_ms=hand['read_span_ms'],position_basis=links[0].get('position_basis'),
                mapping=hand.get('mapping'))
        return result

    def call(self, name, args):
        if name in SCENE_SCHEMAS:
            return call_task(name,args)
        validate(SCHEMAS[name],args)
        image = None
        if name == 'get_surface_checkpoint':
            from surface_checkpoint import configured_checkpoint
            result=configured_checkpoint(self,args)
        elif name == 'get_body_model':
            with self.lock:
                result = self.body.view()
            # This standalone response names its own coordinate frame and measurement time.
            result.pop('overlay_allowed',None)
            if 'link' in args:
                requested = args['link']
                links = result.pop('links',[])
                result['link'] = next((v for v in links if v['name']==requested),None)
                result['requested_link'] = requested
                result.pop('segments',None)
                if links and result['link'] is None:
                    result['status'] = 'link_unavailable'
            if not args.get('include_joints',False):
                result.pop('joints_rad',None)
        elif name == 'get_scene_overview':
            limit=args.get('limit',64)
            result = self.call_ros(name, dict(limit=limit))
            if args.get('front_view'):
                try:
                    full=call_task('get_spatial_view',dict(view='base_forward',anchors=True,geometry='raw',environment_only=True))
                    if full.get('isError'):
                        raise ValueError(full['content'][0]['text'])
                    front=json.loads(full['content'][0]['text'])
                    if front.get('status')=='ok' and str(front.get('session'))!=str(result['session']):
                        front=dict(status='map_session_changed',anchors=[])
                    if front.get('status')=='ok':
                        image=next(item for item in full['content'] if item['type']=='image')
                        front.update(visible_cells=front['valid_pixels'],anchor_kind='measured_geometry_search_seeds',
                                     front_axis='+X',up_axis='+Z',horizontal_fov_deg=90)
                    result['front_view']=front
                except (ValueError,StopIteration,KeyError) as exc:
                    result['front_view']=dict(status='task_service_unavailable',anchors=[],reason=str(exc))
            with self.lock:
                body = self.body.view(result)
            result['body'] = {k:v for k,v in body.items() if k in (
                'status','frame','session','pose_ns','joint_ns','fresh','overlay_allowed','receipt_age_s')}
        elif name=='locate' and args.get('frame','').startswith('body/'):
            result=self.locate_body(args)
        elif name == 'get_region':
            query = dict(args)
            fit = query.pop('fit_plane', False)
            layers = query.pop('surface_layers', False)
            limit = query.get('limit',24)
            if layers:
                query['limit']=4096
            result = self.call_ros(name,query)
            if layers:
                from stable_surface import region_layers
                result['surface_layers'] = region_layers(result,limit)
                if len(result.get('points',[]))>limit:
                    result['points']=result['points'][:limit]
                    result['truncated']=True
            if fit:
                from surface_fit import fit_region_plane
                result['plane_fit'] = fit_region_plane(result)
        else:
            result = self.call_ros(name,args)
        content = [dict(type='text',text=json.dumps(result,separators=(',',':'),allow_nan=False))]
        if image is not None:
            content.append(image)
        return dict(content=content)


def serve(reader, source, output):
    ready = False
    while True:
        line = source.readline(65537)
        if not line:
            break
        if len(line) > 65536:
            while line and not line.endswith(b'\n'):
                line = source.readline(65537)
            output.write('{"jsonrpc":"2.0","id":null,"error":{"code":-32600,"message":"request too large"}}\n')
            output.flush()
            continue
        req_id = None
        try:
            try:
                msg = json.loads(line)
            except (ValueError,UnicodeError):
                raise ProtocolError(-32700,'parse error')
            if not isinstance(msg,dict) or msg.get('jsonrpc') != '2.0' or not isinstance(msg.get('method'),str):
                raise ProtocolError(-32600,'invalid request')
            if 'id' not in msg:
                continue
            if type(msg['id']) not in (str,int) and msg['id'] is not None:
                raise ProtocolError(-32600,'invalid request id')
            req_id = msg['id']
            method,params = msg['method'],msg.get('params',{})
            if not isinstance(params,dict):
                raise ProtocolError(-32602,'invalid params')
            if method == 'initialize':
                version = params.get('protocolVersion')
                res = dict(protocolVersion=version if version in VERSIONS else VERSIONS[0],
                           capabilities={'tools':{}},serverInfo=dict(name='g1-spatial-memory',version='0.1.0'))
                ready = True
            elif method == 'ping':
                res = {}
            elif not ready:
                raise ProtocolError(-32002,'initialize first')
            elif method == 'tools/list':
                res = dict(tools=TOOLS)
            elif method == 'tools/call':
                name = params.get('name')
                if not isinstance(name,str) or name not in SCHEMAS:
                    raise ProtocolError(-32602,'unknown tool')
                try:
                    res = reader.call(name,params.get('arguments',{}))
                except (ValueError,OverflowError,RuntimeError) as exc:
                    res = dict(isError=True,content=[dict(type='text',text=str(exc))])
            else:
                raise ProtocolError(-32601,'method not found')
            reply = dict(jsonrpc='2.0',id=req_id,result=res)
        except ProtocolError as exc:
            reply = dict(jsonrpc='2.0',id=req_id,error=dict(code=exc.code,message=str(exc)))
        output.write(json.dumps(reply,separators=(',',':'),allow_nan=False)+'\n')
        output.flush()


class ProtocolError(Exception):
    def __init__(self,code,message):
        super().__init__(message)
        self.code = code


class ToolRouter:
    """Task-only clients do not need a second ROS participant or its memory."""
    def __init__(self):
        self.reader = self.worker = None

    def call(self, name, args):
        if name in SCENE_SCHEMAS:
            return call_task(name,args)
        if self.reader is None:
            import rclpy
            rclpy.init()
            self.reader = Reader()
            self.worker = threading.Thread(target=rclpy.spin,args=(self.reader.node,),daemon=True)
            self.worker.start()
        return self.reader.call(name,args)

    def close(self):
        if self.reader is not None:
            import rclpy
            rclpy.shutdown()
            self.worker.join(2)
            self.reader.node.destroy_node()


def main():
    reader = ToolRouter()
    try:
        serve(reader,sys.stdin.buffer,sys.stdout)
    finally:
        reader.close()


if __name__ == '__main__':
    main()
