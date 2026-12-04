"""Shared MCP contract and loopback client. Uses only the Python standard library."""
import json
import math
import os
import re
import stat
from pathlib import Path
from urllib.parse import urlsplit
from urllib.request import ProxyHandler, Request, build_opener


def string(length=120):
    return dict(type='string', minLength=1, maxLength=length)


def number(lo=None, hi=None, kind='number'):
    schema = dict(type=kind)
    if lo is not None:
        schema['minimum'] = lo
    if hi is not None:
        schema['maximum'] = hi
    return schema


def array(item, lo, hi):
    return dict(type='array', items=item, minItems=lo, maxItems=hi)


def obj(fields, required=()):
    return dict(type='object', properties=fields, required=list(required), additionalProperties=False)


def choices(*values):
    return dict(type='string', enum=list(values))


def descriptor(name, description, schema):
    return dict(name=name, description=description, inputSchema=schema)


VEC = array(number(), 3, 3)
PIX = array(number(0, 1023, 'integer'), 2, 2)
NAME = string()
BOOL = dict(type='boolean')
ARM_SAMPLE = obj(dict(feedback_epoch=NAME, joint_tick=number(0, 2**32-1, 'integer')), ['feedback_epoch','joint_tick'])
TRACKING_STEP = obj(dict(name=NAME, max_step_m=dict(type='number', exclusiveMinimum=0),
                         tolerance_m=number(0), after_sample=ARM_SAMPLE,
                         min_hand_sample_ns=dict(string(20), pattern='^[1-9][0-9]{0,19}$', format='positive-uint64-decimal'),
                         sonic_side=choices('left','right')), ['name','max_step_m','tolerance_m'])
TASK = dict(task=NAME)
WRITE = dict(**TASK, request_id=string(128), expected_revision=dict(anyOf=[string(20),number(0,None,'integer')]))
MARK = obj(dict(name=NAME, mode=choices('surface','fixed','relative','attached','rigid'), frame=NAME,
                position_m=VEC, normal=VEC, parent=NAME, offset_m=VEC, normal_offset_m=number(),
                radius_m=number(.03,.25), view_ref=string(), pixel=PIX, group=NAME,
                parent_frame=NAME,attachment_confirmed=BOOL), ['name'])
SCENE_TOOLS = [
    descriptor('get_spatial_view',
        'Render retained geometry with optical depth colors: near yellow, far blue. depth_scale_m gives the bounds; '
        'depth_range_m fixes the same color scale across views. color_by=height restores height coloring. depth=true adds a depth image. '
        'Use view_ref and image pixels to recover coordinates. Phone RGB has a separate, uncalibrated viewpoint.',
        obj(dict(**TASK, view=choices('overview','chest','top','look_at','base_forward','depth'), origin_m=VEC,
                 look_at=VEC, target=NAME, up=VEC, orientation=array(number(),4,4), depth=BOOL,
                 depth_encoding=choices('color','millimetres_u16'), color_by=choices('depth','height'),
                 depth_range_m=array(number(0,30),2,2), body=BOOL,
                 environment_only=BOOL, anchors=BOOL, marks=array(NAME,0,128), geometry=choices('raw','refined'),
                 width=number(64,1024,'integer'), height=number(64,768,'integer'), point_radius=number(0,2,'integer'),
                 horizontal_fov_deg=number(15,140), span_m=number(.05,30),
                 roi=obj(dict(center=VEC,half_extent=VEC),['center','half_extent'])))),
    descriptor('sample_spatial_view','Look up actual map XYZ/depth at pixels in exactly the supplied frozen view. '
               'Pass pixels or rect=[left,top,right,bottom] inclusive. Unknown pixels, body occlusion and expired views are explicit.',
               obj(dict(view_ref=string(),pixels=array(PIX,1,128),rect=array(number(0,1023,'integer'),4,4)),['view_ref'])),
    descriptor('set_spatial_marks','Create/update named task positions atomically. A surface mark refines with new observations. '
               'Specify position_m in frame or view_ref and pixel. Relative marks accept parent and normal_offset_m or offset_m. '
               'For retryable writes reuse request_id.',obj(dict(**WRITE, marks=array(MARK,1,32),frame=NAME,session=NAME,output_frame=NAME),['marks'])),
    descriptor('get_spatial_marks','Track a named world target through occlusion. Pin its map session with expected_session. '
               'For close approach query frame="body/pelvis" with body_time_basis="live_arm_held_shape" and contact_point. '
               'contact_point={link,offset_m} locates a link-local point; offset [0,0,0] measures from the joint origin. '
               'For an estimated index fingertip use {link:"L_index_intermediate" or "R_index_intermediate",site:"model_tip"} '
               'or supply the measured pad offset. from_contact.delta_m is the mark minus the selected point in the output frame. '
               'Compare map_position_m on the mark and contact point and from_contact.map_delta_m across fresh samples. '
               'For a fixed-world waypoint request tracking_step={name,max_step_m,tolerance_m,after_sample?} with expected_session. '
               'advance returns a pelvis translation bounded by the remaining distance and max_step_m. Pass its sample as after_sample '
               'after moving. When changing finger shape, set min_hand_sample_ns to the confirmed new hand measurement. '
               'Add sonic_side=left or right for a contact point on that hand; advance then includes '
               'sonic_palm_target with the absolute pelvis-frame SONIC position_m and orientation_wxyz plus the measured pose '
               'from those same encoders. within_tolerance reports sonic_palm_measurement for the selected side and geometric '
               'arrival only. map_state and map_quality describe the target in map. '
               'link_pose and finger hand_shape describe the same FK sample; a mark with a normal reports '
               'signed normal_component_m and normal_delta_m + tangent_delta_m = delta_m in the output frame. '
               'Optionally request pairs for relative vectors in metres. For historical coordinates at the scan time '
               'use body_time_basis=scan_aligned. For a current arm with a slow hand encoder, live_arm_held_shape '
               'requires a fresh arm and recomputes the finger from its current palm and last measured six-axis shape '
               '(up to 24 h). Inspect arm_fresh, hand_shape_held and hand_age_ms. A default read can return a remembered link measurement for up to '
               '24 h with held=true and fresh=false while valid map poses continue. Cached map poses expire after '
               '10 s. Inspect retained_links for timestamps and age.',
               obj(dict(**TASK,names=array(NAME,0,128),frame=NAME,expected_session=string(20),pairs=array(array(NAME,2,2),0,32),diagnostics=BOOL,
                        contact_point=dict(anyOf=[obj(dict(link=NAME,offset_m=VEC),['link','offset_m']),
                                                  obj(dict(link=choices('L_index_intermediate','R_index_intermediate',
                                                                        'body/L_index_intermediate','body/R_index_intermediate'),
                                                           site=choices('model_tip')),['link','site'])]),
                        tracking_step=TRACKING_STEP,body_time_basis=choices('live','scan_aligned','live_arm_held_shape')))),
    descriptor('remove_spatial_marks','Remove named marks in this task. A mark with dependent children must be removed together with them or retained.',
               obj(dict(**WRITE,names=array(NAME,1,32),dependents=choices('reject','cascade','freeze')),['names'])),
]
SCENE_SCHEMAS = {t['name']:t['inputSchema'] for t in SCENE_TOOLS}


def validate_value(schema, value, field='arguments'):
    if 'anyOf' in schema:
        for variant in schema['anyOf']:
            try:
                validate_value(variant,value,field)
                return
            except ValueError:
                pass
        raise ValueError('invalid '+field)
    kind = schema['type']
    if kind == 'object':
        valid = isinstance(value, dict) and not set(value).difference(schema['properties']) and all(k in value for k in schema['required'])
        if valid:
            for key, item in value.items():
                validate_value(schema['properties'][key], item, key)
    elif kind == 'array':
        valid = isinstance(value,list) and schema['minItems'] <= len(value) <= schema['maxItems']
        if valid:
            for item in value:
                validate_value(schema['items'], item, field)
    elif kind == 'boolean':
        valid = type(value) is bool
    elif kind == 'string':
        valid = isinstance(value,str) and schema.get('minLength',1) <= len(value) <= schema.get('maxLength',120)
        if valid and 'enum' in schema:
            valid = value in schema['enum']
        if valid and schema.get('format') == 'positive-uint64-decimal':
            valid = re.fullmatch(schema['pattern'], value) is not None and int(value) < 2**64
    else:
        valid = type(value) in ((int,) if kind == 'integer' else (int,float)) and math.isfinite(value)
        if valid:
            valid = schema.get('minimum',-math.inf) <= value <= schema.get('maximum',math.inf)
            if 'exclusiveMinimum' in schema:
                valid = valid and value > schema['exclusiveMinimum']
    if not valid:
        raise ValueError('invalid ' + field)


def task_endpoint():
    """Re-read the selected tunnel for every call, including existing MCP sessions."""
    override = os.environ.get('G1_SPATIAL_TASK_URL_OVERRIDE')
    nonce = None
    url = override or os.environ.get('G1_SPATIAL_TASK_URL','http://127.0.0.1:9228')
    path = Path.home()/'.cache/g1-spatial-tasks/endpoint.json'
    if not override and path.exists():
        info = path.lstat()
        if not stat.S_ISREG(info.st_mode) or (hasattr(os,'getuid') and info.st_uid != os.getuid()) or info.st_size > 4096:
            raise ValueError('invalid_task_endpoint_owner')
        try:
            record = json.loads(path.read_text(encoding='utf-8'))
        except (OSError, ValueError) as exc:
            raise ValueError('invalid_task_endpoint') from exc
        if not isinstance(record,dict) or set(record)-{'url','nonce','serial','run_id','updated_unix_s'}:
            raise ValueError('invalid_task_endpoint')
        url, nonce = record.get('url'), record.get('nonce')
        if (record.get('serial') != '1421426022480' or not isinstance(url,str)
                or url not in ['http://127.0.0.1:%d' % p for p in range(9228,9232)]
                or not isinstance(nonce,str) or re.fullmatch('[0-9a-f]{32}',nonce) is None):
            raise ValueError('invalid_task_endpoint')
    url = url.rstrip('/')
    parsed = urlsplit(url)
    if (parsed.scheme != 'http' or parsed.hostname not in ('127.0.0.1','localhost','::1')
            or parsed.path or parsed.query or parsed.fragment or parsed.username or parsed.password):
        raise ValueError('G1_SPATIAL_TASK_URL must identify a loopback HTTP listener')
    if nonce is not None:
        try:
            with build_opener(ProxyHandler({})).open(url+'/health', timeout=2) as stream:
                data = stream.read(65537)
                if len(data)>65536:
                    raise ValueError('invalid_task_health')
                health = json.loads(data)
            if not isinstance(health,dict) or health.get('service') != 'g1-spatial-task' or health.get('instance_nonce') != nonce:
                raise ValueError('task_instance_changed')
        except OSError as exc:
            raise ValueError('task_service_unavailable: selected reverse tunnel is offline') from exc
    return url, nonce


def call_task(name, args, *, timeout_s=45):
    validate_value(SCENE_SCHEMAS[name], args)
    url, nonce = task_endpoint()
    payload = json.dumps(dict(name=name,arguments=args),allow_nan=False).encode()
    headers = {'Content-Type':'application/json'}
    if nonce is not None:
        headers['X-Spatial-Instance'] = nonce
    req = Request(url+'/tools/call', data=payload, headers=headers)
    try:
        with build_opener(ProxyHandler({})).open(req,timeout=timeout_s) as stream:
            if nonce is not None and stream.headers.get('X-Spatial-Instance') != nonce:
                raise ValueError('task_instance_changed')
            result = json.load(stream)
    except OSError as exc:
        raise ValueError('task_service_unavailable: check the workstation service and its reverse SSH forward') from exc
    return result

