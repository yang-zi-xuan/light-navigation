#!/usr/bin/env python3
"""Serve bounded snapshots on loopback for the existing console's authenticated proxy."""
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler,ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from g1_spatial_memory.srv import GetScene, GetSceneChunk, GetSceneDelta
from scene_data import BodyCache,empty_scene,scene_payload
from task_observations import ObservationStream


def query_uint(query,key,maximum):
    values=query.get(key,[])
    if len(values)!=1:
        raise ValueError('missing or repeated '+key)
    text=values[0]
    if len(text)>20 or not text.isascii() or not text.isdecimal():
        raise ValueError('invalid '+key)
    value=int(text)
    if value>maximum or text!=str(value):
        raise ValueError('invalid '+key)
    return value


def little_endian_bytes(values):
    if sys.byteorder != 'little':
        values=values[:]
        values.byteswap()
    return values.tobytes()


class Bridge(Node):
    def __init__(self):
        super().__init__('spatial_scene_bridge')
        ns = self.declare_parameter('memory_namespace','/spatial_memory').value.rstrip('/')
        port = self.declare_parameter('http_port',18765).value
        self.limit = self.declare_parameter('display_points',8192).value
        if not 1 <= self.limit <= 8192:
            raise ValueError('display_points must be in [1,8192]')
        self.client = self.create_client(GetScene,ns+'/get_scene')
        self.chunk_client = self.create_client(GetSceneChunk,ns+'/get_scene_chunk')
        self.delta_client = self.create_client(GetSceneDelta,ns+'/get_scene_delta')
        self.downloads = threading.BoundedSemaphore(2)
        self.body = BodyCache()
        self.state = threading.Condition()
        self.scene = None
        self.last_result = self.last_call = self.last_request = -1e10
        self.pending = None
        self.create_subscription(String,ns+'/body',self.on_body,qos_profile_sensor_data)
        self.observations = ObservationStream(self, ns)
        self.create_timer(.1,self.poll)
        node = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                url = urlsplit(self.path)
                if url.path in ('/api/spatial-memory/points','/api/spatial-memory/delta','/api/spatial-memory/observation'):
                    try:
                        query = parse_qs(url.query, strict_parsing=True, keep_blank_values=True) if url.query else {}
                        if url.path.endswith('/observation'):
                            if set(query)-{'after','generation'} or len(query.get('generation',[]))>1:
                                raise ValueError('invalid observation query')
                            generation=query.get('generation',[None])[0]
                            if generation is not None and (len(generation)>64 or not generation.isalnum()):
                                raise ValueError('invalid observation generation')
                            frame=node.observations.read(query_uint(query,'after',2**64-1),generation)
                        elif url.path.endswith('/delta'):
                            if set(query)!={'session','after'}:
                                raise ValueError('invalid cursor query')
                            session=query_uint(query,'session',2**64-1)
                            if not session: raise ValueError('missing session')
                            frame=node.delta_bytes(session,query_uint(query,'after',2**64-1))
                        elif not query:
                            frame=node.point_bytes(None)
                        else:
                            indexed='indexed' in query
                            if set(query)-{'chunk','indexed'} or (indexed and query['indexed']!=['1']):
                                raise ValueError('invalid chunk query')
                            frame=node.point_bytes(query_uint(query,'chunk',127),indexed)
                    except ValueError:
                        self.send_error(400)
                        return
                    if frame is None:
                        self.send_response(204)
                        self.send_header('Cache-Control','no-store')
                        self.end_headers()
                        return
                    headers, payload = frame
                    self.send_response(200)
                    self.send_header('Content-Type','application/octet-stream')
                    for key,value in headers.items():
                        self.send_header('X-Spatial-'+key, str(value))
                elif url.path in ('/api/spatial-memory/snapshot','/api/spatial-memory/task-snapshot'):
                    state=node.snapshot()
                    if url.path.endswith('/task-snapshot'):
                        state.pop('points',None)
                    payload=json.dumps(state,allow_nan=False,separators=(',',':')).encode()
                    self.send_response(200)
                    self.send_header('Content-Type','application/json')
                else:
                    self.send_error(404)
                    return
                self.send_header('Cache-Control','no-store')
                self.send_header('Content-Length',str(len(payload)))
                self.end_headers()
                try:
                    self.wfile.write(payload)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def setup(self):
                super().setup()
                self.connection.settimeout(2)

            def log_message(self,*args):
                pass

        self.http = ThreadingHTTPServer(('127.0.0.1',port),Handler)
        self.io_thread = threading.Thread(target=self.http.serve_forever,daemon=True)
        self.io_thread.start()

    def on_body(self,msg):
        with self.state:
            self.body.update(msg)

    def read_binary_service(self,client,request):
        # Only the requesting HTTP thread waits. Pose and body callbacks keep spinning.
        # An entire scan transfers one bounded slot range at a time, never a copy of the pool.
        if not self.downloads.acquire(blocking=False):
            return None
        try:
            if not client.service_is_ready():
                return None
            future = client.call_async(request)
            ready = threading.Event()
            future.add_done_callback(lambda _: ready.set())
            if not ready.wait(1.5):
                client.remove_pending_request(future)
                future.cancel()
                return None
            return future.result()
        finally:
            self.downloads.release()

    def point_bytes(self,chunk,indexed=False):
        if chunk is None:
            request=GetScene.Request()
            request.limit=131072
            data=self.read_binary_service(self.client,request)
        else:
            request=GetSceneChunk.Request()
            request.chunk=chunk
            request.include_slot_offsets=indexed
            data=self.read_binary_service(self.chunk_client,request)
        if data is None or data.status!='ok':
            return None
        headers=dict(Session=data.session, Revision=data.revision, Stored=data.stored_points)
        payload=little_endian_bytes(data.xyz)
        if chunk is not None:
            headers.update(Chunk=data.chunk, Slots=data.allocated_slots)
            headers['Chunk-Revision']=data.chunk_revision
        if indexed:
            if len(data.slot_offsets)*3!=len(data.xyz):
                return None
            headers['Offsets']='u16'
            headers['Delta-Head']=data.delta_head
            payload+=little_endian_bytes(data.slot_offsets)
        return headers,payload

    def delta_bytes(self,session,after):
        request=GetSceneDelta.Request()
        request.session=session
        request.after=after
        request.limit=32768
        data=self.read_binary_service(self.delta_client,request)
        if data is None or data.status not in ('ok','history_gap','session_changed'):
            return None
        if len(data.slots)>32768 or len(data.xyz)!=3*len(data.slots):
            return None
        headers=dict(Session=data.session, Revision=data.revision, Stored=data.stored_points,
                     Slots=data.allocated_slots)
        headers.update({'Delta-Status':data.status,'Delta-Next':data.next,'Delta-Head':data.head})
        return headers,little_endian_bytes(data.slots)+little_endian_bytes(data.xyz)

    def poll(self):
        now = time.monotonic()
        if self.pending is not None:
            if now-self.last_call > 1.5:
                future,self.pending = self.pending,None
                self.client.remove_pending_request(future)
                future.cancel()
            return
        if now-self.last_request > 2.0 or now-self.last_call < .25 or not self.client.service_is_ready():
            return
        self.last_call = now
        request=GetScene.Request()
        request.limit=self.limit
        future=self.client.call_async(request)
        self.pending=future
        future.add_done_callback(self.received)

    def received(self,future):
        if future is not self.pending:
            return
        self.pending=None
        try:
            response=future.result()
            scene=scene_payload(response)
        except (RuntimeError,ValueError,AttributeError):
            return
        with self.state:
            self.scene=scene
            self.last_result=time.monotonic()
            self.state.notify_all()

    def snapshot(self):
        with self.state:
            self.last_request=time.monotonic()
            if self.last_request-self.last_result > .9:
                self.state.wait_for(lambda: time.monotonic()-self.last_result < .9,timeout=.75)
            age=time.monotonic()-self.last_result
            data=self.scene.copy() if self.scene is not None and age<3 else empty_scene()
            if self.scene is not None and age<3:
                data['receipt_age_s']=round(age,3)
                if age>.9:
                    data['fresh']=False
                    data['status']='snapshot_stale'
            data['body']=self.body.view(data)
            return data

    def close(self):
        self.http.shutdown()
        self.http.server_close()
        self.io_thread.join(2)


def main():
    rclpy.init()
    node=Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()
