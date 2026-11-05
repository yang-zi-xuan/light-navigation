"""Run the shipped phone page against a small SDK boundary, without network/API keys."""
import json
from pathlib import Path
import shutil
import subprocess

import pytest


PAGE = Path(__file__).resolve().parents[2] / 'phone_gps/android-helper/assets/phone-map.html'
NODE = shutil.which('node')


HARNESS = r'''
const fs = require('fs'), vm = require('vm'), assert = require('assert');
const page = fs.readFileSync(process.argv[1], 'utf8');
const script = page.match(/<script>([\s\S]*?)<\/script>/)[1];
const scenario = process.argv[2];
let map, now=1000, timerId=0, frames=[], replies=[], gestures=0;
const timers = new Map(), notices={textContent:''};
function later(fn, delay) { const id=++timerId;timers.set(id,{fn,due:now+delay});return id; }
function runFrames() { while(frames.length) {const batch=frames;frames=[];batch.forEach(f=>f());} }
function advance(ms) {
  now+=ms;
  for (const [id,timer] of [...timers]) if(timer.due<=now) {timers.delete(id);timer.fn();}
}
class FakeMap {
  constructor(id, options) { map=this;this.center=options.center;this.zoom=options.zoom;this.handlers={};this.fits=0;this.moves=0; }
  on(name, fn) {(this.handlers[name]||(this.handlers[name]=[])).push(fn);}
  off(name, fn) {this.handlers[name]=(this.handlers[name]||[]).filter(f=>f!==fn);}
  emit(name) {(this.handlers[name]||[]).slice().forEach(f=>f());}
  add() {} remove() {} resize() {} destroy() {}
  getCenter() {return this.center.slice();}
  getZoom() {return this.zoom;}
  setFitView() {this.fits++;this.emit('zoomstart');this.zoom=12;}
  setZoomAndCenter(zoom, center, immediately) {
    assert.strictEqual(immediately,true);this.moves++;this.emit('zoomstart');
    this.pendingCamera={zoom,center:center.slice()};
    if(!this.deferApply)this.applyCamera();
  }
  applyCamera() {this.zoom=this.pendingCamera.zoom;this.center=this.pendingCamera.center.slice();}
  getBounds() {
    const c=this.center, span=Math.pow(2,16-this.zoom)*0.005;
    return {getSouthWest:()=>[c[0]-span,c[1]-span],getNorthEast:()=>[c[0]+span,c[1]+span]};
  }
}
function Overlay() {}
const sandbox={Map, Math, Date, TextEncoder, isFinite, setTimeout:later, clearTimeout:id=>timers.delete(id),
  setInterval:()=>0,requestAnimationFrame:fn=>frames.push(fn),performance:{now:()=>now},
  document:{getElementById:()=>notices,createElement:()=>({}),head:{appendChild(){}}},
  AMap:{Map:FakeMap,Marker:Overlay,Circle:Overlay,Polyline:Overlay,Walking:function(){},PlaceSearch:function(){},
    convertFrom(){},plugin:(names,fn)=>fn()},
  PhoneMapBridge:{receiveResponse:(id,value)=>replies.push({id,...JSON.parse(value)}),viewportChanged:()=>gestures++},
  addEventListener() {}};
sandbox.window=sandbox;
vm.runInNewContext(script,sandbox);
const api=sandbox.PhoneMap;
function boot(generation=1) {
  api.initialize({generation,key:'fixture-key',security:'fixture-security',init_id:'init'+generation,map_id:'map'+generation});
  sandbox.__phoneMapSdkLoaded();map.emit('complete');
}
function gps(at=[117.13,31.82], changed=false) {
  api.update({generation:1,current:at,destination:null,waypoints:[],route:[],route_changed:changed,preview:false});
}
function coarse(options={}) {
  api.updateCoarse({generation:1,enabled:true,usable_for_visual_context:true,state:'ready',reference_only:true,
    navigable:false,point:[117.13,31.82],accuracy_m:27.5,age_ms:10,max_age_ms:30000,...options});
}
function control(id='one',options={}) {
  api.request({id,generation:1,operation:'viewport',payload:{request_id:id,zoom:1,offset_east_m:0,
    offset_north_m:0,source:'route_map',...options}});
}
function finish() {map.emit('complete');runFrames();}
function reply(id) {return replies.findLast(r=>r.id===id);}
function close(a,b) {assert.ok(Math.abs(a-b)<1e-8,`${a} != ${b}`);}
boot();
if(scenario==='zoom-and-offset') {
  gps();control('one',{zoom:2,offset_east_m:1000,offset_north_m:500});
  assert.strictEqual(reply('one'),undefined,'a reply must wait for map tiles/drawing');finish();
  const value=reply('one');assert.strictEqual(value.ok,true);assert.strictEqual(value.data.zoom_level,17);
  assert.strictEqual(value.data.actual_zoom,2);assert.strictEqual(value.data.anchor_source,'gps');
  close(value.data.center.longitude,117.13+1000/6378137/Math.cos(31.82*Math.PI/180)*180/Math.PI);
  close(value.data.center.latitude,31.82+500/6378137*180/Math.PI);
  assert.strictEqual(value.data.center.coordinate_system,'gcj02');
  assert.ok(value.data.bounds.east>value.data.bounds.west);
} else if(scenario==='coarse-and-wide') {
  coarse();control('wide',{zoom:0.25,offset_east_m:-200,offset_north_m:-100});finish();
  const value=reply('wide');assert.strictEqual(value.ok,true);assert.strictEqual(value.data.zoom_level,14);
  assert.strictEqual(value.data.anchor_source,'coarse_location');
  assert.ok(value.data.center.longitude<117.13);assert.ok(value.data.center.latitude<31.82);
} else if(scenario==='no-current-location') {
  control('missing');assert.strictEqual(reply('missing').error,'location_unavailable');assert.strictEqual(map.moves,0);
  coarse({age_ms:30001});control('stale');assert.strictEqual(reply('stale').error,'location_unavailable');
  assert.strictEqual(map.moves,0);
} else if(scenario==='absolute-reanchor') {
  gps();control('one',{offset_east_m:1000});finish();
  const first=reply('one').data.center.longitude;
  control('two',{offset_east_m:1000});finish();close(reply('two').data.center.longitude,first);
  gps([117.14,31.83]);control('three');finish();
  close(reply('three').data.center.longitude,117.14);close(reply('three').data.center.latitude,31.83);
} else if(scenario==='hold-explicit-view') {
  gps();control('one',{zoom:4,offset_east_m:1000});finish();
  const center=map.center.slice(), zoom=map.zoom, fitted=map.fits;
  gps([117.2,31.9],true);coarse();
  assert.strictEqual(map.fits,fitted);assert.strictEqual(map.zoom,zoom);close(map.center[0],center[0]);
  map.emit('dragstart');assert.strictEqual(gestures,1,'operator drag must invalidate claimed command geometry');
} else if(scenario==='automatic-fit') {
  gps([117.13,31.82],true);gps([117.14,31.83],true);
  assert.strictEqual(map.fits,2,'default automatic fit must survive its own zoom events');
  assert.strictEqual(gestures,0);
} else if(scenario==='cancel-and-newer') {
  gps();control('old',{zoom:2});api.cancel('old');control('new',{zoom:0.5});finish();
  assert.strictEqual(reply('old'),undefined);assert.strictEqual(reply('new').ok,true);
  assert.strictEqual(reply('new').data.actual_zoom,0.5);
  map.emit('dragstart');assert.strictEqual(gestures,1);
} else if(scenario==='cancel-only') {
  gps();control('old');api.cancel('old');finish();
  assert.strictEqual(reply('old'),undefined);map.emit('dragstart');
  assert.strictEqual(gestures,1,'cancelled viewport must not leave gestures disabled');
} else if(scenario==='late-old-render') {
  gps();control('old',{zoom:2});map.emit('complete');
  control('new',{zoom:4});runFrames();
  assert.strictEqual(reply('old'),undefined,'late old render must not acknowledge newer viewport geometry');
  finish();assert.strictEqual(reply('new').ok,true);assert.strictEqual(reply('new').data.actual_zoom,4);
} else if(scenario==='same-view-no-event') {
  gps();control('first');finish();control('second');runFrames();
  assert.strictEqual(reply('second').ok,true,'already applied view must not require a new map-complete event');
} else if(scenario==='moveend-without-complete' || scenario==='zoomend-without-complete') {
  gps();control('changed',{zoom:2,offset_east_m:1000});
  map.emit(scenario==='moveend-without-complete'?'moveend':'zoomend');runFrames();
  assert.strictEqual(reply('changed').ok,true,'SDK end event plus actual camera state must suffice without another tile-complete event');
  assert.strictEqual(reply('changed').data.actual_zoom,2);
  assert.ok(reply('changed').data.center.longitude>117.13);
} else if(scenario==='early-end-event') {
  gps();map.deferApply=true;control('changing',{zoom:2,offset_east_m:1000});
  map.emit('zoomend');runFrames();
  assert.strictEqual(reply('changing'),undefined,'early event before zoom/center apply must not acknowledge');
  map.zoom=17;map.emit('zoomend');runFrames();
  assert.strictEqual(reply('changing'),undefined,'matching zoom alone must not acknowledge an old center');
  map.applyCamera();map.emit('moveend');runFrames();
  assert.strictEqual(reply('changing').ok,true);
  assert.strictEqual(reply('changing').data.zoom_level,17);
  assert.ok(reply('changing').data.center.longitude>117.13);
} else if(scenario==='timeout') {
  gps();map.deferApply=true;control('timeout',{zoom:2});advance(10001);
  assert.strictEqual(reply('timeout').ok,false);assert.strictEqual(reply('timeout').error,'map_render_timeout');
  finish();assert.strictEqual(reply('timeout').ok,false,'late complete must not replace failure');
} else if(scenario==='invalid-values') {
  gps();for (const [id,options] of [['bad-zoom',{zoom:9}],['bad-east',{offset_east_m:50001}],
    ['bad-north',{offset_north_m:NaN}],['bool',{zoom:true}]]) {
    control(id,options);assert.strictEqual(reply(id).error,'invalid_request');
  }
  assert.strictEqual(map.moves,0);
} else throw new Error('Unknown scenario');
console.log(JSON.stringify({ok:true,scenario}));
'''


@pytest.mark.skipif(NODE is None, reason='node is required to exercise the actual shipped JavaScript')
@pytest.mark.parametrize('scenario', [
    'zoom-and-offset', 'coarse-and-wide', 'no-current-location', 'absolute-reanchor',
    'hold-explicit-view', 'automatic-fit', 'cancel-and-newer', 'cancel-only',
    'late-old-render', 'same-view-no-event', 'moveend-without-complete',
    'zoomend-without-complete', 'early-end-event', 'timeout', 'invalid-values',
])
def test_phone_page_viewport_behavior(scenario):
    completed = subprocess.run([NODE, '-e', HARNESS, str(PAGE), scenario], text=True,
                               capture_output=True, timeout=10)
    assert completed.returncode == 0, completed.stderr
    assert json.loads(completed.stdout) == {'ok': True, 'scenario': scenario}
