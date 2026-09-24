import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { parseReplicaStreamPage } from '../src/lib/components/replicas/replicaStreamProtocol.ts';
import { ReplicaStreamLoad } from '../src/lib/components/map3d/replicaStreamLoad.ts';
import { VoxelTerrain } from '../src/lib/components/map3d/voxelTerrain.ts';
const page=JSON.parse(readFileSync(new URL('../../server/tests/fixtures/replica_stream/01-bootstrap-page1.json',import.meta.url),'utf8')).response.body;
const selection={scope:'fleet' as const,sessionId:page.session_id,componentId:page.component_id,robotId:''};
const settle=async()=>{for(let i=0;i<40;i++)await Promise.resolve();};
const payload=()=>{const b=new Uint8Array(80);b.set(new TextEncoder().encode('SDRGB1\0\0'));new DataView(b.buffer).setBigUint64(8,4n,true);return b;};
test('a load receiving chunks past 20 seconds keeps showing them; epoch resets use force-cache',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const terrain=new VoxelTerrain();let request=0;
 const p=structuredClone(page);p.complete=true;
 p.submaps[0].chunks=Array.from({length:240},(_,i)=>({...p.submaps[0].chunks[0],sha256:i.toString(16).padStart(64,'0')}));
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async(url,o)=>{if(String(url).includes('/stream/'))return request++===0?Response.json(p):new Response(null,{status:304});assert.equal(o?.cache,'force-cache');await new Promise(r=>setTimeout(r,1000));return new Response(payload());}) as typeof fetch,onUpdate(){},requestRender(){}});
 load.start(selection);await settle();for(let i=0;i<60;i++){t.mock.timers.tick(1000);await settle();}
 assert.equal(terrain.pointCount,240*4);load.dispose();terrain.dispose();
});
test('pose and placement deltas touch only changed rows and worker messages; frame changes reset view once',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const terrain=new VoxelTerrain(),messages:any[]=[];let resets=0;
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(m){messages.push(m);}},fetch:(async(url)=>String(url).includes('/chunks/')?new Response(payload()):new Promise(()=>{})) as typeof fetch,onUpdate(_c,reset){if(reset)resets++;},requestRender(){}});
 load.start(selection);load.apply(parseReplicaStreamPage(page));await settle();t.mock.timers.tick(250);await settle();messages.length=0;terrain.points.uploadedTexels=0;terrain.points.uploadedAttributeBytes=0;
 const delta=structuredClone(page);delta.reset=false;delta.cursor='next';delta.placements=[];delta.submaps=[];
 const bytes=Buffer.from(delta.transforms,'base64');bytes.writeFloatLE(12,16);delta.transforms=bytes.toString('base64');load.apply(parseReplicaStreamPage(delta));
 assert.equal(terrain.points.uploadedTexels,3);assert.equal(terrain.points.uploadedAttributeBytes,0);assert.deepEqual(messages.map(m=>m.op),['slot']);
 messages.length=0;terrain.points.uploadedTexels=0;delta.transforms='';delta.placements=[structuredClone(page.placements[0])];delta.placements[0].T_world_component[0][3]=20;delta.cursor='placement';load.apply(parseReplicaStreamPage(delta));assert.equal(terrain.points.uploadedTexels,3);assert.deepEqual(messages.map(m=>m.op),['placement']);
 delta.header.frame_revision='new-frame';delta.cursor='frame';delta.reset=true;load.apply(parseReplicaStreamPage(delta));load.apply(parseReplicaStreamPage(delta));assert.equal(resets,2);load.dispose();terrain.dispose();
});
test('tile replies queued before a selection or quality reset are dropped',()=>{
 const terrain=new VoxelTerrain();const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async()=>new Promise(()=>{})) as typeof fetch,onUpdate(){},requestRender(){}});
 load.start(selection);const previous=load.generation;
 const tile={key:'0,0',voxels:{centers:new Float32Array([1,1,1]),colors:new Float32Array([1,0,0]),owners:['r']},mesh:{positions:new Float32Array(),normals:new Float32Array(),colors:new Float32Array(),owners:[]},ground:[],heights:[]};
 load.setQuality('high');load.receive({generation:previous,tiles:[tile],removedTiles:[],voxelSize:0.2});assert.equal(terrain.voxelCount,0);
 load.receive({generation:load.generation,tiles:[tile],removedTiles:[],voxelSize:0.2});assert.equal(terrain.voxelCount,1);
 load.start({...selection,componentId:'other'});load.receive({generation:previous,tiles:[tile],removedTiles:[],voxelSize:0.2});assert.equal(terrain.voxelCount,0);load.dispose();terrain.dispose();
});
test('an invalid reset page preserves held model and points atomically',()=>{
 const terrain=new VoxelTerrain();const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async()=>new Promise(()=>{})) as typeof fetch,onUpdate(){},requestRender(){}});
 load.start(selection);load.apply(parseReplicaStreamPage(page));terrain.points.append(1,'held',new Float32Array([1,2,3]),1);
 const before=load.model.slots.size;const invalid=structuredClone(page);invalid.cursor='bad';invalid.transforms='';
 assert.throws(()=>load.apply(parseReplicaStreamPage(invalid)),/I1/);assert.equal(load.model.slots.size,before);assert.equal(terrain.pointCount,1);load.dispose();terrain.dispose();
});
test('a ten-minute outage recovers waiting chunks on a 304 without a reset or duplicate downloads',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});let online=false,boot=true,draws=0;const messages:string[]=[],terrain=new VoxelTerrain();
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(m){messages.push(m.op);}},fetch:(async(url,o)=>{
  if(String(url).includes('/stream/')){if(boot){boot=false;return Response.json({...page,complete:true});}if(!online)throw Error('offline');assert.equal(new Headers(o?.headers).get('If-None-Match'),`"${page.cursor}"`);return new Response(null,{status:304});}
  if(!online)throw Error('offline');assert.equal(o?.cache,'force-cache');return new Response(payload());
 }) as typeof fetch,onUpdate(){},requestRender(){draws++;}});
 load.start(selection);await settle();for(let i=0;i<40;i++){t.mock.timers.tick(15000);await settle();}
 const resets=messages.filter(m=>m==='reset').length;online=true;t.mock.timers.tick(15000);await settle();t.mock.timers.tick(250);await settle();
 assert.equal(terrain.pointCount,8);assert.equal(messages.filter(m=>m==='reset').length,resets);assert.equal(messages.filter(m=>m==='addChunk').length,2);
 const before=messages.length,rendered=draws;for(let i=0;i<30;i++){t.mock.timers.tick(2000);await settle();}assert.equal(messages.length,before);assert.equal(draws,rendered);load.dispose();terrain.dispose();
});
test('an epoch reset clears the model and reuses cached chunks',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});let calls=0;const caches:RequestCache[]=[],terrain=new VoxelTerrain();
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async(url,o)=>{
  if(String(url).includes('/stream/'))return ++calls===1?Response.json({...page,complete:true}):calls===2?Response.json({...page,epoch:'new',cursor:'opaque-new',complete:true}):new Response(null,{status:304});
  caches.push(o!.cache!);return new Response(payload());
 }) as typeof fetch,onUpdate(){},requestRender(){}});
 load.start(selection);await settle();assert.equal(terrain.pointCount,8);t.mock.timers.tick(2000);await settle();assert.equal(terrain.pointCount,8);assert.equal(load.model.epoch,'new');assert.deepEqual(caches,['force-cache','force-cache','force-cache','force-cache']);load.dispose();terrain.dispose();
});
test('resuming a hidden view flushes changes received just before it paused',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const terrain=new VoxelTerrain(),messages:string[]=[];
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(m){messages.push(m.op);}},fetch:(async()=>new Promise(()=>{})) as typeof fetch,onUpdate(){},requestRender(){}});
 load.start(selection);load.apply(parseReplicaStreamPage(page));load.stop();t.mock.timers.tick(1000);assert.ok(!messages.includes('flush'));load.start(selection);t.mock.timers.tick(250);assert.ok(messages.includes('flush'));load.dispose();terrain.dispose();
});
test('revision-3 group and owner pages update goal provenance with scope-specific frame resets', t => {
 t.mock.timers.enable({apis:['setTimeout','Date']});
 for (const [names, scope, expectedResets] of [
  [['13-group-bootstrap-unoptimized','14-group-new-frame-when-the-order-is-known'],'fleet',[true,true]],
  [['15-owner-scope-bootstrap','16-owner-scope-order-known'],'robot',[true,false]]
 ] as const) {
  const pages=names.map(name=>JSON.parse(readFileSync(new URL(`../../server/tests/fixtures/replica_stream/${name}.json`,import.meta.url),'utf8')).response.body);
  const terrain=new VoxelTerrain(),resets:boolean[]=[],orders:unknown[]=[];
  const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async()=>new Promise(()=>{})) as typeof fetch,
   onUpdate(cloud,reset){resets.push(reset);orders.push(cloud.view.solution_order);},requestRender(){}});
  load.start({scope,sessionId:pages[0].session_id,componentId:pages[0].component_id,robotId:pages[0].robot_id??'fleet'});
  for(const p of pages)load.apply(parseReplicaStreamPage(p));
  assert.deepEqual(orders,[null,[3,0]]);assert.deepEqual(resets,expectedResets);
  assert.equal(load.model.placements.get(0)!.run_id,pages[1].placements[0].run_id);
  load.dispose();terrain.dispose();
 }
});
test('forgetting a cleared selection lets A to none to A redraw from a bootstrap',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const terrain=new VoxelTerrain(),cursors:(string|null)[]=[],clouds:any[]=[];
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async url=>{
  if(String(url).includes('/stream/')){const cursor=new URL(String(url),'http://test').searchParams.get('cursor');cursors.push(cursor);return cursor?new Response(null,{status:304}):Response.json({...page,complete:true});}
  return new Response(payload());
 }) as typeof fetch,onUpdate(c){clouds.push(c);},requestRender(){}});
 load.start(selection);await settle();assert.equal(terrain.pointCount,8);
 load.forget();assert.equal(terrain.pointCount,0);assert.equal(load.model.slots.size,0);assert.equal(load.client.cursor,null);
 const previous=clouds.length;load.start(selection);await settle();
 assert.deepEqual(cursors,[null,null]);assert.equal(terrain.pointCount,8);assert.ok(clouds.length>previous);
 assert.equal(clouds.at(-1).view.component_id,selection.componentId);assert.deepEqual(clouds.at(-1).view.solution_order,page.header.solution_order);
 load.dispose();terrain.dispose();
});
test('healthy conditional polls preserve the capped backoff of a persistently missing chunk',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const terrain=new VoxelTerrain(),attempts:number[]=[];let bootstrap=true;const start=Date.now();
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async url=>{
  if(String(url).includes('/stream/')){if(bootstrap){bootstrap=false;return Response.json({...page,complete:true});}return new Response(null,{status:304});}
  attempts.push(Date.now()-start);return new Response(null,{status:404});
 }) as typeof fetch,onUpdate(){},requestRender(){}});
 try {load.start(selection);await settle();for(let i=0;i<6;i++){t.mock.timers.tick(2000);await settle();}
  assert.deepEqual(attempts,[0,0,2000,2000,10000,10000]);
 } finally {load.dispose();terrain.dispose();}
});
test('owner removal preserves an in-flight tile tombstone from the same stream', t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const terrain=new VoxelTerrain(),messages:any[]=[];
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(m){messages.push(m);}},fetch:(async()=>new Promise(()=>{})) as typeof fetch,onUpdate(){},requestRender(){}});
 try {
  load.start(selection);load.apply(parseReplicaStreamPage(page));
  const generation=load.generation;
  const tile={key:'0,0',voxels:{centers:new Float32Array([1,1,1]),colors:new Float32Array([1,0,0]),owners:['r']},mesh:{positions:new Float32Array(),normals:new Float32Array(),colors:new Float32Array(),owners:[]},ground:[],heights:[]};
  load.receive({generation,tiles:[tile],removedTiles:[],voxelSize:0.2});
  const queued={generation,tiles:[],removedTiles:['0,0'],voxelSize:0.2};
  load.removeOwner(page.submaps[0].owner);load.receive(queued);
  assert.equal(terrain.tiles.has('0,0'),false);assert.equal(load.generation,generation);
  assert.ok(messages.some(m=>m.op==='removeSlot'&&m.generation===generation));
 } finally {load.dispose();terrain.dispose();}
});
test('quality changes retain metadata and cursor and reissue only cached chunks',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const terrain=new VoxelTerrain(),requests:{cursor:string|null;etag:string|null}[]=[],caches:RequestCache[]=[],messages:any[]=[];
 const load=new ReplicaStreamLoad({terrain,worker:{postMessage(m){messages.push(m);}},fetch:(async(url,options)=>{
  if(String(url).includes('/stream/')){requests.push({cursor:new URL(String(url),'http://test').searchParams.get('cursor'),etag:new Headers(options?.headers).get('If-None-Match')});return requests.length===1?Response.json({...page,complete:true}):new Response(null,{status:304});}
  caches.push(options!.cache!);return new Response(payload());
 }) as typeof fetch,onUpdate(){},requestRender(){}});
 try {
  load.start(selection);await settle();const header=load.model.header,slots=[...load.model.slots.values()],cursor=load.client.cursor,generation=load.generation;
  assert.equal(terrain.pointCount,8);load.setQuality('high');
  assert.equal(load.model.header,header);assert.deepEqual([...load.model.slots.values()],slots);assert.equal(load.model.cursor,cursor);assert.equal(load.client.cursor,cursor);
  await settle();assert.equal(requests.length,1);assert.equal(terrain.pointCount,8);assert.equal(load.generation,generation+1);
  assert.deepEqual(caches,['force-cache','force-cache','force-cache','force-cache']);assert.equal(messages.filter(m=>m.op==='reset').at(-1).quality,'high');
  t.mock.timers.tick(2000);await settle();assert.deepEqual(requests[1],{cursor,etag:`"${cursor}"`});
  load.stop();const reads=caches.length,polls=requests.length;load.setQuality('low');await settle();assert.equal(caches.length,reads);assert.equal(requests.length,polls);assert.equal(load.client.cursor,cursor);
  load.start(selection);await settle();assert.equal(terrain.pointCount,8);assert.equal(caches.length,reads+2);assert.deepEqual(requests.at(-1),{cursor,etag:`"${cursor}"`});
 } finally {load.dispose();terrain.dispose();}
});
