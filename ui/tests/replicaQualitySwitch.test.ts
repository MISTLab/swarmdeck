import assert from 'node:assert/strict';
import test from 'node:test';
import {readFileSync} from 'node:fs';
import {ReplicaStreamLoad} from '../src/lib/components/map3d/replicaStreamLoad.ts';
import {VoxelTerrain} from '../src/lib/components/map3d/voxelTerrain.ts';
import {TerrainTiles, type TerrainUpdate} from '../src/lib/components/map3d/terrainTiles.ts';
import {parseReplicaStreamPage} from '../src/lib/components/replicas/replicaStreamProtocol.ts';

const fixture=JSON.parse(readFileSync(new URL('../../server/tests/fixtures/replica_stream/01-bootstrap-page1.json',import.meta.url),'utf8')).response.body;
const selection={scope:'fleet' as const,sessionId:fixture.session_id,componentId:fixture.component_id,robotId:''};
const settle=async()=>{for(let i=0;i<60;i++)await Promise.resolve();};
function harness(pointCount:number,rawBudget?:number) {
  const page=structuredClone(fixture);page.complete=true;
  for(const s of page.submaps)for(const c of s.chunks){c.encoding='application/vnd.swarmdeck.xyz-f32.v1';c.point_count=pointCount;c.size_bytes=16+pointCount*12;}
  const bytes=new Uint8Array(16+pointCount*12);bytes.set(new TextEncoder().encode('SDXYZ1\0\0'));new DataView(bytes.buffer).setBigUint64(8,BigInt(pointCount),true);
  const terrain=new VoxelTerrain(),worker=new TerrainTiles('balanced',80000,rawBudget);
  const requests:string[]=[],cache:RequestCache[]=[],messages:string[]=[],polls:(string|null)[]=[];
  const pending:(()=>void)[]=[],replies:(TerrainUpdate&{generation:number})[]=[];
  let held=false,deferReplies=false,clears=0;
  const clear=terrain.clear.bind(terrain);terrain.clear=()=>{clears++;clear();};
  const load=new ReplicaStreamLoad({terrain,worker:{postMessage(message,transfer){
    messages.push(message.op);
    const copy=structuredClone(message,{transfer:transfer as ArrayBuffer[]});
    const result=worker.message(copy);
    if(result){const reply={...result,generation:copy.generation};if(deferReplies)replies.push(reply);else queueMicrotask(()=>load.receive(reply));}
  }},fetch:(async(url,options)=>{
    if(String(url).includes('/stream/')){const cursor=new URL(String(url),'http://test').searchParams.get('cursor');polls.push(cursor);return cursor?new Response(null,{status:304}):Response.json(page);}
    requests.push(String(url).split('/').at(-1)!);cache.push(options!.cache!);
    if(held)await new Promise<void>((resolve,reject)=>{pending.push(resolve);options?.signal?.addEventListener('abort',()=>reject(Error('aborted')),{once:true});});
    return new Response(bytes);
  }) as typeof fetch,onUpdate(){},requestRender(){}});
  return {load,terrain,worker,page,requests,cache,messages,polls,get clears(){return clears;},
    hold(){held=true;},async release(){held=false;pending.splice(0).forEach(resolve=>resolve());await settle();},
    defer(){deferReplies=true;},async deliver(){deferReplies=false;replies.splice(0).forEach(reply=>load.receive(reply));await settle();},
    dispose(){load.dispose();terrain.dispose();}};
}

test('low to high to low to balanced fetches only finer point ranges and never clears terrain',async t=>{
  t.mock.timers.enable({apis:['setTimeout','Date']});const h=harness(400000);
  try {
    h.load.setQuality('low');h.load.start(selection);await settle();t.mock.timers.tick(250);await settle();
    const clears=h.clears,generation=h.load.generation,cursor=h.load.client.cursor;
    const strides=()=>[...h.terrain.points.ranges.values()].map(r=>r.stride);
    assert.equal(h.requests.length,2);assert.equal(h.terrain.pointCount,200000);assert.deepEqual(strides(),[4,4]);
    const mesh=h.terrain.tiles.values().next().value;assert.ok(mesh);assert.equal(mesh.voxel.visible,true);
    h.hold();h.load.setQuality('high');await settle();
    assert.equal(h.clears,clears);assert.equal(h.terrain.tiles.values().next().value,mesh);assert.equal(h.terrain.pointCount,200000);
    assert.equal(h.requests.length,4);await h.release();assert.equal(h.terrain.pointCount,800000);assert.deepEqual(strides(),[1,1]);
    t.mock.timers.tick(250);await settle();assert.equal(h.worker.voxelSize,0.15);
    h.load.setQuality('low');assert.equal(h.terrain.pointCount,200000);assert.deepEqual(strides(),[4,4]);await settle();
    assert.equal(h.requests.length,4);t.mock.timers.tick(250);await settle();assert.equal(h.worker.voxelSize,0.3);
    h.hold();h.load.setQuality('balanced');await settle();assert.equal(h.requests.length,6);assert.equal(h.terrain.pointCount,200000);
    await h.release();assert.equal(h.terrain.pointCount,400000);assert.deepEqual(strides(),[2,2]);
    t.mock.timers.tick(250);await settle();assert.equal(h.worker.voxelSize,0.2);
    assert.equal(h.clears,clears);assert.equal(h.load.generation,generation);assert.equal(h.load.client.cursor,cursor);assert.equal(h.polls.length,1);
    assert.deepEqual(h.cache,Array(6).fill('force-cache'));assert.equal(h.worker.retainedChunkBytes,9600000);
    // Paused upgrades queue refinement without reading; lowering before resume cancels it.
    h.load.stop();h.load.setQuality('high');await settle();assert.equal(h.requests.length,6);
    h.load.setQuality('low');h.load.start(selection);await settle();assert.equal(h.requests.length,6);assert.equal(h.terrain.pointCount,200000);
    // Already issued refinements may finish after a downgrade, but must not restore old detail.
    h.hold();h.load.setQuality('high');await settle();assert.equal(h.requests.length,8);
    h.load.setQuality('low');await h.release();assert.equal(h.requests.length,8);assert.equal(h.terrain.pointCount,200000);assert.deepEqual(strides(),[4,4]);
    assert.equal(h.clears,clears);
  } finally {h.dispose();}
});

test('an upgrade refills a worker-guard eviction even when its point range is already full detail',async t=>{
  t.mock.timers.enable({apis:['setTimeout','Date']});const h=harness(4,48);
  try {
    h.load.setQuality('low');h.load.start(selection);await settle();t.mock.timers.tick(250);await settle();
    const first=h.requests[0],clears=h.clears;assert.equal(h.requests.length,2);assert.equal(h.worker.retainedChunkBytes,48);
    h.load.setQuality('high');await settle();assert.deepEqual(h.requests,[first,h.requests[1],first]);
    assert.equal(h.clears,clears);assert.equal(h.terrain.pointCount,8);assert.equal(h.worker.retainedChunkBytes,48);
  } finally {h.dispose();}
});

test('an eviction reply in flight during an upgrade is refilled after its quality flush',async t=>{
  t.mock.timers.enable({apis:['setTimeout','Date']});const h=harness(4,48);
  try {
    h.load.setQuality('low');h.defer();h.load.start(selection);await settle();t.mock.timers.tick(250);await settle();
    assert.equal(h.requests.length,2);const first=h.requests[0];h.load.setQuality('high');t.mock.timers.tick(250);await settle();
    await h.deliver();assert.equal(h.requests.length,3);assert.equal(h.requests[2],first);assert.equal(h.terrain.pointCount,8);
  } finally {h.dispose();}
});

test('a downgrade supersedes an in-flight upgrade refill without issuing chunk requests',async t=>{
  t.mock.timers.enable({apis:['setTimeout','Date']});const h=harness(4,48);
  try {
    h.load.setQuality('low');h.defer();h.load.start(selection);await settle();t.mock.timers.tick(250);await settle();
    h.load.setQuality('high');t.mock.timers.tick(250);await settle();h.load.setQuality('low');
    await h.deliver();t.mock.timers.tick(250);await settle();assert.equal(h.requests.length,2);assert.equal(h.terrain.pointCount,8);
  } finally {h.dispose();}
});

test('only a newly selected chunk is fetched and a retired chunk leaves both points and worker cache',async t=>{
  t.mock.timers.enable({apis:['setTimeout','Date']});const h=harness(4);
  try {
    h.load.start(selection);await settle();const delta=structuredClone(h.page),slot=delta.submaps[0].slot,old=delta.submaps[0].chunks[0].sha256;
    delta.reset=false;delta.cursor='replacement';delta.submaps[0].chunks[0].sha256='d'.repeat(64);
    h.load.apply(parseReplicaStreamPage(delta));await settle();
    assert.equal(h.requests.length,3);assert.equal(h.requests[2],'d'.repeat(64));assert.equal(h.terrain.pointCount,8);
    assert.equal(h.terrain.points.ranges.has(`${slot}:${old}`),false);assert.equal(h.worker.slots.get(slot)!.chunks.has(old),false);
    assert.equal(h.worker.retainedChunkBytes,96);assert.ok(h.messages.includes('removeChunk'));
    const clears=h.clears;h.load.setQuality('low');h.load.setQuality('high');await settle();
    assert.equal(h.requests.length,3);assert.equal(h.clears,clears);assert.equal(h.worker.slots.get(slot)!.chunks.has(old),false);
  } finally {h.dispose();}
});
