import assert from 'node:assert/strict';
import test from 'node:test';
import { ChunkFetcher } from '../src/lib/components/map3d/chunkFetcher.ts';
const ref = {sha256: 'a'.repeat(64), encoding: 'application/vnd.swarmdeck.xyz-f32.v1', size_bytes: 28, point_count: 1, bounds: [[0,0,0],[1,1,1]] as [[number,number,number],[number,number,number]]};
const body = () => { const b = new Uint8Array(28); b.set(new TextEncoder().encode('SDXYZ1\0\0')); new DataView(b.buffer).setBigUint64(8,1n,true); return b; };
const settle = async () => { for(let i=0;i<20;i++) await Promise.resolve(); };
test('chunks are fetched nearest the focus first with four concurrent requests', async () => {
  const starts: string[] = []; const f = new ChunkFetcher({fetch: (async (url) => { starts.push(String(url)); return new Promise(() => {}); }) as typeof fetch, onChunk() {}});
  for (const i of [9,8,7,6,5,4]) f.add({slot:i, ref:{...ref,sha256:String(i).repeat(64)}, center:[i,0,0], observedAtNs:i});
  f.pump(); await settle();
  assert.deepEqual(starts.map(s=>s.slice(-64)[0]), ['4','5','6','7']); f.stop();
});
test('a hung chunk times out alone and retries without abandoning other chunks', async t => {
  t.mock.timers.enable({apis:['setTimeout','Date']}); let attempts=0; const done: number[]=[];
  const f = new ChunkFetcher({fetch: (async (_url, options) => {
    attempts++; if(attempts===1) return new Promise((_r,reject) => options?.signal?.addEventListener('abort',()=>reject(new Error('abort'))));
    return new Response(body());
  }) as typeof fetch,onChunk(c){done.push(c.slot);}});
  f.add({slot:0,ref,center:[0,0,0],observedAtNs:0}); f.add({slot:1,ref,center:[1,0,0],observedAtNs:0}); f.pump();
  await settle(); assert.deepEqual(done,[1]);
  t.mock.timers.tick(15000); await settle(); t.mock.timers.tick(2000); await settle();
  assert.deepEqual(done,[1,0]); f.stop();
});
test('an outage longer than every retry step recovers every waiting chunk', async t => {
  t.mock.timers.enable({apis:['setTimeout','Date']}); let online=false, attempts=0, done=0;
  const f = new ChunkFetcher({fetch: (async () => { attempts++; if(!online) throw Error('offline'); return new Response(body()); }) as typeof fetch,onChunk(){done++;}});
  f.add({slot:0,ref,center:[0,0,0],observedAtNs:0}); f.pump(); await settle();
  for(let i=0;i<20;i++){t.mock.timers.tick(60000);await settle();}
  assert.ok(attempts>10); online=true; f.recover(); await settle(); assert.equal(done,1); f.stop();
});
test('successful downloads do not re-sort the entire pending queue before 64 dequeues',async()=>{
 let reads=0;const releases:(()=>void)[]=[];const f=new ChunkFetcher({fetch:(async()=>{await new Promise<void>(r=>releases.push(r));return new Response(body());}) as typeof fetch,onChunk(){}});
 for(let i=0;i<50;i++)f.add({slot:i,ref, get center(){reads++;return [i,0,0] as [number,number,number];},observedAtNs:0});
 f.pump();await settle();const initial=reads;releases.shift()!();await settle();assert.equal(reads,initial);f.stop();releases.forEach(r=>r());await settle();
});
test('oversized advertised chunks are rejected before buffering the response',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});let accepted=0,reads=0;
 const f=new ChunkFetcher({fetch:(async()=>{const r=new Response(body(),{headers:{'Content-Length':String(9*1024*1024)}});const read=r.arrayBuffer.bind(r);r.arrayBuffer=()=>{reads++;return read();};return r;}) as typeof fetch,onChunk(){accepted++;}});
 f.add({slot:0,ref,center:[0,0,0],observedAtNs:0});f.pump();await settle();assert.equal(accepted,0);assert.equal(reads,0);f.stop();
});
test('cancelling an unnecessary refinement clears its retry indicator without another request',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});let requests=0,waiting=0;
 const f=new ChunkFetcher({fetch:(async()=>{requests++;return new Response(null,{status:404});}) as typeof fetch,onChunk(){},onWaiting(n){waiting=n;}});
 try {f.add({slot:0,ref,center:[0,0,0],observedAtNs:0});f.pump();await settle();assert.equal(waiting,1);
  f.remove(`0:${ref.sha256}`);assert.equal(waiting,0);t.mock.timers.tick(60000);await settle();assert.equal(requests,1);
 } finally {f.stop();}
});
