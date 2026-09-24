import assert from 'node:assert/strict';
import test from 'node:test';
import { parseReplicaCatalogue } from '../src/lib/components/replicas/replicaCatalogue.ts';
import { parseReplicaStreamPage } from '../src/lib/components/replicas/replicaStreamProtocol.ts';
import { ReplicaSubmapModel } from '../src/lib/components/map3d/replicaSubmapModel.ts';
const base=process.env.SWARMDECK_REPLICA_BASE_URL?.trim();
const session=process.env.SWARMDECK_REPLICA_SESSION_ID?.trim();
const component=process.env.SWARMDECK_REPLICA_COMPONENT_ID?.trim();
test('HTTP stream bootstrap, conditional polling and cached chunks match the frozen protocol',{skip:!base,timeout:120000},async()=>{
  const catalogueURL=new URL('/api/autonomy/replicas/components',base);if(session)catalogueURL.searchParams.set('session_id',session);
  const response=await fetch(catalogueURL,{signal:AbortSignal.timeout(15000)});assert.equal(response.ok,true);
  const catalogue=parseReplicaCatalogue(await response.json());
  const entry=catalogue.components.find(e=>e.available&&(!session||e.session_id===session)&&(!component||e.component_id===component));assert.ok(entry,'replay must publish an available component');
  const model=new ReplicaSubmapModel();let complete=false;
  for(let i=0;i<1000&&!complete;i++){
    const url=new URL(`/api/autonomy/replicas/components/stream/${encodeURIComponent(entry.session_id)}`,base);url.searchParams.set('component_id',entry.component_id);url.searchParams.set('max_records','2');if(model.cursor)url.searchParams.set('cursor',model.cursor);
    const r=await fetch(url,{signal:AbortSignal.timeout(15000),headers:model.cursor?{'If-None-Match':`"${model.cursor}"`}:{}});
    if(r.status===304){complete=true;continue;}assert.equal(r.status,200);
    const page=parseReplicaStreamPage(await r.json());assert.equal(r.headers.get('etag'),`"${page.cursor}"`);assert.equal(page.session_id,entry.session_id);assert.equal(page.component_id,entry.component_id);model.apply(page);complete=page.complete;
  }
  assert.ok(complete,'stream must finish its paged pass');assert.ok(model.cursor);
  const chunk=[...model.slots.values()][0]?.chunks[0];
  if(chunk){const r=await fetch(new URL(`/api/autonomy/chunks/${chunk.sha256}`,base),{cache:'force-cache',signal:AbortSignal.timeout(15000)});assert.equal(r.status,200);assert.equal((await r.arrayBuffer()).byteLength,chunk.size_bytes);}
  const url=new URL(`/api/autonomy/replicas/components/stream/${encodeURIComponent(entry.session_id)}`,base);url.searchParams.set('component_id',entry.component_id);url.searchParams.set('cursor',model.cursor);
  const poll=await fetch(url,{headers:{'If-None-Match':`"${model.cursor}"`},signal:AbortSignal.timeout(15000)});
  assert.ok(poll.status===200||poll.status===304);if(poll.status===200)model.apply(parseReplicaStreamPage(await poll.json()));else assert.equal(poll.headers.get('etag'),`"${model.cursor}"`);
});
