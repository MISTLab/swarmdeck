import assert from 'node:assert/strict';
import { spawn } from 'node:child_process';
import { createInterface } from 'node:readline';
import { mkdtemp, readFile } from 'node:fs/promises';
import { tmpdir } from 'node:os';
import { join } from 'node:path';
import { setTimeout as wait } from 'node:timers/promises';
import { connect, PairingExpired } from '../ui/src/lib/stores/station.ts';
import { record, selection, setRecorder } from '../ui/src/lib/stores/ideas.ts';
import { recover, verify } from './ideas-review.mjs';

const root = await mkdtemp(join(tmpdir(),'ideas-'));
const dashboard = 'http://localhost:5173';
const child = spawn(process.env.PYTHON || 'python',
  ['swarmdeck_ros/src/swarmdeck_sim/scenario/ideas_console.py',root,dashboard],
  {stdio:['ignore','pipe','inherit']});
const lines = createInterface({input:child.stdout});
try {
  const {value} = await lines[Symbol.asyncIterator]().next();
  const url = new URL(value);
  const admin = url.hash.slice(1);
  const request = async (route, data={}, key=admin, origin=url.origin, expected=200) => {
    const res = await fetch(url.origin+'/'+route,{method:'POST',
      headers:{Authorization:'Bearer '+key,Origin:origin},body:JSON.stringify(data)});
    assert.equal(res.status,expected,route);
    return res.json();
  };
  const html = await (await fetch(url.origin)).text();
  assert.ok(html.includes('Prepare scenario') && !html.includes(admin));
  new Function(html.split('<script>')[1].split('</script>')[0]);
  const cfg={participant:'P02',robots:4,layout:3,width:24,depth:25,seed:42,duration:40};
  await request('prepare', {...cfg,robots:7},admin,url.origin,400);
  const canceled=await request('prepare',cfg);
  await request('cancel');
  await request('status',{},canceled.operator,dashboard,403);
  const trial = await request('prepare',{...cfg,points:5,mode:'known',battery:75,drain:0});
  const key = trial.operator;
  for (const action of ['prepare','start','stop','tag','export','confirm','cancel','csv'])
    await request(action,{},key,dashboard,403);
  await request('start',{},admin,dashboard,403);
  await request('status',{},key,'http://localhost:8080',403);
  const native = globalThis.fetch;
  let replay, receiptAttempts=0, initialProbes=0;
  globalThis.fetch = async (input,options) => {
    if (typeof input==='string' && options?.redirect==='error') {
      options.headers.Origin=dashboard;
      assert.equal(options.credentials, 'same-origin');
      if (input.endsWith('/status') && options.headers.Authorization==='Bearer '+key &&
          ++initialProbes===1) {
        return new Response(null,{status:503,headers:{'Retry-After':'1'}});
      }
      const response=await native(input,options);
      if(input.endsWith('/receipt') && ++receiptAttempts===1) throw Error('Lost final response');
      if(input.endsWith('/event') && !replay) {
        replay=JSON.parse(options.body);
        throw Error('Synthetic lost acknowledgement');
      }
      return response;
    }
    return native(input,options);
  };
  const errors=[];
  assert.throws(() => connect('0.'+key,()=>{}));
  await assert.rejects(connect(url.port+'.'+canceled.operator,()=>{}).status(), PairingExpired);
  const station=connect(' '+url.port+'.'+key+'\n',e=>errors.push(e));
  setRecorder(station.record);
  assert.equal((await station.status()).phase,'ready');
  assert.equal(initialProbes,2);
  const image=new Blob([Uint8Array.from([255,216,255,217])],{type:'image/jpeg'});
  const signal=new AbortController().signal;
  await station.mirror(image,signal); // Must not POST to the ready station.
  selection([],['robot_0']);
  await request('start');
  assert.equal((await station.status()).phase,'running');
  const state=await station.status();
  assert.equal(state.mirror_available,true);
  assert.equal(state.event_count,0);
  await station.mirror(image,signal);
  await station.mirror(new Blob([new Uint8Array(250001)],{type:'image/jpeg'}),signal);
  assert.equal(state.charge,75);
  assert.equal(state.mode,'known');
  assert.equal('objects' in state,false);
  assert.equal('geometry' in state,false);
  assert.equal((await request('status')).geometry.approach_m.length,10);
  selection([],['robot_0']);
  selection(['robot_0'],['robot_0']);
  selection(['robot_0'],['robot_1']);
  record('goal_toggle',{entering:true,robots:['robot_1']});
  record('goal_request_2d',{id:'robot_1',component:'a',x:2,y:3});
  record('detection_review',{action:'accept',proposal:'sample',label:'rubber_duck',robots:['robot_1'],x:1,y:2,confidence:0.8});
  await station.flush();
  assert.deepEqual(errors,[]);
  await request('event',{...replay,seq:9},key,dashboard,400);
  await request('event',{...replay,seq:5,kind:'stop'},key,dashboard,400);
  await request('tag',{label:'review'});
  await request('confirm',{index:0});
  await request('stop');
  assert.equal((await station.status()).phase,'ended');
  await station.mirror(image,signal); // Station no longer accepts previews.
  await station.flush();
  assert.equal(receiptAttempts,2);
  assert.equal((await request('status')).delivery,'matched');
  assert.deepEqual(errors,[]);
  const result=await request('export');
  const csv=await request('csv');
  assert.equal(csv.id,trial.id);
  assert.equal(csv.csv.trim().split('\n').length,10);
  assert.ok(csv.csv.includes('robot_switch,1,0,0,0'));
  assert.ok(csv.csv.includes('goal_toggle,0,1,0,0'));
  assert.ok(csv.csv.includes('goal_request_2d,0,0,1,0'));
  const log=verify(JSON.stringify(result));
  const snapshot=verify(recover(join(root,trial.id)),{allowSnapshot:true});
  assert.deepEqual(snapshot.events,log.events);
  assert.equal(snapshot.discardedBytes,0);
  assert.deepEqual(log.events.map(e=>e.kind),['start','selection','robot_switch','goal_toggle','goal_request_2d','detection_review','marker','experimenter_confirmed','stop']);
  assert.equal(log.id,trial.id);
  assert.equal(log.result.score,5);
  assert.equal((await station.status()).scoreboard.score,5);
  assert.equal(log.participant,'P02');
  assert.deepEqual(JSON.parse(await readFile(join(root,trial.id,'recording.json'),'utf8')),result);
  const race=await request('prepare',cfg);
  const client=connect(url.port+'.'+race.operator,e=>errors.push(e));
  await request('start');
  await client.status();
  let release;
  const blocked=new Promise(resolve=>{release=resolve});
  const previous=globalThis.fetch;
  globalThis.fetch=async(input,options)=>{
    if(String(input).endsWith('/event')) await blocked;
    return previous(input,options);
  };
  client.record('robot_switch',{before:['robot_0'],after:['robot_1']});
  await request('stop');
  assert.equal((await request('status')).delivery,'pending');
  await client.status();
  release();
  await client.flush();
  assert.equal((await request('status')).delivery,'incomplete');
  assert.ok(errors.length);
  const receipt=JSON.parse(await readFile(join(root,race.id,'delivery.json'),'utf8'));
  assert.equal(receipt.queued,1);
  assert.equal(receipt.acknowledged,0);
  assert.equal(receipt.failed,true);
  await request('receipt',{},admin,url.origin,403);
  await request('receipt',{id:race.id,queued:0,acknowledged:0,failed:false},race.operator,dashboard,400);
  // The first write was durable, but two HTTP responses were lost. On
  // reconnection the same event must be acknowledged only once.
  const recovery=await request('prepare',cfg);
  const notices=[];
  const code=url.port+'.'+recovery.operator;
  const first=connect(code,message=>notices.push(message));
  await first.status();
  await request('start');
  await first.status();
  let dropped=0;
  globalThis.fetch=async(input,options)=>{
    const response=await previous(input,options);
    if(String(input).endsWith('/event') && dropped<2) {
      dropped++;
      throw Error('Synthetic interruption');
    }
    return response;
  };
  first.record('selection',{before:[],after:['robot_0']});
  first.record('robot_switch',{before:['robot_0'],after:['robot_1']});
  await first.flush();
  assert.equal(dropped,2);
  assert.equal((await first.status()).event_count,1);
  await first.flush();
  assert.equal((await first.status()).event_count,2);
  // A page reload must not restart the sequence, or certify the gap.
  const resumed=connect(code,message=>notices.push(message));
  assert.equal((await resumed.status()).event_count,2);
  resumed.record('robot_switch',{before:['robot_1'],after:['robot_2']});
  await resumed.flush();
  await request('stop');
  await resumed.status();
  await resumed.flush();
  const recovered=verify(JSON.stringify(await request('export')));
  assert.deepEqual(recovered.events.slice(1,-1).map(e=>e.data.seq),[0,1,2]);
  assert.equal((await request('status')).delivery,'incomplete');
  assert.ok(notices.some(message=>message.includes('Joined after')));
  const next=await request('prepare',{...cfg,duration:1});
  assert.notEqual(next.id,trial.id);
  await request('status',{},key,dashboard,403);
  await request('start');
  await wait(1400);
  const timed=verify(await readFile(join(root,next.id,'recording.json'),'utf8'));
  assert.equal(timed.events.at(-1).data,'timeout');
  assert.equal(timed.events.length,2);
  console.log('PASS console, access isolation, UI event client, retry, ordering, durable export, key rotation, timeout');
} finally {
  lines.close();
  child.kill();
}
