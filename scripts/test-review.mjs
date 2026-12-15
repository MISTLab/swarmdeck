import { readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import test from 'node:test';
import assert from 'node:assert/strict';
import { recover, verify } from './ideas-review.mjs';
import { mkdtempSync, writeFileSync, rmSync } from 'node:fs';
import { basename, join } from 'node:path';
import { tmpdir } from 'node:os';
import { spawnSync } from 'node:child_process';

const page=readFileSync('swarmdeck_ros/src/swarmdeck_sim/scenario/ideas_replay.html','utf8');
const script=page.split('<script>')[1].split('</script>')[0];
new Function(script);
const check=new Function(script.slice(script.indexOf('async function verify'),script.indexOf('function closeVideo'))+';return verify')();
test('recover only durable events and never overwrite a snapshot', async t=>{
 const dir=mkdtempSync(join(tmpdir(),'ideas-replay-'));
 t.after(()=>rmSync(dir,{recursive:true,force:true}));
 const write=(name,value)=>writeFileSync(join(dir,name),value);
 write('session.yaml','test');
 write('metadata.json',JSON.stringify({participant:'P01',id:basename(dir),
   config_sha256:createHash('sha256').update('test').digest('hex')}));
 const start=JSON.stringify({seq:0,utc:1000,kind:'start',ms:0})+'\n';
 write('events.jsonl',start+'{"seq":');
 const out=join(dir,'test.snapshot.json');
 const run=()=>spawnSync(process.execPath,['scripts/ideas-review.mjs','--recover',dir,out]);
 assert.equal(run().status,0);
 const raw=readFileSync(out,'utf8');
 assert.throws(()=>verify(raw));
 const snapshot=await check(raw);
 assert.equal(snapshot.snapshot,true);
 assert.equal(snapshot.discardedBytes,7);
 assert.deepEqual(snapshot.events,[JSON.parse(start)]);
 assert.notEqual(run().status,0);
 assert.equal(readFileSync(out,'utf8'),raw);
 assert.equal(readFileSync(join(dir,'events.jsonl'),'utf8'),start+'{"seq":');
 write('events.jsonl',start+'broken\n');
 assert.throws(()=>recover(dir));
 write('events.jsonl',start+start);
 assert.throws(()=>recover(dir));
 write('events.jsonl',start);
 write('session.yaml','changed');
 assert.throws(()=>recover(dir),/mismatch/);
});
const pack=(events, overrides={})=>{
  const body=JSON.stringify({id:'session-1',participant:'P01',events:events.map(e=>({utc:1000+e.ms,...e})),...overrides});
  return JSON.stringify({body,sha256:createHash('sha256').update(body).digest('hex')});
};
test('replay reader rejects tampering, lost events and incomplete sessions',async()=>{
 const events=[{seq:0,kind:'start',ms:0},{seq:1,kind:'marker',ms:1},{seq:2,kind:'stop',ms:2}];
 assert.deepEqual(await check(pack(events)),verify(pack(events)));
 await assert.rejects(check(pack(events).replace('marker','edit')));
 await assert.rejects(check(pack(events.slice(0,2))));
 await assert.rejects(check(pack([events[0],events[2]])));
});

test('browser and CLI agree on identity, timestamps and nested participant sequence', async()=>{
 const client={seq:0,kind:'selection',data:{},utc:1001,ms:10};
 const events=[{seq:0,kind:'start',ms:0},{seq:1,kind:'selection',ms:1,data:client},
   {seq:2,kind:'marker',ms:2,data:'review'},{seq:3,kind:'stop',ms:3}];
 assert.deepEqual(await check(pack(events)),verify(pack(events)));
 const changed=patch=>pack(events.map(e=>e.seq===1?{...e,...patch}:e));
 for(const raw of [pack(events,{id:''}),pack(events,{participant:'invalid name'}),
   changed({utc:null}),changed({kind:''}),changed({data:{...client,seq:1}}),
   changed({data:{...client,kind:'robot_switch'}}),changed({data:{...client,utc:null}}),
   changed({data:{...client,ms:-1}})]){
   await assert.rejects(check(raw));
   assert.throws(()=>verify(raw));
 }
});
