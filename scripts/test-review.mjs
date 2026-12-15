import { readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import test from 'node:test';
import assert from 'node:assert/strict';
import { verify } from './ideas-review.mjs';

const page=readFileSync('swarmdeck_ros/src/swarmdeck_sim/scenario/ideas_replay.html','utf8');
const script=page.split('<script>')[1].split('</script>')[0];
new Function(script);
const check=new Function(script.slice(script.indexOf('async function verify'),script.indexOf('function closeVideo'))+';return verify')();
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
