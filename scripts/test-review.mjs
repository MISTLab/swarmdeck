import { readFileSync } from 'node:fs';
import { createHash } from 'node:crypto';
import test from 'node:test';
import assert from 'node:assert/strict';

const page=readFileSync('swarmdeck_ros/src/swarmdeck_sim/scenario/ideas_replay.html','utf8');
const script=page.split('<script>')[1].split('</script>')[0];
new Function(script);
const check=new Function(script.slice(script.indexOf('async function verify'),script.indexOf('function closeVideo'))+';return verify')();
const pack=events=>{
  const body=JSON.stringify({events});
  return JSON.stringify({body,sha256:createHash('sha256').update(body).digest('hex')});
};
test('replay reader rejects tampering, lost events and incomplete sessions',async()=>{
 const events=[{seq:0,kind:'start',ms:0},{seq:1,kind:'marker',ms:1},{seq:2,kind:'stop',ms:2}];
 assert.deepEqual((await check(pack(events))).events,events);
 await assert.rejects(check(pack(events).replace('marker','edit')));
 await assert.rejects(check(pack(events.slice(0,2))));
 await assert.rejects(check(pack([events[0],events[2]])));
});
