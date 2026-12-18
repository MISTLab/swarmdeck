import assert from 'node:assert/strict';
import test from 'node:test';
import { createServer } from 'node:http';
import { mapAudit, sample } from './ideas-map-audit.mjs';

const fleet = ['a','b','c','d'];
const entry = (ids, overrides={}) => ({
  session_id:'current', component_id:'component:'+ids.join('-'), frame_id:'map',
  robot_ids:ids, source_count:ids.length, submap_count:4, point_count:120,
  sources:[], solution_order:null, available:true, status:'ready', ...overrides
});
const body = (...components) => ({version:1, active_session_id:'current', components});

test('no false merges from deployment, other missions, empty maps or unavailable robots',()=>{
  const report = mapAudit(body(entry(fleet,{composite:true}),entry(fleet,{component_id:'deployment:x'}),
    entry(fleet,{session_id:'old'}),entry(fleet,{status:'syncing'}),entry(fleet,{available:false}),
    entry(fleet,{point_count:0}),entry(['a']),entry(['b'])),fleet);
  assert.deepEqual(report.missingMaps,['c','d']);
  assert.deepEqual(report.largestMergedGroup,[]);
  assert.equal(report.fleetTogether,false);
  assert.equal(report.excludedComposites,2);
  assert.throws(()=>mapAudit({...body(),active_session_id:null},fleet));
});

test('two independent pairs are not a single four-robot component',()=>{
  const report = mapAudit(body(entry(['a','b']),entry(['c','d'])),fleet);
  assert.deepEqual(report.missingMaps,[]);
  assert.equal(report.largestMergedGroup.length,2);
  assert.equal(report.fleetTogether,false);
});

test('poll the API contract and fail closed on a subsequent outage',async t=>{
  let ok=true;
  const server=createServer((req,res)=>{
    if(!ok || req.url!=='/api/autonomy/replicas/components') return res.writeHead(503).end();
    res.end(JSON.stringify(body(entry(fleet))));
  });
  await new Promise(resolve=>server.listen(0,'127.0.0.1',resolve));
  t.after(()=>server.close());
  const base='http://127.0.0.1:'+server.address().port;
  assert.equal((await sample(base,fleet)).fleetTogether,true);
  ok=false;
  await assert.rejects(sample(base,fleet),/503/);
});
