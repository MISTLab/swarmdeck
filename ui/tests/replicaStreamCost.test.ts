import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import { ReplicaStreamLoad } from '../src/lib/components/map3d/replicaStreamLoad.ts';
import { VoxelTerrain } from '../src/lib/components/map3d/voxelTerrain.ts';
import { TerrainTiles } from '../src/lib/components/map3d/terrainTiles.ts';
import { parseReplicaStreamPage } from '../src/lib/components/replicas/replicaStreamProtocol.ts';
const source=JSON.parse(readFileSync(new URL('../../server/tests/fixtures/replica_stream/01-bootstrap-page1.json',import.meta.url),'utf8')).response.body;
const selection={scope:'fleet' as const,sessionId:source.session_id,componentId:source.component_id,robotId:''};
function transforms(count:number,first=0){const b=Buffer.alloc(count*52);for(let j=0;j<count;j++){b.writeUInt32LE(first+j,j*52);for(const k of [0,5,10])b.writeFloatLE(1,j*52+4+k*4);}return b.toString('base64');}
const settle=async()=>{for(let i=0;i<40;i++)await Promise.resolve();};
test('one new keyframe delta fetches its chunks and touches only its slot',async t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});const results=[];
 for(const size of [2000,8000]){
  const terrain=new VoxelTerrain(),worker=new TerrainTiles(),messages:string[]=[];let fetches=0;
  const load=new ReplicaStreamLoad({terrain,worker:{postMessage(m){messages.push(m.op);worker.message(m);}},fetch:(async url=>{
    if(!String(url).includes('/chunks/'))return new Promise(()=>{});fetches++;const b=new Uint8Array(80);b.set(new TextEncoder().encode('SDRGB1\0\0'));new DataView(b.buffer).setBigUint64(8,4n,true);return new Response(b);
  }) as typeof fetch,onUpdate(){},requestRender(){}});
  load.start(selection);
  const bootstrap={...source,complete:true,submaps:Array.from({length:size},(_,slot)=>({...source.submaps[0],slot,placement:0,submap_id:`r/run/${slot}`,chunks:[]})),transforms:transforms(size)};
  load.apply(parseReplicaStreamPage(bootstrap));worker.flush();messages.length=0;terrain.points.uploadedAttributeBytes=0;terrain.points.uploadedTexels=0;
  const chunks=['a','b'].map(c=>({...source.submaps[0].chunks[0],sha256:c.repeat(64)}));
  load.apply(parseReplicaStreamPage({...source,reset:false,cursor:'delta',complete:true,placements:[],submaps:[{...source.submaps[0],slot:size,placement:0,chunks}],transforms:transforms(1,size)}));
  await settle();const output=worker.flush();
  const counts={fetches,adds:messages.filter(m=>m==='addChunk').length,slots:messages.filter(m=>m==='slot').length,placements:messages.filter(m=>m==='placement').length,bytes:terrain.points.uploadedAttributeBytes,texels:terrain.points.uploadedTexels,tiles:output.tiles.length,voxels:output.tiles.reduce((n,t)=>n+t.voxels.centers.length/3,0)};
  assert.deepEqual(counts,{fetches:2,adds:2,slots:1,placements:0,bytes:8*19,texels:4,tiles:1,voxels:1});results.push(counts);load.dispose();terrain.dispose();
 }
 assert.deepEqual(results[0],results[1]);
});
test('chunk queue composes each pending centre once per sort and only new centres per page', t=>{
 t.mock.timers.enable({apis:['setTimeout','Date']});
 const terrain=new VoxelTerrain();const load=new ReplicaStreamLoad({terrain,worker:{postMessage(){}},fetch:(async()=>new Promise(()=>{})) as typeof fetch,onUpdate(){},requestRender(){}});
 load.start(selection);let compositions=0;const world=load.model.world.bind(load.model);load.model.world=slot=>{compositions++;return world(slot);};
 const chunks=['a','b'].map(c=>({...source.submaps[0].chunks[0],sha256:c.repeat(64)}));
 const records=(first:number,count:number)=>Array.from({length:count},(_,i)=>({...source.submaps[0],slot:first+i,placement:0,submap_id:`r/run/${first+i}`,chunks}));
 try {
  load.apply(parseReplicaStreamPage({...source,submaps:records(0,2000),transforms:transforms(2000)}));
  assert.equal(compositions,2000+4000);
  compositions=0;load.apply(parseReplicaStreamPage({...source,reset:false,cursor:'page-two',placements:[],submaps:records(2000,512),transforms:transforms(512,2000)}));
  assert.equal(compositions,512+1024);
  compositions=0;load.setFocus([10,0,0]);load.apply(parseReplicaStreamPage({...source,reset:false,cursor:'focus',placements:[],submaps:[],transforms:''}));
  assert.equal(compositions,5024-4);
 } finally {load.dispose();terrain.dispose();}
});
