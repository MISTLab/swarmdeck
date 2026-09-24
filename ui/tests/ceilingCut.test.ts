import assert from 'node:assert/strict';
import test from 'node:test';
import { CeilingCut } from '../src/lib/components/map3d/ceilingCut.ts';
import { TerrainTiles } from '../src/lib/components/map3d/terrainTiles.ts';
import { VoxelTerrain } from '../src/lib/components/map3d/voxelTerrain.ts';
test('merged tile height percentiles match whole-cloud floor within one bin',()=>{
 const worker=new TerrainTiles('high'),terrain=new VoxelTerrain();
 const I=Float64Array.from([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);worker.message({op:'placement',index:0,world:I});worker.message({op:'slot',slot:0,placement:0,Tcs:I});
 const points:number[]=[],zs:number[]=[];for(let i=0;i<200;i++){const z=i<40?-0.12:2.9;points.push(i,0,z);zs.push(z);}
 worker.message({op:'addChunk',slot:0,sha256:'a',owner:'r',local:new Float32Array(points)});terrain.apply(worker.flush());
 const floor=zs.sort((a,b)=>a-b)[20];assert.ok(Math.abs(terrain.floorZ!-floor)<=0.05);assert.ok(terrain.floorZ!<0);
 worker.message({op:'removeSlot',slot:0});terrain.apply(worker.flush());assert.equal(terrain.floorZ,null);terrain.dispose();
});
test('automatic ceiling opening runs once and never overrides an operator cut',()=>{
 const cut=new CeilingCut();assert.equal(cut.automatic(null,3),null);assert.equal(cut.automatic(0,3),2.3);assert.equal(cut.automatic(1,4),null);
 cut.reset();cut.setManual();assert.equal(cut.automatic(0,3),null);
 cut.reset();assert.equal(cut.automatic(0,10),10.2);
});
