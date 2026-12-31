import { test } from 'node:test';
import assert from 'node:assert/strict';
import { TerrainTiles } from '../src/lib/components/map3d/terrainTiles.ts';
const I=Float64Array.from([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);
function terrain(points:number[]){const t=new TerrainTiles('high');t.message({op:'placement',index:0,world:I});t.message({op:'slot',slot:0,placement:0,Tcs:I});t.message({op:'addChunk',slot:0,sha256:'a',owner:'robot',local:new Float32Array(points)});return t.flush();}
test('mesh triangulates connected surfaces with outward normals',()=>{
 const data=terrain([0.01,0.01,0.01,0.16,0.01,0.04,0.01,0.16,0.02,0.16,0.16,0.05]);
 const m=data.tiles[0].mesh;assert.equal(m.positions.length/9,2);
 for(let i=0;i<m.positions.length;i+=9){const p=m.positions,n=m.normals;const a=[p[i+3]-p[i],p[i+4]-p[i+1],p[i+5]-p[i+2]],b=[p[i+6]-p[i],p[i+7]-p[i+1],p[i+8]-p[i+2]];assert.ok((a[1]*b[2]-a[2]*b[1])*n[i]+(a[2]*b[0]-a[0]*b[2])*n[i+1]+(a[0]*b[1]-a[1]*b[0])*n[i+2]>0);}
});
test('mesh retains vertical walls without bridging vertical discontinuities',()=>{
 const wall=terrain([0.01,0.01,0.01,0.01,0.16,0.01,0.01,0.01,0.16,0.01,0.16,0.16]);assert.ok(wall.tiles[0].mesh.positions.length>=18);
 const d=terrain([0.01,0.01,0.01,0.16,0.01,1.01,0.01,0.16,0.01,0.16,0.16,1.01]);
 for(const t of d.tiles)for(let i=0;i<t.mesh.positions.length;i+=9){const p=t.mesh.positions;if(Math.abs(t.mesh.normals[i+2])>0.5)assert.ok(Math.max(p[i+2],p[i+5],p[i+8])-Math.min(p[i+2],p[i+5],p[i+8])<=d.voxelSize*2.01);}
});
test('negative coordinates retain their own voxel and empty clouds have no geometry',()=>{
 const d=terrain([-0.01,0,0,0.01,0,0]);assert.equal(d.tiles.reduce((n,t)=>n+t.voxels.centers.length/3,0),2);assert.equal(terrain([]).tiles.length,0);
});
