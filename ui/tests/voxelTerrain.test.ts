import assert from 'node:assert/strict';
import test from 'node:test';
import { VoxelTerrain } from '../src/lib/components/map3d/voxelTerrain.ts';
import { buildTile } from '../src/lib/components/map3d/terrainTiles.ts';
const tile=(key:string,x:number)=>buildTile(key,[{x,y:1,z:1,count:1,rgb:[1,0,0],owner:'r'}],[],0.2);
test('tile add replace and remove preserve unrelated meshes and ground',()=>{
 const t=new VoxelTerrain();t.apply({tiles:[tile('0,0',1),tile('1,0',81)],removedTiles:[],voxelSize:0.2});
 const held=t.tiles.get('1,0');t.apply({tiles:[tile('0,0',2)],removedTiles:[],voxelSize:0.2});assert.equal(t.tiles.get('1,0'),held);
 assert.equal(t.voxelCount,2);t.apply({tiles:[],removedTiles:['0,0'],voxelSize:0.2});assert.equal(t.voxelCount,1);assert.equal(t.getGroundZ(0.1,0.1),0);t.dispose();
});
test('new chunk points remain visible until their terrain tiles arrive',()=>{
 const t=new VoxelTerrain();t.apply({tiles:[tile('0,0',1)],removedTiles:[],voxelSize:0.2});assert.equal(t.points.mesh.visible,false);
 t.setProgressive(true);assert.equal(t.points.mesh.visible,true);t.setProgressive(false);assert.equal(t.points.mesh.visible,false);t.setRenderMode('points');assert.equal(t.points.mesh.visible,true);t.dispose();
});
