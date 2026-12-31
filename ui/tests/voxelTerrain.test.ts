import assert from 'node:assert/strict';
import test from 'node:test';
import { VoxelTerrain } from '../src/lib/components/map3d/voxelTerrain.ts';
import { buildTile } from '../src/lib/components/map3d/terrainTiles.ts';
const tile=(key:string,x:number)=>buildTile(key,[{x,y:1,z:1,count:1,rgb:[1,0,0],owner:'r'}],[],0.2);
test('tile add replace and remove preserve unrelated meshes and ground',()=>{
 const t=new VoxelTerrain();t.apply({tiles:[tile('0,0',1),tile('1,0',81)],removedTiles:[],voxelSize:0.2});
 const held=t.tiles.get('1,0');t.apply({tiles:[tile('0,0',2)],removedTiles:[],voxelSize:0.2});assert.equal(t.tiles.get('1,0'),held);
 assert.equal(t.voxelCount,2);t.apply({tiles:[],removedTiles:['0,0'],voxelSize:0.2});assert.equal(t.voxelCount,1);assert.equal(t.sampleGroundZ(0.1,0.1),undefined);assert.equal(t.getGroundZ(0.1,0.1),0);t.dispose();
});
test('new chunk points remain visible until their terrain tiles arrive',()=>{
 const t=new VoxelTerrain();t.apply({tiles:[tile('0,0',1)],removedTiles:[],voxelSize:0.2});assert.equal(t.points.mesh.visible,false);
 t.setProgressive(true);assert.equal(t.points.mesh.visible,true);t.setProgressive(false);assert.equal(t.points.mesh.visible,false);t.setRenderMode('points');assert.equal(t.points.mesh.visible,true);t.dispose();
});

// A drone's 3D goal is the displayed surface the click ray meets (drone scout §3.5).
import * as THREE from 'three';
type Cell = { x: number; y: number; z: number; count: number; rgb: [number, number, number]; owner: string };
const cells = (x0: number, x1: number, z: number): Cell[] => {
  const out: Cell[] = [];
  for (let x = x0; x <= x1; x++) for (let y = -5; y <= 4; y++) out.push({ x, y, z, count: 1, rgb: [0.5, 0.5, 0.5], owner: 'r' });
  return out;
};
const terrainOf = (all: Cell[]) => {
  const t = new VoxelTerrain();
  t.apply({ tiles: [buildTile('0,0', all, all, 0.2)], removedTiles: [], voxelSize: 0.2 });
  return t;
};
const ray = (from: [number, number, number], to: [number, number, number]) => {
  const origin = new THREE.Vector3(...from);
  return new THREE.Raycaster(origin, new THREE.Vector3(...to).sub(origin).normalize());
};
const near = (actual: THREE.Vector3 | null, expected: [number, number, number]) => {
  assert.ok(actual, 'the ray meets a surface');
  for (const [i, axis] of (['x', 'y', 'z'] as const).entries()) {
    assert.ok(Math.abs(actual[axis] - expected[i]) < 1e-3, `${axis}: ${actual[axis]} vs ${expected[i]}`);
  }
};

test('an oblique click on a ledge meets the ledge, not the ground under it', () => {
  // Ground (tops at 0.2) everywhere; a ledge (tops at 2.2) over x 2..4.
  const t = terrainOf([...cells(0, 29, 0), ...cells(10, 19, 10)]);
  near(t.surfaceHit(ray([-3, 0.05, 8], [3, 0.05, 2.2])), [3, 0.05, 2.2]);
  // The bin minimum under the plane pick is the lower ground: not the surface.
  assert.ok(Math.abs(t.getGroundZ(3, 0.05) - 0.1) < 1e-6);
  // In mesh mode the triangle surface (through the voxel centres) is hit.
  t.setRenderMode('mesh');
  const mesh = t.surfaceHit(ray([-3, 0.2, 8], [3.1, 0.2, 2.1]));
  assert.ok(mesh && Math.abs(mesh.z - 2.1) < 1e-3 && Math.abs(mesh.x - 3.1) < 1e-3, `mesh hit ${mesh?.toArray()}`);
  t.dispose();
});

test('an oblique click into a pit meets the pit floor at the hit', () => {
  // Ground at x 0..2 and 4..6; the pit's floor (tops at -2.8) between.
  const t = terrainOf([...cells(0, 9, 0), ...cells(20, 29, 0), ...cells(10, 19, -15)]);
  near(t.surfaceHit(ray([1, 0.05, 6], [3.5, 0.05, -2.8])), [3.5, 0.05, -2.8]);
  t.dispose();
});

test('a surface above the ceiling cut is not displayed, and is not hit', () => {
  const t = terrainOf([...cells(0, 29, 0), ...cells(10, 19, 10), ...cells(0, 29, 20)]);
  t.setCeilingCutoff(10);
  near(t.surfaceHit(ray([3, 0.05, 20], [3, 0.05, 2.2])), [3, 0.05, 4.2]);
  t.setCeilingCutoff(3.0);
  near(t.surfaceHit(ray([3, 0.05, 20], [3, 0.05, 2.2])), [3, 0.05, 2.2]);
  assert.equal(t.surfaceHit(ray([-3, 0.05, 8], [-30, 0.05, 9])), null);
  t.dispose();
});
