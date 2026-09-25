import assert from 'node:assert/strict';
import test from 'node:test';
import { TerrainTiles } from '../src/lib/components/map3d/terrainTiles.ts';
const I=Float64Array.from([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);
function setup(){const t=new TerrainTiles('balanced');t.message({op:'placement',index:0,world:I});t.message({op:'slot',slot:0,placement:0,Tcs:I});return t;}
function add(t:TerrainTiles,sha256:string,xyz:number[],slot=0){t.message({op:'addChunk',slot,sha256,owner:'r',local:new Float32Array(xyz)});}
test('adding a submap dirties only the tiles it covers',()=>{const t=setup();add(t,'a',[2,2,0,18,2,0]);assert.deepEqual(t.flush().tiles.map(t=>t.key).sort(),['0,0','1,0']);assert.equal(t.flush().tiles.length,0);});
test('a move below half a voxel dirties nothing; a larger move dirties the old and new tiles only',()=>{
 const t=setup();add(t,'a',[2,2,0]);t.flush();const m=I.slice();m[3]=0.04;t.message({op:'slot',slot:0,placement:0,Tcs:m});assert.equal(t.flush().tiles.length,0);
 m[3]=16;t.message({op:'slot',slot:0,placement:0,Tcs:m});const out=t.flush();assert.deepEqual(out.removedTiles,['0,0']);assert.deepEqual(out.tiles.map(t=>t.key),['1,0']);
});
test('many sub-threshold moves accumulate against the built transform',()=>{
 const t=setup();add(t,'a',[2,2,0]);t.flush();let rebuilt=0;
 for(let i=1;i<=40;i++){const m=I.slice();m[3]=i*0.02;t.message({op:'slot',slot:0,placement:0,Tcs:m});if(t.flush().tiles.length)rebuilt++;assert.ok(Math.abs(t.slots.get(0)!.built![3]-m[3])<0.1+1e-10);}
 assert.ok(rebuilt>=7);
});
test('chunks arriving at different times each add voxels; eviction and replacement affect only dropped chunks',()=>{
 const t=setup();add(t,'a',[2,2,0]);assert.equal(t.flush().tiles[0].voxels.centers.length,3);
 add(t,'b',[3,2,0]);assert.equal(t.flush().tiles[0].voxels.centers.length,6);
 t.message({op:'removeChunk',slot:0,sha256:'a'});add(t,'c',[4,2,0]);const out=t.flush();assert.equal(out.tiles[0].voxels.centers.length,6);
 assert.ok(!Array.from(out.tiles[0].voxels.centers).includes(Math.fround(2.1)) || out.tiles[0].voxels.centers[0]>2.5);
});
test('removing an owner dirties only its tiles',()=>{const t=setup();add(t,'a',[2,2,0]);t.message({op:'slot',slot:1,placement:0,Tcs:I});add(t,'b',[34,2,0],1);t.flush();t.message({op:'removeSlot',slot:0});assert.deepEqual(t.flush().removedTiles,['0,0']);});
test('the voxel size stays fixed until the budget is exceeded and never shrinks',()=>{
 const t=new TerrainTiles('low',2);t.message({op:'placement',index:0,world:I});t.message({op:'slot',slot:0,placement:0,Tcs:I});add(t,'a',[2,2,0]);assert.equal(t.flush().voxelSize,0.3);add(t,'b',[3,2,0,4,2,0]);assert.equal(t.flush().voxelSize,0.45-Number.EPSILON/4);t.message({op:'removeChunk',slot:0,sha256:'b'});assert.ok(t.flush().voxelSize>=0.45-1e-10);
});
test('tile seams match a whole-map triangulation',async()=>{
 const {prepareTerrain}=await import('./referenceTerrain.ts');
 const xyz:number[]=[];for(let x=104;x<110;x++)for(let y=10;y<15;y++)xyz.push((x+0.2)*0.15,(y+0.2)*0.15,0.03);
 const points=new Float32Array(xyz),t=new TerrainTiles('high');t.message({op:'placement',index:0,world:I});t.message({op:'slot',slot:0,placement:0,Tcs:I});add(t,'a',xyz);
 const triangles=(a:ArrayLike<number>)=>Array.from({length:a.length/9},(_,i)=>Array.from(a).slice(i*9,i*9+9).join(',')).sort();
 const tiles=t.flush().tiles.flatMap(t=>Array.from(t.mesh.positions));
 const whole=prepareTerrain({positions:points,owners:new Uint8Array(xyz.length/3),quality:'high'});
 assert.deepEqual(triangles(tiles),triangles(whole.meshPositions));
});
test('a later distant chunk rechecks accumulated rotational drift at its enlarged radius',()=>{
 const t=setup();add(t,'near',[1,0,0]);t.flush();const m=I.slice(),angle=0.02;m[0]=Math.cos(angle);m[1]=-Math.sin(angle);m[4]=Math.sin(angle);m[5]=Math.cos(angle);t.message({op:'slot',slot:0,placement:0,Tcs:m});assert.equal(t.flush().tiles.length,0);
 add(t,'far',[100,0,0]);assert.deepEqual(t.slots.get(0)!.built,m);
});
test('quality rebuilds retained raw chunks without losing detail to earlier centroid reduction',()=>{
 const t=new TerrainTiles('low'),pose=I.slice();pose[3]=0.1;pose[7]=0.02;
 t.message({op:'placement',index:0,world:I});t.message({op:'slot',slot:0,placement:0,Tcs:pose});
 const local=new Float32Array([0.01,2.01,0,0.09,2.01,0,0.01,2.09,0,0.09,2.09,0]),rgba=new Uint8Array([255,0,0,255,0,255,0,255,0,0,255,255,255,255,255,255]);
 t.message({op:'addChunk',slot:0,sha256:'a',owner:'r',local,rgba});
 assert.equal(t.flush().tiles[0].voxels.centers.length,3);const held=t.slots.get(0);
 t.message({op:'quality',quality:'high'});const high=t.flush();
 assert.equal(high.voxelSize,0.15);assert.equal(high.tiles[0].voxels.centers.length,12);assert.equal(high.tiles[0].mesh.positions.length,18);assert.equal(t.slots.get(0),held);
 assert.equal(t.retainedChunkBytes,64);
 t.message({op:'quality',quality:'low'});assert.equal(t.flush().tiles[0].voxels.centers.length,3);
 t.message({op:'quality',quality:'high'});const rebuilt=t.flush();assert.deepEqual(rebuilt.tiles[0].voxels,high.tiles[0].voxels);assert.deepEqual(rebuilt.tiles[0].mesh,high.tiles[0].mesh);
 t.message({op:'removeChunk',slot:0,sha256:'a'});assert.equal(t.retainedChunkBytes,0);const removed=t.flush();assert.ok(removed.removedTiles.includes('0,0'));assert.equal(removed.tiles.length,0);
});
test('the raw chunk guard bounds retained bytes and reports every evicted chunk',()=>{
 const t=new TerrainTiles('balanced',1000,32);
 t.message({op:'placement',index:0,world:I});t.message({op:'slot',slot:0,placement:0,Tcs:I});
 for(const [sha,x] of [['a',1],['b',17],['c',33]] as const)t.message({op:'addChunk',slot:0,sha256:sha,owner:'r',local:new Float32Array([x,2,0]),rgba:new Uint8Array([1,2,3,255])});
 assert.equal(t.retainedChunkBytes,32);assert.equal(t.slots.get(0)!.chunks.has('a'),false);
 assert.deepEqual(t.flush().evictedChunks,[{slot:0,sha256:'a'}]);assert.deepEqual(t.flush().evictedChunks,[]);
 t.message({op:'removeChunk',slot:0,sha256:'b'});assert.equal(t.retainedChunkBytes,16);
 add(t,'too-big',[1,2,0,2,2,0,3,2,0]);assert.equal(t.retainedChunkBytes,16);assert.deepEqual(t.flush().evictedChunks,[{slot:0,sha256:'too-big'}]);
 t.message({op:'quality',quality:'high'});assert.equal(t.flush().tiles.find(t=>t.key==='2,0')!.voxels.centers.length,3);
 t.message({op:'reset',quality:'low'});assert.equal(t.retainedChunkBytes,0);
});
