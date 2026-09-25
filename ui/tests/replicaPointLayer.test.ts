import assert from 'node:assert/strict';
import test from 'node:test';
import { ReplicaPointLayer } from '../src/lib/components/map3d/replicaPointLayer.ts';
const I = Float64Array.from([1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]);
test('appends upload only the new range', () => {
  const p=new ReplicaPointLayer(); p.append(0,'a',new Float32Array([1,2,3,4,5,6]),1);
  p.uploadedAttributeBytes=0; p.append(0,'b',new Float32Array([7,8,9]),1);
  assert.equal(p.uploadedAttributeBytes,19); assert.equal(p.pointCount,3); p.dispose();
});
test('hiding a range clips exactly its points and uploads only that range',()=>{
  const p=new ReplicaPointLayer(); p.append(0,'a',new Float32Array([1,2,3]),1); p.append(0,'b',new Float32Array([4,5,6]),1);
  p.uploadedAttributeBytes=0; p.remove(0,'a');
  assert.equal(p.geometry.getAttribute('slot').getX(0),0);
  assert.equal(p.geometry.getAttribute('slot').getX(1),1);
  assert.equal(p.uploadedAttributeBytes,4); p.dispose();
});
test('compaction keeps every drawn point and stride doubling keeps a subset',()=>{
  const p=new ReplicaPointLayer(); p.append(0,'a',new Float32Array([1,2,3,4,5,6,7,8,9]),1);
  p.append(1,'b',new Float32Array([10,11,12]),1); p.remove(1,'b'); p.setStride(2); p.compact();
  assert.equal(p.pointCount,2); assert.deepEqual(Array.from(p.geometry.getAttribute('position').array).slice(0,6),[1,2,3,7,8,9]); p.dispose();
});
test('matrix changes upload only their texels',()=>{
  const p=new ReplicaPointLayer(); p.setSlot(0,0,I); p.setPlacement(0,I); p.texture.onUpdate?.(p.texture);
  p.uploadedTexels=0; p.uploadedAttributeBytes=0; const t=I.slice();t[3]=2; p.setSlot(0,0,t);
  assert.equal(p.uploadedTexels,3); assert.equal(p.uploadedAttributeBytes,0);
  assert.deepEqual(p.texture.updateRanges,[{start:12,count:12}]);
  p.texture.clearUpdateRanges();p.uploadedTexels=0;p.setPlacement(0,t);
  assert.equal(p.uploadedTexels,3);assert.deepEqual(p.texture.updateRanges,[{start:0,count:12}]);p.dispose();
});
test('partial matrix uploads split at texture row boundaries',()=>{
 const p=new ReplicaPointLayer();p.setPlacement(146,I);assert.equal(p.texture.updateRanges.length,0);p.texture.onUpdate?.(p.texture);p.uploadedTexels=0;
 const moved=I.slice();moved[3]=3;p.setPlacement(146,moved);
 assert.deepEqual(p.texture.updateRanges,[{start:4088,count:8},{start:4096,count:4}]);assert.equal(p.uploadedTexels,3);p.dispose();
});
test('matrix texture growth requests a full upload until the renderer consumes it',()=>{
 const p=new ReplicaPointLayer(),placed=I.slice();placed[3]=12;p.setPlacement(0,placed);
 p.texture.onUpdate?.(p.texture);const old=p.texture;let disposed=false;old.addEventListener('dispose',()=>{disposed=true;});
 p.setSlot(146,0,I);
 assert.notEqual(p.texture,old);assert.equal(disposed,true);
 assert.equal(p.texture.updateRanges.length,0);
 assert.equal(p.texture.image.data[3],12);
 p.setPlacement(1,I);assert.equal(p.texture.updateRanges.length,0);
 p.texture.onUpdate?.(p.texture);p.setPlacement(0,I);
 assert.deepEqual(p.texture.updateRanges,[{start:0,count:12}]);p.dispose();
});
test('point buffer growth replaces the geometry and disposes its original GPU attributes',()=>{
 const p=new ReplicaPointLayer(),points=Float32Array.from({length:1024*3},(_,i)=>i+1);
 p.append(0,'a',points,1);const old=p.geometry,oldPosition=old.getAttribute('position');let disposed=0;
 old.addEventListener('dispose',()=>{disposed++;assert.equal(old.getAttribute('position'),oldPosition);});
 p.append(1,'b',new Float32Array([4000,4001,4002]),1);
 assert.notEqual(p.geometry,old);assert.equal(disposed,1);assert.equal(p.mesh.geometry,p.geometry);
 assert.deepEqual(Array.from(p.geometry.getAttribute('position').array).slice(0,3072),Array.from(points));
 assert.equal(p.geometry.getAttribute('slot').getX(1023),1);assert.equal(p.geometry.getAttribute('slot').getX(1024),2);
 assert.equal(p.geometry.drawRange.count,1025);assert.equal(p.pointCount,1025);p.dispose();assert.equal(disposed,1);
});

test('vertex colours are written through .rgb so the shader compiles whatever vColor width three declares',()=>{
    // three r185 declares `varying vec4 vColor`; assigning a vec3 to it fails to compile and the
    // whole points view disappears (live tuf, points mode).
    const layer = new ReplicaPointLayer();
    const shader = { uniforms: {}, vertexShader: 'void main() {\n#include <begin_vertex>\n#include <project_vertex>\n}', fragmentShader: '' };
    (layer.material.onBeforeCompile as any)(shader);
    const injected = shader.vertexShader;
    assert.match(injected, /vColor\.rgb=info\.yzw/);
    assert.match(injected, /vColor\.rgb=mix\(/);
    assert.doesNotMatch(injected, /vColor=(?!\s*vec4)/, 'no whole-vector assignment of a vec3 to vColor');
});
test('a finer chunk replaces only its old strided range while other chunks remain drawn',()=>{
 const p=new ReplicaPointLayer(),xyz=Float32Array.from({length:24},(_,i)=>i);
 p.append(0,'a',xyz,4);p.append(1,'b',new Float32Array([40,41,42]),1);
 assert.equal(p.pointCount,3);
 p.append(0,'a',xyz,1);assert.equal(p.pointCount,9);
 assert.equal(p.ranges.get('0:a')!.stride,1);assert.equal(p.ranges.get('1:b')!.count,1);
 p.setStride(4);assert.equal(p.pointCount,3);assert.equal(p.ranges.get('0:a')!.stride,4);
 p.append(0,'a',xyz,2);assert.equal(p.pointCount,5);assert.equal(p.ranges.get('0:a')!.stride,2);
 p.append(0,'a',xyz,4);assert.equal(p.pointCount,5);p.dispose();
});
