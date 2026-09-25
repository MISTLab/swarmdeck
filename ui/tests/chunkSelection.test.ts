import assert from 'node:assert/strict';
import test from 'node:test';
import { ChunkSelection } from '../src/lib/components/map3d/chunkSelection.ts';
const refs = (start: number, count: number) => Array.from({length: count}, (_, j) => {
  const i = start+j;
  return {slot: i, sha256: ((Math.imul(i+1, 2654435761) >>> 0).toString(16).padStart(8,'0') + '0'.repeat(56)), size_bytes: 65552, point_count: 8192};
});
test('growing past the byte budget keeps the previously selected chunks', () => {
  const s = new ChunkSelection(); s.update(refs(0,4400), []);
  const before = new Set(s.selected.keys());
  const delta = s.update(refs(4400,20), []);
  assert.equal(delta.removed.length, 0);
  assert.ok(delta.added.every(c => c.slot >= 4400));
  assert.ok([...before].every(k => s.selected.has(k)));
});
test('lowering tau only evicts and never re-admits within an epoch', () => {
  const s = new ChunkSelection(65552 * 10); const evicted = new Set<string>();
  for (let i=0;i<200;i+=10) {
    const d = s.update(refs(i,10), []);
    d.removed.forEach(k => evicted.add(k));
    assert.ok(d.added.every(c => !evicted.has(`${c.slot}:${c.sha256}`)));
    assert.ok(s.bytes <= 65552 * 10);
  }
});
test('the diagnosis growth profile displays progress on every cycle without duplicate downloads', () => {
  for (const start of [3500,4400]) {
    const s = new ChunkSelection(); s.update(refs(0,start), []);
    const downloaded = new Set<string>();
    for (let cycle=0;cycle<8;cycle++) {
      s.update(refs(start+cycle*80,80), []);
      const pending = [...s.selected.keys()].filter(k => !downloaded.has(k));
      assert.ok(pending.length > 0);
      pending.slice(0,150).forEach(k => { assert.ok(!downloaded.has(k)); downloaded.add(k); });
    }
  }
});
test('stride doubling keeps a subset of the previous points', () => {
  const s = new ChunkSelection(Infinity, 10);
  s.update([{...refs(0,1)[0], point_count: 20}], []);
  assert.equal(s.stride, 2);
  s.update([{...refs(1,1)[0], point_count: 20}], []);
  assert.equal(s.stride, 4);
  assert.deepEqual(Array.from({length: 5}, (_, i) => i*s.stride), [0,4,8,12,16]);
  s.update([], [1]); assert.equal(s.stride, 4);
});
test('stride uses actual per-chunk rounding and stops at one point per chunk',()=>{
 const s=new ChunkSelection(Infinity,3);s.update(refs(0,2).map(c=>({...c,point_count:3})),[]);assert.equal(s.stride,4);
 const tiny=new ChunkSelection(Infinity,2);tiny.update(refs(0,3).map(c=>({...c,point_count:1})),[]);assert.equal(tiny.stride,1);assert.equal(tiny.partial,true);
});
test('quality point budgets change stride without reshuffling the byte-bounded selection',()=>{
 const s=new ChunkSelection(20,4);
 s.update(['0','f','7'].map((h,slot)=>({slot,sha256:h.repeat(64),size_bytes:10,point_count:8})),[]);
 const keys=[...s.selected.keys()],threshold=s.threshold;
 assert.equal(s.stride,4);assert.equal(s.drawnPoints,4);
 s.setPointBudget(16);assert.equal(s.stride,1);assert.equal(s.drawnPoints,16);
 s.setPointBudget(4);assert.equal(s.stride,4);assert.equal(s.drawnPoints,4);
 s.setPointBudget(8);assert.equal(s.stride,2);assert.equal(s.drawnPoints,8);
 assert.deepEqual([...s.selected.keys()],keys);assert.equal(s.threshold,threshold);assert.equal(s.bytes,20);
});
