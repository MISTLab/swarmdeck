import assert from 'node:assert/strict';
import test from 'node:test';
import { readdirSync, readFileSync } from 'node:fs';
import { parseReplicaStreamPage } from '../src/lib/components/replicas/replicaStreamProtocol.ts';
import { ReplicaSubmapModel } from '../src/lib/components/map3d/replicaSubmapModel.ts';

const dir = new URL('../../server/tests/fixtures/replica_stream/', import.meta.url);
export const fixtures = readdirSync(dir).filter(n => /^\d\d-.*json$/.test(n))
  .sort().map(n => JSON.parse(readFileSync(new URL(n, dir), 'utf8')));
function state(model: ReplicaSubmapModel) {
  return {
    cursor: model.cursor, epoch: model.epoch,
    placements: Object.fromEntries([...model.placements.values()].map(p => [p.index, {
      T_world_component: p.T_world_component, robot_id: p.robot_id, run_id: p.run_id
    }])),
    slots: Object.fromEntries([...model.slots.values()].map(s => [s.slot, {
      submap_id: s.submap_id, placement: s.placement,
      geometry_revision: s.geometry_revision, chunks: s.chunks.map(c => c.sha256),
      T_component_submap_f32: Array.from(s.Tcs)
    }]))
  };
}
test('applying the golden pages yields the expected client state', () => {
  const model = new ReplicaSubmapModel();
  for (const fixture of fixtures) {
    if (fixture.response.body) model.apply(parseReplicaStreamPage(fixture.response.body));
    if (fixture.expected_client_state) assert.deepEqual(state(model), fixture.expected_client_state);
  }
});
test('re-applying any golden page changes nothing', () => {
  const model = new ReplicaSubmapModel();
  for (const fixture of fixtures) {
    if (!fixture.response.body) continue;
    const page = parseReplicaStreamPage(fixture.response.body);
    model.apply(page);
    const before = state(model);
    model.apply(page);
    assert.deepEqual(state(model), before);
  }
});
test('the revision-1 answer to step 05 is rejected as an I2 protocol error atomically', () => {
  const model = new ReplicaSubmapModel();
  for (const f of fixtures.slice(0, 3)) model.apply(parseReplicaStreamPage(f.response.body));
  const before = state(model);
  const page = structuredClone(fixtures[4].response.body);
  page.submaps = [];
  assert.throws(() => model.apply(parseReplicaStreamPage(page)), /I2/);
  assert.deepEqual({...state(model), cursor: before.cursor}, before);
  assert.equal(model.cursor, null);
});
test('removing an unknown slot or placement is a no-op', () => {
  const model = new ReplicaSubmapModel();
  const page = structuredClone(fixtures[0].response.body);
  model.apply(parseReplicaStreamPage(page));
  const before = state(model);
  page.reset = false; page.removed = [999]; page.removed_placements = [999];
  model.apply(parseReplicaStreamPage(page));
  assert.deepEqual(state(model), before);
});
test('malformed transforms, chunks and missing same-page transforms are rejected', () => {
  for (const mutate of [
    (p: any) => { p.transforms = 'AAA='; },
    (p: any) => { p.submaps[0].chunks[0].sha256 = 'bad'; },
    (p: any) => { p.submaps[0].bounds = [[1,0,0],[0,1,1]]; },
    (p: any) => { p.transforms = ''; },
    (p: any) => { p.submaps[0].observed_at_ns = 0.5; }
  ]) {
    const page = structuredClone(fixtures[0].response.body); mutate(page);
    assert.throws(() => new ReplicaSubmapModel().apply(parseReplicaStreamPage(page)));
  }
});
