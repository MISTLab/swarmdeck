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
function fixtureModel(models: Map<string, ReplicaSubmapModel>, fixture: typeof fixtures[number]) {
  const {path, query} = fixture.request;
  const key = JSON.stringify([path, query.component_id, query.robot_id ?? null]);
  let model = models.get(key);
  if (!model) models.set(key, model = new ReplicaSubmapModel());
  return model;
}
test('applying the golden pages yields the expected client state for each stream', () => {
  const models = new Map<string, ReplicaSubmapModel>();
  for (const fixture of fixtures) {
    const model = fixtureModel(models, fixture);
    if (fixture.response.body) model.apply(parseReplicaStreamPage(fixture.response.body));
    if (fixture.expected_client_state) assert.deepEqual(state(model), fixture.expected_client_state);
  }
  assert.equal(models.size, 3);
});
test('re-applying any golden page changes nothing', () => {
  const models = new Map<string, ReplicaSubmapModel>();
  for (const fixture of fixtures) {
    if (!fixture.response.body) continue;
    const model = fixtureModel(models, fixture);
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
test('non-composite group placements accept null run IDs and unknown optimizer orders', () => {
  const page = structuredClone(fixtures[0].response.body);
  page.component_id = 'component:group';
  page.header = {...page.header, composite: false, frame_revision: 'opaque group frame',
    solution_order: null, solution_order_known: false,
    solution_orders: {robot_0: null, robot_1: [3, 1]}};
  page.placements = [{...page.placements[0], index: 0, component_id: page.component_id,
    robot_id: null, run_id: null, solution_order: null}];
  page.submaps = page.submaps.map((s: any) => ({...s, placement: 0}));
  const parsed = parseReplicaStreamPage(page);
  const model = new ReplicaSubmapModel();
  model.apply(parsed);
  assert.equal(model.placements.get(0)!.run_id, null);
  assert.equal(model.header!.solution_order, null);
  assert.deepEqual(model.header!.solution_orders, {robot_0: null, robot_1: [3, 1]});
  assert.equal(model.header!.frame_revision, 'opaque group frame');
  page.header.solution_order = [3, 1];
  page.header.solution_order_known = true;
  page.placements[0].solution_order = [3, 1];
  assert.deepEqual(parseReplicaStreamPage(page).placements[0].solution_order, [3, 1]);
});
test('non-composite owner placements retain the run and permit an unknown optimizer order', () => {
  const page = structuredClone(fixtures[0].response.body);
  const placement = page.placements[0];
  page.robot_id = placement.robot_id;
  page.component_id = placement.component_id;
  page.header = {...page.header, composite: false, solution_order: null,
    solution_order_known: false, solution_orders: {[placement.robot_id]: null}};
  page.placements = [{...placement, index: 0, solution_order: null}];
  page.submaps = [];
  page.transforms = '';
  const parsed = parseReplicaStreamPage(page);
  assert.equal(parsed.placements[0].run_id, placement.run_id);
  assert.equal(parsed.placements[0].robot_id, page.robot_id);
  assert.equal(parsed.placements[0].solution_order, null);
  const order: [number, number] | null = parsed.header.solution_orders![page.robot_id];
  assert.equal(order, null);
  for (const run_id of [undefined, 7, '']) {
    page.placements[0].run_id = run_id;
    assert.throws(() => parseReplicaStreamPage(page), /placement/);
  }
});
