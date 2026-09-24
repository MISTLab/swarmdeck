import assert from 'node:assert/strict';
import test from 'node:test';
import { readFileSync } from 'node:fs';
import ts from 'typescript';
import { automaticCatalogueEntry, catalogueSelection, parseReplicaCatalogue } from '../src/lib/components/replicas/replicaCatalogue.ts';
import { selectGlobalOptimizedScope } from '../src/lib/stores/optimizedScopes.ts';
import { parseLiveReplicaFrame } from '../src/lib/components/map3d/liveReplicaFrame.ts';
import { LiveReplicaPoll } from '../src/lib/components/map3d/liveReplicaPoll.ts';
import { replicaSelectionKey } from '../src/lib/components/map3d/replicaTactical.ts';
import * as membership from '../src/lib/components/map/mapMembership.ts';
import { projectRobotToRaster } from '../src/lib/components/map2d/mapFrames.ts';
import { mergeRobotState } from '../src/lib/stores/robotStateMerge.ts';
import * as liveBindings from '../src/lib/components/map3d/liveReplicaFrame.ts';
import * as telemetryBindings from '../src/lib/components/map3d/liveTelemetry.ts';
import type { RobotState } from '../src/lib/types/protocol.ts';

const components = [
  { component_id: 'component:large', robot_ids: ['a', 'b', 'c'] },
  { component_id: 'component:small', robot_ids: ['d', 'e'] }
];
const catalogue = parseReplicaCatalogue({
  version: 1, active_session_id: 'mission', components: components.map((entry) => ({
    ...entry, session_id: 'mission', frame_id: entry.component_id,
    source_count: 1, submap_count: 1, point_count: 1, available: true,
    status: 'ready', solution_order: [1, 2], sources: []
  }))
});
const scopes = components.map((entry) => ({
  scope: entry.component_id, robots: entry.robot_ids, width: 10, height: 10,
  resolution: 1, origin: { x: 0, y: 0 }
}));

// Execute the actual component consumers, not parallel reimplementations of
// their membership rules. Three.js and the canvas itself need no DOM here.
function componentFunction(path: string, start: string, end: string, bindings: Record<string, unknown>) {
  const source = readFileSync(new URL(path, import.meta.url), 'utf8');
  const body = source.slice(source.indexOf(start), source.indexOf(end, source.indexOf(start)));
  const { outputText } = ts.transpileModule(body, { compilerOptions: { target: ts.ScriptTarget.ESNext } });
  return new Function(...Object.keys(bindings), `${outputText}\nreturn ${start.match(/function (\w+)/)![1]};`)(...Object.values(bindings));
}

test('global auto follows the raster scope even when fleet selection changes components', () => {
  const scope = selectGlobalOptimizedScope(scopes)!.scope;
  for (const selected of ['a', 'd', 'e', null]) {
    const entry = automaticCatalogueEntry(catalogue, selected, true, 2, true, scope);
    assert.equal(entry?.component_id, 'component:large');
    let shown: unknown;
    const apply = componentFunction('../src/lib/components/replicas/ReplicaCatalogueAuto.svelte', 'function apply()', '\n  // Re-evaluate', {
      replicaCatalogue: { catalogue },
      replicaTactical: { selection: null, preference: 'auto', setActiveMissionPresent() {},
        setMergedRobotIds() {}, setAutoStatus() {}, show: (selection: unknown) => { shown = selection; } },
      mapStore: { viewMode: 'global', selectedGlobalScope: scope },
      preferredRobotId: () => selected, enabled: true, automaticCatalogueEntry, catalogueSelection,
      activeMergedRobotIds: () => null
    });
    apply();
    assert.deepEqual(shown, { scope: 'fleet', robotId: 'fleet', sessionId: 'mission', componentId: 'component:large' });
  }
  assert.equal(automaticCatalogueEntry(catalogue, 'd', true, 2, true, 'component:missing'), null, 'wait rather than choose another component');
  assert.equal(automaticCatalogueEntry(catalogue, 'd', false, 1, false)?.component_id, 'component:small', 'Local still follows its robot');
});

const identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];

/** The fleet store's bookkeeping (`fleet.svelte.ts`): merged robot_state, and when each arrived. */
class Fleet {
  readonly states = new Map<string, RobotState>();
  readonly received = new Map<string, number>();
  readonly disabled = new Set<string>();
  private readonly clock: () => number;
  constructor(clock: () => number) { this.clock = clock; }
  apply(message: RobotState) {
    this.received.set(message.robot_id, this.clock());
    this.states.set(message.robot_id, mergeRobotState(this.states.get(message.robot_id), message).value);
  }
  get robots() { return [...this.states.values()].filter((robot) => this.isEnabled(robot.robot_id)); }
  get(id: string) { return this.states.get(id); }
  isEnabled = (id: string) => !this.disabled.has(id);
  telemetry = (id: string) => ({ state: this.states.get(id), receivedAt: this.received.get(id) });
}

/**
 * A robot_state whose authority is in `component`, with a route when `path` is
 * given. `age` is the authority age the robot reported; the server adds the
 * time since then as `telemetry_age_s` when it sends (`sentAge`, default the same).
 */
function robotState(robot_id: string, component: string, options: {
  x?: number; age?: number; sentAge?: number; mission?: string; run?: string; path?: { x: number; y: number }[];
} = {}): RobotState {
  const { x = 1, age = 0, mission = 'mission', run = `run-${robot_id}`, path = [] } = options;
  const sentAge = options.sentAge ?? age;
  return {
    robot_id, online: true, pose: { x, y: 2, yaw: 0 }, goal: null,
    nav_status: path.length ? 'active' : 'idle', planned_path: path, global_planned_path: path, local_planned_path: [],
    live_mapping: {
      robot_id, mission_id: mission, component_id: component, navigation_frame: robot_id, robot_map_epoch: 0,
      run_id: run, solution_order: [1, 2], T_component_navigation: identity, authority_age_s: age,
      telemetry_age_s: sentAge, pose: { x, y: 2, z: 0, yaw: 0 }, goal: null
    }
  } as unknown as RobotState;
}

function liveFrame(componentId: string, ids: string[]) {
  return parseLiveReplicaFrame({
    version: 1, mission_id: 'mission', session_id: 'mission', component_id: componentId,
    frame_id: componentId, solution_order: [1, 2], robots: ids.map((robot_id) => ({
      robot_id, mission_id: 'mission', component_id: componentId, navigation_frame: robot_id,
      run_id: `run-${robot_id}`, solution_order: [1, 2], T_component_navigation: identity,
      pose: { x: 0, y: 0, yaw: 0 }, goal: null, planned_path: [],
      freshness: { pose_s: 0, goal_s: null, path_s: null }
    }))
  });
}

/** The actual 2D canvas and 3D scene robot lists over one fleet, poll and selection. */
function crossView(fleet: Fleet, poll: LiveReplicaPoll, now: () => number) {
  const view = {
    selection: catalogueSelection(catalogue.components[0]),
    localRobot: null as string | null,
    readOnly: false,
    registration: { frameId: 'component:large', solutionOrder: [1, 2] as unknown }
  };
  const mapRobots = {
    get ids() {
      return membership.qualifiedMapRobotIds([...fleet.states.values()], {
        localRobot: view.localRobot, members: view.localRobot ? null : ['a', 'b', 'c'],
        isEnabled: fleet.isEnabled, selection: view.selection, readOnly: view.readOnly,
        live: poll.current, registration: view.registration as never, telemetry: fleet.telemetry, now: now()
      });
    },
    get live() { return poll.current; },
    telemetry: fleet.telemetry
  };
  const mapStore = { viewMode: 'global', viewRobot: null, info: { transforms: undefined } };
  const bindings = { fleet, mapStore, mapRobots, ...membership, performance: { now },
    overlayCache: { project: projectRobotToRaster } };
  const membersOfMap = componentFunction('../src/lib/components/map2d/MapView.svelte', 'function membersOfMap()', '\n  function robotsOnMap()', bindings);
  const raster = componentFunction('../src/lib/components/map2d/MapView.svelte', 'function robotsOnMap()', '\n  function centreOnFleet()', { ...bindings, membersOfMap });
  const scene = () => componentFunction('../src/lib/components/map3d/Map3D.svelte', 'function robotsOnMap()', '\n  // Public camera', {
    ...bindings, ...liveBindings, ...telemetryBindings, tacticalReplica: view.selection
  })();
  type Drawn = { robot_id: string; pose: { x: number }; planned_path?: unknown[]; global_planned_path?: unknown[] };
  return {
    view, raster: raster as () => Drawn[], scene: scene as () => Drawn[],
    both(expected: string[], message = '') {
      assert.deepEqual(raster().map((r: Drawn) => r.robot_id), expected, `2D ${message}`);
      assert.deepEqual(scene().map((r: Drawn) => r.robot_id), expected, `3D ${message}`);
    }
  };
}

test('actual 2D and live 3D consumers share membership through selection, expiry and read-only inspection', () => {
  let now = 1000;
  const fleet = new Fleet(() => now);
  const poll = new LiveReplicaPoll({ onRegistrationChange() {}, stillWanted: () => true }, { clock: () => now });
  const { view, raster, scene, both } = crossView(fleet, poll, () => now);
  for (const id of ['a', 'b', 'c']) fleet.apply(robotState(id, 'component:large', { age: id === 'b' ? 2 : 0 }));
  for (const id of ['d', 'e']) fleet.apply(robotState(id, 'component:small'));
  function publish(ids: string[]) {
    poll.select(replicaSelectionKey(view.selection));
    poll.set({ receivedAt: now, frame: liveFrame(view.selection.componentId, ids) });
  }
  publish(['a', 'b', 'c']); both(['a', 'b', 'c']);
  fleet.disabled.add('a'); both(['b', 'c']); fleet.disabled.clear();
  // b's robot_state carried a two-second-old authority and nothing newer came.
  now += 1001; both(['a', 'c']);
  now += 2000; both([]);
  view.selection = catalogueSelection(catalogue.components[1], 'robot', 'd');
  view.localRobot = 'd'; view.registration = { frameId: view.selection.componentId, solutionOrder: [1, 2] };
  poll.select(replicaSelectionKey(view.selection)); both([], 'a new selection forgets the old registration');
  for (const id of ['d', 'e']) fleet.apply(robotState(id, 'component:small', { x: 1.5 }));
  publish(['d', 'e']); both(['d']);
  view.registration = { frameId: 'wrong-frame', solutionOrder: [1, 2] }; both([]);
  view.registration = { frameId: view.selection.componentId, solutionOrder: [1, 3] }; both([]);
  view.registration = { frameId: view.selection.componentId, solutionOrder: [1, 2] };
  view.readOnly = true; both([]);
  view.readOnly = false; both(['d']);
  fleet.apply({ ...fleet.get('d')!, navigation_transform: { x: 0, y: 0, yaw: 0 } });
  assert.deepEqual(raster(), [], 'approved raster placement exception');
  assert.deepEqual(scene().map((r) => r.robot_id), ['d']);
  poll.reset(); both([], 'a map epoch reset clears the registration');
  poll.dispose();
});

// Measured on the deployed dashboard (2026-09-24, 15:44:16.819 UTC = 0 ms):
// a live frame answered after 1074 ms, the next three were abandoned at the
// 1.5 s client timeout, and the one after answered at 8122 ms. Robot
// telemetry kept arriving every second meanwhile.
const ANSWERED_AT: Record<number, number> = { 0: 1074, 4: 8122 };

test('both views keep moving and parked robots and their routes through the measured live-frame stall', async (t) => {
  t.mock.timers.enable({ apis: ['setTimeout'] });
  let now = 0;
  const fleet = new Fleet(() => now);
  const requests: { answer: () => void; at: number }[] = [];
  const poll = new LiveReplicaPoll({ onRegistrationChange() {}, stillWanted: () => true }, {
    clock: () => now,
    setTimeout: (run, ms) => setTimeout(run, ms),
    clearTimeout: (handle) => clearTimeout(handle as ReturnType<typeof setTimeout>),
    fetchFrame: (selection, signal) => new Promise((resolve, reject) => {
      const index = requests.length;
      requests.push({ answer: () => resolve(liveFrame(selection.componentId, ['a', 'b', 'c'])), at: ANSWERED_AT[index] ?? Infinity });
      signal.addEventListener('abort', () => reject(new DOMException('aborted', 'AbortError')));
    })
  });
  const { view, raster, scene, both } = crossView(fleet, poll, () => now);
  poll.select(replicaSelectionKey(view.selection));
  const offsets: Record<string, number> = { a: 0, b: 300, c: 600 };
  const x: Record<string, number> = { a: 1, b: 1, c: 1 };
  const silent = new Map<string, number>();
  const route = (from: number) => Array.from({ length: 43 }, (_, i) => ({ x: from + i * 0.1, y: 2 }));
  const last: Record<string, RobotState> = {};
  async function step(ms: number) {
    now += ms;
    t.mock.timers.tick(ms);
    for (const [id, offset] of Object.entries(offsets)) {
      if (now % 1000 !== offset) continue;
      if (silent.has(id)) {
        // The server's keep-alive repeats a silent robot's stored authority,
        // sent with its age now.
        const sentAge = 0.2 + (now - silent.get(id)!) / 1000;
        fleet.apply({ ...last[id], t_mono: now, live_mapping: { ...last[id].live_mapping!, telemetry_age_s: sentAge } });
        continue;
      }
      // b is parked and healthy: it resends an identical payload.
      if (id !== 'b') x[id] += 0.25;
      last[id] = robotState(id, 'component:large', { x: x[id], age: 0.2, path: route(x[id]) });
      fleet.apply(last[id]);
    }
    for (const request of requests) if (request.at === now) request.answer();
    if (now % 1000 === 0) void poll.refresh(view.selection); // MapView's 1 s tick
    await new Promise((resolve) => setImmediate(resolve));
  }
  function drawnCurrent(message: string) {
    for (const drawn of [raster(), scene()]) {
      for (const robot of drawn) {
        assert.equal(robot.pose.x, x[robot.robot_id], `${message}: ${robot.robot_id} is where its robot_state says`);
        assert.equal(robot.global_planned_path?.length, 43, `${message}: ${robot.robot_id} keeps its route`);
      }
    }
  }
  for (const id of ['a', 'b', 'c']) {
    last[id] = robotState(id, 'component:large', { x: x[id], age: 0.2, path: route(x[id]) });
    fleet.apply(last[id]);
  }
  void poll.refresh(view.selection);
  while (now < 1074) await step(1);
  both(['a', 'b', 'c'], 'first frame');
  while (now < 8200) {
    await step(1);
    if (now % 50 === 0) { both(['a', 'b', 'c'], `at ${now} ms`); drawnCurrent(`at ${now} ms`); }
  }
  assert.deepEqual(requests.map((request) => request.at), [1074, Infinity, Infinity, Infinity, 8122]);
  assert.equal(poll.current?.receivedAt, 8122, 'stamped on completion');
  // Genuine expiry: c's robot falls silent after its reading at 8600 ms and
  // is hidden 2.8 s later (its authority was 0.2 s old), in both views.
  while (now < 8601) await step(1);
  silent.set('c', 8600);
  while (now < 11400) await step(1);
  both(['a', 'b', 'c']);
  await step(1);
  both(['a', 'b'], 'c went stale');
  both(['a', 'b'], 'b, parked, is still current');
  // Telemetry for another mission or map epoch is rejected at once.
  fleet.apply(robotState('b', 'component:large', { x: x.b, mission: 'other' }));
  both(['a'], 'mission');
  fleet.apply(robotState('a', 'component:large', { x: x.a, run: 'run-a-reset' }));
  both([], 'epoch');
  fleet.apply(robotState('a', 'component:large', { x: x.a }));
  both(['a']);
  view.registration = { frameId: 'component:other', solutionOrder: [1, 2] };
  both([], 'frame');
  view.registration = { frameId: 'component:large', solutionOrder: [1, 2] };
  poll.select(''); both([], 'a new selection clears the registration');
  poll.dispose();
});
