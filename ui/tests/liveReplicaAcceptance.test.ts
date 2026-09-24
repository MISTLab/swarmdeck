import assert from 'node:assert/strict';
import test from 'node:test';
import {
  fetchLiveReplicaFrame,
  postLiveReplicaGoal,
  parseLiveReplicaFrame
} from '../src/lib/components/map3d/liveReplicaFrame.ts';
import {
  catalogueSelection,
  fetchReplicaCatalogue,
  parseReplicaCatalogue
} from '../src/lib/components/replicas/replicaCatalogue.ts';
import { ReplicaStreamLoad } from '../src/lib/components/map3d/replicaStreamLoad.ts';
import { VoxelTerrain } from '../src/lib/components/map3d/voxelTerrain.ts';
import { readFileSync } from 'node:fs';

const session = '12345678-1234-4234-8234-567812345678';
const component = 'component:merged';
const localDigest = 'a'.repeat(64);

function xyz() {
  const bytes = new Uint8Array(28);
  bytes.set(new TextEncoder().encode('SDXYZ1\0\0'));
  new DataView(bytes.buffer).setBigUint64(8, 1n, true);
  new DataView(bytes.buffer).setFloat32(16, 1, true);
  new DataView(bytes.buffer).setFloat32(20, 2, true);
  new DataView(bytes.buffer).setFloat32(24, 3, true);
  return bytes;
}

function stream(robotId: string | null) {
  const page = JSON.parse(readFileSync(new URL('../../server/tests/fixtures/replica_stream/01-bootstrap-page1.json', import.meta.url), 'utf8')).response.body;
  return {...page, session_id: session, component_id: component, robot_id: robotId, complete: true,
    header: {...page.header, frame_id:'component_frame', solution_order:[1,1]}, submaps:[], transforms:''};
}
async function load(selection: Parameters<ReplicaStreamLoad['start']>[0]) {
  const terrain = new VoxelTerrain();
  let loader: ReplicaStreamLoad;
  try {
    return await new Promise<Parameters<ConstructorParameters<typeof ReplicaStreamLoad>[0]['onUpdate']>[0]>((resolve,reject)=>{
      loader = new ReplicaStreamLoad({terrain,worker:{postMessage(){}},onUpdate:resolve,onError:e=>e&&reject(Error(e)),requestRender(){}});
      loader.start(selection);
    });
  } finally { loader!.dispose(); terrain.dispose(); }
}

function liveBody() {
  return {
    version: 1,
    mission_id: session,
    session_id: session,
    component_id: component,
    frame_id: 'component_frame',
    solution_order: [1, 1],
    robots: [{
      robot_id: 'robot_7', mission_id: session, component_id: component,
      navigation_frame: 'robot_7/map',
      T_component_navigation: [[1, 0, 0, 4], [0, 1, 0, 5], [0, 0, 1, 0], [0, 0, 0, 1]],
      pose: { x: 1, y: 2, z: 0, yaw: 0 }, goal: { x: 2, y: 2, z: 0, yaw: 0 },
      planned_path: [{ x: 1, y: 2 }, { x: 2, y: 2 }],
      global_planned_path: [], local_planned_path: [],
      freshness: { pose_s: 0, goal_s: 0, path_s: 0 }, nav_status: 'active', mode: 'nav'
    }]
  };
}

test('bounded mocked UI contract covers Global/Local source scopes, live icons, and component goal POST', async () => {
  const oldFetch = globalThis.fetch;
  const requests: string[] = [];
  globalThis.fetch = async (input, init) => {
    const url = String(input);
    requests.push(`${init?.method ?? 'GET'} ${url}`);
    if (url === '/api/autonomy/replicas/components') {
      return Response.json({
        version: 1, active_session_id: session,
        components: [{
          session_id: session, component_id: component, frame_id: 'component_frame',
          robot_ids: ['robot_7', 'robot_8'], source_count: 2, submap_count: 2,
          point_count: 1, available: true, status: 'ready', detail: '', solution_order: [1, 1],
          sources: []
        }]
      });
    }
    if (url.includes('/chunks/')) return new Response(xyz());
    if (url.includes('/components/live/') && init?.method === 'POST') return Response.json({ ok: true });
    if (url.includes('/components/live/')) return Response.json(liveBody());
    if (url.includes('/components/stream/')) return Response.json(stream(new URL(url,'http://test').searchParams.get('robot_id')));
    throw new Error(`Unexpected fixture request ${url}`);
  };
  try {
    const catalogue = parseReplicaCatalogue(await fetchReplicaCatalogue());
    const entry = catalogue.components[0];
    assert.ok(entry);
    const globalSelection = catalogueSelection(entry, 'fleet', 'fleet');
    const localSelection = catalogueSelection(entry, 'robot', 'robot_7');

    const global = await load(globalSelection);
    const local = await load(localSelection);
    assert.equal(global?.view.scope, 'fleet');
    assert.equal(local?.view.scope, 'robot');

    const frame = await fetchLiveReplicaFrame(globalSelection);
    assert.ok(frame);
    // The frame registers the robot; its icon is drawn from its robot_state
    // (tests/liveTelemetry.test.ts).
    const robot = parseLiveReplicaFrame(frame).robots[0];
    assert.equal(robot.navigation_frame, 'robot_7/map');
    assert.deepEqual(robot.T_component_navigation[0], [1, 0, 0, 4]);
    await postLiveReplicaGoal(globalSelection, 'robot_7', [1, 1], { x: 5, y: 7, z: 0, yaw: 0 });

    assert.ok(requests.some((request) => request.includes('/components/stream/') && !request.includes('robot_id=')));
    assert.ok(requests.some((request) => request.includes('/components/stream/') && request.includes('robot_id=robot_7')));
    assert.ok(requests.some((request) => request.startsWith('POST /api/autonomy/replicas/components/live/')));
  } finally {
    globalThis.fetch = oldFetch;
  }
});
