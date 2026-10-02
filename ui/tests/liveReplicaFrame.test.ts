import assert from 'node:assert/strict';
import test from 'node:test';
import {
  liveRegistrationChanged,
  liveReplicaMatchesSelection,
  parseLiveReplicaFrame,
  postLiveReplicaGoal
} from '../src/lib/components/map3d/liveReplicaFrame.ts';

const session = '12345678-1234-4234-8234-567812345678';
const component = 'component:merged';

function payload() {
  return {
    version: 1,
    mission_id: session,
    session_id: session,
    component_id: component,
    frame_id: 'component_frame',
    solution_order: [2, 7],
    robots: [{
      robot_id: 'robot-a',
      mission_id: session,
      component_id: component,
      navigation_frame: 'nav_a',
      T_component_navigation: [
        [0, -1, 0, 10],
        [1, 0, 0, 20],
        [0, 0, 1, 1],
        [0, 0, 0, 1]
      ],
      pose: { x: 1, y: 2, z: 0, yaw: 0 },
      goal: { x: 2, y: 2, z: 0, yaw: 0 },
      planned_path: [{ x: 1, y: 2 }, { x: 2, y: 2 }],
      global_planned_path: [{ x: 1, y: 2 }, { x: 3, y: 2 }],
      local_planned_path: [{ x: 1, y: 2 }, { x: 1, y: 3 }],
      freshness: { pose_s: 0, goal_s: 0, path_s: 0 },
      nav_status: 'active',
      mode: 'nav'
    }]
  };
}

test('a live robot carries its registration: run, own frame revision and composite member', () => {
  const plain = parseLiveReplicaFrame(payload()).robots[0];
  assert.equal(plain.run_id, undefined);
  assert.equal(plain.member, undefined);
  const value = payload();
  Object.assign(value.robots[0], {
    run_id: 'run-a', solution_order: [2, 5],
    member: { component_id: 'component:a', solution_order: [0, -1] }
  });
  const robot = parseLiveReplicaFrame(value).robots[0];
  assert.equal(robot.run_id, 'run-a');
  assert.deepEqual(robot.solution_order, [2, 5]);
  assert.deepEqual(robot.member, { component_id: 'component:a', solution_order: [0, -1] });
  Object.assign(value.robots[0], { member: { component_id: '', solution_order: [0, -1] } });
  assert.throws(() => parseLiveReplicaFrame(value), /member.component_id/);
});

test('telemetry rejects non-rigid transforms and mismatched robot component identity', () => {
  const invalidTransform = payload();
  invalidTransform.robots[0].T_component_navigation[0][0] = 2;
  assert.throws(() => parseLiveReplicaFrame(invalidTransform), /rotation is invalid/);
  const mismatch = payload();
  mismatch.robots[0].component_id = 'component:other';
  assert.throws(() => parseLiveReplicaFrame(mismatch), /frame identity/);
});

test('telemetry from an old mission or component cannot serve the current selection', () => {
  const frame = parseLiveReplicaFrame(payload());
  const live = { frame, receivedAt: 1 };
  const selection = { scope: 'fleet' as const, robotId: 'fleet', sessionId: session, componentId: component };
  assert.equal(liveReplicaMatchesSelection(live, selection, [2, 7]), true);
  assert.equal(liveReplicaMatchesSelection(live, selection, [2, 8]), false);
  assert.equal(liveReplicaMatchesSelection(live, selection, null), false);
  assert.equal(liveReplicaMatchesSelection(live, { ...selection, componentId: 'component:old' }, [2, 7]), false);
  assert.equal(liveReplicaMatchesSelection(live, { ...selection, sessionId: '99999999-9999-4999-8999-999999999999' }, [2, 7]), false);
});

test('live goal endpoint posts component coordinates to the bounded route', async () => {
  const oldFetch = globalThis.fetch;
  let request: { url: string; init?: RequestInit } | null = null;
  globalThis.fetch = async (input, init) => {
    request = { url: String(input), init };
    return Response.json({ ok: true });
  };
  try {
    await postLiveReplicaGoal(
      { scope: 'fleet', robotId: 'fleet', sessionId: session, componentId: component },
      'robot-a',
      [2, 7],
      { x: 8, y: 22, z: 0.4, yaw: 0 }
    );
  } finally {
    globalThis.fetch = oldFetch;
  }
  assert.equal(request?.url, `/api/autonomy/replicas/components/live/${session}/goal`);
  assert.deepEqual(JSON.parse(String(request?.init?.body)), {
    robot_id: 'robot-a', component_id: component, solution_order: [2, 7],
    goal: { x: 8, y: 22, z: 0.4, yaw: 0 },
    // The route takes the operator's "explore if unknown" choice with the
    // goal; not sending it at all is not the same as sending false.
    explore_if_unknown: false
  });
});

test('initial frame sentinel is explicit and missing solution order is rejected', () => {
  const initial = payload();
  initial.solution_order = [0, -1];
  const frame = parseLiveReplicaFrame(initial);
  const selection = { scope: 'robot' as const, robotId: 'robot-a', sessionId: session, componentId: component };
  assert.equal(liveReplicaMatchesSelection({ frame, receivedAt: 1 }, selection, null), true);

  const missing = payload();
  delete (missing as { solution_order?: unknown }).solution_order;
  assert.throws(() => parseLiveReplicaFrame(missing), /solution_order/);
});

test('a live frame that only moves robots or ages their telemetry keeps the registration', () => {
  const previous = { frame: parseLiveReplicaFrame(payload()), receivedAt: 1000 };
  const moved = payload();
  // The maps draw poses from robot_state; the frame only registers robots.
  moved.robots[0].freshness = { pose_s: 2.9, goal_s: 2.9, path_s: 2.9 };
  moved.robots[0].pose = { x: 7, y: 2, z: 0, yaw: 1 };
  moved.robots[0].planned_path = [];
  moved.robots[0].T_component_navigation[0][3] = 10.0000000001;
  const next = { frame: parseLiveReplicaFrame(moved), receivedAt: 2000 };
  assert.equal(liveRegistrationChanged(previous, next), false);
});

test('a live frame that changes a registration is reported', () => {
  const previous = { frame: parseLiveReplicaFrame(payload()), receivedAt: 1000 };
  const changed = (edit: (value: ReturnType<typeof payload>) => void) => {
    const value = payload();
    edit(value);
    return liveRegistrationChanged(previous, { frame: parseLiveReplicaFrame(value), receivedAt: 2000 });
  };
  assert.equal(changed((value) => { value.frame_id = 'component_frame_2'; }), true);
  assert.equal(changed((value) => { value.solution_order = [3, 7]; }), true);
  assert.equal(changed((value) => { value.robots.push({ ...value.robots[0], robot_id: 'robot-b' }); }), true);
  assert.equal(changed((value) => { value.robots[0].navigation_frame = 'nav_b'; }), true);
  assert.equal(changed((value) => { Object.assign(value.robots[0], { run_id: 'run-b' }); }), true);
  assert.equal(changed((value) => { value.robots[0].T_component_navigation[0][3] = 11; }), true);
});

test('a live frame appearing or being dropped is reported', () => {
  const live = { frame: parseLiveReplicaFrame(payload()), receivedAt: 1000 };
  assert.equal(liveRegistrationChanged(null, live), true);
  assert.equal(liveRegistrationChanged(live, null), true);
  assert.equal(liveRegistrationChanged(null, null), false);
});

test('goal refusal displays the server reason, not a telemetry error code', async () => {
  const previous = globalThis.fetch;
  globalThis.fetch = async () => new Response(JSON.stringify({ detail: 'mapping authority missing or stale' }), { status: 409 });
  try {
    await assert.rejects(postLiveReplicaGoal(
      { scope: 'robot', robotId: 'robot-a', sessionId: session, componentId: component },
      'robot-a', [2, 7], { x: 1, y: 2, z: 1, yaw: 0 }, undefined, true
    ), /mapping authority missing or stale/);
  } finally {
    globalThis.fetch = previous;
  }
});
