import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  componentGoal,
  postGlobalRasterGoal,
  usesLiveRasterGoal
} from '../src/lib/components/map2d/globalGoal.ts';

test('every displayed optimized raster uses the live goal path', () => {
  assert.equal(usesLiveRasterGoal('global', 'component:abc'), true);
  assert.equal(usesLiveRasterGoal('global', 'deployment:session'), true);
  assert.equal(usesLiveRasterGoal('local', 'deployment:session'), true);
  assert.equal(usesLiveRasterGoal('global', null), false);
});

test('a raster click becomes a component-frame goal at the robot height, heading toward it', () => {
  // Navigation frame translated by (10, -2, 0.3) into the component frame.
  const robot = {
    robot_id: 'robot_2',
    pose: { x: 1, y: 1, z: 0.1, yaw: 0 },
    T_component_navigation: [
      [1, 0, 0, 10],
      [0, 1, 0, -2],
      [0, 0, 1, 0.3],
      [0, 0, 0, 1]
    ]
  };
  const goal = componentGoal(robot, { x: 11, y: 4 });
  assert.equal(goal.x, 11);
  assert.equal(goal.y, 4);
  assert.ok(Math.abs(goal.z - 0.4) < 1e-9);
  // Robot at (11, -1) in the component frame, goal straight up in y.
  assert.ok(Math.abs(goal.yaw - Math.PI / 2) < 1e-9);
  // A flat 16-element matrix reads the same.
  const flat = { ...robot, T_component_navigation: robot.T_component_navigation.flat() };
  assert.deepEqual(componentGoal(flat, { x: 11, y: 4 }), goal);
});

test('the goal is posted with the displayed solution order and component id', async () => {
  const calls: { url: string; body?: unknown }[] = [];
  const fetchImpl = (async (input: string | URL | Request, init?: RequestInit) => {
    const url = String(input);
    calls.push({ url, body: init?.body ? JSON.parse(String(init.body)) : undefined });
    const json = url.endsWith('/components')
      ? { active_session_id: 'mission-1' }
      : url.includes('/goal')
        ? { ok: true }
        : {
            session_id: 'mission-1',
            solution_order: [42, 0],
            robots: [
              {
                robot_id: 'robot_2',
                pose: { x: 0, y: 0, z: 0, yaw: 0 },
                T_component_navigation: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
              }
            ]
          };
    return new Response(JSON.stringify(json), { status: 200 });
  }) as typeof fetch;
  // postLiveReplicaGoal uses the global fetch; route it through the same fake.
  const original = globalThis.fetch;
  globalThis.fetch = fetchImpl;
  try {
    await postGlobalRasterGoal('robot_2', 'component:abc', { x: 3, y: 4 }, fetchImpl);
    // "Explore if unknown" rides along on the same request.
    await postGlobalRasterGoal('robot_2', 'component:abc', { x: 3, y: 4 }, fetchImpl, true);
  } finally {
    globalThis.fetch = original;
  }
  const posted = calls.filter((call) => call.url.endsWith('/goal'));
  assert.equal(posted.length, 2);
  assert.equal(posted[0].url, '/api/autonomy/replicas/components/live/mission-1/goal');
  assert.deepEqual(posted[0].body, {
    robot_id: 'robot_2',
    component_id: 'component:abc',
    solution_order: [42, 0],
    goal: { x: 3, y: 4, z: 0, yaw: Math.atan2(4, 3) },
    explore_if_unknown: false
  });
  assert.equal((posted[1].body as { explore_if_unknown: boolean }).explore_if_unknown, true);
});

test('an explore-here goal is the usual goal request with a flag', async () => {
  const calls: { url: string; body?: unknown }[] = [];
  const fetchImpl = (async (input: string | URL | Request, init?: RequestInit) => {
    const url = String(input);
    calls.push({ url, body: init?.body ? JSON.parse(String(init.body)) : undefined });
    const json = url.endsWith('/components')
      ? { active_session_id: 'mission-1' }
      : url.includes('/goal')
        ? { ok: true }
        : {
            session_id: 'mission-1',
            solution_order: [42, 0],
            robots: [
              {
                robot_id: 'robot_4',
                pose: { x: 0, y: 0, z: 1.3, yaw: 0 },
                T_component_navigation: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]
              }
            ]
          };
    return new Response(JSON.stringify(json), { status: 200 });
  }) as typeof fetch;
  const original = globalThis.fetch;
  globalThis.fetch = fetchImpl;
  try {
    await postGlobalRasterGoal('robot_4', 'component:abc', { x: 3, y: 4 }, fetchImpl, false, true);
    await postGlobalRasterGoal('robot_4', 'component:abc', { x: 3, y: 4 }, fetchImpl, false);
  } finally {
    globalThis.fetch = original;
  }
  const posted = calls
    .filter((call) => call.url.endsWith('/goal'))
    .map((call) => call.body as Record<string, unknown>);
  assert.equal(posted[0].explore_here, true);
  // A 2D click has no surface: the drone flies level, at its own height.
  assert.equal((posted[0].goal as { z: number }).z, 1.3);
  assert.equal('explore_here' in posted[1], false);
});
