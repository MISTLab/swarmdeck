import assert from 'node:assert/strict';
import test from 'node:test';
import { LIVE_REPLICA_TIMEOUT_MS, LiveReplicaPoll } from '../src/lib/components/map3d/liveReplicaPoll.ts';
import { parseLiveReplicaFrame, type LiveReplicaFrame } from '../src/lib/components/map3d/liveReplicaFrame.ts';
import { replicaSelectionKey, type ReplicaTacticalSelection } from '../src/lib/components/map3d/replicaTactical.ts';

const session = '12345678-1234-4234-8234-567812345678';
const selection: ReplicaTacticalSelection = {
  scope: 'fleet', robotId: 'fleet', sessionId: session, componentId: 'component:merged'
};

function frame(x = 1, poseAge = 0): LiveReplicaFrame {
  return parseLiveReplicaFrame({
    version: 1, mission_id: session, session_id: session, component_id: 'component:merged',
    frame_id: 'component_frame', solution_order: [2, 7],
    robots: [{
      robot_id: 'robot-a', mission_id: session, component_id: 'component:merged', navigation_frame: 'nav_a',
      T_component_navigation: [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
      pose: { x, y: 2, z: 0, yaw: 0 }, goal: null,
      planned_path: [], global_planned_path: [], local_planned_path: [],
      freshness: { pose_s: poseAge, goal_s: null, path_s: null },
      nav_status: 'idle', mode: 'idle'
    }]
  });
}

function harness() {
  let now = 1000;
  const events: string[] = [];
  const requests: { resolve: (value: LiveReplicaFrame | null) => void; reject: (reason: unknown) => void; signal: AbortSignal }[] = [];
  const timeouts: number[] = [];
  let wanted = true;
  const poll = new LiveReplicaPoll(
    {
      onRegistrationChange: () => events.push('draw'),
      stillWanted: () => wanted
    },
    {
      clock: () => now,
      fetchFrame: (_selection, signal) => new Promise((resolve, reject) => requests.push({ resolve, reject, signal })),
      setTimeout: (_run, ms) => timeouts.push(ms),
      clearTimeout: () => {}
    }
  );
  return {
    poll, events, requests, timeouts,
    advance: (ms: number) => { now += ms; },
    unwant: () => { wanted = false; }
  };
}

const settle = () => new Promise((resolve) => setImmediate(resolve));

test('a new frame is adopted, drawn once, and not requested twice at a time', async () => {
  const { poll, events, requests, timeouts } = harness();
  poll.select(replicaSelectionKey(selection));
  void poll.refresh(selection);
  void poll.refresh(selection);
  assert.equal(requests.length, 1);
  assert.deepEqual(timeouts, [LIVE_REPLICA_TIMEOUT_MS]);
  requests[0].resolve(frame());
  await settle();
  assert.equal(poll.current?.receivedAt, 1000);
  assert.deepEqual(events, ['draw']);
  void poll.refresh(selection);
  requests[1].resolve(frame());
  await settle();
  assert.deepEqual(events, ['draw'], 'the same pose again is not a redraw');
});

test('a missing frame or a failure keeps the last one', async () => {
  const { poll, requests } = harness();
  poll.select(replicaSelectionKey(selection));
  void poll.refresh(selection);
  requests[0].resolve(frame());
  await settle();
  const kept = poll.current;
  void poll.refresh(selection);
  requests[1].resolve(null);
  await settle();
  void poll.refresh(selection);
  requests[2].reject(new Error('503'));
  await settle();
  assert.equal(poll.current, kept);
});

test('a changed selection abandons the request and forgets the frame', async () => {
  const { poll, events, requests } = harness();
  poll.select(replicaSelectionKey(selection));
  void poll.refresh(selection);
  requests[0].resolve(frame());
  await settle();
  void poll.refresh(selection);
  poll.select('');
  assert.equal(requests[1].signal.aborted, true);
  assert.equal(poll.current, null);
  requests[1].resolve(frame(5));
  await settle();
  assert.equal(poll.current, null, 'a response for the old selection is dropped');
  assert.deepEqual(events, ['draw', 'draw']);
});

test('a response no longer wanted is dropped', async () => {
  const { poll, requests, unwant } = harness();
  poll.select(replicaSelectionKey(selection));
  void poll.refresh(selection);
  unwant();
  requests[0].resolve(frame());
  await settle();
  assert.equal(poll.current, null);
});

test('a frame is stamped when its response arrives, not when it was asked for', async () => {
  const { poll, requests, advance } = harness();
  poll.select(replicaSelectionKey(selection));
  void poll.refresh(selection);
  advance(1400);
  requests[0].resolve(frame());
  await settle();
  assert.equal(poll.current?.receivedAt, 2400);
});

test('a stalled or abandoned request keeps the last registration however long it takes', async () => {
  const { poll, events, requests, advance } = harness();
  poll.select(replicaSelectionKey(selection));
  void poll.refresh(selection);
  requests[0].resolve(frame());
  await settle();
  const kept = poll.current;
  // The measured sequence: abandoned at 1.5 s, three times over.
  for (let i = 1; i <= 3; i++) {
    void poll.refresh(selection);
    advance(1500);
    requests[i].reject(new DOMException('aborted', 'AbortError'));
    await settle();
    advance(500);
  }
  assert.equal(poll.current, kept);
  assert.deepEqual(events, ['draw'], 'a stall is not a registration change');
  poll.dispose();
});

test('a reset abandons the request in flight and never adopts its late response', async () => {
  const { poll, events, requests } = harness();
  poll.select(replicaSelectionKey(selection));
  void poll.refresh(selection);
  requests[0].resolve(frame());
  await settle();
  void poll.refresh(selection);
  poll.reset();
  assert.equal(requests[1].signal.aborted, true);
  assert.equal(poll.current, null);
  requests[1].resolve(frame(5));
  await settle();
  assert.equal(poll.current, null, 'a response asked for before the reset is dropped');
  assert.deepEqual(events, ['draw', 'draw']);
  void poll.refresh(selection);
  assert.equal(requests.length, 3, 'the next poll is not held back by the abandoned one');
  requests[2].resolve(frame(6));
  await settle();
  assert.equal(poll.current?.frame.robots[0].pose.x, 6);
});
