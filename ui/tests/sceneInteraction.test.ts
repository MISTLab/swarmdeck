import { test } from 'node:test';
import assert from 'node:assert/strict';
import {
  liveGoalTargets,
  SceneInteraction,
  type InteractionScene,
  type LiveGoalContext,
  type SceneInteractionHost
} from '../src/lib/components/map3d/sceneInteraction.ts';
import {
  armExploreHere,
  beginGoal,
  endGoal,
  enterGoalMode,
  type GoalIntent,
  type GoalModeState
} from '../src/lib/stores/goalIntent.ts';

type Live = LiveGoalContext<string>;

interface Options {
  goalMode?: boolean;
  replica?: 'none' | 'live' | 'readonly';
  solutionOrderKnown?: boolean;
  ground?: { x: number; y: number; z: number } | null;
  surface?: { x: number; y: number; z: number } | null;
  robotAt?: string | null;
  detectionAt?: string | null;
  detectionSelected?: string | null;
  selected?: string[];
  drawn?: string[];
  refuse?: string;
}

function harness(options: Options = {}) {
  const calls: string[] = [];
  const log = (entry: string) => calls.push(entry);
  const reticlePositions: number[][] = [];
  const scene: InteractionScene = {
    yaw: 0,
    pitch: 1,
    panBy: (dx, dy) => log(`pan ${dx},${dy}`),
    groundAt: () => (options.ground === undefined ? { x: 1, y: 2, z: 0.5 } : options.ground),
    surfaceAt: () => (options.surface === undefined ? { x: 1.5, y: 2, z: 2.2 } : options.surface),
    robotAt: () => options.robotAt ?? null,
    detectionAt: () => options.detectionAt ?? null,
    reticle: { visible: false, position: { set: (x, y, z) => reticlePositions.push([x, y, z]) } }
  };
  const replica = options.replica ?? 'none';
  const host: SceneInteractionHost<string> = {
    scene: () => scene,
    requestRender: () => log('render'),
    cameraMoved: () => log('camera'),
    setDragging: (dragging) => log(`dragging ${dragging}`),
    setCursor: (point, planar) => log(`cursor ${point ? `${point.x},${point.y},${point.z}` : 'none'} ${planar ? 'planar' : '-'}`),
    goalMode: () => options.goalMode ?? false,
    replicaShown: () => replica !== 'none',
    liveReplica: () =>
      replica === 'live'
        ? { selection: 'component:ab', solutionOrder: [2, 7], solutionOrderKnown: options.solutionOrderKnown ?? true }
        : null,
    drawnRobotIds: () => options.drawn ?? ['r0', 'r1'],
    selected: () => options.selected ?? ['r0', 'r1'],
    canNavigate: (id) => id !== 'r1',
    sendGoal: async (live: Live, id, goal, surface) => {
      if (id === options.refuse) throw new Error('stale solution order');
      log(`goal ${live.selection} ${id} ${goal.x},${goal.y},${goal.z},${goal.yaw}`);
      if (surface) log(`surface ${surface.x},${surface.y},${surface.z}`);
    },
    goalFailed: (message) => log(`failed ${message}`),
    beginGoal: () => ({ armed: 1, exploreHereRobot: null }),
    cancelGoalMode: () => log('cancel'),
    finishGoal: (goal) => log(`finish ${goal.x},${goal.y}`),
    selectRobot: (id, additive) => log(`select ${id}${additive ? ' +' : ''}`),
    selectDetection: (id) => log(`detection ${id}`),
    detectionSelected: () => options.detectionSelected ?? null
  };
  const interaction = new SceneInteraction(host);
  const ndc = () => ({ x: 0, y: 0 });
  const click = async (additive = false) => {
    interaction.pointerDown({ x: 50, y: 50 }, 0, false);
    await interaction.pointerUp(0, false, ndc, additive);
  };
  return { calls, scene, reticlePositions, interaction, click };
}

test('a left-drag orbits, a right-drag pans, and neither clicks', async () => {
  const orbit = harness({ robotAt: 'r0' });
  orbit.interaction.pointerDown({ x: 0, y: 0 }, 0, false);
  orbit.interaction.pointerMove({ x: 3, y: 0 }, { x: 0, y: 0 });
  orbit.interaction.pointerMove({ x: 10, y: 100 }, { x: 0, y: 0 });
  await orbit.interaction.pointerUp(0, false, () => ({ x: 0, y: 0 }), false);
  assert.deepEqual(orbit.calls, ['dragging true', 'render', 'camera', 'render', 'dragging false']);
  assert.ok(Math.abs(orbit.scene.yaw - -0.07) < 1e-12);
  assert.equal(orbit.scene.pitch, 1.48, 'pitch is clamped');

  const pan = harness();
  pan.interaction.pointerDown({ x: 0, y: 0 }, 2, false);
  pan.interaction.pointerMove({ x: 10, y: 5 }, { x: 0, y: 0 });
  assert.deepEqual(pan.calls, ['dragging true', 'camera', 'pan -8,-4', 'render']);
});

test('hovering moves the cursor, and the reticle only in goal mode on a live replica', () => {
  const plain = harness();
  plain.interaction.pointerMove({ x: 1, y: 1 }, { x: 0, y: 0 });
  assert.deepEqual(plain.calls, ['cursor 1,2,0.5 planar'], 'a still scene is not redrawn for a hover');

  const live = harness({ goalMode: true, replica: 'live' });
  live.interaction.pointerMove({ x: 1, y: 1 }, { x: 0, y: 0 });
  assert.deepEqual(live.calls, ['cursor 1,2,0.5 -', 'render']);
  assert.deepEqual(live.reticlePositions, [[1, 2, 0.515]]);

  const off = harness({ goalMode: true, replica: 'live', ground: null });
  off.scene.reticle.visible = true;
  off.interaction.pointerMove({ x: 1, y: 1 }, { x: 0, y: 0 });
  assert.deepEqual(off.calls, ['cursor none -', 'render']);
  assert.equal(off.scene.reticle.visible, false);
});

test('a click selects the robot under it, else a detection, else clears the detection', async () => {
  const robot = harness({ robotAt: 'r2', detectionAt: 'det1' });
  await robot.click(true);
  assert.deepEqual(robot.calls.slice(2), ['select r2 +', 'render']);
  const detection = harness({ detectionAt: 'det1' });
  await detection.click();
  assert.deepEqual(detection.calls.slice(2), ['detection det1', 'render']);
  const empty = harness({ detectionSelected: 'det1' });
  await empty.click();
  assert.deepEqual(empty.calls.slice(2), ['detection null']);
});

test('a read-only replica ignores clicks', async () => {
  const { calls, click } = harness({ replica: 'readonly', robotAt: 'r0' });
  await click();
  assert.deepEqual(calls, ['dragging true', 'dragging false']);
});

test('a goal on a live replica goes to the drawn robots that can navigate, then finishes', async () => {
  const { calls, click, scene } = harness({ goalMode: true, replica: 'live', selected: ['r0', 'r1', 'r9'] });
  scene.reticle.visible = true;
  await click();
  assert.deepEqual(calls.slice(2), [
    'goal component:ab r0 1,2,0.5,0',
    'surface 1.5,2,2.2',
    'finish 1,2',
    'render'
  ]);
  assert.equal(scene.reticle.visible, false);
});

test('a refused goal reports the error and leaves goal mode', async () => {
  const { calls, click } = harness({ goalMode: true, replica: 'live', refuse: 'r0' });
  await click();
  assert.deepEqual(calls.slice(2), ['failed stale solution order', 'cancel', 'render']);
});

test('a goal without a known solution order or an eligible robot is cancelled and keeps the reticle', async () => {
  for (const options of [{ solutionOrderKnown: false }, { selected: ['r1'] }, { drawn: [] as string[] }]) {
    const { calls, click, scene } = harness({ goalMode: true, replica: 'live', ...options });
    scene.reticle.visible = true;
    await click();
    assert.deepEqual(calls.slice(2), ['cancel']);
    assert.equal(scene.reticle.visible, true);
  }
});

test('goal mode without a replica cancels; off the ground it falls through to picking', async () => {
  const none = harness({ goalMode: true, robotAt: 'r0' });
  await none.click();
  assert.deepEqual(none.calls.slice(2), ['cancel', 'render']);
  const sky = harness({ goalMode: true, replica: 'live', ground: null, robotAt: 'r0' });
  await sky.click();
  assert.deepEqual(sky.calls.slice(2), ['select r0', 'render']);
});

test('a cancelled pointer never clicks', async () => {
  const { calls, interaction } = harness({ robotAt: 'r0' });
  interaction.pointerDown({ x: 0, y: 0 }, 0, false);
  await interaction.pointerUp(0, true, () => ({ x: 0, y: 0 }), false);
  assert.deepEqual(calls, ['dragging true', 'dragging false']);
});

test('live goal qualification needs a drawn robot that can navigate', () => {
  assert.deepEqual(liveGoalTargets(['a', 'b', 'c'], ['a', 'b'], (id) => id !== 'b'), ['a']);
});

test('a goal click with no displayed surface under it still reaches the host, without one', async () => {
  const { calls, click } = harness({ goalMode: true, replica: 'live', surface: null });
  await click();
  assert.deepEqual(calls.slice(2), ['goal component:ab r0 1,2,0.5,0', 'finish 1,2', 'render']);
});

/** SceneInteraction over the real goal-intent functions, with a deferred request. */
function storeHarness(store: GoalModeState, robots: string[], deferred: string) {
  const sent: string[] = [];
  let answer!: () => void;
  const pending = new Promise<void>((resolve) => (answer = resolve));
  const scene: InteractionScene = {
    yaw: 0,
    pitch: 1,
    panBy: () => {},
    groundAt: () => ({ x: 1, y: 2, z: 0 }),
    surfaceAt: () => ({ x: 1, y: 2, z: 0 }),
    robotAt: () => null,
    detectionAt: () => null,
    reticle: { visible: false, position: { set: () => {} } }
  };
  const interaction = new SceneInteraction<string>({
    scene: () => scene,
    requestRender: () => {},
    cameraMoved: () => {},
    setDragging: () => {},
    setCursor: () => {},
    goalMode: () => store.goalMode,
    replicaShown: () => true,
    liveReplica: () => ({ selection: 'c', solutionOrder: [1, 1], solutionOrderKnown: true }),
    drawnRobotIds: () => robots,
    selected: () => robots,
    canNavigate: () => true,
    beginGoal: () => beginGoal(store),
    sendGoal: async (_live, id, _goal, _surface, intent: GoalIntent) => {
      sent.push(`${id}${intent.exploreHereRobot === id ? ' explore_here' : ''}`);
      if (id === deferred) await pending;
    },
    goalFailed: () => {},
    cancelGoalMode: (intent) => (intent ? endGoal(store, intent) : (store.goalMode = false)),
    finishGoal: (goal, intent) => endGoal(store, intent, goal),
    selectRobot: () => {},
    selectDetection: () => {},
    detectionSelected: () => null
  });
  const click = () => {
    interaction.pointerDown({ x: 0, y: 0 }, 0, false);
    return interaction.pointerUp(0, false, () => ({ x: 0, y: 0 }), false);
  };
  return { sent, answer, click };
}

test('an in-flight click neither consumes nor ends an Explore here armed after it started', async () => {
  // Ground robot g and drone d selected; an ordinary goal click; while g's
  // request is pending, the operator arms an Explore here for d.
  const store: GoalModeState = { goalMode: false, exploreHereRobot: null, armed: 0, lastTarget: null };
  enterGoalMode(store);
  const { sent, answer, click } = storeHarness(store, ['g', 'd'], 'g');
  const clicked = click();
  await Promise.resolve();
  armExploreHere(store, 'd');
  answer();
  await clicked;
  assert.deepEqual(sent, ['g', 'd'], 'the old click sends d an ordinary goal');
  assert.deepEqual([store.goalMode, store.exploreHereRobot], [true, 'd'], 'the new arm waits for its own click');
});

test('one Explore here arming sends one Explore here, however fast the clicks come', async () => {
  const store: GoalModeState = { goalMode: false, exploreHereRobot: null, armed: 0, lastTarget: null };
  armExploreHere(store, 'd');
  const { sent, answer, click } = storeHarness(store, ['d'], 'd');
  const first = click();
  await Promise.resolve();
  // The first click took the arming: the second is not a goal click.
  assert.deepEqual([store.goalMode, store.exploreHereRobot], [false, null]);
  const second = click();
  answer();
  await Promise.all([first, second]);
  assert.deepEqual(sent, ['d explore_here']);
  assert.deepEqual([store.goalMode, store.exploreHereRobot], [false, null]);
});
