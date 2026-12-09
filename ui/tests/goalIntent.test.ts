import assert from 'node:assert/strict';
import test from 'node:test';

import {
  armExploreHere,
  beginGoal,
  endGoal,
  enterGoalMode,
  type GoalModeState
} from '../src/lib/stores/goalIntent.ts';

const idle = (): GoalModeState => ({ goalMode: false, exploreHereRobot: null, armed: 0, lastTarget: null });

test('a click snapshots whether it is an Explore here, and for which drone', () => {
  const state = idle();
  armExploreHere(state, 'drone');
  assert.deepEqual(beginGoal(state), { armed: 1, exploreHereRobot: 'drone' });
  enterGoalMode(state);
  assert.deepEqual(beginGoal(state), { armed: 2, exploreHereRobot: null });
});

test('a click ends the goal mode it started in, and only that one', () => {
  const state = idle();
  enterGoalMode(state);
  const ordinary = beginGoal(state);
  armExploreHere(state, 'drone');
  endGoal(state, ordinary, { x: 1, y: 2 });
  assert.deepEqual(state, { goalMode: true, exploreHereRobot: 'drone', armed: 2, lastTarget: { x: 1, y: 2 } });
  endGoal(state, ordinary);
  assert.equal(state.exploreHereRobot, 'drone', 'nor cancels it');
  const explore = beginGoal(state);
  endGoal(state, explore, { x: 3, y: 4 });
  assert.deepEqual(state, { goalMode: false, exploreHereRobot: null, armed: 2, lastTarget: { x: 3, y: 4 } });
});

test('the first click takes an Explore here arming whole; its end stays scoped', () => {
  const state = idle();
  armExploreHere(state, 'drone');
  const explore = beginGoal(state);
  assert.deepEqual(explore, { armed: 1, exploreHereRobot: 'drone' });
  assert.deepEqual([state.goalMode, state.exploreHereRobot], [false, null]);
  // A second click from the same arming is no longer in goal mode.
  assert.deepEqual(beginGoal(state), { armed: 1, exploreHereRobot: null });
  // A newer arming is neither consumed nor ended by the first click's end.
  armExploreHere(state, 'drone');
  endGoal(state, explore, { x: 1, y: 2 });
  endGoal(state, explore);
  assert.deepEqual([state.goalMode, state.exploreHereRobot, state.armed], [true, 'drone', 2]);
});
