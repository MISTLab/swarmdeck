import { record } from './ideas';
import { untrack } from 'svelte';
import type { Point } from '$lib/types/protocol';
import { exploreHereStillValid } from '$lib/components/fleet/flightStatus';
import { fleet } from './fleet.svelte';
import { session } from './session.svelte';
import {
  armExploreHere,
  beginGoal,
  endGoal,
  enterGoalMode,
  leaveGoalMode,
  type GoalIntent
} from './goalIntent';

const state = $state({
  goalMode: false,
  // Explore toward a goal the map does not reach yet, instead of failing it.
  exploreIfUnknown: false,
  // The drone whose next goal click is an "Explore here".
  exploreHereRobot: null as string | null,
  armed: 0,
  lastTarget: null as Point | null
});

export const navigation = {
  get goalMode() {
    return state.goalMode;
  },
  get lastTarget() {
    return state.lastTarget;
  },
  get exploreIfUnknown() {
    return state.exploreIfUnknown;
  },
  setExploreIfUnknown(value: boolean) {
    state.exploreIfUnknown = value;
  },
  /** The drone whose next goal click is an "Explore here", or null. */
  get exploreHereRobot() {
    return state.exploreHereRobot;
  },
  armExploreHere(robotId: string) {
    armExploreHere(state, robotId);
  },
  toggleGoalMode() {
    record('goal_toggle', { entering: !state.goalMode, robots: [...fleet.selected] });
    if (state.goalMode) leaveGoalMode(state);
    else enterGoalMode(state);
  },
  cancelGoalMode() {
    leaveGoalMode(state);
  },
  finishGoal(target: Point) {
    state.lastTarget = target;
    leaveGoalMode(state);
  },
  /** Snapshot a goal click as it starts: see goalIntent.ts. */
  beginGoal(): GoalIntent {
    return beginGoal(state);
  },
  /** End the click `intent` began: only the goal mode it started in ends. */
  endGoal(intent: GoalIntent, target?: Point) {
    endGoal(state, intent, target);
  }
};

// One place drops an armed "Explore here" that no longer stands: another
// robot selected, the link lost, or the drone offline, not flying or already
// on an operator task. Goal mode ends with it: the operator armed an Explore
// here, not an ordinary goal.
$effect.root(() => {
  $effect(() => {
    const robotId = state.exploreHereRobot;
    if (robotId === null) return;
    const valid = exploreHereStillValid({
      robotId,
      selected: fleet.selected,
      connection: session.connection,
      robot: fleet.get(robotId)
    });
    if (!valid) untrack(() => navigation.cancelGoalMode());
  });
});
