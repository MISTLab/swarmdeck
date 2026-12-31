import type { Point } from '../types/protocol.ts';

/** Goal mode as the navigation store holds it. */
export interface GoalModeState {
  goalMode: boolean;
  /** The drone whose next goal click is an "Explore here", or null. */
  exploreHereRobot: string | null;
  /** Counts each entry into goal mode: which arming a click belongs to. */
  armed: number;
  lastTarget: Point | null;
}

/** What a goal click was when it started; its requests and its end use this. */
export interface GoalIntent {
  armed: number;
  exploreHereRobot: string | null;
}

export function enterGoalMode(state: GoalModeState) {
  state.armed += 1;
  state.goalMode = true;
  state.exploreHereRobot = null;
}

export function armExploreHere(state: GoalModeState, robotId: string) {
  state.armed += 1;
  state.goalMode = true;
  state.exploreHereRobot = robotId;
}

/** Leave goal mode, whichever arming it was. */
export function leaveGoalMode(state: GoalModeState) {
  state.goalMode = false;
  state.exploreHereRobot = null;
}

/**
 * Snapshot a goal click as it starts. An Explore here arming is one-shot:
 * this click takes it whole and goal mode ends at once, so another click
 * before this one's requests are answered is no goal click. The snapshot
 * keeps the arming's count, so this click's own end stays scoped to it.
 */
export function beginGoal(state: GoalModeState): GoalIntent {
  const intent = { armed: state.armed, exploreHereRobot: state.goalMode ? state.exploreHereRobot : null };
  if (intent.exploreHereRobot !== null) leaveGoalMode(state);
  return intent;
}

/**
 * A click's goal is sent (`target`) or given up. It ends goal mode only if
 * goal mode is still the arming the click started in: a click still in flight
 * neither consumes nor ends one armed after it.
 */
export function endGoal(state: GoalModeState, intent: GoalIntent, target?: Point) {
  if (target) state.lastTarget = target;
  if (intent.armed === state.armed) leaveGoalMode(state);
}
