import type { Point } from '$lib/types/protocol';

const state = $state({
  goalMode: false,
  // Explore toward a goal the map does not reach yet, instead of failing it.
  exploreIfUnknown: false,
  // The drone whose next goal click is an "Explore here".
  exploreHereRobot: null as string | null,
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
    state.exploreHereRobot = robotId;
    state.goalMode = true;
  },
  clearExploreHere() {
    state.exploreHereRobot = null;
  },
  toggleGoalMode() {
    state.goalMode = !state.goalMode;
    if (!state.goalMode) state.exploreHereRobot = null;
  },
  cancelGoalMode() {
    state.goalMode = false;
    state.exploreHereRobot = null;
  },
  finishGoal(target: Point) {
    state.lastTarget = target;
    state.goalMode = false;
    state.exploreHereRobot = null;
  }
};
