import assert from 'node:assert/strict';
import test from 'node:test';
import { parseLiveReplicaFrame, type LiveReplicaFrame } from '../src/lib/components/map3d/liveReplicaFrame.ts';
import {
  compatibleSolutionOrders,
  liveTelemetryDeadline,
  liveTelemetryMapRobot,
  liveTelemetryTransform,
  navigationPoint
} from '../src/lib/components/map3d/liveTelemetry.ts';
import { mergeRobotState } from '../src/lib/stores/robotStateMerge.ts';
import type { Pose, RobotState } from '../src/lib/types/protocol.ts';

const mission = '12345678-1234-4234-8234-567812345678';
const identity = [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]];
// Navigation -> component: a quarter turn, a translation and a height.
const componentNavigation = [[0, -1, 0, 10], [1, 0, 0, 20], [0, 0, 1, 1], [0, 0, 0, 1]];
const placement: Pose = { x: 4, y: -2, z: 1.5, yaw: Math.PI / 2 };

/** `robot_state` in server/swarmdeck_server/api/state.py: navigation -> world. */
function toWorld<T extends { x: number; y: number; z?: number; yaw?: number }>(point: T, at: Pose): T {
  const c = Math.cos(at.yaw), s = Math.sin(at.yaw);
  const value = { ...point, x: at.x + point.x * c - point.y * s, y: at.y + point.x * s + point.y * c };
  if (point.z !== undefined) value.z = (at.z ?? 0) + point.z;
  if (point.yaw !== undefined) value.yaw = point.yaw + at.yaw;
  return value;
}

function frame(member = false): LiveReplicaFrame {
  return parseLiveReplicaFrame({
    version: 1, mission_id: mission, session_id: mission,
    component_id: member ? `deployment:${mission}` : 'component:a',
    frame_id: member ? 'deployment' : 'component:a', solution_order: member ? [0, -1] : [5, 1],
    robots: [{
      robot_id: 'r0', mission_id: mission, component_id: member ? `deployment:${mission}` : 'component:a',
      navigation_frame: 'r0/map', run_id: 'run-0', solution_order: member ? [0, -1] : [4, 1],
      T_component_navigation: member
        ? [[0, -1, 0, 4], [1, 0, 0, -2], [0, 0, 1, 1.5], [0, 0, 0, 1]]
        : componentNavigation,
      ...(member ? { member: { component_id: 'component:a', solution_order: [4, 1] } } : {}),
      pose: { x: 0, y: 0, z: 0, yaw: 0 }, goal: null, planned_path: [],
      freshness: { pose_s: 0, goal_s: null, path_s: null }
    }]
  });
}

/**
 * The robot_state the server sends for a navigation-frame pose and route;
 * `sentAge` is its `telemetry_age_s`, null for an older server without it.
 */
function robotState(pose = { x: 2, y: 1, z: -0.25, yaw: -0.4 }, age = 0.2, sentAge: number | null = age): RobotState {
  const route = [{ x: 2, y: 1, z: -0.25 }, { x: 3, y: 1 }];
  return {
    robot_id: 'r0', online: true, navigation_transform: placement,
    pose: toWorld(pose, placement), goal: toWorld({ x: 3, y: 1, z: 0 }, placement),
    planned_path: route.map((point) => toWorld(point, placement)),
    global_planned_path: route.map((point) => toWorld(point, placement)),
    local_planned_path: [],
    live_mapping: {
      robot_id: 'r0', mission_id: mission, component_id: 'component:a', navigation_frame: 'r0/map',
      robot_map_epoch: 0, run_id: 'run-0', solution_order: [4, 1],
      T_component_navigation: componentNavigation, authority_age_s: age,
      ...(sentAge === null ? {} : { telemetry_age_s: sentAge }), pose, goal: null
    }
  } as unknown as RobotState;
}

test('solution orders are compatible exactly as the server decides', () => {
  assert.equal(compatibleSolutionOrders([4, 1], [9, 1]), true);
  assert.equal(compatibleSolutionOrders([0, -1], [0, -1]), true);
  assert.equal(compatibleSolutionOrders([0, -1], [4, 1]), false);
  assert.equal(compatibleSolutionOrders([4, 1], [4, 2]), false);
});

test('a world-frame robot_state point returns to the navigation frame the server placed it from', () => {
  const local = { x: 2, y: 1, z: -0.25 };
  const back = navigationPoint(toWorld(local, placement), placement);
  for (const axis of ['x', 'y', 'z'] as const) assert.ok(Math.abs(back[axis] - local[axis]) < 1e-12, axis);
  // A point without a height had none added.
  assert.equal(navigationPoint(toWorld({ x: 2, y: 1 }, placement), placement).z, 0);
  // An older server sends no placement height; it reads as 0.
  const { z: _z, ...planar } = placement;
  assert.ok(Math.abs(navigationPoint({ x: 3, y: 0, z: 1.25 }, planar as Pose).z - 1.25) < 1e-12);
  assert.deepEqual(navigationPoint({ x: 3, y: 0 }, undefined), { x: 3, y: 0, z: 0 });
});

test('a current, matching robot_state is placed; each mismatch or stale authority hides it', () => {
  const live = frame();
  const at = (state: RobotState, receivedAt = 1000, now = 1500) =>
    liveTelemetryTransform(live, live.robots[0], { state, receivedAt }, now);
  assert.equal(at(robotState()), componentNavigation, 'a component robot follows its own authority');
  assert.notEqual(at(robotState(), 1000, 1000 + 2800), null);
  assert.equal(at(robotState(), 1000, 1000 + 2801), null, 'authority age plus time since receipt');
  assert.equal(liveTelemetryTransform(live, live.robots[0], { state: robotState(), receivedAt: undefined }, 1500), null);
  const edits: [string, (state: RobotState) => void][] = [
    ['mission', (state) => { state.live_mapping!.mission_id = 'other'; }],
    ['component', (state) => { state.live_mapping!.component_id = 'component:b'; }],
    ['navigation frame', (state) => { state.live_mapping!.navigation_frame = 'r0/odom'; }],
    ['epoch', (state) => { state.live_mapping!.run_id = 'run-1'; }],
    ['frame revision', (state) => { state.live_mapping!.solution_order = [4, 2]; }],
    ['offline', (state) => { state.online = false; }],
    ['no authority', (state) => { state.live_mapping = null; }]
  ];
  for (const [name, edit] of edits) {
    const state = robotState();
    edit(state);
    assert.equal(at(state), null, name);
  }
});

test('a composite member is placed with its registered transform and fenced on its own component', () => {
  const live = frame(true);
  const transform = liveTelemetryTransform(live, live.robots[0], { state: robotState(), receivedAt: 0 }, 0);
  assert.equal(transform, live.robots[0].T_component_navigation);
  const moved = robotState();
  moved.live_mapping!.component_id = `deployment:${mission}`;
  assert.equal(liveTelemetryTransform(live, live.robots[0], { state: moved, receivedAt: 0 }, 0), null);
});

test('3D draws the same pose, goal and routes as 2D for one robot_state', () => {
  // The composite's frame is the world frame the 2D map draws in.
  const live = frame(true);
  const state = robotState();
  const robot = liveTelemetryMapRobot(state, liveTelemetryTransform(live, live.robots[0], { state, receivedAt: 0 }, 0)!);
  // A 2D point without a height is compared in the plane only.
  const near = (a: { x: number; y: number; z?: number }, b: { x: number; y: number; z?: number }) =>
    Math.hypot(a.x - b.x, a.y - b.y, b.z === undefined ? 0 : (a.z ?? 0) - b.z) < 1e-9;
  assert.ok(near(robot.pose, state.pose));
  assert.ok(Math.abs(robot.pose.yaw - state.pose.yaw) < 1e-9);
  assert.ok(near(robot.goal!, state.goal!));
  assert.equal(robot.global_planned_path!.length, 2);
  robot.global_planned_path!.forEach((point, i) => assert.ok(near(point, state.global_planned_path![i]), `${i}`));
  assert.deepEqual(robot.local_planned_path, []);
});

test('a component robot is drawn in component coordinates, keeping route references', () => {
  const state = robotState({ x: 1, y: 2, z: 0, yaw: 0 });
  const robot = liveTelemetryMapRobot(state, componentNavigation);
  assert.deepEqual(robot.pose, { x: 8, y: 21, z: 1, yaw: Math.PI / 2 });
  const route = robot.global_planned_path!;
  assert.ok(Math.abs(route[1].x - 9) < 1e-9 && Math.abs(route[1].y - 23) < 1e-9);
  const again = liveTelemetryMapRobot({ ...state, t_mono: 5 } as RobotState, componentNavigation);
  assert.equal(again.global_planned_path, route, 'an unchanged route is not rebuilt');
  assert.equal(again.goal, robot.goal);
  const moved = liveTelemetryMapRobot(state, frame(true).robots[0].T_component_navigation);
  assert.notEqual(moved.global_planned_path, route, 'a new placement is');
});

test('the next deadline is when the first drawn robot telemetry goes stale', () => {
  const live = frame();
  const sample = { state: robotState(undefined, 0.5), receivedAt: 1000 };
  assert.equal(liveTelemetryDeadline(live, () => sample, 1000), 1000 + 2500 + 1);
  assert.equal(liveTelemetryDeadline(live, () => sample, 3501), null);
  assert.equal(liveTelemetryDeadline(null, () => sample, 1000), null);
});

test('a parked robot resending identical telemetry stays current; a silent one expires', () => {
  const live = frame();
  const current = (state: RobotState, receivedAt: number, now: number) =>
    liveTelemetryTransform(live, live.robots[0], { state, receivedAt }, now) !== null;
  // Parked and healthy: the same payload every second, each 0.2 s old when sent.
  for (let receivedAt = 0; receivedAt <= 10000; receivedAt += 1000) {
    assert.equal(current(robotState(), receivedAt, receivedAt + 999), true, `parked at ${receivedAt} ms`);
  }
  // Moving: a new pose every second.
  for (let receivedAt = 0; receivedAt <= 10000; receivedAt += 1000) {
    const moving = robotState({ x: receivedAt / 1000, y: 1, z: 0, yaw: 0 });
    assert.equal(current(moving, receivedAt, receivedAt + 999), true, `moving at ${receivedAt} ms`);
  }
  // Silent since 0 ms: the keep-alive repeats its stored authority, older each second.
  assert.equal(current(robotState(undefined, 0.2, 2.2), 2000, 2800), true);
  assert.equal(current(robotState(undefined, 0.2, 2.2), 2000, 2801), false);
  // An older server sends no telemetry_age_s: the robot's own age counts from receipt.
  assert.equal(current(robotState(undefined, 0.2, null), 2000, 4800), true);
  assert.equal(current(robotState(undefined, 0.2, null), 2000, 4801), false);
});

test('the send-time telemetry age is a clock: a keep-alive stores it without a redraw', () => {
  const previous = robotState();
  const keepalive = mergeRobotState(previous, robotState(undefined, 0.2, 1.7));
  assert.equal(keepalive.drawable, false);
  assert.equal(keepalive.value.live_mapping?.telemetry_age_s, 1.7);
});

test('pad circles in the live 3D map use the robot navigation transform', () => {
  const state = robotState();
  state.pad_exclusions = [toWorld({drone_id: 'd', x: 1, y: 0, z: 0, radius_m: 2.4}, placement)];
  const projected = liveTelemetryMapRobot(state, componentNavigation);
  const pad = projected.pad_exclusions![0];
  assert.ok(Math.abs(pad.x - 10) < 1e-9);
  assert.ok(Math.abs(pad.y - 21) < 1e-9);
  assert.equal(pad.z, 1);
  assert.equal(pad.radius_m, 2.4);
});
