import type { LiveMapping, Pose, RobotState } from '../../types/protocol.ts';
import type { MapRobot, RoutePoint } from '../map/mapRobot.ts';
import {
  LIVE_REPLICA_FRESHNESS_BUDGET_S,
  type LiveReplicaFrame,
  type LiveReplicaRobot
} from './liveReplicaFrame.ts';

/**
 * Robots over a live replica, drawn from their WebSocket robot_state.
 *
 * The live frame (`liveReplicaPoll.ts`) registers each robot: the mission,
 * component, run and frame revision it is placed in and, for the deployment
 * composite, the transform that places its navigation frame. Whether a robot
 * is current, and where it and its routes are, come from its own robot_state,
 * which arrives every second whether or not the slower live frame does.
 */

/** A robot's latest robot_state and when it arrived. */
export interface LiveTelemetrySample {
  state: RobotState | undefined;
  /** When this browser received that robot_state, in the `now` clock. */
  receivedAt: number | undefined;
}

/** Equal, or two real solutions of one optimizer: `compatible_solution_orders` on the server. */
export function compatibleSolutionOrders(first: readonly number[], second: readonly number[]): boolean {
  if (first[0] === second[0] && first[1] === second[1]) return true;
  if (first[1] === -1 || second[1] === -1) return false;
  return first[1] === second[1];
}

function finite(value: unknown): value is number {
  return typeof value === 'number' && Number.isFinite(value);
}

function isMatrix(value: unknown): value is number[][] {
  return Array.isArray(value) && value.length === 4 &&
    value.every((row) => Array.isArray(row) && row.length === 4 && row.every(finite));
}

function liveMapping(state: RobotState | undefined): LiveMapping | null {
  const value = state?.online === false ? null : state?.live_mapping;
  if (!value || typeof value !== 'object') return null;
  const order = value.solution_order;
  if (!Array.isArray(order) || order.length !== 2 || !order.every(finite) ||
      !finite(value.authority_age_s) ||
      (value.telemetry_age_s !== undefined && !finite(value.telemetry_age_s)) ||
      !isMatrix(value.T_component_navigation) ||
      !value.pose || !finite(value.pose.x) || !finite(value.pose.y) || !finite(value.pose.yaw)) {
    return null;
  }
  return value;
}

/**
 * How old the robot's mapping authority is at `now` (ms), in seconds: its age
 * when the server sent the robot_state, plus the time since it arrived. An
 * older server sends no `telemetry_age_s`; the robot's own age is the best it
 * offers, and it stops sending the authority once the robot is offline.
 */
function authorityAge(mapping: LiveMapping, receivedAt: number, now: number): number {
  return (mapping.telemetry_age_s ?? mapping.authority_age_s) + Math.max(0, now - receivedAt) / 1000;
}

/**
 * The transform from `registered`'s navigation frame into the frame of
 * `frame`, when the robot's own robot_state is current and still the one its
 * registration names; otherwise null and the robot is not drawn.
 *
 * The robot's authority must be in the frame's mission, in the robot's own
 * component (a composite member's), with the registered run and navigation
 * frame and a compatible frame revision. A composite member is placed with the
 * registered member transform; a component robot, like the server does, with
 * its authority's own `T_component_navigation`.
 */
export function liveTelemetryTransform(
  frame: LiveReplicaFrame,
  registered: LiveReplicaRobot,
  sample: LiveTelemetrySample,
  now: number
): number[][] | null {
  const mapping = liveMapping(sample.state);
  const order = registered.member?.solution_order ?? registered.solution_order;
  if (!mapping || sample.receivedAt === undefined || !order ||
      mapping.robot_id !== registered.robot_id ||
      mapping.mission_id !== frame.mission_id ||
      mapping.component_id !== (registered.member?.component_id ?? frame.component_id) ||
      mapping.navigation_frame !== registered.navigation_frame ||
      (registered.run_id !== undefined && mapping.run_id !== registered.run_id) ||
      !compatibleSolutionOrders(mapping.solution_order, order) ||
      authorityAge(mapping, sample.receivedAt, now) > LIVE_REPLICA_FRESHNESS_BUDGET_S) {
    return null;
  }
  return registered.member ? registered.T_component_navigation : mapping.T_component_navigation;
}

/**
 * When the next drawn robot's telemetry goes stale, in the `now` clock, or
 * null when none drawn at `now` will. One millisecond past its last fresh
 * instant.
 */
export function liveTelemetryDeadline(
  frame: LiveReplicaFrame | null,
  telemetry: (robotId: string) => LiveTelemetrySample,
  now: number
): number | null {
  let next: number | null = null;
  for (const robot of frame?.robots ?? []) {
    const sample = telemetry(robot.robot_id);
    if (!liveTelemetryTransform(frame!, robot, sample, now)) continue;
    const lastFresh = now + (LIVE_REPLICA_FRESHNESS_BUDGET_S -
      authorityAge(sample.state!.live_mapping!, sample.receivedAt!, now)) * 1000;
    if (next === null || lastFresh + 1 < next) next = lastFresh + 1;
  }
  return next;
}

/**
 * A world-frame robot_state point back in the robot's navigation frame:
 * the inverse of the server's `robot_state` placement (`to_world`). Without a
 * placement the robot reports in the world frame already. A point without a
 * height had none added and reads as the navigation frame's 0, as the live
 * frame's paths do.
 */
export function navigationPoint(point: RoutePoint, placement: Pose | undefined): RoutePoint & { z: number } {
  if (!placement) return { x: point.x, y: point.y, z: point.z ?? 0 };
  const c = Math.cos(placement.yaw), s = Math.sin(placement.yaw);
  const dx = point.x - placement.x, dy = point.y - placement.y;
  return {
    x: c * dx + s * dy,
    y: -s * dx + c * dy,
    z: point.z === undefined ? 0 : point.z - (placement.z ?? 0)
  };
}

function transformed(transform: number[][], point: { x: number; y: number; z: number }) {
  return {
    x: transform[0][0] * point.x + transform[0][1] * point.y + transform[0][2] * point.z + transform[0][3],
    y: transform[1][0] * point.x + transform[1][1] * point.y + transform[1][2] * point.z + transform[1][3],
    z: transform[2][0] * point.x + transform[2][1] * point.y + transform[2][2] * point.z + transform[2][3]
  };
}

function transformedYaw(yaw: number, transform: number[][]): number {
  const x = transform[0][0] * Math.cos(yaw) + transform[0][1] * Math.sin(yaw);
  const y = transform[1][0] * Math.cos(yaw) + transform[1][1] * Math.sin(yaw);
  return Math.atan2(y, x);
}

// Routes and goals keep their reference while neither they nor the placement
// changed, so the 3D layers (`layerChanges.ts`) do not rebuild them per frame.
const projected = new WeakMap<object, { key: string; value: unknown }>();
const noRoute = Object.freeze([]) as unknown as RoutePoint[];

function reused<T>(source: object, key: string, build: () => T): T {
  const held = projected.get(source);
  if (held && held.key === key) return held.value as T;
  const value = build();
  projected.set(source, { key, value });
  return value;
}

/**
 * The robot as the 3D scene draws it over the replica: its robot_state pose
 * (the authority's navigation-frame pose) and the same goal and routes the 2D
 * map draws, placed with `transform` from `liveTelemetryTransform`.
 */
export function liveTelemetryMapRobot(state: RobotState, transform: number[][]): MapRobot {
  const mapping = state.live_mapping!;
  const placement = state.navigation_transform;
  const key = JSON.stringify([transform, placement ?? null]);
  const place = (point: RoutePoint) => Object.freeze(transformed(transform, navigationPoint(point, placement)));
  const route = (path: RoutePoint[] | undefined) =>
    path && path.length > 0
      ? reused(path, key, () => Object.freeze(path.map(place)) as unknown as RoutePoint[])
      : noRoute;
  const pose = { x: mapping.pose.x, y: mapping.pose.y, z: mapping.pose.z ?? 0 };
  return {
    ...state,
    pose: { ...transformed(transform, pose), yaw: transformedYaw(mapping.pose.yaw, transform) },
    pad_exclusions: state.pad_exclusions
      ? reused(state.pad_exclusions, key, () => state.pad_exclusions!.map(pad => ({...pad, ...place(pad)})))
      : undefined,
    goal: state.goal ? reused(state.goal, key, () => place(state.goal!)) : null,
    planned_path: route(state.planned_path),
    global_planned_path: route(state.global_planned_path),
    local_planned_path: route(state.local_planned_path)
  };
}
